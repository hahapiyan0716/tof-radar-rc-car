// VL53L0X 模擬晶片（Wokwi Custom Chip）
//
// Wokwi 沒有內建 VL53L0X，這個晶片模擬韌體會用到的暫存器行為，讓 Pololu 函式庫的
// init()、setAddress()、setMeasurementTimingBudget() 與韌體的單次量測流程能照常執行：
//   - 0xC0 IDENTIFICATION_MODEL_ID 回傳 0xEE
//   - 0x8A I2C_SLAVE_DEVICE_ADDRESS 寫入後改變 I2C 位址（預設 0x29）
//   - 0x00 SYSRANGE_START 寫入 bit0 = 1 → 經過 MEASURE_US 後 0x13 RESULT_INTERRUPT_STATUS = 0x04，
//     距離寫在 0x1E～0x1F（RESULT_RANGE_STATUS + 10，大端序）
//   - 0x0B SYSTEM_INTERRUPT_CLEAR 寫入 → 清除完成旗標
//   - 0x83 讀值不為 0（getSpadInfo() 會等它變成非 0）
//   - XSHUT 拉低 → 晶片關閉、位址回到 0x29；放開後重新開機
// 其餘暫存器當成一般記憶體，寫什麼讀回什麼。
//
// 距離來源：模擬器裡點選晶片可拖動滑桿（leftMm／frontMm／rightMm）。
// SERVO 腳接到伺服機的 PWM 時，晶片量測脈寬換算角度，依角度選左、前、右三個距離之一；
// 沒接（車尾感測器）就一律用 frontMm。滑桿拉到 2000 代表「量程內沒有目標」，回傳 8190。
//
// 編譯：wokwi-cli chip compile vl53l0x.chip.c -o vl53l0x.chip.wasm

#include "wokwi-api.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define DEFAULT_ADDR 0x29
#define MEASURE_US 22000          // 單次量測時間，對應韌體設定的 20 ms 時間預算
#define NO_TARGET_MM 8190         // 實際感測器在量程內沒有目標時的讀值

// 伺服角度換算，必須和 firmware/include/config.h 一致：
// us = SERVO_CENTER_US + SERVO_DIR × SERVO_US_PER_DEG × deg，SERVO_DIR = -1
#define SERVO_CENTER_US 1500.0f
#define SERVO_US_PER_DEG 11.1f
#define SERVO_DIR (-1.0f)
#define SECTOR_EDGE_DEG 30.0f     // |角度| ≤ 30° 算正前方（韌體 9 點中的 -20、0、+20）

typedef struct {
    uint8_t regs[256];
    uint8_t addr;
    bool powered;
    bool measuring;

    // I2C 交易狀態
    bool expect_index;            // 寫入交易的第一個位元組是暫存器位址
    uint8_t index;

    pin_t xshut;
    pin_t servo;
    uint64_t servo_rise_ns;
    float servo_deg;

    timer_t measure_timer;
    uint32_t attr_left, attr_front, attr_right, attr_fail;
    uint32_t noise_seed;
} chip_state_t;

static void reset_regs(chip_state_t *c) {
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[0xC0] = 0xEE;   // IDENTIFICATION_MODEL_ID
    c->regs[0x91] = 0x3C;   // stop_variable，實際值因晶片而異
    c->regs[0x92] = 0x2C;   // SPAD 資訊：數量 44、非 aperture 型
    c->regs[0x14] = 0x58;   // RESULT_RANGE_STATUS：量測有效
    c->addr = DEFAULT_ADDR;
    c->measuring = false;
}

static bool failing(chip_state_t *c) {
    return attr_read(c->attr_fail) != 0;
}

static uint32_t current_distance(chip_state_t *c) {
    uint32_t attr = c->attr_front;
    if (c->servo_deg < -SECTOR_EDGE_DEG) attr = c->attr_left;
    else if (c->servo_deg > SECTOR_EDGE_DEG) attr = c->attr_right;
    uint32_t mm = attr_read(attr);
    if (mm >= 2000) return NO_TARGET_MM;

    // ±5 mm 雜訊（線性同餘亂數），讓讀值不會完全固定
    c->noise_seed = c->noise_seed * 1103515245u + 12345u;
    int32_t noisy = (int32_t)mm + (int32_t)((c->noise_seed >> 16) % 11) - 5;
    return noisy < 0 ? 0 : (uint32_t)noisy;
}

static void on_measure_done(void *user_data) {
    chip_state_t *c = user_data;
    if (!c->powered || !c->measuring) return;
    uint32_t mm = current_distance(c);
    c->regs[0x1E] = (uint8_t)(mm >> 8);
    c->regs[0x1F] = (uint8_t)(mm & 0xFF);
    c->regs[0x13] = 0x04;   // RESULT_INTERRUPT_STATUS：新量測完成
    c->measuring = false;
}

static void start_measure(chip_state_t *c) {
    c->regs[0x13] = 0x00;
    c->measuring = true;
    timer_start(c->measure_timer, MEASURE_US, false);
}

static void write_reg(chip_state_t *c, uint8_t reg, uint8_t value) {
    bool page0 = c->regs[0xFF] == 0x00;   // 0xFF 不為 0 時，0x00 等位址屬於其他頁面（初始化流程用）
    switch (reg) {
    case 0x00:   // SYSRANGE_START
        if (page0) {
            if (value & 0x01) start_measure(c);
            c->regs[0x00] = value & ~0x01;   // 開始量測後 bit0 由晶片清除
            return;
        }
        break;
    case 0x0B:   // SYSTEM_INTERRUPT_CLEAR
        if (value & 0x07) c->regs[0x13] = 0x00;
        return;
    case 0x8A:   // I2C_SLAVE_DEVICE_ADDRESS
        c->addr = value & 0x7F;
        break;
    default:
        break;
    }
    c->regs[reg] = value;
}

static uint8_t read_reg(chip_state_t *c, uint8_t reg) {
    if (reg == 0x83 && c->regs[0x83] == 0x00) return 0x01;   // getSpadInfo() 等待非 0
    return c->regs[reg];
}

// ---------- I2C ----------

static bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
    chip_state_t *c = user_data;
    if (!c->powered || failing(c) || address != c->addr) return false;   // NACK
    if (!read) c->expect_index = true;
    return true;
}

static uint8_t on_i2c_read(void *user_data) {
    chip_state_t *c = user_data;
    return read_reg(c, c->index++);   // 連續讀取時位址自動遞增
}

static bool on_i2c_write(void *user_data, uint8_t data) {
    chip_state_t *c = user_data;
    if (c->expect_index) {
        c->index = data;
        c->expect_index = false;
    } else {
        write_reg(c, c->index++, data);
    }
    return true;
}

static void on_i2c_disconnect(void *user_data) {
    (void)user_data;
}

// ---------- XSHUT 與 SERVO 腳 ----------

static void on_xshut_change(void *user_data, pin_t pin, uint32_t value) {
    (void)pin;
    chip_state_t *c = user_data;
    if (value == LOW) {
        c->powered = false;
        timer_stop(c->measure_timer);
        reset_regs(c);
    } else {
        c->powered = true;
    }
}

static void on_servo_change(void *user_data, pin_t pin, uint32_t value) {
    (void)pin;
    chip_state_t *c = user_data;
    uint64_t now = get_sim_nanos();
    if (value == HIGH) {
        c->servo_rise_ns = now;
        return;
    }
    float us = (float)(now - c->servo_rise_ns) / 1000.0f;
    if (us < 400.0f || us > 2600.0f) return;   // 不是伺服脈波（或伺服已停止輸出），沿用上一個角度
    c->servo_deg = (us - SERVO_CENTER_US) / (SERVO_DIR * SERVO_US_PER_DEG);
}

void chip_init(void) {
    chip_state_t *c = calloc(1, sizeof(chip_state_t));
    reset_regs(c);
    c->noise_seed = 0x1234u;

    c->attr_left = attr_init("leftMm", 800);
    c->attr_front = attr_init("frontMm", 800);
    c->attr_right = attr_init("rightMm", 800);
    c->attr_fail = attr_init("fail", 0);

    const timer_config_t timer_cfg = {
        .user_data = c,
        .callback = on_measure_done,
    };
    c->measure_timer = timer_init(&timer_cfg);

    // XSHUT 沒接時視為高電位（實際模組板上也有上拉電阻）
    c->xshut = pin_init("XSHUT", INPUT_PULLUP);
    c->powered = pin_read(c->xshut) == HIGH;
    const pin_watch_config_t xshut_cfg = {
        .user_data = c,
        .edge = BOTH,
        .pin_change = on_xshut_change,
    };
    pin_watch(c->xshut, &xshut_cfg);

    c->servo = pin_init("SERVO", INPUT_PULLDOWN);
    const pin_watch_config_t servo_cfg = {
        .user_data = c,
        .edge = BOTH,
        .pin_change = on_servo_change,
    };
    pin_watch(c->servo, &servo_cfg);

    const i2c_config_t i2c_cfg = {
        .user_data = c,
        .address = 0,   // 0 = 收到所有位址的交易，由 on_i2c_connect 依目前位址決定是否 ACK
        .scl = pin_init("SCL", INPUT_PULLUP),
        .sda = pin_init("SDA", INPUT_PULLUP),
        .connect = on_i2c_connect,
        .read = on_i2c_read,
        .write = on_i2c_write,
        .disconnect = on_i2c_disconnect,
    };
    i2c_init(&i2c_cfg);
}
