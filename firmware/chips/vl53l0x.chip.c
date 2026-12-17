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
// 距離來源：模擬器裡點選晶片可拖動滑桿（frontMm）。滑桿拉到 2000 代表「量程內沒有目標」，回傳 8190。
// 前後兩顆感測器現在都固定朝向，SERVO 腳都不接，一律用 frontMm。
// （SERVO 腳與 leftMm／rightMm 是舊的伺服掃描版本留下的：接上伺服 PWM 時會依角度選左、前、右三個距離之一。
//   保留在晶片裡，是因為移除要重新編譯 .wasm；diagram.json 與 chip.json 都已不再使用。）
//
// 編譯：wokwi-cli chip compile vl53l0x.chip.c -o vl53l0x.chip.wasm
// （只改註解不必重新編譯：註解不會影響 .wasm 的內容）
//
// 程式結構：Wokwi 呼叫 chip_init() 建立晶片，之後所有動作都由事件 callback 驅動
//   I²C 交易 → on_i2c_connect／read／write／disconnect
//   腳位變化 → on_xshut_change、on_servo_change
//   計時器到期 → on_measure_done

#include "wokwi-api.h"   // Wokwi Custom Chip 的 API（pin、timer、i2c、attr）
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define DEFAULT_ADDR 0x29         // VL53L0X 出廠 I²C 位址
#define MEASURE_US 22000          // 單次量測時間，對應韌體設定的 20 ms 時間預算
#define NO_TARGET_MM 8190         // 實際感測器在量程內沒有目標時的讀值

// 伺服角度換算，必須和 firmware/include/config.h 一致：
// us = SERVO_CENTER_US + SERVO_DIR × SERVO_US_PER_DEG × deg，SERVO_DIR = -1
#define SERVO_CENTER_US 1500.0f
#define SERVO_US_PER_DEG 11.1f
#define SERVO_DIR (-1.0f)
#define SECTOR_EDGE_DEG 30.0f     // |角度| ≤ 30° 算正前方（韌體 9 點中的 -20、0、+20）

// 一顆晶片的全部狀態（每顆晶片各有一份，透過 user_data 傳給 callback）
typedef struct {
    uint8_t regs[256];            // 模擬的暫存器（8 bit 位址空間）
    uint8_t addr;                 // 目前的 I²C 位址
    bool powered;                 // XSHUT 為高電位 = 開機
    bool measuring;               // 量測進行中

    // I2C 交易狀態
    bool expect_index;            // 寫入交易的第一個位元組是暫存器位址
    uint8_t index;                // 目前讀寫的暫存器位址（每讀寫一個位元組自動 +1）

    pin_t xshut;                  // XSHUT 腳
    pin_t servo;                  // SERVO 腳（接到伺服的 PWM，用來知道目前朝哪個方向）
    uint64_t servo_rise_ns;       // 伺服脈波上升緣的模擬時間（ns）
    float servo_deg;              // 由脈寬換算出的角度

    timer_t measure_timer;        // 量測完成的計時器
    uint32_t attr_left, attr_front, attr_right, attr_fail;   // 模擬器面板上的滑桿與開關
    uint32_t noise_seed;          // 亂數種子（產生雜訊用）
} chip_state_t;

// 開機（或 XSHUT 拉低）時把暫存器恢復成預設值
static void reset_regs(chip_state_t *c) {
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[0xC0] = 0xEE;   // IDENTIFICATION_MODEL_ID
    c->regs[0x91] = 0x3C;   // stop_variable，實際值因晶片而異
    c->regs[0x92] = 0x2C;   // SPAD 資訊：數量 44、非 aperture 型
    c->regs[0x14] = 0x58;   // RESULT_RANGE_STATUS：量測有效
    c->addr = DEFAULT_ADDR;
    c->measuring = false;
}

// 面板上的 fail 開關：打開時晶片完全不回應 I²C，模擬感測器故障或線路鬆脫
static bool failing(chip_state_t *c) {
    return attr_read(c->attr_fail) != 0;
}

// 依伺服角度決定這次量到的距離（左／前／右三個滑桿之一），並加上少量雜訊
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

// 計時器到期：量測完成，把距離寫進結果暫存器並設定完成旗標
static void on_measure_done(void *user_data) {
    chip_state_t *c = user_data;
    if (!c->powered || !c->measuring) return;
    uint32_t mm = current_distance(c);
    c->regs[0x1E] = (uint8_t)(mm >> 8);     // 高位元組
    c->regs[0x1F] = (uint8_t)(mm & 0xFF);   // 低位元組
    c->regs[0x13] = 0x04;   // RESULT_INTERRUPT_STATUS：新量測完成
    c->measuring = false;
}

// 開始一次量測：清除完成旗標，MEASURE_US 後由 on_measure_done 完成
static void start_measure(chip_state_t *c) {
    c->regs[0x13] = 0x00;
    c->measuring = true;
    timer_start(c->measure_timer, MEASURE_US, false);   // false = 只觸發一次，不重複
}

// 韌體寫入一個暫存器：少數暫存器有特殊行為，其餘直接存起來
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
        if (value & 0x07) c->regs[0x13] = 0x00;   // 清除完成旗標
        return;
    case 0x8A:   // I2C_SLAVE_DEVICE_ADDRESS
        c->addr = value & 0x7F;   // 7 bit 位址，之後只回應新位址
        break;
    default:
        break;
    }
    c->regs[reg] = value;
}

// 韌體讀取一個暫存器
static uint8_t read_reg(chip_state_t *c, uint8_t reg) {
    if (reg == 0x83 && c->regs[0x83] == 0x00) return 0x01;   // getSpadInfo() 等待非 0
    return c->regs[reg];
}

// ---------- I2C ----------

// 一筆 I²C 交易開始（主機送出位址）：回傳 true = ACK（有回應），false = NACK
static bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
    chip_state_t *c = user_data;
    if (!c->powered || failing(c) || address != c->addr) return false;   // NACK
    if (!read) c->expect_index = true;
    return true;
}

// 主機要讀一個位元組
static uint8_t on_i2c_read(void *user_data) {
    chip_state_t *c = user_data;
    return read_reg(c, c->index++);   // 連續讀取時位址自動遞增
}

// 主機寫入一個位元組：第一個是暫存器位址，之後是資料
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

// 交易結束（STOP），這個晶片不需要處理
static void on_i2c_disconnect(void *user_data) {
    (void)user_data;
}

// ---------- XSHUT 與 SERVO 腳 ----------

// XSHUT 變化：LOW = 關機（位址也回到 0x29），HIGH = 開機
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

// SERVO 腳變化：記下上升緣時間，下降緣時算出脈寬並換算成角度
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
    c->servo_deg = (us - SERVO_CENTER_US) / (SERVO_DIR * SERVO_US_PER_DEG);   // 韌體換算公式的反運算
}

// Wokwi 啟動模擬時呼叫一次：配置狀態、建立面板屬性、計時器、腳位監看與 I²C
void chip_init(void) {
    chip_state_t *c = calloc(1, sizeof(chip_state_t));
    reset_regs(c);
    c->noise_seed = 0x1234u;

    // 面板屬性（名稱要和 vl53l0x.chip.json 一致），預設 800 mm、故障關閉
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

    // SERVO 沒接時下拉為低電位，不會產生脈波，角度維持 0（一律用 frontMm）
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
