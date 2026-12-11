#include "tof.h"

#include <Arduino.h>
#include <VL53L0X.h>
#include <Wire.h>

static VL53L0X sensors[2];
static uint8_t stop_variable[2];   // 單次量測啟動時需要的值，函式庫把它設為 private，這裡自己讀一份
static bool rear_ready;            // 車尾感測器已完成初始化（開機失敗時由 G6 重試）

// 與 Pololu 函式庫 init() 相同的讀法：取得 stop_variable
static uint8_t read_stop_variable(VL53L0X &s) {
    s.writeReg(0x80, 0x01);
    s.writeReg(0xFF, 0x01);
    s.writeReg(0x00, 0x00);
    uint8_t v = s.readReg(0x91);
    s.writeReg(0x00, 0x01);
    s.writeReg(0xFF, 0x00);
    s.writeReg(0x80, 0x00);
    return v;
}

static bool i2c_present(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

static bool setup_sensor(VL53L0X &s, uint8_t idx) {
    s.setTimeout(TOF_TIMEOUT_MS);
    if (!s.setMeasurementTimingBudget(TOF_BUDGET_US)) return false;
    stop_variable[idx] = read_stop_variable(s);
    return s.last_status == 0;
}

bool tof_init_pair() {
    // 1. 車尾感測器 XSHUT 拉低，讓匯流排上只剩前方感測器
    pinMode(PIN_XSHUT_REAR, OUTPUT);
    digitalWrite(PIN_XSHUT_REAR, LOW);
    delay(10);   // 只在 G0 X0 初始化時阻塞，loop() 運作期間不使用 delay()

    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    VL53L0X &front = sensors[TOF_FRONT];
    VL53L0X &rear = sensors[TOF_REAR];
    rear_ready = false;
    front.setBus(&Wire);
    rear.setBus(&Wire);

    // 2. 初始化前方感測器並改位址為 0x30。
    //    從 X7 重置回到 X0 時，前方感測器沒有斷電，位址已經是 0x30，就直接沿用。
    if (i2c_present(TOF_ADDR_FRONT)) {
        // setAddress() 會先把位址暫存器寫給物件目前記錄的位址；車尾關閉時那個位址沒有裝置，
        // 這次寫入沒有作用，只用來更新物件記錄的位址
        front.setAddress(TOF_ADDR_FRONT);
        if (!front.init()) {
            Serial.println("[tof] 前方感測器重新初始化失敗（0x30）");
            return false;
        }
    } else {
        front.setAddress(0x29);
        if (!front.init()) {
            Serial.println("[tof] 前方感測器初始化失敗（0x29 沒有回應）");
            return false;
        }
        front.setAddress(TOF_ADDR_FRONT);
    }
    if (!setup_sensor(front, TOF_FRONT)) {
        Serial.println("[tof] 前方感測器設定失敗");
        return false;
    }

    // 3. 放開 XSHUT，等車尾感測器開機（規格最長 1.2 ms）
    digitalWrite(PIN_XSHUT_REAR, HIGH);
    delay(10);

    // 4. 初始化車尾感測器，維持 0x29。
    //    失敗時不回報 init_fail：與運轉中車尾失效一樣降級（只禁止後退），由 G6 X60 每 REAR_RETRY_MS 重試初始化
    rear.setAddress(TOF_ADDR_REAR);
    rear.setTimeout(TOF_TIMEOUT_MS);
    rear_ready = rear.init() && setup_sensor(rear, TOF_REAR);
    if (rear_ready) {
        Serial.println("[tof] 兩顆感測器初始化完成（前 0x30、後 0x29）");
    } else {
        Serial.println("[tof] 前方感測器初始化完成；車尾感測器初始化失敗，禁止後退並持續重試");
    }
    return true;
}

bool tof_rear_ready() { return rear_ready; }

bool tof_init_rear() {
    VL53L0X &rear = sensors[TOF_REAR];
    // 先用一次空交易確認有沒有回應：沒接時只失敗這一筆（ESP32 核心印一行錯誤），不跑完整的 init()
    if (!i2c_present(TOF_ADDR_REAR)) return false;
    rear.setTimeout(TOF_TIMEOUT_MS);   // init() 內的校正也受逾時保護，避免感測器異常時卡住 loop()
    rear_ready = rear.init() && setup_sensor(rear, TOF_REAR);
    return rear_ready;
}

bool tof_start(TofId id) {
    VL53L0X &s = sensors[id];
    // 先清除上一次的完成旗標，data_ready 才不會讀到舊結果
    s.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    // 第一筆就沒有回應（線路鬆脫、感測器失效）時不再送後面 7 筆：
    // 每筆失敗的交易 ESP32 核心都會印一行錯誤，序列埠塞滿後 loop() 會被拖慢
    if (s.last_status != 0) return false;
    // 以下與函式庫 readRangeSingleMillimeters() 的啟動部分相同，但不等待完成
    s.writeReg(0x80, 0x01);
    s.writeReg(0xFF, 0x01);
    s.writeReg(0x00, 0x00);
    s.writeReg(0x91, stop_variable[id]);
    s.writeReg(0x00, 0x01);
    s.writeReg(0xFF, 0x00);
    s.writeReg(0x80, 0x00);
    s.writeReg(VL53L0X::SYSRANGE_START, 0x01);
    // 失敗時 data_ready 不會成立，由 Grafcet 的 tof_timeout 轉移處理（5.2 節）
    return s.last_status == 0;
}

bool tof_data_ready(TofId id) {
    VL53L0X &s = sensors[id];
    uint8_t st = s.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (s.last_status != 0) return false;
    return (st & 0x07) != 0;
}

bool tof_bus_ok(TofId id) { return sensors[id].last_status == 0; }

uint16_t tof_read_mm(TofId id) {
#if TEST_REAR_FAIL
    if (id == TOF_REAR) return TOF_ERR;
#endif
    VL53L0X &s = sensors[id];
    uint16_t mm = s.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    bool ok = s.last_status == 0;
    s.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    return ok ? mm : TOF_ERR;
}

RangeSample validate_range(uint16_t raw, uint32_t ts) {
    RangeSample r{0, RF_INVALID, ts};
    if (raw == 65535 || raw == TOF_ERR) return r;
    if (raw >= 8190 || raw > RANGE_MAX) {   // 8190／8191：量程內沒有目標，視為暢通
        r.mm = RANGE_MAX;
        r.flag = RF_OUT_OF_RANGE;
        return r;
    }
    r.mm = raw;
    r.flag = RF_OK;
    return r;
}
