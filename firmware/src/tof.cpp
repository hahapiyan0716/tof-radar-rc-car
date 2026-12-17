// ============================================================================
// tof.cpp — 兩顆 VL53L0X 共用的 FB：A11／A61、A12／A62、A13／A63，以及開機初始化 tof_init_pair()
//
// 使用 Pololu 的 VL53L0X 函式庫做初始化（init() 內有複雜的校正流程），
// 但量測改成自己寫的非阻塞版本（start → data_ready → read），
// 暫存器操作與函式庫的 readRangeSingleMillimeters() 相同，只是不在函式裡等待。
//
// 兩顆感測器出廠 I²C 位址都是 0x29，接在同一條匯流排上會衝突，所以開機時：
//   1. 用 XSHUT 把車尾關掉 → 匯流排上只剩前方
//   2. 把前方改成 0x30
//   3. 放開 XSHUT 讓車尾開機 → 車尾維持 0x29
// 位址設定在斷電後會恢復成 0x29，所以每次開機都要重做一次。
// ============================================================================
#include "tof.h"

#include <Arduino.h>
#include <VL53L0X.h>   // Pololu VL53L0X 函式庫
#include <Wire.h>      // I²C

static VL53L0X sensors[2];         // [TOF_FRONT]、[TOF_REAR]
static uint8_t stop_variable[2];   // 單次量測啟動時需要的值，函式庫把它設為 private，這裡自己讀一份
static bool rear_ready;            // 車尾感測器已完成初始化（開機失敗時由 G6 重試）

// 與 Pololu 函式庫 init() 相同的讀法：取得 stop_variable
// （這串暫存器寫入沿用 ST 官方 API 的做法，Pololu 函式庫也一樣；ST 沒有公開各暫存器的意義）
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

// 用一次空的 I²C 交易確認該位址有沒有裝置回應（ACK）
static bool i2c_present(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;   // 0 = 成功（有 ACK）
}

// init() 之後的共同設定：逾時、量測時間預算、讀 stop_variable
static bool setup_sensor(VL53L0X &s, uint8_t idx) {
    s.setTimeout(TOF_TIMEOUT_MS);
    if (!s.setMeasurementTimingBudget(TOF_BUDGET_US)) return false;
    stop_variable[idx] = read_stop_variable(s);
    return s.last_status == 0;   // last_status：上一筆 I²C 交易的結果，0 = 成功
}

bool tof_init_pair() {
    // 1. 車尾感測器 XSHUT 拉低，讓匯流排上只剩前方感測器
    pinMode(PIN_XSHUT_REAR, OUTPUT);
    digitalWrite(PIN_XSHUT_REAR, LOW);
    delay(10);   // 只在 G0 X0 初始化時阻塞，loop() 運作期間不使用 delay()

    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);   // 線路異常時，單筆交易最多卡 10 ms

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
        front.setAddress(0x29);   // 物件先指向出廠位址
        if (!front.init()) {
            Serial.println("[tof] 前方感測器初始化失敗（0x29 沒有回應）");
            return false;
        }
        front.setAddress(TOF_ADDR_FRONT);   // 寫入感測器的位址暫存器，之後它只回應 0x30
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
    rear.setAddress(TOF_ADDR_REAR);   // 0x29 本來就是預設值，這裡只更新物件記錄的位址
    rear.setTimeout(TOF_TIMEOUT_MS);
    rear_ready = rear.init() && setup_sensor(rear, TOF_REAR);
    if (rear_ready) {
        Serial.println("[tof] 兩顆感測器初始化完成（前 0x30、後 0x29）");
    } else {
        Serial.println("[tof] 前方感測器初始化完成；車尾感測器初始化失敗，禁止後退並持續重試");
    }
    return true;   // 只要前方成功就算初始化成功
}

bool tof_rear_ready() { return rear_ready; }

// G6 在車子停止時呼叫：重試車尾初始化
bool tof_init_rear() {
    VL53L0X &rear = sensors[TOF_REAR];
    // 先用一次空交易確認有沒有回應：沒接時只失敗這一筆（ESP32 核心印一行錯誤），不跑完整的 init()
    if (!i2c_present(TOF_ADDR_REAR)) return false;
    rear.setTimeout(TOF_TIMEOUT_MS);   // init() 內的校正也受逾時保護，避免感測器異常時卡住 loop()
    rear_ready = rear.init() && setup_sensor(rear, TOF_REAR);
    return rear_ready;
}

// A11／A61：發出單次量測，不等待結果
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
    s.writeReg(VL53L0X::SYSRANGE_START, 0x01);   // 0x01 = 單次量測模式，開始量
    // 失敗時 data_ready 不會成立，由 Grafcet 的 tof_timeout 轉移處理（5.2 節）
    return s.last_status == 0;
}

// A11／A61：量測完成了沒（讀中斷狀態暫存器）
bool tof_data_ready(TofId id) {
    VL53L0X &s = sensors[id];
    uint8_t st = s.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (s.last_status != 0) return false;   // I²C 失敗：當作還沒好，交給逾時或 poll_fail 處理
    return (st & 0x07) != 0;   // 低 3 bit 不為 0 = 有新結果
}

bool tof_bus_ok(TofId id) { return sensors[id].last_status == 0; }

// A11／A61：讀出距離並清除完成旗標
uint16_t tof_read_mm(TofId id) {
#if TEST_REAR_FAIL
    if (id == TOF_REAR) return TOF_ERR;   // 故障注入：車尾一律回傳錯誤
#endif
    VL53L0X &s = sensors[id];
    // 距離在 RESULT_RANGE_STATUS 往後 10 個位元組的 16 bit 暫存器（與函式庫相同）
    uint16_t mm = s.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    bool ok = s.last_status == 0;   // 先記下讀值這筆的結果，下一行的寫入會覆蓋 last_status
    s.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    return ok ? mm : TOF_ERR;
}

// A12／A62：原始讀值 → RangeSample（距離＋旗標＋量測開始時間）
RangeSample validate_range(uint16_t raw, uint32_t ts) {
    RangeSample r{0, RF_INVALID, ts};
    if (raw == 65535 || raw == TOF_ERR) return r;   // 65535：函式庫的逾時值；TOF_ERR：I²C 錯誤
    if (raw >= 8190 || raw > RANGE_MAX) {   // 8190／8191：量程內沒有目標，視為暢通
        r.mm = RANGE_MAX;
        r.flag = RF_OUT_OF_RANGE;
        return r;
    }
    r.mm = raw;
    r.flag = RF_OK;
    return r;
}

// ---------------- A13／A63 平滑距離（前後共用） ----------------

void smoother_reset(RangeSmoother &sm) { sm.n = sm.pos = sm.invalid_run = 0; }

// 取中位數：複製一份再排序，不改動原陣列
static uint16_t median(const uint16_t *v, uint8_t n) {
    uint16_t a[RANGE_MEDIAN_N];
    for (uint8_t i = 0; i < n; i++) a[i] = v[i];
    for (uint8_t i = 1; i < n; i++) {   // 最多 3 筆，插入排序即可
        uint16_t x = a[i];
        int8_t j = i - 1;
        while (j >= 0 && a[j] > x) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = x;
    }
    return a[n / 2];   // n = 1 → a[0]；n = 2 → a[1]（兩筆中較大的）；n = 3 → a[1]
}

// 中位數能濾掉單筆突然跳很大或很小的雜訊，又不像平均值那樣被極端值拉走。
// 超量程（RF_OUT_OF_RANGE，以 RANGE_MAX 代入）也算有效值，代表「很遠、暢通」。
void range_smooth(RangeSmoother &sm, const RangeSample &s, RangeData &out, uint32_t now) {
    if (s.flag == RF_INVALID) {
        if (sm.invalid_run < 255) sm.invalid_run++;   // 避免 uint8_t 溢位回到 0
        if (sm.invalid_run >= RANGE_INVALID_LIMIT) {
            out.valid = false;
            sm.n = 0;   // 恢復後重新累積，不混用失效前的舊資料
        }
        // 未達連續 3 次時，沿用上一筆的距離、valid 與 fresh_ts（偶爾一筆失敗不影響）
    } else {
        sm.invalid_run = 0;
        sm.mm[sm.pos] = s.mm;
        sm.ts[sm.pos] = s.ts;
        sm.pos = (sm.pos + 1) % RANGE_MEDIAN_N;   // 環狀：寫到尾端後回到 0
        if (sm.n < RANGE_MEDIAN_N) sm.n++;
        // 已存的 n 筆在環狀緩衝區中的位置不一定是 0～n-1，以 pos 往回推
        uint16_t buf[RANGE_MEDIAN_N];
        uint32_t oldest = UINT32_MAX;
        for (uint8_t k = 0; k < sm.n; k++) {
            uint8_t i = (sm.pos + RANGE_MEDIAN_N - 1 - k) % RANGE_MEDIAN_N;
            buf[k] = sm.mm[i];
            if (sm.ts[i] < oldest) oldest = sm.ts[i];
        }
        out.dist_mm = median(buf, sm.n);
        out.fresh_ts = oldest;
        out.valid = true;   // 一筆有效值就恢復
        out.seq++;
    }
    out.ts = now;
}
