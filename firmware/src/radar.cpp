// ============================================================================
// radar.cpp — A1 感測前方距離（G1 與 A11、A131～A133 的 FB）
//
// 一個點的量測流程（G1 的步驟）：
//   X10 轉伺服、等穩定 → X11 啟動量測 → X12 等量測完成
//     ├─ 完成 → X13 讀值並檢查 ─┐
//     └─ 逾時 → X16 標記無效 ───┴→ X14 記錄到表格
//   X14 ──還有下一點──> X10（角度 +1）
//   X14 ──9 點都量完──> X15 整理扇區、發布 g_radar ──> X10（反向掃下一趟）
//
// 一趟約 9 ×（50 ms 穩定 + 約 20～30 ms 量測）≈ 0.6～0.7 秒。
// ============================================================================
#include "radar.h"

#include <Arduino.h>

#include "tof.h"   // tof_start()、tof_data_ready()、tof_read_mm()、validate_range()

RadarData g_radar;   // 前方雷達資料（單一寫入者：G1 X15）

// ---------------- A11 控制掃描角度（SG90，LEDC 硬體 PWM） ----------------

static bool servo_attached = false;   // LEDC 通道是否綁定成功

// 綁定伺服的 LEDC 通道（只做一次），並轉回正前方
void servo_begin() {
    if (!servo_attached) {
        // 明確指定通道 0（timer 0），與馬達的 timer 1 分開（2.4 節）
        servo_attached = ledcAttachChannel(PIN_SERVO, SERVO_PWM_FREQ, SERVO_PWM_BITS, LEDC_CH_SERVO);
        if (!servo_attached) Serial.println("[servo] LEDC 設定失敗");
    }
    servo_set_angle(0);
}

// 角度 → 脈寬 → LEDC duty
// 例：+80°、SERVO_DIR = -1 → 1500 - 11.1 × 80 ≈ 612 us
void servo_set_angle(int deg) {
    if (deg < SCAN_MIN_DEG) deg = SCAN_MIN_DEG;     // 截斷到 -80°
    if (deg > -SCAN_MIN_DEG) deg = -SCAN_MIN_DEG;   // 截斷到 +80°
    float us = SERVO_CENTER_US + SERVO_DIR * SERVO_US_PER_DEG * deg;
    // 週期 20 ms，duty = 脈寬 / 20000 × 2^bits
    uint32_t duty = (uint32_t)(us * (1UL << SERVO_PWM_BITS) / 20000.0f);
    ledcWrite(PIN_SERVO, duty);
}

// duty = 0 → 不輸出脈波，SG90 不再出力（可以用手轉動）
void servo_release() {
    if (servo_attached) ledcWrite(PIN_SERVO, 0);
}

// ---------------- A131～A133（純計算） ----------------

// A131：把第 i 個角度的量測結果存進表格
void scan_record(RangeSample table[], uint8_t i, const RangeSample &s) {
    table[i] = s;
}

// A132、A133：從 9 點的表格算出三個扇區的最小距離、整趟是否可信，並複製到 out
// 扇區依角度劃分（1.2 節）：左 = 0～2（-80～-40°）、前 = 3～5、右 = 6～8
void scan_min_per_sector(const RangeSample table[], RadarData &out) {
    uint8_t invalid = 0;           // 無效點數
    uint32_t f_ts = UINT32_MAX;    // 前扇區最早的量測時間（先設成最大值，找最小）
    for (uint8_t s = 0; s < 3; s++) {   // s = 扇區（0 左、1 前、2 右）
        uint16_t m = RANGE_MAX;
        bool any = false;               // 這個扇區有沒有任何一點有效
        for (uint8_t k = 0; k < 3; k++) {
            uint8_t i = s * 3 + k;      // 扇區 s 的第 k 點在表格中的索引
            if (table[i].flag == RF_INVALID) continue;   // 無效點不參與最小值
            any = true;
            if (table[i].mm < m) m = table[i].mm;
        }
        // 整個扇區都無效時以 0 代入（視為受阻），不當成暢通
        out.sector_min[s] = any ? m : 0;
    }
    for (uint8_t i = 0; i < SCAN_POINTS; i++) {
        out.dist_mm[i] = table[i].mm;
        out.flag[i] = table[i].flag;
        if (table[i].flag == RF_INVALID) invalid++;
        if (i >= 3 && i <= 5 && table[i].ts < f_ts) f_ts = table[i].ts;   // 前扇區三點
    }
    out.valid = invalid < SCAN_INVALID_LIMIT;   // 無效點 ≥ 3 → 整趟不可信（會讓 G0 進入 X7）
    out.f_ts = f_ts;
}

// ---------------- G1 感測前方距離（6.3 節） ----------------

static bool X10, X11, X12, X13, X14, X15, X16;   // 步驟旗標
static uint32_t t_in;             // 目前步驟的進入時間
static uint8_t i_pt;              // 本趟第幾點（0～8），不是角度索引
static bool reverse_dir;          // false：-80 → +80；true：+80 → -80
static RangeSample table[SCAN_POINTS];   // 本趟的量測表格（依角度索引存放）
static RangeSample sample;        // 目前這一點的量測結果
static uint32_t t_start;          // 本點量測開始時間
static uint32_t last_poll;        // 上一次輪詢 data_ready 的時間
static uint32_t settle_ms;       // 開機第一點要從 0° 轉到 -80°（約 133 ms），等久一點
// 完成訊號（由 Action 設定，進入新步驟時清除）
static bool start_ok, data_ready, read_done, marked, recorded, summary_done;

// 第 i_pt 點對應的角度索引：正向時 0→8，反向時 8→0
static uint8_t point_index() { return reverse_dir ? (SCAN_POINTS - 1 - i_pt) : i_pt; }
// 角度索引 → 角度（-80、-60、…、+80）
static int point_deg(uint8_t idx) { return SCAN_MIN_DEG + SCAN_STEP_DEG * idx; }

// G1 的步驟轉移：切換步驟旗標、記錄進入時間、清除完成訊號
static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    start_ok = data_ready = read_done = marked = recorded = summary_done = false;
}

// 開機或重置時回到 X10，從 -80° 開始正向掃描
void radar_reset() {
    X10 = true;
    X11 = X12 = X13 = X14 = X15 = X16 = false;
    t_in = millis();
    i_pt = 0;
    reverse_dir = false;
    settle_ms = 300;   // 第一點要從 0° 轉到 -80°，比平常的 50 ms 多等一點
    start_ok = data_ready = read_done = marked = recorded = summary_done = false;
    memset(&g_radar, 0, sizeof(g_radar));
    g_radar.valid = true;   // 第一趟完成前 scan_id = 0，A3 不會用這些資料；設 true 避免 G0 誤判 fault
}

// G1 的轉移
void grafcet1(uint32_t now) {
    if (X10 && now - t_in >= settle_ms) {   // 伺服已穩定
        settle_ms = SETTLE_MS;              // 之後每點只轉 20°，等 50 ms 即可
        go(X10, X11, now);
    }
    else if (X11 && start_ok) go(X11, X12, now);
    else if (X12 && data_ready) go(X12, X13, now);
    else if (X12 && !data_ready && now - t_in >= TOF_TIMEOUT_MS) go(X12, X16, now);   // 逾時 60 ms
    else if (X13 && read_done) go(X13, X14, now);
    else if (X16 && marked) go(X16, X14, now);
    else if (X14 && recorded && i_pt == SCAN_POINTS - 1) go(X14, X15, now);   // 最後一點 → 整理
    else if (X14 && recorded && i_pt < SCAN_POINTS - 1) {
        i_pt++;   // 角度索引 i + 1
        go(X14, X10, now);
    } else if (X15 && summary_done) {
        reverse_dir = !reverse_dir;   // 反轉掃描方向，i 歸零（伺服停在端點，直接往回掃）
        i_pt = 0;
        go(X15, X10, now);
    }
}

// G1 的動作
void action1(uint32_t now) {
    if (X10) servo_set_angle(point_deg(point_index()));   // A11
    if (X11 && !start_ok) {                              // A121 啟動單次量測
        t_start = now;
        tof_start(TOF_FRONT);
        start_ok = true;   // 啟動失敗時 data_ready 不會成立，交給 tof_timeout
        last_poll = now;
    }
    if (X12 && now - last_poll >= 1) {                    // A121 等待完成（每 ms 輪詢一次）
        last_poll = now;
        data_ready = tof_data_ready(TOF_FRONT);
    }
    if (X13 && !read_done) {                             // A121、A122
        sample = validate_range(tof_read_mm(TOF_FRONT), t_start);
        read_done = true;
    }
    if (X16 && !marked) {                                // A122 標記逾時
        sample = RangeSample{0, RF_INVALID, t_start};
        marked = true;
    }
    if (X14 && !recorded) {                               // A131
        scan_record(table, point_index(), sample);
        recorded = true;
    }
    if (X15 && !summary_done) {                           // A132、A133，發布 RadarData
        scan_min_per_sector(table, g_radar);
        g_radar.ts = now;
        g_radar.scan_id++;   // scan_id 改變 = 有新的一趟（G33、G5 用它判斷）
        summary_done = true;
    }
}

// 回傳 G1 目前的步驟編號（10～16）
uint8_t radar_step() {
    if (X10) return 10;
    if (X11) return 11;
    if (X12) return 12;
    if (X13) return 13;
    if (X14) return 14;
    if (X15) return 15;
    return 16;
}
