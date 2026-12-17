// ============================================================================
// rear.cpp — A6 感測後方距離（G6 與 A63 的 FB）
//
// G6 的步驟：
//   X60 啟動量測 ──成功──> X61 等量測完成 ──完成──> X62 讀值並檢查 ─┐
//      └──失敗────────────────> X64 標記無效 <──逾時／斷線── X61   │
//                                  └────────────────────────> X63 平滑並發布 g_rear
//   X63 ──正常時立刻、失效時每 100 ms──> X60
//
// 與前方 G1 的差別：失效時只「禁止後退」，不讓整台車安全停止；開機初始化失敗時會自己重試。
// A61～A63 的 FB 與前方共用（tof.cpp）。
// ============================================================================
#include "rear.h"

#include <Arduino.h>

#include "motion.h"   // motion_pwm()：判斷車子是否停止
#include "tof.h"

RangeData g_rear;   // 車尾距離（單一寫入者：G6 X63）

static RangeSmoother smoother;   // A63 的平滑歷史

// ---------------- G6 感測後方距離（6.10 節） ----------------

static bool X60, X61, X62, X63, X64;   // 步驟旗標
static uint32_t t_in;                  // 進入目前步驟的時間
static uint32_t t_start;               // 本次量測開始時間
static uint32_t last_poll;             // 上一次輪詢 data_ready 的時間
static RangeSample sample;             // 本次量測結果
// 完成訊號（由 Action 設定，進入新步驟時清除）
static bool start_tried, start_ok, data_ready, poll_fail, read_done, marked, published;
static bool fail_reported;      // 已印過「失效」，恢復時才印「恢復」

// G6 的步驟轉移：切換步驟旗標、記錄進入時間、清除完成訊號
static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
}

// 開機或重置時回到 X60，清空平滑器
void rear_reset() {
    X60 = true;
    X61 = X62 = X63 = X64 = false;
    t_in = millis();
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
    smoother_reset(smoother);
    fail_reported = false;
    g_rear = RangeData{0, false, 0, 0, 0};   // 第一筆有效值出現前不允許後退
}

// G6 的轉移
void grafcet6(uint32_t now) {
    if (X60 && start_tried && start_ok) go(X60, X61, now);
    else if (X60 && start_tried && !start_ok) go(X60, X64, now);   // start_fail：感測器沒有回應，不必等 60 ms 逾時
    else if (X61 && data_ready) go(X61, X62, now);
    else if (X61 && poll_fail) go(X61, X64, now);   // 量測中途斷線，不必等到 60 ms 逾時
    else if (X61 && !data_ready && now - t_in >= TOF_TIMEOUT_MS) go(X61, X64, now);
    else if (X62 && read_done) go(X62, X63, now);
    else if (X64 && marked) go(X64, X63, now);
    // 失效期間降低重試頻率：每次失敗的 I2C 交易都會讓 ESP32 核心印一行錯誤
    else if (X63 && published && (g_rear.valid || now - t_in >= REAR_RETRY_MS)) go(X63, X60, now);
}

// G6 的動作
void action6(uint32_t now) {
    if (X60 && !start_tried) {   // A61 啟動單次量測
        t_start = now;
        if (!tof_rear_ready()) {
            // 開機時車尾初始化失敗：先重試初始化，失敗就當作這次無效（start_fail），與運轉中失效相同處理。
            // 感測器接上時 init() 的校正會阻塞 loop() 約 100 ms，所以只在馬達停止（PWM = 0）時才重試，
            // 不讓車子在感測與指令都暫停的狀態下行駛
            // （&& 由左到右短路：前一項為 false 就不會執行後面的函式）
            start_ok = motion_pwm() == 0 && tof_init_rear() && tof_start(TOF_REAR);
            if (start_ok) Serial.println("[rear] 車尾感測器初始化完成，恢復量測");
        } else {
            start_ok = tof_start(TOF_REAR);
        }
        start_tried = true;
        last_poll = now;
    }
    if (X61 && now - last_poll >= 1) {   // A61 等待完成（每 ms 輪詢一次）
        last_poll = now;
        data_ready = tof_data_ready(TOF_REAR);
        poll_fail = !tof_bus_ok(TOF_REAR);   // I²C 沒回應 → 不必等逾時
    }
    if (X62 && !read_done) {   // A61、A62
        sample = validate_range(tof_read_mm(TOF_REAR), t_start);
        read_done = true;
    }
    if (X64 && !marked) {   // A62 標記無效
        sample = RangeSample{0, RF_INVALID, t_start};
        marked = true;
    }
    if (X63 && !published) {   // A63 平滑並發布
        bool was_valid = g_rear.valid;
        range_smooth(smoother, sample, g_rear, now);
        published = true;
        // 只在狀態改變時印一次訊息，避免序列埠被洗版
        // 開機時 valid 由 false 變 true 不算恢復，只在報過失效之後才印
        if (was_valid && !g_rear.valid) {
            Serial.println("[rear] 車尾感測失效，禁止後退");
            fail_reported = true;
        } else if (fail_reported && g_rear.valid) {
            Serial.printf("[rear] 車尾感測恢復（%u mm）\r\n", (unsigned)g_rear.dist_mm);
            fail_reported = false;
        }
    }
}
