// ============================================================================
// front.cpp — A1 感測前方距離（G1 與 A11～A13 的 FB）
//
// G1 的步驟（與車尾的 G6 相同）：
//   X10 啟動量測 ──成功──> X11 等量測完成 ──完成──> X12 讀值並檢查 ─┐
//      └──失敗────────────────> X14 標記無效 <──逾時／斷線── X11   │
//                                  └────────────────────────> X13 平滑並發布 g_front
//   X13 ──有效時立刻、無效時等 100 ms──> X10
//
// 一筆約 20～30 ms（量測時間預算 20 ms），所以前方距離最舊約 30 ms＋中位數多延遲一筆。
// 原本伺服掃描版本一趟 0.63 秒、前方資料最舊約 1.0 秒，改成固定朝前後反應快很多，
// 代價是看不到左右（1.2 節）。
// ============================================================================
#include "front.h"

#include <Arduino.h>

#include "tof.h"   // tof_start()、tof_data_ready()、tof_read_mm()、validate_range()、range_smooth()

RangeData g_front;   // 前方距離（單一寫入者：G1 X13）

static RangeSmoother smoother;   // A13 的平滑歷史

// ---------------- G1 感測前方距離（6.3 節） ----------------

static bool X10, X11, X12, X13, X14;   // 步驟旗標
static uint32_t t_in;                  // 進入目前步驟的時間
static uint32_t t_start;               // 本次量測開始時間
static uint32_t last_poll;             // 上一次輪詢 data_ready 的時間
static RangeSample sample;             // 本次量測結果
// 完成訊號（由 Action 設定，進入新步驟時清除）
static bool start_tried, start_ok, data_ready, poll_fail, read_done, marked, published;

// G1 的步驟轉移：切換步驟旗標、記錄進入時間、清除完成訊號
static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
}

// 開機或重置時回到 X10，清空平滑器
void front_reset() {
    X10 = true;
    X11 = X12 = X13 = X14 = false;
    t_in = millis();
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
    smoother_reset(smoother);
    // seq = 0：還沒有資料，A341 一律視為 STOP（不允許前進與轉向）。
    // valid 先設 true，避免第一筆量到之前 G0 就誤判 fault；真的連續 3 次無效才會變 false
    g_front = RangeData{0, true, 0, 0, 0};
}

// G1 的轉移
void grafcet1(uint32_t now) {
    if (X10 && start_tried && start_ok) go(X10, X11, now);
    else if (X10 && start_tried && !start_ok) go(X10, X14, now);   // start_fail：感測器沒有回應，不必等 60 ms 逾時
    else if (X11 && data_ready) go(X11, X12, now);
    else if (X11 && poll_fail) go(X11, X14, now);   // 量測中途斷線，不必等到 60 ms 逾時
    else if (X11 && !data_ready && now - t_in >= TOF_TIMEOUT_MS) go(X11, X14, now);   // tof_timeout
    else if (X12 && read_done) go(X12, X13, now);
    else if (X14 && marked) go(X14, X13, now);
    // 有效值立刻量下一筆；無效時等 FRONT_RETRY_MS 再重試，避免瞬間接觸不良就連續 3 次無效（config.h）
    else if (X13 && published && (sample.flag != RF_INVALID || now - t_in >= FRONT_RETRY_MS)) go(X13, X10, now);
}

// G1 的動作
void action1(uint32_t now) {
    if (X10 && !start_tried) {   // A11 啟動單次量測
        t_start = now;
        start_ok = tof_start(TOF_FRONT);
        start_tried = true;
        last_poll = now;
    }
    if (X11 && now - last_poll >= 1) {   // A11 等待完成（每 ms 輪詢一次）
        last_poll = now;
        data_ready = tof_data_ready(TOF_FRONT);
        poll_fail = !tof_bus_ok(TOF_FRONT);   // I²C 沒回應 → 不必等逾時
    }
    if (X12 && !read_done) {   // A11 讀值、A12 判斷數值有效性
        sample = validate_range(tof_read_mm(TOF_FRONT), t_start);
        read_done = true;
    }
    if (X14 && !marked) {   // A12 標記無效
        sample = RangeSample{0, RF_INVALID, t_start};
        marked = true;
    }
    if (X13 && !published) {   // A13 平滑並發布
        bool was_valid = g_front.valid;
        range_smooth(smoother, sample, g_front, now);
        published = true;
        if (was_valid && !g_front.valid) Serial.println("[front] 前方感測連續無效，G0 將進入安全停止");
    }
}

// 回傳 G1 目前的步驟編號（10～14）
uint8_t front_step() {
    if (X10) return 10;
    if (X11) return 11;
    if (X12) return 12;
    if (X13) return 13;
    return 14;
}
