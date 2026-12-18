// ============================================================================
// report.cpp — A5 回報車輛狀態（車端）：G5 與 A51～A53 的 FB
//
// G5 的步驟：
//   X50 等待 ──滿 200 ms──> X51 收集快照（A51）
//   X51 ──> X52 編碼成 JSON（A52）──> X53 送出（A53）──> X50
//
// 為什麼先拍「快照」再編碼：g_front 等資料隨時會被其他 Grafcet 更新，
// 先複製一份，編碼時用的就是同一個時間點的資料，不會前後不一致。
// ============================================================================
#include "report.h"

#include <Arduino.h>

#include "decision.h"   // g_status、avoid_step()
#include "front.h"      // g_front
#include "rear.h"       // g_rear
#include "remote.h"     // remote_send_all()、remote_housekeeping()

// Dir → 一個字元的字串（與手機送來的方向字元相同）
const char *dir_str(Dir d) {
    switch (d) {
    case DIR_FWD: return "F";
    case DIR_BACK: return "B";
    case DIR_LEFT: return "L";
    case DIR_RIGHT: return "R";
    default: return "S";
    }
}

// Hazard → 字串（手機網頁依這個字串決定顏色）
const char *hazard_str(Hazard h) {
    switch (h) {
    case HZ_SAFE: return "SAFE";
    case HZ_WARN: return "WARN";
    case HZ_STOP: return "STOP";
    default: return "INVALID";
    }
}

// ---------------- A51～A53 ----------------

// A51 的輸出：某一時間點的完整狀態
struct Snapshot {
    RangeData front;
    RangeData rear;
    SystemStatus status;
    uint32_t loop_max_us;    // 這個回報週期內 loop() 最長的一輪
    uint16_t g33;            // G33 目前步驟（手機除錯顯示用）
};

static uint32_t loop_max_us;          // 本回報週期內 loop() 最長的一輪
static uint32_t loop_max_reported;    // 上一次回報出去的值（給序列埠除錯輸出用）

// 每輪 loop() 結束時呼叫，只保留最大值
void report_note_loop_us(uint32_t us) {
    if (us > loop_max_us) loop_max_us = us;
}

uint32_t report_loop_max_us() { return loop_max_reported; }

// A51：收集快照，並把 loop() 最長時間歸零重新統計
static Snapshot status_collect() {
    Snapshot s;
    s.front = g_front;   // 結構體整個複製
    s.rear = g_rear;
    s.status = g_status;
    s.loop_max_us = loop_max_us;
    s.g33 = avoid_step();
    loop_max_reported = loop_max_us;
    loop_max_us = 0;
    return s;
}

// A52：status（5.4 節）
// 欄位固定，直接用 snprintf 組 JSON 字串，不必建立 ArduinoJson 文件。
// 回傳字串長度；緩衝區不夠時回傳 0（這次不送，避免送出被截斷的 JSON）
// 範例：{"t":"status","mode":"MANUAL","assist":true,"hz":"SAFE","rhz":"WARN",
//        "front":450,"rear":150,"trap":false,"pause":false,"cmd":"F","spd":200,"g33":331,"lp":850}
//   front = 前方距離（還沒有資料或失效時 -1）、rear = 後方距離（失效時 -1）、
//   pause = 緊急停止中、lp = loop() 最長一輪（us）
static size_t status_encode(const Snapshot &s, char *buf, size_t cap) {
    const SystemStatus &st = s.status;
    int n = snprintf(buf, cap,
                     "{\"t\":\"status\",\"mode\":\"%s\",\"assist\":%s,\"hz\":\"%s\",\"rhz\":\"%s\","
                     "\"front\":%d,\"rear\":%d,\"trap\":%s,\"pause\":%s,\"cmd\":\"%s\",\"spd\":%u,"
                     "\"g33\":%u,\"lp\":%lu}",
                     st.mode == MODE_AUTO ? "AUTO" : "MANUAL", st.assist ? "true" : "false",
                     hazard_str(st.hazard_front), hazard_str(st.hazard_rear),
                     s.front.valid && s.front.seq > 0 ? (int)s.front.dist_mm : -1,
                     s.rear.valid ? (int)s.rear.dist_mm : -1, st.trapped ? "true" : "false",
                     st.paused ? "true" : "false", dir_str(st.cmd.dir),
                     (unsigned)st.cmd.speed, (unsigned)s.g33,
                     (unsigned long)s.loop_max_us);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

// A53：送出（長度 0 代表編碼失敗，不送）
static bool status_send(const char *buf, size_t len) { return len > 0 && remote_send_all(buf, len); }

// G0 X7 直接呼叫：送出安全停止的原因，例如 {"t":"fault","why":"tof_timeout"}
void report_send_fault(const char *why) {
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "{\"t\":\"fault\",\"why\":\"%s\"}", why);
    if (n > 0) status_send(buf, n);
}

// ---------------- G5 回報車輛狀態（6.9 節） ----------------

static bool X50, X51, X52, X53;   // 步驟旗標
static uint32_t t_in;             // 回報週期的起點（上一次送出的時間）
static Snapshot snap;             // A51 的快照
static char status_buf[256];      // status JSON 的緩衝區
static size_t status_len;
static bool snapshot_ready, encoded, sent;   // 完成訊號

// G5 的步驟轉移；回到 X50 時重新開始計算回報週期
static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    if (&to == &X50) t_in = now;   // 回傳週期從上一次送出後開始計算
    snapshot_ready = encoded = sent = false;
}

// 開機或重置時回到 X50
void report_reset() {
    X50 = true;
    X51 = X52 = X53 = false;
    t_in = millis();
    snapshot_ready = encoded = sent = false;
}

// G5 的轉移
void grafcet5(uint32_t now) {
    if (X50 && now - t_in >= REPORT_PERIOD_MS) go(X50, X51, now);   // 每 200 ms 送一次
    else if (X51 && snapshot_ready) go(X51, X52, now);
    else if (X52 && encoded) go(X52, X53, now);
    else if (X53 && sent) go(X53, X50, now);
}

// G5 的動作
void action5(uint32_t) {
    if (X51 && !snapshot_ready) {   // A51
        snap = status_collect();
        snapshot_ready = true;
    }
    if (X52 && !encoded) {   // A52
        status_len = status_encode(snap, status_buf, sizeof(status_buf));
        encoded = true;
    }
    if (X53 && !sent) {   // A53
        status_send(status_buf, status_len);
        remote_housekeeping();   // 順便清理斷線的用戶端
        sent = true;   // 無連線時 A53 不動作，仍視為完成
    }
}
