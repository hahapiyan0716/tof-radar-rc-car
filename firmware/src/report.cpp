#include "report.h"

#include <Arduino.h>

#include "decision.h"
#include "radar.h"
#include "rear.h"
#include "remote.h"

const char *dir_str(Dir d) {
    switch (d) {
    case DIR_FWD: return "F";
    case DIR_BACK: return "B";
    case DIR_LEFT: return "L";
    case DIR_RIGHT: return "R";
    default: return "S";
    }
}

const char *hazard_str(Hazard h) {
    switch (h) {
    case HZ_SAFE: return "SAFE";
    case HZ_WARN: return "WARN";
    case HZ_STOP: return "STOP";
    default: return "INVALID";
    }
}

// ---------------- A51～A53 ----------------

struct Snapshot {
    RadarData radar;
    RearData rear;
    SystemStatus status;
    bool with_scan;
    uint32_t loop_max_us;
    uint16_t g33;
};

static uint32_t loop_max_us;          // 本回報週期內 loop() 最長的一輪
static uint32_t loop_max_reported;

void report_note_loop_us(uint32_t us) {
    if (us > loop_max_us) loop_max_us = us;
}

uint32_t report_loop_max_us() { return loop_max_reported; }

// A51
static Snapshot status_collect(bool with_scan) {
    Snapshot s;
    s.radar = g_radar;
    s.rear = g_rear;
    s.status = g_status;
    s.with_scan = with_scan;
    s.loop_max_us = loop_max_us;
    s.g33 = avoid_step();
    loop_max_reported = loop_max_us;
    loop_max_us = 0;
    return s;
}

// A52：status（5.4 節）；scan 另外編碼
static size_t status_encode(const Snapshot &s, char *buf, size_t cap) {
    const SystemStatus &st = s.status;
    int n = snprintf(buf, cap,
                     "{\"t\":\"status\",\"mode\":\"%s\",\"assist\":%s,\"hz\":\"%s\",\"rhz\":\"%s\","
                     "\"sec\":[%u,%u,%u],\"rear\":%d,\"trap\":%s,\"cmd\":\"%s\",\"spd\":%u,"
                     "\"g33\":%u,\"lp\":%lu}",
                     st.mode == MODE_AUTO ? "AUTO" : "MANUAL", st.assist ? "true" : "false",
                     hazard_str(st.hazard_front), hazard_str(st.hazard_rear), (unsigned)s.radar.sector_min[SEC_L],
                     (unsigned)s.radar.sector_min[SEC_F], (unsigned)s.radar.sector_min[SEC_R],
                     s.rear.valid ? (int)s.rear.dist_mm : -1, st.trapped ? "true" : "false", dir_str(st.cmd.dir),
                     (unsigned)st.cmd.speed, (unsigned)s.g33,
                     (unsigned long)s.loop_max_us);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

static size_t scan_encode(const RadarData &r, char *buf, size_t cap) {
    int n = snprintf(buf, cap, "{\"t\":\"scan\",\"id\":%lu,\"pts\":[", (unsigned long)r.scan_id);
    for (uint8_t i = 0; i < SCAN_POINTS && n > 0 && (size_t)n < cap; i++) {
        int deg = SCAN_MIN_DEG + SCAN_STEP_DEG * i;
        int mm = r.flag[i] == RF_INVALID ? -1 : r.dist_mm[i];
        n += snprintf(buf + n, cap - n, "%s[%d,%d]", i ? "," : "", deg, mm);
    }
    if (n > 0 && (size_t)n < cap) n += snprintf(buf + n, cap - n, "],\"valid\":%s}", r.valid ? "true" : "false");
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

// A53
static bool status_send(const char *buf, size_t len) { return len > 0 && remote_send_all(buf, len); }

void report_send_fault(const char *why) {
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "{\"t\":\"fault\",\"why\":\"%s\"}", why);
    if (n > 0) status_send(buf, n);
}

// ---------------- G5 回報車輛狀態（6.9 節） ----------------

static bool X50, X51, X52, X53;
static uint32_t t_in;
static uint32_t last_scan_sent;
static Snapshot snap;
static char status_buf[256];
static char scan_buf[256];
static size_t status_len, scan_len;
static bool snapshot_ready, encoded, sent;

static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    if (&to == &X50) t_in = now;   // 回傳週期從上一次送出後開始計算
    snapshot_ready = encoded = sent = false;
}

void report_reset() {
    X50 = true;
    X51 = X52 = X53 = false;
    t_in = millis();
    last_scan_sent = 0;
    snapshot_ready = encoded = sent = false;
}

static bool scan_done() { return g_radar.scan_id != last_scan_sent; }

void grafcet5(uint32_t now) {
    if (X50 && (now - t_in >= REPORT_PERIOD_MS || scan_done())) go(X50, X51, now);
    else if (X51 && snapshot_ready) go(X51, X52, now);
    else if (X52 && encoded) go(X52, X53, now);
    else if (X53 && sent) go(X53, X50, now);
}

void action5(uint32_t) {
    if (X51 && !snapshot_ready) {
        bool with_scan = scan_done();
        last_scan_sent = g_radar.scan_id;
        snap = status_collect(with_scan);
        snapshot_ready = true;
    }
    if (X52 && !encoded) {
        status_len = status_encode(snap, status_buf, sizeof(status_buf));
        scan_len = snap.with_scan ? scan_encode(snap.radar, scan_buf, sizeof(scan_buf)) : 0;
        encoded = true;
    }
    if (X53 && !sent) {
        status_send(status_buf, status_len);
        if (scan_len) status_send(scan_buf, scan_len);
        remote_housekeeping();
        sent = true;   // 無連線時 A53 不動作，仍視為完成
    }
}
