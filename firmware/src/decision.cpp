#include "decision.h"

#include <Arduino.h>

#include "radar.h"
#include "rear.h"
#include "remote.h"

MotionCmd g_cmd;
SystemStatus g_status;

// ======================= 純計算的 FB =======================

// A341：前方危險等級。沒有資料（第一趟掃描前）或 valid = false 一律視為 STOP
Hazard hazard_front(const RadarData &radar) {
    if (!radar.valid || radar.scan_id == 0) return HZ_STOP;
    uint16_t f = radar.sector_min[SEC_F];
    if (f < STOP_DIST) return HZ_STOP;
    if (f < SAFE_DIST) return HZ_WARN;
    return HZ_SAFE;
}

// A341：後方危險等級。valid = false → INVALID（只禁止後退）
Hazard hazard_rear(const RearData &rear) {
    if (!rear.valid) return HZ_INVALID;
    if (rear.dist_mm < REAR_STOP_DIST) return HZ_STOP;
    if (rear.dist_mm < REAR_SAFE_DIST) return HZ_WARN;
    return HZ_SAFE;
}

// 可原地轉向（1.5 節）：前方 ≠ 停止 ∧ 後方 ≠ 停止 ∧ 左右 ≥ SIDE_STOP_DIST；後方失效時不檢查後方
bool spin_clear(const RadarData &radar, const RearData &rear) {
    if (hazard_front(radar) == HZ_STOP) return false;
    if (hazard_rear(rear) == HZ_STOP) return false;
    return radar.sector_min[SEC_L] >= SIDE_STOP_DIST && radar.sector_min[SEC_R] >= SIDE_STOP_DIST;
}

// A331（1.3 節的狀態表）
AvoidState avoid_eval(const RadarData &radar, const RearData &rear) {
    AvoidState s{};
    s.L = radar.sector_min[SEC_L];
    s.F = radar.sector_min[SEC_F];
    s.R = radar.sector_min[SEC_R];
    s.f_block = s.F < BLOCK_DIST;
    s.l_block = s.L < BLOCK_DIST;
    s.r_block = s.R < BLOCK_DIST;
    s.three_block = s.f_block && s.l_block && s.r_block;
    s.spin_ok = spin_clear(radar, rear);
    s.need_back = s.f_block && (s.three_block || !s.spin_ok);
    s.rear_clear = rear.valid && rear.dist_mm >= REAR_BLOCK_DIST;   // 失效視為受阻
    return s;
}

// A332：六個互斥且完整的條件（1.3 節）
AvoidAction avoid_choose(const AvoidState &s) {
    if (!s.f_block) return AV_FWD;                          // 1. 前方暢通
    if (!s.need_back) return s.L >= s.R ? AV_LEFT : AV_RIGHT;   // 2、3
    if (s.rear_clear) return AV_BACK;                       // 4. 需後退 ∧ 後方暢通
    if (s.spin_ok) return AV_ESCAPE;                        // 5. 後方受阻 ∧ 可原地轉向
    return AV_TRAPPED;                                      // 6. 受困
}

// A333：動作 → 避障建議（動作＋持續時間＋受困旗標）
Advice avoid_duration(AvoidAction a, Dir esc_dir) {
    switch (a) {
    case AV_FWD: return Advice{a, DIR_FWD, 0, false};
    case AV_LEFT: return Advice{a, DIR_LEFT, (uint16_t)TURN_MS, false};
    case AV_RIGHT: return Advice{a, DIR_RIGHT, (uint16_t)TURN_MS, false};
    case AV_BACK: return Advice{a, DIR_BACK, (uint16_t)BACK_MS, false};
    case AV_ESCAPE: return Advice{a, esc_dir, (uint16_t)ESCAPE_TURN_MS, false};
    case AV_TRAPPED: return Advice{a, DIR_STOP, (uint16_t)TRAPPED_WAIT_MS, true};
    default: return Advice{AV_WAIT, DIR_STOP, 0, false};
    }
}

// A321：速度超過上限時截斷
MotionCmd manual_to_motion(Dir dir, uint8_t speed, uint8_t spd_max) {
    if (dir == DIR_STOP) return MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};
    return MotionCmd{dir, speed > spd_max ? spd_max : speed, 0, SRC_MANUAL};
}

// A322（1.4 節）
MotionCmd assist_apply(const MotionCmd &manual, const Advice &adv, Mode mode, bool assist) {
    if (!assist || mode != MODE_MANUAL || manual.dir != DIR_FWD) return manual;
    switch (adv.action) {
    case AV_FWD:
        return manual;
    case AV_LEFT:
    case AV_RIGHT:
    case AV_ESCAPE:   // 迴轉照建議方向原地轉向，速度沿用手動速度
        return MotionCmd{adv.dir, manual.speed, adv.duration_ms, SRC_ASSIST};
    default:          // 後退、受困、等新掃描 → 停車（不替使用者倒車）
        return MotionCmd{DIR_STOP, 0, 0, SRC_ASSIST};
    }
}

// G3 X33：自動模式採用避障建議
MotionCmd advice_to_cmd(const Advice &adv) {
    switch (adv.action) {
    case AV_FWD: return MotionCmd{DIR_FWD, AUTO_SPEED, 0, SRC_AUTO};
    case AV_LEFT:
    case AV_RIGHT:
    case AV_ESCAPE: return MotionCmd{adv.dir, TURN_SPEED, adv.duration_ms, SRC_AUTO};
    case AV_BACK: return MotionCmd{DIR_BACK, BACK_SPEED, adv.duration_ms, SRC_AUTO};
    default: return MotionCmd{DIR_STOP, 0, 0, SRC_AUTO};
    }
}

// A342（1.5 節）：不允許時一律改為 STOP
MotionCmd motion_filter(const MotionCmd &cand, Hazard hz_f, Hazard hz_r, bool spin_ok) {
    bool ok;
    switch (cand.dir) {
    case DIR_FWD: ok = hz_f == HZ_SAFE; break;
    case DIR_BACK: ok = hz_r == HZ_SAFE; break;   // 失效（INVALID）時不允許
    case DIR_LEFT:
    case DIR_RIGHT: ok = spin_ok; break;
    default: ok = true; break;
    }
    if (ok) return cand;
    return MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
}

// ======================= G33 規劃避障動作（6.7 節） =======================

static bool X330, X331, X332, X333, X334, X335, X336, X337;
static uint32_t t33_in;
static AvoidAction branch;
static bool branch_ready, cmd_emitted;
static Advice advice;           // G33 的輸出（G3 讀取）
static Dir esc_dir;             // 迴轉方向鎖定（DIR_STOP = 尚未鎖定）
static uint32_t scan_at_wait;   // X336 進入時的 scan_id

static void go33(bool &from, bool &to, uint32_t now) {
#if DEBUG_SERIAL
    // 除錯：X336 實際等了多久（設計上最多約兩趟掃描）
    if (&from == &X336)
        Serial.printf("[G33] X336 等新掃描 %lu ms（scan %lu → %lu）\r\n", (unsigned long)(now - t33_in),
                      (unsigned long)scan_at_wait, (unsigned long)g_radar.scan_id);
#endif
    from = false;
    to = true;
    t33_in = now;
    branch_ready = cmd_emitted = false;
    if (&to == &X336) scan_at_wait = g_radar.scan_id;   // X336：記下 t_in 與 scan_id
}

static bool rear_blocked() { return !(g_rear.valid && g_rear.dist_mm >= REAR_BLOCK_DIST); }

void grafcet33(uint32_t now) {
    uint32_t t = now - t33_in;
    if (X330 && branch_ready) {
        switch (branch) {
        case AV_FWD: go33(X330, X331, now); break;
        case AV_LEFT: go33(X330, X332, now); break;
        case AV_RIGHT: go33(X330, X333, now); break;
        case AV_BACK: go33(X330, X334, now); break;
        case AV_ESCAPE: go33(X330, X337, now); break;
        default: go33(X330, X335, now); break;
        }
    } else if (X331 && cmd_emitted) go33(X331, X330, now);
    else if (X332 && t >= TURN_MS) go33(X332, X336, now);
    else if (X333 && t >= TURN_MS) go33(X333, X336, now);
    else if (X334 && (t >= BACK_MS || rear_blocked())) go33(X334, X337, now);
    else if (X335 && t >= TRAPPED_WAIT_MS) go33(X335, X330, now);
    else if (X336 && g_radar.scan_id != scan_at_wait && g_radar.f_ts >= t33_in) go33(X336, X330, now);
    else if (X337 && t >= ESCAPE_TURN_MS) go33(X337, X336, now);
}

void action33(uint32_t) {
    if (X330 && !branch_ready && g_radar.scan_id > 0) {   // A331、A332（第一趟掃描完成後才評估）
        branch = avoid_choose(avoid_eval(g_radar, g_rear));
        branch_ready = true;
    }
    if (X331) {
        advice = avoid_duration(AV_FWD, DIR_STOP);
        esc_dir = DIR_STOP;   // 清除迴轉方向鎖定
        cmd_emitted = true;
    }
    if (X332) advice = avoid_duration(AV_LEFT, DIR_STOP);
    if (X333) advice = avoid_duration(AV_RIGHT, DIR_STOP);
    if (X334) advice = avoid_duration(AV_BACK, DIR_STOP);
    if (X335) advice = avoid_duration(AV_TRAPPED, DIR_STOP);
    if (X336) advice = Advice{AV_WAIT, DIR_STOP, 0, false};
    if (X337) {
        if (esc_dir == DIR_STOP) {   // 尚未鎖定：左 ≥ 右取左轉並鎖定
            esc_dir = g_radar.sector_min[SEC_L] >= g_radar.sector_min[SEC_R] ? DIR_LEFT : DIR_RIGHT;
        }
        advice = avoid_duration(AV_ESCAPE, esc_dir);
    }
}

uint16_t avoid_step() {
    if (X330) return 330;
    if (X331) return 331;
    if (X332) return 332;
    if (X333) return 333;
    if (X334) return 334;
    if (X335) return 335;
    if (X336) return 336;
    return 337;
}

// ======================= G3 決定運動指令（6.6 節） =======================

static bool X30, X31, X32, X33, X34;
static uint32_t last_tick;
static Mode mode_req;
static bool assist_req;
static Dir manual_dir;
static uint8_t manual_speed;
static MotionCmd cand;
static bool mode_set, cand_ready, auto_cmd_ready, cmd_published;
static bool tick_now;

static void go3(bool &from, bool &to) {
    from = false;
    to = true;
    mode_set = cand_ready = auto_cmd_ready = cmd_published = false;
}

void decision_reset() {
    X330 = true;
    X331 = X332 = X333 = X334 = X335 = X336 = X337 = false;
    t33_in = millis();
    branch_ready = cmd_emitted = false;
    advice = Advice{AV_WAIT, DIR_STOP, 0, false};
    esc_dir = DIR_STOP;

    X30 = true;
    X31 = X32 = X33 = X34 = false;
    last_tick = millis();
    tick_now = false;
    mode_set = cand_ready = auto_cmd_ready = cmd_published = false;
    // 開機預設手動模式且停止、協助預設開啟（第 0 章）
    g_status = SystemStatus{MODE_MANUAL, true, HZ_STOP, HZ_INVALID, false, MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY}};
    mode_req = MODE_MANUAL;
    assist_req = true;
    manual_dir = DIR_STOP;
    manual_speed = 0;
    g_cmd = MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
}

// 讀取 G2 的操控事件（A31、A321 的 Input）
static void drain_events() {
    RemoteEvent e;
    while (remote_pop_event(e)) {
        switch (e.type) {
        case EVT_DRIVE:
            manual_dir = e.dir;
            manual_speed = e.speed;
            break;
        case EVT_STOP:   // 斷線：停車；自動模式也一併切回手動，避免斷線後繼續自動行駛
            manual_dir = DIR_STOP;
            manual_speed = 0;
            mode_req = MODE_MANUAL;
            break;
        case EVT_MODE: mode_req = e.mode; break;
        case EVT_ASSIST: assist_req = e.assist; break;
        }
    }
}

static MotionCmd candidate_for_mode() {
    if (g_status.mode == MODE_AUTO) return advice_to_cmd(advice);
    MotionCmd manual = manual_to_motion(manual_dir, manual_speed, SPEED_MAX);
    return assist_apply(manual, advice, g_status.mode, g_status.assist);
}

void grafcet3(uint32_t now) {
    if (X30 && tick_now) {
        tick_now = false;
        bool changed = mode_req != g_status.mode || assist_req != g_status.assist;   // 設定變更
        if (changed) go3(X30, X31);
        else if (g_status.mode == MODE_MANUAL) go3(X30, X32);
        else go3(X30, X33);
    } else if (X31 && mode_set) go3(X31, X34);
    else if (X32 && cand_ready) go3(X32, X34);
    else if (X33 && auto_cmd_ready) go3(X33, X34);
    else if (X34 && cmd_published) go3(X34, X30);
}

void action3(uint32_t now) {
    if (X30) {
        drain_events();
        if (now - last_tick >= TICK_MS) {
            last_tick = now;
            tick_now = true;
        }
    }
    if (X31 && !mode_set) {   // A31：切換模式時先停車；只切換協助開關時不停車
        if (mode_req != g_status.mode) {
            g_status.mode = mode_req;
            manual_dir = DIR_STOP;
            manual_speed = 0;
            cand = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};
            Serial.printf("[mode] 切換到 %s（先停車）\r\n", g_status.mode == MODE_AUTO ? "AUTO" : "MANUAL");
        } else {
            cand = candidate_for_mode();
        }
        g_status.assist = assist_req;
        mode_set = true;
    }
    if (X32 && !cand_ready) {   // A321 → A322
        cand = candidate_for_mode();
        cand_ready = true;
    }
    if (X33 && !auto_cmd_ready) {   // 採用避障建議
        cand = candidate_for_mode();
        auto_cmd_ready = true;
    }
    if (X34 && !cmd_published) {   // A341 → A342 → A343
        Hazard hf = hazard_front(g_radar);
        Hazard hr = hazard_rear(g_rear);
        bool spin_ok = spin_clear(g_radar, g_rear);
        g_cmd = motion_filter(cand, hf, hr, spin_ok);
        g_status.hazard_front = hf;
        g_status.hazard_rear = hr;
        // 受困只在「車子正在依建議行駛」時通知：自動模式，或手動按住前進且協助開啟
        g_status.trapped = advice.trapped && (g_status.mode == MODE_AUTO ||
                                              (g_status.assist && manual_dir == DIR_FWD));
        g_status.cmd = g_cmd;
        cmd_published = true;
    }
}

uint8_t decision_step() {
    if (X30) return 30;
    if (X31) return 31;
    if (X32) return 32;
    if (X33) return 33;
    return 34;
}
