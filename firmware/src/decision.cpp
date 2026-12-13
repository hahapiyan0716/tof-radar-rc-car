// ============================================================================
// decision.cpp — A3 決定運動指令（G3、G33 與 A31～A34 的 FB）
//
// 檔案分三段：
//   1. 純計算的 FB：只看參數、回傳結果，可在電腦上單獨測試
//   2. G33 規劃避障動作：依雷達資料決定要前進、轉向、後退還是迴轉，產生「建議」
//   3. G3 決定運動指令：依模式（手動／自動）取得候選指令，經安全過濾後發布 g_cmd
//
// 指令的產生路徑：
//   手動：手機方向/速度 → A321 截斷速度 → A322 協助避障改寫 ┐
//   自動：G33 建議 → X33 換成自動速度 ───────────────────┴→ A342 安全過濾 → g_cmd
// ============================================================================
#include "decision.h"

#include <Arduino.h>

#include "radar.h"    // g_radar
#include "rear.h"     // g_rear
#include "remote.h"   // remote_pop_event()

MotionCmd g_cmd;          // 給 A4 的運動指令（單一寫入者：G3 X34）
SystemStatus g_status;    // 給 A5 的系統狀態（單一寫入者：G3 X31、X34）

// ======================= 純計算的 FB =======================

// A341：前方危險等級。沒有資料（第一趟掃描前）或 valid = false 一律視為 STOP
Hazard hazard_front(const RadarData &radar) {
    if (!radar.valid || radar.scan_id == 0) return HZ_STOP;
    uint16_t f = radar.sector_min[SEC_F];   // 只看前扇區（-20°～+20°）
    if (f < STOP_DIST) return HZ_STOP;      // < 60 mm
    if (f < SAFE_DIST) return HZ_WARN;      // < 300 mm
    return HZ_SAFE;
}

// A341：後方危險等級。valid = false → INVALID（只禁止後退，不會讓車子安全停止）
Hazard hazard_rear(const RearData &rear) {
    if (!rear.valid) return HZ_INVALID;
    if (rear.dist_mm < REAR_STOP_DIST) return HZ_STOP;   // < 50 mm
    if (rear.dist_mm < REAR_SAFE_DIST) return HZ_WARN;   // < 200 mm
    return HZ_SAFE;
}

// 可原地轉向（1.5 節）：前方 ≠ 停止 ∧ 後方 ≠ 停止 ∧ 左右 ≥ SIDE_STOP_DIST；後方失效時不檢查後方
// 原地轉向時車頭、車尾、兩側都會掃過一個圓，任何一邊太近都會擦撞。
bool spin_clear(const RadarData &radar, const RearData &rear) {
    if (hazard_front(radar) == HZ_STOP) return false;
    if (hazard_rear(rear) == HZ_STOP) return false;   // INVALID 不等於 STOP，所以後方失效時不擋轉向
    return radar.sector_min[SEC_L] >= SIDE_STOP_DIST && radar.sector_min[SEC_R] >= SIDE_STOP_DIST;
}

// A331（1.3 節的狀態表）：把距離整理成一組布林條件，讓 A332 用來選動作
AvoidState avoid_eval(const RadarData &radar, const RearData &rear) {
    AvoidState s{};   // {} 讓所有欄位先歸零
    s.L = radar.sector_min[SEC_L];
    s.F = radar.sector_min[SEC_F];
    s.R = radar.sector_min[SEC_R];
    s.f_block = s.F < BLOCK_DIST;   // < 350 mm 視為該方向受阻
    s.l_block = s.L < BLOCK_DIST;
    s.r_block = s.R < BLOCK_DIST;
    s.three_block = s.f_block && s.l_block && s.r_block;
    s.spin_ok = spin_clear(radar, rear);
    // 前方受阻時，若三面都受阻或空間不夠原地轉，就必須先後退
    s.need_back = s.f_block && (s.three_block || !s.spin_ok);
    s.rear_clear = rear.valid && rear.dist_mm >= REAR_BLOCK_DIST;   // 失效視為受阻（不敢盲退）
    return s;
}

// A332：六個互斥且完整的條件（1.3 節），由上往下判斷，第一個成立的就是答案
AvoidAction avoid_choose(const AvoidState &s) {
    if (!s.f_block) return AV_FWD;                              // 1. 前方暢通 → 前進
    if (!s.need_back) return s.L >= s.R ? AV_LEFT : AV_RIGHT;   // 2、3. 不必後退 → 轉向較空的一側（相等取左）
    if (s.rear_clear) return AV_BACK;                           // 4. 需後退 ∧ 後方暢通 → 後退
    if (s.spin_ok) return AV_ESCAPE;                            // 5. 後方受阻 ∧ 可原地轉向 → 迴轉脫困
    return AV_TRAPPED;                                          // 6. 受困：前進、轉向、後退都不行
}

// A333：動作 → 避障建議（動作＋方向＋持續時間＋受困旗標）
// Advice{動作, 方向, 持續時間 ms, 受困}
Advice avoid_duration(AvoidAction a, Dir esc_dir) {
    switch (a) {
    case AV_FWD: return Advice{a, DIR_FWD, 0, false};                       // 前進：持續到下次評估
    case AV_LEFT: return Advice{a, DIR_LEFT, (uint16_t)TURN_MS, false};
    case AV_RIGHT: return Advice{a, DIR_RIGHT, (uint16_t)TURN_MS, false};
    case AV_BACK: return Advice{a, DIR_BACK, (uint16_t)BACK_MS, false};
    case AV_ESCAPE: return Advice{a, esc_dir, (uint16_t)ESCAPE_TURN_MS, false};   // 迴轉方向由 G33 鎖定後傳入
    case AV_TRAPPED: return Advice{a, DIR_STOP, (uint16_t)TRAPPED_WAIT_MS, true};
    default: return Advice{AV_WAIT, DIR_STOP, 0, false};                    // 其他（含 AV_WAIT）→ 停車等待
    }
}

// A321：手機的方向與速度 → 手動運動指令；速度超過上限時截斷
MotionCmd manual_to_motion(Dir dir, uint8_t speed, uint8_t spd_max) {
    if (dir == DIR_STOP) return MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};   // 停止時速度一律 0
    return MotionCmd{dir, speed > spd_max ? spd_max : speed, 0, SRC_MANUAL};
}

// A322（1.4 節）：協助避障
// 只有「手動模式 ∧ 協助開啟 ∧ 使用者按前進」才介入；其他情況原封不動回傳手動指令。
// 使用者按後退、左右轉時不介入（交給 A342 的安全過濾即可）。
MotionCmd assist_apply(const MotionCmd &manual, const Advice &adv, Mode mode, bool assist) {
    if (!assist || mode != MODE_MANUAL || manual.dir != DIR_FWD) return manual;
    switch (adv.action) {
    case AV_FWD:
        return manual;   // 前方暢通：照使用者的指令前進
    case AV_LEFT:
    case AV_RIGHT:
    case AV_ESCAPE:   // 迴轉照建議方向原地轉向，速度沿用手動速度
        return MotionCmd{adv.dir, manual.speed, adv.duration_ms, SRC_ASSIST};
    default:          // 後退、受困、等新掃描 → 停車（不替使用者倒車）
        return MotionCmd{DIR_STOP, 0, 0, SRC_ASSIST};
    }
}

// G3 X33：自動模式採用避障建議，套用自動模式的固定速度
MotionCmd advice_to_cmd(const Advice &adv) {
    switch (adv.action) {
    case AV_FWD: return MotionCmd{DIR_FWD, AUTO_SPEED, 0, SRC_AUTO};
    case AV_LEFT:
    case AV_RIGHT:
    case AV_ESCAPE: return MotionCmd{adv.dir, TURN_SPEED, adv.duration_ms, SRC_AUTO};
    case AV_BACK: return MotionCmd{DIR_BACK, BACK_SPEED, adv.duration_ms, SRC_AUTO};
    default: return MotionCmd{DIR_STOP, 0, 0, SRC_AUTO};   // 受困、等新掃描 → 停車
    }
}

// A342（1.5 節）：安全過濾，最後一道防線。不允許時一律改為 STOP
// 不論指令來自手動、協助或自動，都要通過這裡才會送到馬達。
MotionCmd motion_filter(const MotionCmd &cand, Hazard hz_f, Hazard hz_r, bool spin_ok) {
    bool ok;
    switch (cand.dir) {
    case DIR_FWD: ok = hz_f == HZ_SAFE; break;    // 前進：前方必須 SAFE（WARN 也不行）
    case DIR_BACK: ok = hz_r == HZ_SAFE; break;   // 後退：後方必須 SAFE；失效（INVALID）時不允許
    case DIR_LEFT:
    case DIR_RIGHT: ok = spin_ok; break;          // 原地轉向：四周要有空間
    default: ok = true; break;                    // 停止永遠允許
    }
    if (ok) return cand;
    return MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};   // 來源標記為 SAFETY，手機可顯示「被安全機制擋下」
}

// ======================= G33 規劃避障動作（6.7 節） =======================
//
// X330 評估：等第一趟掃描完成後，用 A331/A332 選出分支
//   ├─ AV_FWD    → X331 前進（送出一次建議就回 X330 重新評估）
//   ├─ AV_LEFT   → X332 左轉 TURN_MS     → X336
//   ├─ AV_RIGHT  → X333 右轉 TURN_MS     → X336
//   ├─ AV_BACK   → X334 後退 BACK_MS（或後方變近就提早結束）→ X337
//   ├─ AV_ESCAPE → X337 迴轉 ESCAPE_TURN_MS → X336
//   └─ AV_TRAPPED→ X335 停車等 TRAPPED_WAIT_MS → X330
// X336 等新掃描：轉完向後，舊的掃描資料是轉向前量的，必須等「轉完之後才量」的新資料再評估

// 步驟旗標（同一時間只有一個為 true）
static bool X330, X331, X332, X333, X334, X335, X336, X337;
static uint32_t t33_in;         // 進入目前步驟的時間
static AvoidAction branch;      // X330 選出的分支
static bool branch_ready, cmd_emitted;   // 完成訊號：X330 已評估完、X331 已送出建議
static Advice advice;           // G33 的輸出（G3 讀取）
static Dir esc_dir;             // 迴轉方向鎖定（DIR_STOP = 尚未鎖定）；避免左右來回擺盪
static uint32_t scan_at_wait;   // X336 進入時的 scan_id

// G33 的步驟轉移：from 變 false、to 變 true，並清除完成訊號
// 用參考（bool &）傳入步驟旗標，以 &from == &X336 這種位址比較判斷是哪個步驟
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

// 後方受阻：失效或 < REAR_BLOCK_DIST。X334 後退途中後方變近就提早結束
static bool rear_blocked() { return !(g_rear.valid && g_rear.dist_mm >= REAR_BLOCK_DIST); }

// G33 的轉移（一輪最多轉移一次）
void grafcet33(uint32_t now) {
    uint32_t t = now - t33_in;   // 在目前步驟停留了多久
    if (X330 && branch_ready) {  // 評估完成 → 依分支轉移
        switch (branch) {
        case AV_FWD: go33(X330, X331, now); break;
        case AV_LEFT: go33(X330, X332, now); break;
        case AV_RIGHT: go33(X330, X333, now); break;
        case AV_BACK: go33(X330, X334, now); break;
        case AV_ESCAPE: go33(X330, X337, now); break;
        default: go33(X330, X335, now); break;   // AV_TRAPPED
        }
    } else if (X331 && cmd_emitted) go33(X331, X330, now);   // 前進：建議送出後立刻回去重新評估
    else if (X332 && t >= TURN_MS) go33(X332, X336, now);    // 左轉時間到 → 等新掃描
    else if (X333 && t >= TURN_MS) go33(X333, X336, now);    // 右轉時間到 → 等新掃描
    else if (X334 && (t >= BACK_MS || rear_blocked())) go33(X334, X337, now);   // 後退完 → 迴轉
    else if (X335 && t >= TRAPPED_WAIT_MS) go33(X335, X330, now);              // 受困等完 → 重新評估
    // 等新掃描：scan_id 變了（有新的一趟），而且前扇區最早的量測時間在進入 X336 之後
    // （確保前方三點全部是轉完之後才量的，不是轉向途中量到的）
    else if (X336 && g_radar.scan_id != scan_at_wait && g_radar.f_ts >= t33_in) go33(X336, X330, now);
    else if (X337 && t >= ESCAPE_TURN_MS) go33(X337, X336, now);               // 迴轉完 → 等新掃描
}

// G33 的動作：每個步驟把對應的建議寫進 advice，G3 每 20 ms 讀一次
void action33(uint32_t) {
    if (X330 && !branch_ready && g_radar.scan_id > 0) {   // A331、A332（第一趟掃描完成後才評估）
        branch = avoid_choose(avoid_eval(g_radar, g_rear));
        branch_ready = true;
    }
    if (X331) {
        advice = avoid_duration(AV_FWD, DIR_STOP);
        esc_dir = DIR_STOP;   // 能前進代表已脫困，清除迴轉方向鎖定
        cmd_emitted = true;
    }
    if (X332) advice = avoid_duration(AV_LEFT, DIR_STOP);
    if (X333) advice = avoid_duration(AV_RIGHT, DIR_STOP);
    if (X334) advice = avoid_duration(AV_BACK, DIR_STOP);
    if (X335) advice = avoid_duration(AV_TRAPPED, DIR_STOP);
    if (X336) advice = Advice{AV_WAIT, DIR_STOP, 0, false};   // 等新掃描期間停車
    if (X337) {
        if (esc_dir == DIR_STOP) {   // 尚未鎖定：左 ≥ 右取左轉並鎖定
            esc_dir = g_radar.sector_min[SEC_L] >= g_radar.sector_min[SEC_R] ? DIR_LEFT : DIR_RIGHT;
        }
        advice = avoid_duration(AV_ESCAPE, esc_dir);   // 鎖定後一直往同一邊轉，直到能前進為止
    }
}

// 回傳 G33 目前的步驟編號（330～337）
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
//
// X30 等待：持續讀取遙控事件，每 TICK_MS（20 ms）觸發一次決策
//   ├─ 模式或協助設定有變 → X31 切換設定
//   ├─ 手動模式           → X32 手動指令（A321 → A322）
//   └─ 自動模式           → X33 採用避障建議
// X31／X32／X33 → X34 安全過濾並發布 g_cmd、g_status → X30

static bool X30, X31, X32, X33, X34;     // 步驟旗標
static uint32_t last_tick;               // 上一次決策的時間
static Mode mode_req;                    // 使用者要求的模式（來自事件，尚未生效）
static bool assist_req;                  // 使用者要求的協助開關（尚未生效）
static Dir manual_dir;                   // 手機目前按住的方向
static uint8_t manual_speed;             // 手機目前的速度
static MotionCmd cand;                   // 候選指令（X31～X33 產生，X34 過濾後發布）
static bool mode_set, cand_ready, auto_cmd_ready, cmd_published;   // 各步驟的完成訊號
static bool tick_now;                    // 這一輪是否到了 20 ms 的決策時間

// G3 的步驟轉移：切換步驟旗標並清除所有完成訊號
static void go3(bool &from, bool &to) {
    from = false;
    to = true;
    mode_set = cand_ready = auto_cmd_ready = cmd_published = false;
}

// 開機或重置時把 G3、G33 都回到初始步驟
void decision_reset() {
    // G33 回到 X330
    X330 = true;
    X331 = X332 = X333 = X334 = X335 = X336 = X337 = false;
    t33_in = millis();
    branch_ready = cmd_emitted = false;
    advice = Advice{AV_WAIT, DIR_STOP, 0, false};
    esc_dir = DIR_STOP;

    // G3 回到 X30
    X30 = true;
    X31 = X32 = X33 = X34 = false;
    last_tick = millis();
    tick_now = false;
    mode_set = cand_ready = auto_cmd_ready = cmd_published = false;
    // 開機預設手動模式且停止、協助預設開啟（第 0 章）
    // 前方危險等級先設 STOP、後方 INVALID：第一筆資料進來前不允許任何移動
    g_status = SystemStatus{MODE_MANUAL, true, HZ_STOP, HZ_INVALID, false, MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY}};
    mode_req = MODE_MANUAL;
    assist_req = true;
    manual_dir = DIR_STOP;
    manual_speed = 0;
    g_cmd = MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
}

// 讀取 G2 的操控事件（A31、A321 的 Input）
// 一次把佇列清空，只保留最新狀態：例如連續收到兩次 drive，只採用後面那次。
static void drain_events() {
    RemoteEvent e;
    while (remote_pop_event(e)) {
        switch (e.type) {
        case EVT_DRIVE:   // 手機按住方向鍵（放開時會送 S）
            manual_dir = e.dir;
            manual_speed = e.speed;
            break;
        case EVT_STOP:   // 斷線：停車；自動模式也一併切回手動，避免斷線後繼續自動行駛
            manual_dir = DIR_STOP;
            manual_speed = 0;
            mode_req = MODE_MANUAL;
            break;
        case EVT_MODE: mode_req = e.mode; break;           // 只記下要求，X31 才真正切換
        case EVT_ASSIST: assist_req = e.assist; break;
        }
    }
}

// 依目前模式產生候選指令（還沒經過安全過濾）
static MotionCmd candidate_for_mode() {
    if (g_status.mode == MODE_AUTO) return advice_to_cmd(advice);                // 自動：採用 G33 的建議
    MotionCmd manual = manual_to_motion(manual_dir, manual_speed, SPEED_MAX);    // 手動：A321
    return assist_apply(manual, advice, g_status.mode, g_status.assist);         // 再經 A322 協助避障
}

// G3 的轉移
void grafcet3(uint32_t now) {
    if (X30 && tick_now) {   // 到了 20 ms 的決策時間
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

// G3 的動作。每個步驟的動作只做一次（用完成訊號擋住），做完後下一輪 grafcet3 轉移
void action3(uint32_t now) {
    if (X30) {
        drain_events();                    // 等待期間持續收事件，避免佇列塞滿
        if (now - last_tick >= TICK_MS) {  // 每 20 ms 觸發一次決策
            last_tick = now;
            tick_now = true;
        }
    }
    if (X31 && !mode_set) {   // A31：切換模式時先停車；只切換協助開關時不停車
        if (mode_req != g_status.mode) {
            g_status.mode = mode_req;
            manual_dir = DIR_STOP;   // 清掉手動方向，切回手動時不會延續之前按住的方向
            manual_speed = 0;
            cand = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};
            Serial.printf("[mode] 切換到 %s（先停車）\r\n", g_status.mode == MODE_AUTO ? "AUTO" : "MANUAL");
        } else {
            cand = candidate_for_mode();   // 只改協助開關：照常產生指令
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
        // A341：用最新的雷達與後方資料算危險等級
        Hazard hf = hazard_front(g_radar);
        Hazard hr = hazard_rear(g_rear);
        bool spin_ok = spin_clear(g_radar, g_rear);
        // A342：安全過濾；A343：發布給 A4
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

// 回傳 G3 目前的步驟編號（30～34）
uint8_t decision_step() {
    if (X30) return 30;
    if (X31) return 31;
    if (X32) return 32;
    if (X33) return 33;
    return 34;
}
