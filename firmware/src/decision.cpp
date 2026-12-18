// ============================================================================
// decision.cpp — A3 決定運動指令（G3、G33 與 A31～A34 的 FB）
//
// 檔案分三段：
//   1. 純計算的 FB：只看參數、回傳結果，可在電腦上單獨測試
//   2. G33 規劃避障動作：依前後距離決定要前進、原地轉向找路、後退還是受困，產生「建議」
//   3. G3 決定運動指令：依模式（手動／自動）取得候選指令，經安全過濾後發布 g_cmd
//
// 指令的產生路徑：
//   手動：手機方向/速度 → A321 截斷速度 → A322 協助避障改寫 ┐
//   自動：G33 建議 → X33 換成自動速度 ───────────────────┴→ A342 安全過濾 → g_cmd
// ============================================================================
#include "decision.h"

#include <Arduino.h>

#include "front.h"    // g_front
#include "rear.h"     // g_rear
#include "remote.h"   // remote_pop_event()

MotionCmd g_cmd;          // 給 A4 的運動指令（單一寫入者：G3 X34）
SystemStatus g_status;    // 給 A5 的系統狀態（單一寫入者：G3 X31、X34）

// ======================= 純計算的 FB =======================

// A341：前方危險等級。還沒有資料（seq = 0）或 valid = false 一律視為 STOP
Hazard hazard_front(const RangeData &front) {
    if (!front.valid || front.seq == 0) return HZ_STOP;
    if (front.dist_mm < STOP_DIST) return HZ_STOP;   // < 60 mm
    if (front.dist_mm < SAFE_DIST) return HZ_WARN;   // < 300 mm
    return HZ_SAFE;
}

// A341：後方危險等級。valid = false → INVALID（只禁止後退，不會讓車子安全停止）
Hazard hazard_rear(const RangeData &rear) {
    if (!rear.valid) return HZ_INVALID;
    if (rear.dist_mm < REAR_STOP_DIST) return HZ_STOP;   // < 50 mm
    if (rear.dist_mm < REAR_SAFE_DIST) return HZ_WARN;   // < 200 mm
    return HZ_SAFE;
}

// 可原地轉向（1.5 節）：前方 ≠ 停止 ∧ 後方 ≠ 停止；後方失效時不檢查後方
// 原地轉向時車頭、車尾都會掃過一個圓，前後任何一邊太近都會擦撞。
// 車身兩側沒有感測器，看不到側邊的障礙物（已知限制，8.3 節）。
bool spin_clear(const RangeData &front, const RangeData &rear) {
    if (hazard_front(front) == HZ_STOP) return false;
    return hazard_rear(rear) != HZ_STOP;   // INVALID 不等於 STOP，所以後方失效時不擋轉向
}

// A331（1.3 節的狀態表）：把距離整理成一組布林條件，讓 A332 用來選動作
// turns：這次受阻後已經連續原地轉了幾次（G33 記錄，重新前進時歸零）
AvoidState avoid_eval(const RangeData &front, const RangeData &rear, uint8_t turns) {
    AvoidState s{};   // {} 讓所有欄位先歸零
    s.F = front.dist_mm;
    s.f_block = s.F < BLOCK_DIST;   // < 350 mm 視為前方受阻
    s.spin_ok = spin_clear(front, rear);
    s.circled = turns >= MAX_TURNS;
    s.rear_clear = rear.valid && rear.dist_mm >= REAR_BLOCK_DIST;   // 失效視為受阻（不敢盲退）
    return s;
}

// A332：四個互斥且完整的條件（1.3 節），由上往下判斷，第一個成立的就是答案
AvoidAction avoid_choose(const AvoidState &s) {
    if (!s.f_block) return AV_FWD;                  // 1. 前方暢通 → 前進
    if (s.spin_ok && !s.circled) return AV_TURN;    // 2. 可以原地轉、還沒轉滿一圈 → 轉一小段再看
    if (s.rear_clear) return AV_BACK;               // 3. 轉不了或轉一圈都不通 ∧ 後方暢通 → 後退
    return AV_TRAPPED;                              // 4. 受困：前進、轉向、後退都不行
}

// A333：動作 → 避障建議（動作＋方向＋持續時間＋受困旗標）
// Advice{動作, 方向, 持續時間 ms, 受困}
Advice avoid_duration(AvoidAction a, Dir turn_dir) {
    switch (a) {
    case AV_FWD: return Advice{a, DIR_FWD, 0, false};                        // 前進：持續到下次評估
    case AV_TURN: return Advice{a, turn_dir, (uint16_t)TURN_MS, false};      // 轉向方向由 G33 鎖定後傳入
    case AV_BACK: return Advice{a, DIR_BACK, (uint16_t)BACK_MS, false};
    case AV_TRAPPED: return Advice{a, DIR_STOP, (uint16_t)TRAPPED_WAIT_MS, true};
    default: return Advice{AV_WAIT, DIR_STOP, 0, false};                     // 其他（含 AV_WAIT）→ 停車等待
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
    case AV_TURN:        // 前方受阻：照建議方向原地轉向，速度沿用手動速度
        return MotionCmd{adv.dir, manual.speed, adv.duration_ms, SRC_ASSIST};
    default:             // 後退、受困、等新讀值 → 停車（不替使用者倒車）
        return MotionCmd{DIR_STOP, 0, 0, SRC_ASSIST};
    }
}

// G3 X33：自動模式採用避障建議，套用自動模式的固定速度
MotionCmd advice_to_cmd(const Advice &adv) {
    switch (adv.action) {
    case AV_FWD: return MotionCmd{DIR_FWD, AUTO_SPEED, 0, SRC_AUTO};
    case AV_TURN: return MotionCmd{adv.dir, TURN_SPEED, adv.duration_ms, SRC_AUTO};
    case AV_BACK: return MotionCmd{DIR_BACK, BACK_SPEED, adv.duration_ms, SRC_AUTO};
    default: return MotionCmd{DIR_STOP, 0, 0, SRC_AUTO};   // 受困、等新讀值 → 停車
    }
}

// A342（1.5 節）：安全過濾，最後一道防線。不允許時一律改為 STOP
// 不論指令來自手動、協助或自動，都要通過這裡才會送到馬達。
// 緊急停止中（paused，1.7 節）不看方向一律停車，所以兩種模式、任何來源的指令都會被擋下。
MotionCmd motion_filter(const MotionCmd &cand, Hazard hz_f, Hazard hz_r, bool spin_ok, bool paused) {
    if (paused) return MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
    bool ok;
    switch (cand.dir) {
    case DIR_FWD: ok = hz_f == HZ_SAFE; break;    // 前進：前方必須 SAFE（WARN 也不行）
    case DIR_BACK: ok = hz_r == HZ_SAFE; break;   // 後退：後方必須 SAFE；失效（INVALID）時不允許
    case DIR_LEFT:
    case DIR_RIGHT: ok = spin_ok; break;          // 原地轉向：前後要有空間
    default: ok = true; break;                    // 停止永遠允許
    }
    if (ok) return cand;
    return MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};   // 來源標記為 SAFETY，手機可顯示「被安全機制擋下」
}

// ======================= G33 規劃避障動作（6.7 節） =======================
//
// X330 評估：有前方資料後，用 A331/A332 選出分支
//   ├─ AV_FWD    → X331 前進（送出一次建議就回 X330 重新評估；轉向次數歸零、解除方向鎖定）
//   ├─ AV_TURN   → X332 原地轉向 TURN_MS（轉向次數 +1）→ X335
//   ├─ AV_BACK   → X333 後退 BACK_MS（或後方變近就提早結束；轉向次數歸零）→ X335
//   └─ AV_TRAPPED→ X334 停車等 TRAPPED_WAIT_MS → X330
// X335 等新讀值：轉完向後，舊的前方資料是轉向前量的，必須等「轉完之後才量」的新資料再評估
// 緊急停止中（g_status.paused）X330 不評估、停在 X330；其他步驟照常走完（最長 500 ms）後回到 X330 等待。
// 按「恢復」後，X330 用當下的前後距離重新評估，不會接著執行暫停前的舊動作。
//
// 轉向方向：第一次受阻時鎖定一個方向，之後一直往同一邊轉，避免左右來回擺盪；
// 重新前進時解除鎖定，下一次受阻改往另一邊轉（看不到左右，輪流試兩邊）。

// 步驟旗標（同一時間只有一個為 true）
static bool X330, X331, X332, X333, X334, X335;
static uint32_t t33_in;         // 進入目前步驟的時間
static AvoidAction branch;      // X330 選出的分支
// 完成訊號：X330 已評估完、X331 已送出建議、X332／X333 的進入動作已做過
static bool branch_ready, cmd_emitted, entry_done;
static Advice advice;           // G33 的輸出（G3 讀取）
static Dir turn_dir;            // 轉向方向鎖定（DIR_STOP = 尚未鎖定）
static Dir last_turn;           // 上一次鎖定的方向（下一次受阻改往另一邊）
static uint8_t turns;           // 這次受阻後連續原地轉了幾次

// G33 的步驟轉移：from 變 false、to 變 true，並清除完成訊號
// 用參考（bool &）傳入步驟旗標，以 &from == &X335 這種位址比較判斷是哪個步驟
static void go33(bool &from, bool &to, uint32_t now) {
#if DEBUG_SERIAL
    // 除錯：X335 實際等了多久（設計上約 3 筆量測，60～100 ms）
    if (&from == &X335) Serial.printf("[G33] X335 等新讀值 %lu ms（第 %u 次轉向後）\r\n", (unsigned long)(now - t33_in), (unsigned)turns);
#endif
    from = false;
    to = true;
    t33_in = now;
    branch_ready = cmd_emitted = entry_done = false;
}

// 後方受阻：失效或 < REAR_BLOCK_DIST。X333 後退途中後方變近就提早結束
static bool rear_blocked() { return !(g_rear.valid && g_rear.dist_mm >= REAR_BLOCK_DIST); }

// 前方有「轉完之後才量」的新資料：中位數用到的每一筆都在進入 X335 之後才開始量
static bool front_fresh() { return g_front.seq > 0 && g_front.fresh_ts >= t33_in; }

// G33 的轉移（一輪最多轉移一次）
void grafcet33(uint32_t now) {
    uint32_t t = now - t33_in;   // 在目前步驟停留了多久
    if (X330 && branch_ready && !g_status.paused) {  // 評估完成且不在緊急停止中 → 依分支轉移
        switch (branch) {
        case AV_FWD: go33(X330, X331, now); break;
        case AV_TURN: go33(X330, X332, now); break;
        case AV_BACK: go33(X330, X333, now); break;
        default: go33(X330, X334, now); break;   // AV_TRAPPED
        }
    } else if (X331 && cmd_emitted) go33(X331, X330, now);   // 前進：建議送出後立刻回去重新評估
    else if (X332 && t >= TURN_MS) go33(X332, X335, now);    // 轉向時間到 → 等新讀值
    else if (X333 && (t >= BACK_MS || rear_blocked())) go33(X333, X335, now);   // 後退完 → 等新讀值
    else if (X334 && t >= TRAPPED_WAIT_MS) go33(X334, X330, now);              // 受困等完 → 重新評估
    else if (X335 && front_fresh()) go33(X335, X330, now);                     // 有新讀值 → 重新評估
}

// G33 的動作：每個步驟把對應的建議寫進 advice，G3 每 20 ms 讀一次
void action33(uint32_t) {
    // A331、A332：有前方資料、且不在緊急停止中才評估
    if (X330 && !branch_ready && g_front.seq > 0 && !g_status.paused) {
        branch = avoid_choose(avoid_eval(g_front, g_rear, turns));
        branch_ready = true;
    }
    // 緊急停止中停在 X330：建議改為等待（停車），並丟掉暫停前的評估，恢復後用當下的距離重新評估
    if (X330 && g_status.paused) {
        advice = Advice{AV_WAIT, DIR_STOP, 0, false};
        branch_ready = false;
    }
    if (X331) {
        advice = avoid_duration(AV_FWD, DIR_STOP);
        turn_dir = DIR_STOP;   // 能前進代表已找到路：解除方向鎖定、轉向次數歸零
        turns = 0;
        cmd_emitted = true;
    }
    if (X332) {
        if (!entry_done) {   // 進入時做一次：必要時鎖定方向、轉向次數 +1
            if (turn_dir == DIR_STOP) {
                turn_dir = last_turn == DIR_LEFT ? DIR_RIGHT : DIR_LEFT;   // 與上一次相反（第一次往左）
                last_turn = turn_dir;
            }
            turns++;
            entry_done = true;
        }
        advice = avoid_duration(AV_TURN, turn_dir);
    }
    if (X333) {
        if (!entry_done) {   // 後退到新位置，可以再轉一圈找路
            turns = 0;
            entry_done = true;
        }
        advice = avoid_duration(AV_BACK, DIR_STOP);
    }
    if (X334) advice = avoid_duration(AV_TRAPPED, DIR_STOP);
    if (X335) advice = Advice{AV_WAIT, DIR_STOP, 0, false};   // 等新讀值期間停車
}

// 回傳 G33 目前的建議（唯讀）
Advice avoid_advice() { return advice; }

// 回傳 G33 目前的步驟編號（330～335）
uint16_t avoid_step() {
    if (X330) return 330;
    if (X331) return 331;
    if (X332) return 332;
    if (X333) return 333;
    if (X334) return 334;
    return 335;
}

// ======================= G3 決定運動指令（6.6 節） =======================
//
// X30 等待：持續讀取遙控事件，每 TICK_MS（20 ms）觸發一次決策
//   ├─ 模式、協助或緊急停止有變 → X31 切換設定
//   ├─ 手動模式           → X32 手動指令（A321 → A322）
//   └─ 自動模式           → X33 採用避障建議
// X31／X32／X33 → X34 安全過濾並發布 g_cmd、g_status → X30

static bool X30, X31, X32, X33, X34;     // 步驟旗標
static uint32_t last_tick;               // 上一次決策的時間
static Mode mode_req;                    // 使用者要求的模式（來自事件，尚未生效）
static bool assist_req;                  // 使用者要求的協助開關（尚未生效）
static bool pause_req;                   // 使用者要求緊急停止（true）或恢復（false），尚未生效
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
    X331 = X332 = X333 = X334 = X335 = false;
    t33_in = millis();
    branch_ready = cmd_emitted = entry_done = false;
    advice = Advice{AV_WAIT, DIR_STOP, 0, false};
    turn_dir = DIR_STOP;
    last_turn = DIR_RIGHT;   // 第一次受阻往左轉
    turns = 0;

    // G3 回到 X30
    X30 = true;
    X31 = X32 = X33 = X34 = false;
    last_tick = millis();
    tick_now = false;
    mode_set = cand_ready = auto_cmd_ready = cmd_published = false;
    // 開機預設手動模式且停止、協助預設開啟（第 0 章）
    // 前方危險等級先設 STOP、後方 INVALID：第一筆資料進來前不允許任何移動
    // 緊急停止解除（BOOT 重置後一律從未暫停開始）
    g_status = SystemStatus{MODE_MANUAL, true, HZ_STOP, HZ_INVALID, false, false, MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY}};
    mode_req = MODE_MANUAL;
    assist_req = true;
    pause_req = false;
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
        case EVT_ESTOP:   // 緊急停止：清掉手動方向，暫停由 X31 生效（模式維持不變，恢復後照原模式繼續）
            manual_dir = DIR_STOP;
            manual_speed = 0;
            pause_req = true;
            break;
        case EVT_RESUME: pause_req = false; break;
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
        bool changed = mode_req != g_status.mode || assist_req != g_status.assist ||   // 設定變更
                       pause_req != g_status.paused;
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
    if (X31 && !mode_set) {   // A31：切換模式、緊急停止、恢復時先停車；只切換協助開關時不停車
        bool pause_changed = pause_req != g_status.paused;
        if (pause_changed) {   // 緊急停止／恢復（緊急停止期間的停車由 A342 依 paused 執行）
            g_status.paused = pause_req;
            manual_dir = DIR_STOP;   // 恢復時不延續暫停前按住的方向
            manual_speed = 0;
            if (g_status.paused) Serial.println("[estop] 緊急停止：車子停止，按手機上的「恢復」繼續");
            else Serial.printf("[estop] 恢復，繼續 %s 模式\r\n", g_status.mode == MODE_AUTO ? "AUTO" : "MANUAL");
        }
        if (mode_req != g_status.mode) {
            g_status.mode = mode_req;
            manual_dir = DIR_STOP;   // 清掉手動方向，切回手動時不會延續之前按住的方向
            manual_speed = 0;
            cand = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};
            Serial.printf("[mode] 切換到 %s（先停車）\r\n", g_status.mode == MODE_AUTO ? "AUTO" : "MANUAL");
        } else if (pause_changed) {
            cand = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};   // 這一輪先停車，下一輪才依新狀態產生指令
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
        // A341：用最新的前方與後方資料算危險等級
        Hazard hf = hazard_front(g_front);
        Hazard hr = hazard_rear(g_rear);
        bool spin_ok = spin_clear(g_front, g_rear);
        // A342：安全過濾；A343：發布給 A4
        g_cmd = motion_filter(cand, hf, hr, spin_ok, g_status.paused);
        g_status.hazard_front = hf;
        g_status.hazard_rear = hr;
        // 受困只在「車子正在依建議行駛」時通知：自動模式，或手動按住前進且協助開啟；緊急停止中不通知
        g_status.trapped = !g_status.paused && advice.trapped &&
                           (g_status.mode == MODE_AUTO || (g_status.assist && manual_dir == DIR_FWD));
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
