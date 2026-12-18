// ============================================================================
// bench_a3.cpp — 分模組測試：A3 決定運動指令（環境 bench_a3）
//
// 不用接任何硬體。開機後以固定輸入測試純計算的 FB，逐項印出 PASS／FAIL 與總結：
//   - A3：hazard_front／hazard_rear／spin_clear（A341）、avoid_eval＋avoid_choose 的四個分支（A331、A332）、
//         manual_to_motion（A321）、assist_apply（A322）、advice_to_cmd（X33）、motion_filter（A342）
//   - G33：以人工時間推進 grafcet33()／action33()，確認轉向 → 等新讀值 → 重新評估、轉滿一圈 → 後退、
//         方向鎖定與下一次受阻換邊、受困的步驟順序，以及緊急停止中不評估、恢復後重新評估
//   - 另含其他模組的純計算 FB：validate_range（A12／A62）、range_smooth（A13／A63，前後共用）
// 期望值依設計文件 1.3～1.5 節與第 0 章參數；改了 config.h 的門檻後，部分期望值要跟著調整。
// 實車上 A1、A6 的結果怪怪的時，先跑這個：全部 PASS 代表計算沒問題，問題在感測器或接線。
//
// 也是第一個建議燒錄的測試：不用接硬體，可以同時確認燒錄流程與開發板設定正確。
//
// 每一項測試的寫法：check_xxx("說明", 實際算出來的值, 期望值)
//   相等 → 印 PASS；不相等 → 印 FAIL 與實際值，最後統計總數。
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "decision.h"   // A3 的 FB 與 G33
#include "front.h"      // g_front、front_reset()
#include "motion.h"     // motion_begin()
#include "rear.h"       // g_rear、rear_reset()
#include "tof.h"        // validate_range()、range_smooth()、TOF_ERR

static const char HELP[] = "  run   重新執行全部測試\r\n";

static uint16_t n_pass, n_fail;   // 通過與失敗的項數

// 記錄一項結果並印出；got 是失敗時要顯示的實際值
static void check(const char *name, bool ok, const char *got) {
    if (ok) n_pass++;
    else n_fail++;
    if (ok) Serial.printf("  PASS  %s\r\n", name);
    else Serial.printf("  FAIL  %s（實際：%s）\r\n", name, got);
}

// 印出一組測試的標題
static void section(const char *title) { Serial.printf("\r\n[%s]\r\n", title); }

// AvoidAction → 中文（順序與 decision.h 的列舉相同）
static const char *action_str(AvoidAction a) {
    static const char *names[] = {"前進", "原地轉向", "後退", "受困", "等新讀值"};
    return a <= AV_WAIT ? names[a] : "?";
}

// RangeFlag → 中文
static const char *flag_str(RangeFlag f) { return f == RF_OK ? "OK" : f == RF_OUT_OF_RANGE ? "超量程" : "無效"; }

// 測試用的距離資料（前方、後方共用 RangeData）；seq = 0 代表還沒有資料
static RangeData range(uint16_t mm, bool valid = true, uint32_t seq = 1, uint32_t fresh_ts = 0) {
    return RangeData{mm, valid, 0, fresh_ts, seq};
}

static char buf[96];   // 組「實際值」字串用的共用緩衝區

// 以下 check_xxx 是針對不同型別的比對函式

static void check_hazard(const char *name, Hazard got, Hazard want) {
    snprintf(buf, sizeof(buf), "%s", hazard_str(got));
    check(name, got == want, buf);
}

static void check_bool(const char *name, bool got, bool want) {
    check(name, got == want, got ? "true" : "false");
}

// 直接從距離與已轉向次數算到避障動作（A331 → A332）
static void check_choose(const char *name, const RangeData &f, const RangeData &b, uint8_t turns, AvoidAction want) {
    AvoidAction got = avoid_choose(avoid_eval(f, b, turns));
    check(name, got == want, action_str(got));
}

// 比對運動指令的方向、速度、來源（不比 duration_ms）
static void check_cmd(const char *name, const MotionCmd &got, Dir dir, uint8_t speed, Source src) {
    static const char *src_names[] = {"MANUAL", "ASSIST", "AUTO", "SAFETY"};
    snprintf(buf, sizeof(buf), "%s 速度 %u 來源 %s", dir_str(got.dir), (unsigned)got.speed,
             got.source <= SRC_SAFETY ? src_names[got.source] : "?");
    check(name, got.dir == dir && got.speed == speed && got.source == src, buf);
}

// 比對 G33 目前的步驟
static void check_step(const char *name, uint16_t want) {
    uint16_t got = avoid_step();
    snprintf(buf, sizeof(buf), "X%u", (unsigned)got);
    check(name, got == want, buf);
}

// 比對 G33 目前建議的方向
static void check_advice_dir(const char *name, Dir want) {
    Dir got = avoid_advice().dir;
    check(name, got == want, dir_str(got));
}

static void check_sample(const char *name, const RangeSample &s, uint16_t mm, RangeFlag f) {
    snprintf(buf, sizeof(buf), "%u mm %s", (unsigned)s.mm, flag_str(s.flag));
    check(name, s.mm == mm && s.flag == f, buf);
}

// valid = false 時不比距離（失效時距離沒有意義）
static void check_range(const char *name, const RangeData &r, uint16_t mm, bool valid) {
    snprintf(buf, sizeof(buf), "%u mm valid=%d", (unsigned)r.dist_mm, (int)r.valid);
    check(name, r.valid == valid && (!valid || r.dist_mm == mm), buf);
}

// ---------------- A341：危險等級與可原地轉向 ----------------

static void test_hazard() {
    section("A341 危險等級（SAFE_DIST 300、STOP_DIST 60、REAR_SAFE_DIST 200、REAR_STOP_DIST 50）");
    check_hazard("前方失效（valid = false）→ STOP", hazard_front(range(800, false)), HZ_STOP);
    check_hazard("前方還沒有資料（seq = 0）→ STOP", hazard_front(range(800, true, 0)), HZ_STOP);
    check_hazard("前方 50 mm → STOP", hazard_front(range(50)), HZ_STOP);
    check_hazard("前方 200 mm → WARN", hazard_front(range(200)), HZ_WARN);
    check_hazard("前方 300 mm → SAFE（剛好等於門檻）", hazard_front(range(300)), HZ_SAFE);
    check_hazard("後方失效 → INVALID", hazard_rear(range(500, false)), HZ_INVALID);
    check_hazard("後方 40 mm → STOP", hazard_rear(range(40)), HZ_STOP);
    check_hazard("後方 150 mm → WARN", hazard_rear(range(150)), HZ_WARN);
    check_hazard("後方 200 mm → SAFE", hazard_rear(range(200)), HZ_SAFE);

    section("A341 可原地轉向 spin_clear（前後都不是 STOP）");
    check_bool("前後都空曠 → 可以轉", spin_clear(range(800), range(500)), true);
    check_bool("前方 200 mm（WARN）→ 可以轉", spin_clear(range(200), range(500)), true);
    check_bool("前方 50 mm → 不能轉", spin_clear(range(50), range(500)), false);
    check_bool("前方還沒有資料 → 不能轉", spin_clear(range(800, true, 0), range(500)), false);
    check_bool("後方 40 mm → 不能轉", spin_clear(range(800), range(40)), false);
    check_bool("後方失效 → 不檢查後方，可以轉", spin_clear(range(800), range(40, false)), true);
}

// ---------------- A331＋A332：避障動作的四個分支（1.3 節） ----------------

static void test_avoid() {
    section("A331＋A332 避障動作（BLOCK_DIST 350、REAR_BLOCK_DIST 250、MAX_TURNS 8）");
    check_choose("1. 前方暢通 → 前進", range(800), range(500), 0, AV_FWD);
    check_choose("1. 前方剛好 350 mm → 前進（等於門檻不算受阻）", range(350), range(500), 0, AV_FWD);
    check_choose("2. 前方受阻、還沒轉過 → 原地轉向", range(200), range(500), 0, AV_TURN);
    check_choose("2. 前方受阻、已轉 7 次 → 繼續轉", range(200), range(100), 7, AV_TURN);
    check_choose("3. 前方受阻、轉滿 8 次、後方暢通 → 後退", range(200), range(500), 8, AV_BACK);
    check_choose("3. 前方 50 mm（不能原地轉）、後方暢通 → 後退", range(50), range(500), 0, AV_BACK);
    check_choose("4. 轉滿 8 次、後方受阻 → 受困", range(200), range(200), 8, AV_TRAPPED);
    check_choose("4. 轉滿 8 次、後方失效（視為受阻）→ 受困", range(200), range(500, false), 8, AV_TRAPPED);
    check_choose("4. 前方 50 mm、後方受阻 → 受困", range(50), range(200), 0, AV_TRAPPED);
}

// ---------------- A321、A322、X33、A342 ----------------

static void test_cmd() {
    section("A321 轉換手動方向");
    check_cmd("前進 200、上限 150 → 截斷為 150", manual_to_motion(DIR_FWD, 200, 150), DIR_FWD, 150, SRC_MANUAL);
    check_cmd("停止 → 速度 0", manual_to_motion(DIR_STOP, 200, 255), DIR_STOP, 0, SRC_MANUAL);

    section("A322 套用協助避障（1.4 節）");
    MotionCmd fwd{DIR_FWD, 180, 0, SRC_MANUAL};
    MotionCmd back{DIR_BACK, 180, 0, SRC_MANUAL};
    Advice left = avoid_duration(AV_TURN, DIR_LEFT);
    check_cmd("協助開、按前進、建議往左轉 → 左轉（沿用手動速度）", assist_apply(fwd, left, MODE_MANUAL, true), DIR_LEFT, 180,
              SRC_ASSIST);
    check_cmd("協助關 → 照手動前進", assist_apply(fwd, left, MODE_MANUAL, false), DIR_FWD, 180, SRC_MANUAL);
    check_cmd("按後退 → 照手動後退（協助只管前進）", assist_apply(back, left, MODE_MANUAL, true), DIR_BACK, 180, SRC_MANUAL);
    check_cmd("建議前進 → 前進", assist_apply(fwd, avoid_duration(AV_FWD, DIR_STOP), MODE_MANUAL, true), DIR_FWD, 180,
              SRC_MANUAL);
    check_cmd("建議後退 → 停車（不替使用者倒車）", assist_apply(fwd, avoid_duration(AV_BACK, DIR_STOP), MODE_MANUAL, true),
              DIR_STOP, 0, SRC_ASSIST);
    check_cmd("建議受困 → 停車", assist_apply(fwd, avoid_duration(AV_TRAPPED, DIR_STOP), MODE_MANUAL, true), DIR_STOP, 0,
              SRC_ASSIST);
    check_cmd("建議往右轉 → 右轉", assist_apply(fwd, avoid_duration(AV_TURN, DIR_RIGHT), MODE_MANUAL, true), DIR_RIGHT,
              180, SRC_ASSIST);
    check_cmd("建議等新讀值 → 停車", assist_apply(fwd, Advice{AV_WAIT, DIR_STOP, 0, false}, MODE_MANUAL, true), DIR_STOP,
              0, SRC_ASSIST);

    section("X33 自動模式採用建議");
    check_cmd("建議前進 → 前進 AUTO_SPEED", advice_to_cmd(avoid_duration(AV_FWD, DIR_STOP)), DIR_FWD, AUTO_SPEED,
              SRC_AUTO);
    check_cmd("建議後退 → 後退 BACK_SPEED", advice_to_cmd(avoid_duration(AV_BACK, DIR_STOP)), DIR_BACK, BACK_SPEED,
              SRC_AUTO);
    check_cmd("建議往左轉 → 左轉 TURN_SPEED", advice_to_cmd(avoid_duration(AV_TURN, DIR_LEFT)), DIR_LEFT, TURN_SPEED,
              SRC_AUTO);
    check_cmd("建議受困 → 停車", advice_to_cmd(avoid_duration(AV_TRAPPED, DIR_STOP)), DIR_STOP, 0, SRC_AUTO);

    section("A342 修正運動指令（1.5 節）");
    MotionCmd left_cmd{DIR_LEFT, 180, 0, SRC_MANUAL};
    MotionCmd stop_cmd{DIR_STOP, 0, 0, SRC_MANUAL};
    check_cmd("前進、前方 SAFE → 允許", motion_filter(fwd, HZ_SAFE, HZ_SAFE, true, false), DIR_FWD, 180, SRC_MANUAL);
    check_cmd("前進、前方 WARN → 改成停車", motion_filter(fwd, HZ_WARN, HZ_SAFE, true, false), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("後退、後方 SAFE → 允許", motion_filter(back, HZ_STOP, HZ_SAFE, false, false), DIR_BACK, 180, SRC_MANUAL);
    check_cmd("後退、後方 WARN → 改成停車", motion_filter(back, HZ_SAFE, HZ_WARN, true, false), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("後退、後方失效 → 改成停車", motion_filter(back, HZ_SAFE, HZ_INVALID, true, false), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("左轉、可原地轉 → 允許", motion_filter(left_cmd, HZ_WARN, HZ_WARN, true, false), DIR_LEFT, 180, SRC_MANUAL);
    check_cmd("左轉、不能原地轉 → 改成停車", motion_filter(left_cmd, HZ_SAFE, HZ_SAFE, false, false), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("停止 → 一律允許", motion_filter(stop_cmd, HZ_STOP, HZ_STOP, false, false), DIR_STOP, 0, SRC_MANUAL);
    check_cmd("緊急停止中：前進、前方 SAFE → 改成停車", motion_filter(fwd, HZ_SAFE, HZ_SAFE, true, true), DIR_STOP, 0,
              SRC_SAFETY);
    check_cmd("緊急停止中：後退、後方 SAFE → 改成停車", motion_filter(back, HZ_SAFE, HZ_SAFE, true, true), DIR_STOP, 0,
              SRC_SAFETY);
    check_cmd("緊急停止中：左轉、可原地轉 → 改成停車", motion_filter(left_cmd, HZ_SAFE, HZ_SAFE, true, true), DIR_STOP, 0,
              SRC_SAFETY);
}

// ---------------- G33：以人工時間推進（6.7 節） ----------------

// 模擬 loop() 的一輪：先轉移、再動作（與 main.cpp 相同順序）
static void g33_step(uint32_t now) {
    grafcet33(now);
    action33(now);
}

// 推進到 G33 離開 X335：給一筆「轉完之後才量」的前方資料（fresh_ts = now），回傳新的時間
static uint32_t give_fresh(uint32_t now, uint16_t front_mm) {
    g_front = range(front_mm, true, g_front.seq + 1, now);
    g33_step(now);       // X335 → X330，同一輪的 action33 就評估出下一個分支
    g33_step(now + 1);   // X330 → 依分支轉移
    return now + 1;
}

// 不等真實時間，而是把「現在時間」當參數直接傳進去（t、t + 1、t + 300…），
// 幾毫秒內就能測完原本要好幾秒的步驟順序。
static void test_g33() {
    section("G33 規劃避障動作：步驟順序（人工推進時間）");
    decision_reset();   // X330，t_in = 現在時間；第一次受阻往左轉
    uint32_t t = millis();
    g_rear = range(500);                // 後方暢通
    g_front = range(200, true, 1, t);   // 前方受阻

    g33_step(t);   // X330 評估 → 原地轉向
    g33_step(t + 1);
    check_step("前方受阻 → X332 原地轉向", 332);
    check_advice_dir("第一次受阻往左轉", DIR_LEFT);
    g33_step(t + 1 + TURN_MS - 1);
    check_step("轉向還沒滿 300 ms → 仍在 X332", 332);
    uint32_t t_turn_end = t + 1 + TURN_MS;
    g33_step(t_turn_end);
    check_step("轉向滿 300 ms → X335 等新讀值", 335);

    g_front = range(200, true, 2, t_turn_end - 30);   // 中位數裡還有轉向結束前量的資料
    g33_step(t_turn_end + 40);
    check_step("前方資料是轉向前量的 → 仍在 X335", 335);

    uint32_t now = give_fresh(t_turn_end + 90, 200);   // 轉完後才量的新資料，前方仍受阻
    check_step("轉完後的新讀值仍受阻 → 再轉一次（X332）", 332);
    check_advice_dir("方向鎖定：仍往左轉", DIR_LEFT);

    // 一直受阻：轉滿 MAX_TURNS 次（已轉 2 次）
    for (uint8_t k = 2; k < MAX_TURNS; k++) {
        now += TURN_MS;
        g33_step(now);                // X332 → X335
        now = give_fresh(now + 80, 200);
    }
    now += TURN_MS;
    g33_step(now);                    // 第 8 次轉完 → X335
    now = give_fresh(now + 80, 200);  // 轉滿一圈仍受阻、後方暢通 → 後退
    check_step("轉滿 8 次仍受阻、後方暢通 → X333 後退", 333);

    g_rear = range(200);   // 後退途中後方變受阻（< REAR_BLOCK_DIST）
    g33_step(now + 100);
    check_step("後退 100 ms 時後方受阻 → 提前結束，X335 等新讀值", 335);
    g_rear = range(500);
    now = give_fresh(now + 200, 200);
    check_step("後退後轉向次數歸零 → 再轉一圈找路（X332）", 332);
    check_advice_dir("後退後方向仍鎖定往左", DIR_LEFT);

    now += TURN_MS;
    g33_step(now);
    now = give_fresh(now + 80, 800);   // 轉到前方暢通
    check_step("前方暢通 → X331 前進", 331);
    g33_step(now + 1);
    check_step("建議前進後 → 回到 X330", 330);

    g_front = range(200, true, g_front.seq + 1, now + 2);   // 再次受阻
    g33_step(now + 2);   // X330 沿用上一輪的評估（前進）→ X331
    g33_step(now + 3);   // X331 → X330，用新的資料重新評估 → 原地轉向
    g33_step(now + 4);
    check_step("再次受阻 → X332 原地轉向", 332);
    check_advice_dir("前進後解除鎖定，下一次受阻改往右轉", DIR_RIGHT);

    // 受困：前方 50 mm（不能原地轉）、後方受阻
    now += 4 + TURN_MS;
    g33_step(now);
    g_rear = range(200);
    now = give_fresh(now + 80, 50);
    check_step("前方 50 mm、後方受阻 → X334 受困", 334);
    check_bool("受困建議帶 trapped 旗標", avoid_advice().trapped, true);
    g33_step(now + TRAPPED_WAIT_MS);
    check_step("受困等滿 TRAPPED_WAIT_MS → 回到 X330 重新評估", 330);

    // 緊急停止（1.7 節）：X330 不評估、建議改為等待；恢復後用當下的距離重新評估
    now += TRAPPED_WAIT_MS;
    g_status.paused = true;
    g_front = range(200, true, g_front.seq + 1, now);
    g_rear = range(500);
    g33_step(now + 1);
    g33_step(now + 2);
    check_step("緊急停止中 → 停在 X330，不評估", 330);
    check_bool("緊急停止中 → 建議為等待（停車）", avoid_advice().action == AV_WAIT, true);
    g_status.paused = false;
    g33_step(now + 3);   // X330 評估
    g33_step(now + 4);   // 依分支轉移
    check_step("恢復後重新評估：前方受阻、可轉 → X332", 332);
}

// ---------------- 其他模組的純計算 FB ----------------

static void test_other_fb() {
    section("A12／A62 判斷數值有效性 validate_range（RANGE_MAX 1200）");
    check_sample("500 → 500 mm OK", validate_range(500, 0), 500, RF_OK);
    check_sample("8190 → 超量程，以 1200 代入", validate_range(8190, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("8191 → 超量程", validate_range(8191, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("1500（> RANGE_MAX）→ 超量程", validate_range(1500, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("65535（函式庫逾時）→ 無效", validate_range(65535, 0), 0, RF_INVALID);
    check_sample("TOF_ERR（I2C 錯誤）→ 無效", validate_range(TOF_ERR, 0), 0, RF_INVALID);

    section("A13／A63 平滑距離 range_smooth（中位數 3 筆、連續 3 次無效判定失效）");
    RangeSmoother sm{};
    smoother_reset(sm);
    RangeData out{};
    range_smooth(sm, RangeSample{500, RF_OK, 100}, out, 0);
    check_range("第 1 筆 500 → 500", out, 500, true);
    range_smooth(sm, RangeSample{520, RF_OK, 120}, out, 0);
    range_smooth(sm, RangeSample{900, RF_OK, 140}, out, 0);
    check_range("500、520、900（跳值）→ 中位數 520", out, 520, true);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)out.fresh_ts);
    check("fresh_ts = 三筆中最早的量測時間（100）", out.fresh_ts == 100, buf);
    range_smooth(sm, RangeSample{510, RF_OK, 160}, out, 0);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)out.fresh_ts);
    check("再來一筆，最舊的 100 被擠掉 → fresh_ts = 120", out.fresh_ts == 120, buf);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)out.seq);
    check("seq = 收到的有效筆數（4）", out.seq == 4, buf);
    range_smooth(sm, RangeSample{1200, RF_OUT_OF_RANGE, 180}, out, 0);
    check_range("超量程也算有效：最近 3 筆 900、510、1200 → 900", out, 900, true);
    range_smooth(sm, RangeSample{0, RF_INVALID, 0}, out, 0);
    range_smooth(sm, RangeSample{0, RF_INVALID, 0}, out, 0);
    check_range("連續 2 次無效 → 仍有效，維持 900", out, 900, true);
    range_smooth(sm, RangeSample{0, RF_INVALID, 0}, out, 0);
    check_range("連續 3 次無效 → valid = false", out, 0, false);
    range_smooth(sm, RangeSample{300, RF_OK, 300}, out, 0);
    check_range("恢復後第 1 筆 300 → 300（寫入位置不在開頭也不混用失效前的資料）", out, 300, true);
}

// 依序跑完全部測試並印出總結（開機時與輸入 run 時呼叫）
static void run_all() {
    n_pass = n_fail = 0;
    test_hazard();
    test_avoid();
    test_cmd();
    test_g33();
    test_other_fb();
    // G33 測試改過 g_front／g_rear，恢復成初始狀態
    decision_reset();
    rear_reset();
    front_reset();
    Serial.println();
    Serial.println("==================================================");
    Serial.printf("結果：%u 項 PASS、%u 項 FAIL%s\r\n", (unsigned)n_pass, (unsigned)n_fail,
                  n_fail ? "　← 有 FAIL，請把上面 FAIL 的那幾行貼給 Claude" : "　全部通過");
    Serial.println("==================================================");
}

void setup() {
    Serial.begin(115200);
    delay(1500);   // 等序列埠監看視窗連上，避免漏掉開頭的結果
    bench_banner("A3 決定運動指令＋純計算 FB 自我測試（不用接硬體）", HELP);
    motion_begin();   // 馬達腳位先設成停止（有接 L298N 時也不會亂轉）
    run_all();
}

// 測完就閒置，等使用者輸入 run 重跑
void loop() {
    char line[48];
    if (bench_read_line(line, sizeof(line))) {
        if (strcmp(line, "run") == 0) run_all();
        else Serial.print(HELP);
    }
}
