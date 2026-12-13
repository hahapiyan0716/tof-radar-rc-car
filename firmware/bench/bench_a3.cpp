// ============================================================================
// bench_a3.cpp — 分模組測試：A3 決定運動指令（環境 bench_a3）
//
// 不用接任何硬體。開機後以固定輸入測試純計算的 FB，逐項印出 PASS／FAIL 與總結：
//   - A3：hazard_front／hazard_rear／spin_clear（A341）、avoid_eval＋avoid_choose 的六個分支（A331、A332）、
//         manual_to_motion（A321）、assist_apply（A322）、advice_to_cmd（X33）、motion_filter（A342）
//   - G33：以人工時間推進 grafcet33()／action33()，確認轉向 → 等新掃描 → 重新評估、後退 → 迴轉的步驟順序
//   - 另含其他模組的純計算 FB：validate_range（A122／A62）、scan_min_per_sector（A133）、rear_smooth（A63）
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
#include "motion.h"     // motion_begin()
#include "radar.h"      // scan_min_per_sector()、g_radar
#include "rear.h"       // rear_smooth()、g_rear
#include "tof.h"        // validate_range()、TOF_ERR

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
    static const char *names[] = {"前進", "左轉", "右轉", "後退", "脫困迴轉", "受困", "等新掃描"};
    return a <= AV_WAIT ? names[a] : "?";
}

// RangeFlag → 中文
static const char *flag_str(RangeFlag f) { return f == RF_OK ? "OK" : f == RF_OUT_OF_RANGE ? "超量程" : "無效"; }

// 測試用的輸入資料：只填三個扇區的最近距離（A3 的 FB 只看這些欄位）
static RadarData radar(uint16_t L, uint16_t F, uint16_t R, bool valid = true, uint32_t scan_id = 1) {
    RadarData r{};
    r.sector_min[SEC_L] = L;
    r.sector_min[SEC_F] = F;
    r.sector_min[SEC_R] = R;
    r.valid = valid;
    r.scan_id = scan_id;
    return r;
}

// 測試用的後方資料
static RearData rear(uint16_t mm, bool valid = true) { return RearData{mm, valid, 0}; }

static char buf[96];   // 組「實際值」字串用的共用緩衝區

// 以下 check_xxx 是針對不同型別的比對函式

static void check_hazard(const char *name, Hazard got, Hazard want) {
    snprintf(buf, sizeof(buf), "%s", hazard_str(got));
    check(name, got == want, buf);
}

static void check_bool(const char *name, bool got, bool want) {
    check(name, got == want, got ? "true" : "false");
}

// 直接從距離算到避障動作（A331 → A332）
static void check_choose(const char *name, const RadarData &r, const RearData &b, AvoidAction want) {
    AvoidAction got = avoid_choose(avoid_eval(r, b));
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

static void check_sample(const char *name, const RangeSample &s, uint16_t mm, RangeFlag f) {
    snprintf(buf, sizeof(buf), "%u mm %s", (unsigned)s.mm, flag_str(s.flag));
    check(name, s.mm == mm && s.flag == f, buf);
}

// valid = false 時不比距離（失效時距離沒有意義）
static void check_rear(const char *name, const RearData &r, uint16_t mm, bool valid) {
    snprintf(buf, sizeof(buf), "%u mm valid=%d", (unsigned)r.dist_mm, (int)r.valid);
    check(name, r.valid == valid && (!valid || r.dist_mm == mm), buf);
}

// ---------------- A341：危險等級與可原地轉向 ----------------

static void test_hazard() {
    section("A341 危險等級（SAFE_DIST 300、STOP_DIST 60、REAR_SAFE_DIST 200、REAR_STOP_DIST 50）");
    check_hazard("前方失效（valid = false）→ STOP", hazard_front(radar(800, 800, 800, false)), HZ_STOP);
    check_hazard("還沒有完成任何一趟掃描（scan_id = 0）→ STOP", hazard_front(radar(800, 800, 800, true, 0)), HZ_STOP);
    check_hazard("前方 50 mm → STOP", hazard_front(radar(800, 50, 800)), HZ_STOP);
    check_hazard("前方 200 mm → WARN", hazard_front(radar(800, 200, 800)), HZ_WARN);
    check_hazard("前方 300 mm → SAFE（剛好等於門檻）", hazard_front(radar(800, 300, 800)), HZ_SAFE);
    check_hazard("後方失效 → INVALID", hazard_rear(rear(500, false)), HZ_INVALID);
    check_hazard("後方 40 mm → STOP", hazard_rear(rear(40)), HZ_STOP);
    check_hazard("後方 150 mm → WARN", hazard_rear(rear(150)), HZ_WARN);
    check_hazard("後方 200 mm → SAFE", hazard_rear(rear(200)), HZ_SAFE);

    section("A341 可原地轉向 spin_clear（SIDE_STOP_DIST 110）");
    check_bool("四周都空曠 → 可以轉", spin_clear(radar(800, 800, 800), rear(500)), true);
    check_bool("前方 50 mm → 不能轉", spin_clear(radar(800, 50, 800), rear(500)), false);
    check_bool("左邊 100 mm → 不能轉", spin_clear(radar(100, 800, 800), rear(500)), false);
    check_bool("右邊 100 mm → 不能轉", spin_clear(radar(800, 800, 100), rear(500)), false);
    check_bool("後方 40 mm → 不能轉", spin_clear(radar(800, 800, 800), rear(40)), false);
    check_bool("後方失效 → 不檢查後方，可以轉", spin_clear(radar(800, 800, 800), rear(40, false)), true);
}

// ---------------- A331＋A332：避障動作的六個分支（1.3 節） ----------------

static void test_avoid() {
    section("A331＋A332 避障動作（BLOCK_DIST 350、REAR_BLOCK_DIST 250）");
    check_choose("1. 前方暢通 → 前進", radar(800, 800, 800), rear(500), AV_FWD);
    check_choose("2. 前方受阻、左 ≥ 右 → 左轉", radar(600, 200, 400), rear(500), AV_LEFT);
    check_choose("2. 左右相等 → 左轉", radar(500, 200, 500), rear(500), AV_LEFT);
    check_choose("3. 前方受阻、左 < 右 → 右轉", radar(400, 200, 600), rear(500), AV_RIGHT);
    check_choose("4. 三面受阻、後方暢通 → 後退", radar(200, 200, 200), rear(500), AV_BACK);
    check_choose("4. 前方受阻、右邊 100 mm 不能轉、後方暢通 → 後退", radar(600, 200, 100), rear(500), AV_BACK);
    check_choose("5. 三面受阻、後方受阻、可原地轉 → 脫困迴轉", radar(200, 200, 200), rear(200), AV_ESCAPE);
    check_choose("5. 三面受阻、後方失效（視為受阻）→ 脫困迴轉", radar(200, 200, 200), rear(500, false), AV_ESCAPE);
    check_choose("6. 三面受阻、後方受阻、左邊 100 mm 不能轉 → 受困", radar(100, 200, 200), rear(200), AV_TRAPPED);
}

// ---------------- A321、A322、X33、A342 ----------------

static void test_cmd() {
    section("A321 轉換手動方向");
    check_cmd("前進 200、上限 150 → 截斷為 150", manual_to_motion(DIR_FWD, 200, 150), DIR_FWD, 150, SRC_MANUAL);
    check_cmd("停止 → 速度 0", manual_to_motion(DIR_STOP, 200, 255), DIR_STOP, 0, SRC_MANUAL);

    section("A322 套用協助避障（1.4 節）");
    MotionCmd fwd{DIR_FWD, 180, 0, SRC_MANUAL};
    MotionCmd back{DIR_BACK, 180, 0, SRC_MANUAL};
    Advice left = avoid_duration(AV_LEFT, DIR_STOP);
    check_cmd("協助開、按前進、建議左轉 → 左轉（沿用手動速度）", assist_apply(fwd, left, MODE_MANUAL, true), DIR_LEFT, 180,
              SRC_ASSIST);
    check_cmd("協助關 → 照手動前進", assist_apply(fwd, left, MODE_MANUAL, false), DIR_FWD, 180, SRC_MANUAL);
    check_cmd("按後退 → 照手動後退（協助只管前進）", assist_apply(back, left, MODE_MANUAL, true), DIR_BACK, 180, SRC_MANUAL);
    check_cmd("建議前進 → 前進", assist_apply(fwd, avoid_duration(AV_FWD, DIR_STOP), MODE_MANUAL, true), DIR_FWD, 180,
              SRC_MANUAL);
    check_cmd("建議後退 → 停車（不替使用者倒車）", assist_apply(fwd, avoid_duration(AV_BACK, DIR_STOP), MODE_MANUAL, true),
              DIR_STOP, 0, SRC_ASSIST);
    check_cmd("建議受困 → 停車", assist_apply(fwd, avoid_duration(AV_TRAPPED, DIR_STOP), MODE_MANUAL, true), DIR_STOP, 0,
              SRC_ASSIST);
    check_cmd("建議脫困迴轉（右）→ 右轉", assist_apply(fwd, avoid_duration(AV_ESCAPE, DIR_RIGHT), MODE_MANUAL, true),
              DIR_RIGHT, 180, SRC_ASSIST);
    check_cmd("建議等新掃描 → 停車", assist_apply(fwd, Advice{AV_WAIT, DIR_STOP, 0, false}, MODE_MANUAL, true), DIR_STOP,
              0, SRC_ASSIST);

    section("X33 自動模式採用建議");
    check_cmd("建議前進 → 前進 AUTO_SPEED", advice_to_cmd(avoid_duration(AV_FWD, DIR_STOP)), DIR_FWD, AUTO_SPEED,
              SRC_AUTO);
    check_cmd("建議後退 → 後退 BACK_SPEED", advice_to_cmd(avoid_duration(AV_BACK, DIR_STOP)), DIR_BACK, BACK_SPEED,
              SRC_AUTO);
    check_cmd("建議脫困迴轉（左）→ 左轉 TURN_SPEED", advice_to_cmd(avoid_duration(AV_ESCAPE, DIR_LEFT)), DIR_LEFT,
              TURN_SPEED, SRC_AUTO);
    check_cmd("建議受困 → 停車", advice_to_cmd(avoid_duration(AV_TRAPPED, DIR_STOP)), DIR_STOP, 0, SRC_AUTO);

    section("A342 修正運動指令（1.5 節）");
    MotionCmd left_cmd{DIR_LEFT, 180, 0, SRC_MANUAL};
    MotionCmd stop_cmd{DIR_STOP, 0, 0, SRC_MANUAL};
    check_cmd("前進、前方 SAFE → 允許", motion_filter(fwd, HZ_SAFE, HZ_SAFE, true), DIR_FWD, 180, SRC_MANUAL);
    check_cmd("前進、前方 WARN → 改成停車", motion_filter(fwd, HZ_WARN, HZ_SAFE, true), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("後退、後方 SAFE → 允許", motion_filter(back, HZ_STOP, HZ_SAFE, false), DIR_BACK, 180, SRC_MANUAL);
    check_cmd("後退、後方 WARN → 改成停車", motion_filter(back, HZ_SAFE, HZ_WARN, true), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("後退、後方失效 → 改成停車", motion_filter(back, HZ_SAFE, HZ_INVALID, true), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("左轉、可原地轉 → 允許", motion_filter(left_cmd, HZ_WARN, HZ_WARN, true), DIR_LEFT, 180, SRC_MANUAL);
    check_cmd("左轉、不能原地轉 → 改成停車", motion_filter(left_cmd, HZ_SAFE, HZ_SAFE, false), DIR_STOP, 0, SRC_SAFETY);
    check_cmd("停止 → 一律允許", motion_filter(stop_cmd, HZ_STOP, HZ_STOP, false), DIR_STOP, 0, SRC_MANUAL);
}

// ---------------- G33：以人工時間推進（6.7 節） ----------------

// 模擬 loop() 的一輪：先轉移、再動作（與 main.cpp 相同順序）
static void g33_step(uint32_t now) {
    grafcet33(now);
    action33(now);
}

// 不等真實時間，而是把「現在時間」當參數直接傳進去（t、t + 1、t + 300…），
// 幾毫秒內就能測完原本要好幾秒的步驟順序。
static void test_g33() {
    section("G33 規劃避障動作：步驟順序（人工推進時間）");
    decision_reset();   // X330，t_in = 現在時間
    uint32_t t = millis();
    g_rear = rear(500);               // 後方暢通
    g_radar = radar(600, 200, 400);   // 前方受阻、左 ≥ 右
    g_radar.f_ts = t;                 // 前扇區的量測時間

    g33_step(t);   // X330 評估 → 選左轉
    g33_step(t + 1);
    check_step("前方受阻、左 ≥ 右 → X332 左轉", 332);
    g33_step(t + 1 + TURN_MS - 1);
    check_step("左轉還沒滿 300 ms → 仍在 X332", 332);
    uint32_t t_turn_end = t + 1 + TURN_MS;
    g33_step(t_turn_end);
    check_step("左轉滿 300 ms → X336 等新掃描", 336);

    g_radar.scan_id = 2;
    g_radar.f_ts = t_turn_end - 50;   // 前扇區在轉向結束前就量到了（舊方向的資料）
    g33_step(t_turn_end + 200);
    check_step("新的一趟，但前扇區是轉向前量的 → 仍在 X336", 336);

    g_radar = radar(800, 800, 800, true, 3);
    g_radar.f_ts = t_turn_end + 100;   // 轉向結束後才量到
    g33_step(t_turn_end + 600);
    check_step("轉向後才量到的新掃描 → 回到 X330", 330);   // 同一輪的 action33 已評估出「前進」
    g33_step(t_turn_end + 601);
    check_step("前方暢通 → X331 前進", 331);
    g33_step(t_turn_end + 602);
    check_step("建議前進後 → 回到 X330", 330);

    // 後退途中後方變受阻 → 提前結束，接著迴轉
    uint32_t t2 = t_turn_end + 1000;
    g_radar = radar(200, 200, 200, true, 4);   // 三面受阻
    g_radar.f_ts = t2;
    g33_step(t2);       // X330 沿用上一輪的評估（前進）→ X331
    g33_step(t2 + 1);   // X331 → X330，用新的掃描重新評估 → 後退
    g33_step(t2 + 2);
    check_step("三面受阻、後方暢通 → X334 後退", 334);
    g_rear = rear(200);   // 後方變成受阻（< REAR_BLOCK_DIST）
    g33_step(t2 + 100);
    check_step("後退 100 ms 時後方受阻 → 提前結束，X337 脫困迴轉", 337);
    g33_step(t2 + 100 + ESCAPE_TURN_MS);
    check_step("迴轉滿 ESCAPE_TURN_MS → X336 等新掃描", 336);
}

// ---------------- 其他模組的純計算 FB ----------------

static void test_other_fb() {
    section("A122／A62 判斷數值有效性 validate_range（RANGE_MAX 1200）");
    check_sample("500 → 500 mm OK", validate_range(500, 0), 500, RF_OK);
    check_sample("8190 → 超量程，以 1200 代入", validate_range(8190, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("8191 → 超量程", validate_range(8191, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("1500（> RANGE_MAX）→ 超量程", validate_range(1500, 0), RANGE_MAX, RF_OUT_OF_RANGE);
    check_sample("65535（函式庫逾時）→ 無效", validate_range(65535, 0), 0, RF_INVALID);
    check_sample("TOF_ERR（I2C 錯誤）→ 無效", validate_range(TOF_ERR, 0), 0, RF_INVALID);

    section("A133 計算扇區最近距離 scan_min_per_sector（無效點 ≥ 3 → valid = false）");
    RangeSample table[SCAN_POINTS];
    for (uint8_t i = 0; i < SCAN_POINTS; i++) table[i] = RangeSample{900, RF_OK, (uint32_t)(100 + i * 10)};
    // 左扇區 800、無效、700；前扇區 超量程、300、900；右扇區 900、900、900
    table[0].mm = 800;
    table[1] = RangeSample{0, RF_INVALID, 110};
    table[2].mm = 700;
    table[3] = RangeSample{RANGE_MAX, RF_OUT_OF_RANGE, 130};
    table[4].mm = 300;
    RadarData r{};
    scan_min_per_sector(table, r);
    snprintf(buf, sizeof(buf), "%u／%u／%u", (unsigned)r.sector_min[SEC_L], (unsigned)r.sector_min[SEC_F],
             (unsigned)r.sector_min[SEC_R]);
    check("左 800、無效、700 → 700；前 超量程、300、900 → 300；右 900", r.sector_min[SEC_L] == 700 &&
          r.sector_min[SEC_F] == 300 && r.sector_min[SEC_R] == 900, buf);
    check_bool("無效點 1 個 → valid = true", r.valid, true);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)r.f_ts);
    check("f_ts = 前扇區三點中最早的量測時間（130）", r.f_ts == 130, buf);
    table[6] = table[7] = table[8] = RangeSample{0, RF_INVALID, 0};   // 再把右扇區三點都設成無效
    scan_min_per_sector(table, r);
    snprintf(buf, sizeof(buf), "右 %u", (unsigned)r.sector_min[SEC_R]);
    check("右扇區全部無效 → 以 0 代入（視為受阻）", r.sector_min[SEC_R] == 0, buf);
    check_bool("無效點 4 個 → valid = false", r.valid, false);

    section("A63 平滑後方距離 rear_smooth（中位數 3 筆、連續 3 次無效判定失效）");
    rear_reset();   // 清空平滑器的歷史
    RearData out{};
    rear_smooth(RangeSample{500, RF_OK, 0}, out, 0);
    check_rear("第 1 筆 500 → 500", out, 500, true);
    rear_smooth(RangeSample{520, RF_OK, 0}, out, 0);
    rear_smooth(RangeSample{900, RF_OK, 0}, out, 0);
    check_rear("500、520、900（跳值）→ 中位數 520", out, 520, true);
    rear_smooth(RangeSample{0, RF_INVALID, 0}, out, 0);
    rear_smooth(RangeSample{0, RF_INVALID, 0}, out, 0);
    check_rear("連續 2 次無效 → 仍有效，維持 520", out, 520, true);
    rear_smooth(RangeSample{0, RF_INVALID, 0}, out, 0);
    check_rear("連續 3 次無效 → valid = false", out, 0, false);
    rear_smooth(RangeSample{300, RF_OK, 0}, out, 0);
    check_rear("恢復後第 1 筆 300 → 300（不混用失效前的資料）", out, 300, true);
}

// 依序跑完全部測試並印出總結（開機時與輸入 run 時呼叫）
static void run_all() {
    n_pass = n_fail = 0;
    test_hazard();
    test_avoid();
    test_cmd();
    test_g33();
    test_other_fb();
    // G33 測試改過 g_radar／g_rear，恢復成初始狀態
    decision_reset();
    rear_reset();
    radar_reset();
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
