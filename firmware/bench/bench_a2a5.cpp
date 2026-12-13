// ============================================================================
// bench_a2a5.cpp — 分模組測試：A2 接收遠端操控＋A5 回報車輛狀態（環境 bench_a2a5）
//
// 硬體：只要 ESP32（USB 供電即可），不接感測器、馬達也不會動。
// G2（grafcet2／action2）與 G5（grafcet5／action5）照常執行；這個程式扮演 A1、A6、A3：
//   - 每 630 ms 產生一趟假的掃描資料（一個會左右移動的障礙物），經 A133 scan_min_per_sector() 算出扇區
//   - 後方距離在 150～650 mm 之間來回變化，讓手機上的後方距離條變色
//   - 讀取 G2 產生的操控事件並印在序列埠，同時寫回 SystemStatus，讓手機畫面顯示收到的指令
// 用來確認：手機連得上熱點、網頁打得開、按鍵事件正確、放開即停、斷線 500 ms 偵測、雷達畫面與提示正常。
//
// 為什麼 A2 和 A5 一起測：兩者共用同一條 WebSocket 連線，手機要有 A5 送來的狀態，
// 網頁才會顯示連線正常、按鍵才可以按；單獨測其中一個看不出完整的效果。
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "decision.h"   // g_status、hazard_front()、hazard_rear()
#include "motion.h"     // motion_begin()
#include "radar.h"      // g_radar、scan_min_per_sector()
#include "rear.h"       // g_rear
#include "remote.h"     // G2、WiFi、WebSocket
#include "report.h"     // G5

// 開機時與輸入錯誤時印出的指令說明
static const char HELP[] =
    "  trap   切換「受困」提示（手機上應出現黃色橫幅）\r\n"
    "  rx     切換後方感測器失效（手機上後方應顯示「失效」）\r\n"
    "  fault  切換安全停止（停送狀態、每秒送 fault；手機畫面應變灰、按鍵停用）\r\n"
    "  手機：連上 WiFi 熱點後開 http://192.168.4.1/\r\n";

constexpr uint32_t FAKE_SCAN_MS = 630;   // 與實際掃描一趟的時間相近

static uint32_t scan_at;                 // 上一趟假掃描的時間
static uint8_t obstacle_i = 0;           // 障礙物所在的掃描點（0～8）
static int8_t obstacle_step = 1;         // 障礙物移動方向：+1 往右、-1 往左
static bool rear_fail = false;           // rx 指令：模擬後方失效
static bool faulted = false;             // fault 指令：模擬安全停止
static uint32_t fault_at;                // 上一次送 fault 的時間；0 = 剛進入
static uint32_t info_at;                 // 上一次印連線摘要的時間
static uint32_t last_event_at;           // 上一個操控事件的時間（計算事件間隔）

// 扮演 A1：產生一趟假的掃描並發布到 g_radar（和 G1 X15 做的事一樣）
static void fake_scan(uint32_t now) {
    RangeSample table[SCAN_POINTS];
    for (uint8_t i = 0; i < SCAN_POINTS; i++) {
        table[i] = RangeSample{900, RF_OK, now};   // 背景：900 mm，安全
    }
    table[0] = RangeSample{RANGE_MAX, RF_OUT_OF_RANGE, now};   // 最左邊：量程內沒有目標
    table[obstacle_i] = RangeSample{250, RF_OK, now};          // 障礙物（< SAFE_DIST，紅色）
    if (obstacle_i + 1 < SCAN_POINTS) table[obstacle_i + 1] = RangeSample{330, RF_OK, now};   // 警告色
    scan_min_per_sector(table, g_radar);   // A133
    g_radar.ts = now;
    g_radar.scan_id++;
    // 障礙物每趟移動一格，到兩端就反向
    if (obstacle_i == 0) obstacle_step = 1;
    if (obstacle_i == SCAN_POINTS - 1) obstacle_step = -1;
    obstacle_i += obstacle_step;
}

// 扮演 A6：後方距離做三角波，在 150～650 mm 之間來回
static void fake_rear(uint32_t now) {
    uint32_t p = (now / 10) % 1000;   // 10 秒一個來回
    g_rear.dist_mm = 150 + (p < 500 ? p : 1000 - p);
    g_rear.valid = !rear_fail;
    g_rear.ts = now;
}

static const char *mode_name(Mode m) { return m == MODE_AUTO ? "AUTO" : "MANUAL"; }

// 扮演 A3 的讀取者：取出操控事件、印出來，並寫回 SystemStatus 讓手機看到
static void drain_events(uint32_t now) {
    RemoteEvent e;
    while (remote_pop_event(e)) {
        uint32_t gap = last_event_at ? now - last_event_at : 0;
        last_event_at = now;
        switch (e.type) {
        case EVT_DRIVE:
            Serial.printf("[%6lu ms] 事件 DRIVE %s 速度 %u（距上一個事件 %lu ms）\r\n", (unsigned long)now,
                          dir_str(e.dir), (unsigned)e.speed, (unsigned long)gap);
            g_status.cmd = MotionCmd{e.dir, e.dir == DIR_STOP ? (uint8_t)0 : e.speed, 0, SRC_MANUAL};
            break;
        case EVT_MODE:
            Serial.printf("[%6lu ms] 事件 MODE %s\r\n", (unsigned long)now, mode_name(e.mode));
            g_status.mode = e.mode;
            g_status.cmd = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};   // 切換模式時先停車（A31）
            break;
        case EVT_ASSIST:
            Serial.printf("[%6lu ms] 事件 ASSIST %s\r\n", (unsigned long)now, e.assist ? "開" : "關");
            g_status.assist = e.assist;
            break;
        case EVT_STOP:
            Serial.printf("[%6lu ms] 事件 STOP（斷線），模式切回 MANUAL\r\n", (unsigned long)now);
            g_status.cmd = MotionCmd{DIR_STOP, 0, 0, SRC_MANUAL};
            g_status.mode = MODE_MANUAL;
            break;
        }
    }
}

// 處理一行序列埠指令
static void handle_line(const char *line, uint32_t now) {
    if (strcmp(line, "trap") == 0) {
        g_status.trapped = !g_status.trapped;
        Serial.printf("受困提示：%s\r\n", g_status.trapped ? "開" : "關");
    } else if (strcmp(line, "rx") == 0) {
        rear_fail = !rear_fail;
        Serial.printf("後方感測器：%s\r\n", rear_fail ? "失效" : "正常");
    } else if (strcmp(line, "fault") == 0) {
        faulted = !faulted;
        fault_at = 0;
        if (faulted) {
            Serial.println("安全停止：停送狀態，每秒送一次 fault（再輸入 fault 恢復）");
        } else {
            report_reset();   // G5 從 X50 重新開始
            Serial.println("恢復送狀態（手機收到下一筆狀態就會恢復正常顯示）");
        }
    } else {
        Serial.printf("不認得的指令：%s\r\n", line);
        Serial.print(HELP);
    }
    (void)now;   // 沒用到 now，告訴編譯器不要警告
}

void setup() {
    Serial.begin(115200);
    delay(300);
    bench_banner("A2 接收遠端操控＋A5 回報車輛狀態（假感測資料）", HELP);
    Serial.printf("參數：連線逾時 %lu ms、狀態回傳 %lu ms\r\n", (unsigned long)LINK_TIMEOUT_MS,
                  (unsigned long)REPORT_PERIOD_MS);
    motion_begin();   // 馬達腳位先設成停止
    remote_begin();   // WiFi 熱點、網頁、WebSocket
    remote_reset();
    report_reset();
    memset(&g_radar, 0, sizeof(g_radar));   // scan_id = 0：還沒有掃描資料
    // 與 decision_reset() 相同的開機狀態：手動、協助開、停止
    g_status = SystemStatus{MODE_MANUAL, true, HZ_STOP, HZ_INVALID, false, MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY}};
    scan_at = millis();
}

void loop() {
    uint32_t now = millis();
    uint32_t t0 = micros();   // 量 loop() 一輪的時間，隨 status 回報給手機
    char line[48];
    if (bench_read_line(line, sizeof(line))) handle_line(line, now);

    if (now - scan_at >= FAKE_SCAN_MS) {
        scan_at = now;
        fake_scan(now);
    }
    fake_rear(now);
    g_status.hazard_front = hazard_front(g_radar);   // A341，讓手機的警告配色跟著假資料變
    g_status.hazard_rear = hazard_rear(g_rear);

    // 實車的 G2，一行都沒改；產生的事件由這個程式取出
    grafcet2(now);
    action2(now);
    drain_events(now);

    // 模擬 G0 X7：不跑 G5，每秒送一次 fault
    if (faulted) {
        if (fault_at == 0 || now - fault_at >= 1000) {
            fault_at = now;
            report_send_fault("bench");
        }
    } else {   // 正常時跑實車的 G5
        grafcet5(now);
        action5(now);
    }

    // 每 5 秒印一次連線摘要
    if (now - info_at >= 5000) {
        info_at = now;
        Serial.printf("[%6lu ms] 連線中的手機 %u 支｜G2=X%u｜模式 %s%s｜指令 %s\r\n", (unsigned long)now,
                      (unsigned)remote_client_count(), (unsigned)remote_step(), mode_name(g_status.mode),
                      g_status.assist ? "＋協助" : "", dir_str(g_status.cmd.dir));
    }
    report_note_loop_us(micros() - t0);
}
