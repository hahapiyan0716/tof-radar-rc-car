// ============================================================================
// main.cpp — TOF 雷達避障＋手機遙控自走車：主程式與 G0 主控制器（設計文件 6.2 節、7.1 節）
//
// 執行模型：
//   loop() 每一輪讓每張 Grafcet 各檢查一次轉移、執行一次 Action，
//   以 millis() 計時，不使用 delay()（只有 X0 初始化時有幾毫秒的等待）。
//   這樣七張 Grafcet 看起來像「同時」在跑，但其實是在同一個 loop() 裡輪流做一小步，
//   不需要 RTOS 的多工，也沒有共用資料被兩邊同時寫的問題。
//
// 每輪順序：
//   1. grafcet0() → grafcet1()～grafcet6()（X3 時同時 grafcet33()）：先算所有轉移
//   2. action0() → action1()～action6()（X3 時同時 action33()）：再執行目前步驟的動作
//   先轉移、後動作，對應 Grafcet 的語意：步驟改變後，同一輪就執行新步驟的動作。
//
// G0 的步驟：
//   X0 初始化 ──init_ok──> X1～X6 同時啟動（AND 分歧）
//      └──init_fail──> X7 安全停止
//   X1～X6 ──前方感測失效──> X7 安全停止（AND 匯合）
//   X7 ──長按 BOOT 鍵 1 秒──> X0 重新初始化
// ============================================================================

#include <Arduino.h>

#include "decision.h"   // A3：G3、G33
#include "motion.h"     // A4：G4
#include "radar.h"      // A1：G1
#include "rear.h"       // A6：G6
#include "remote.h"     // A2：G2
#include "report.h"     // A5：G5
#include "tof.h"        // 兩顆 VL53L0X 的初始化

// ---------------- G0 主控制器 ----------------

// 步驟旗標：true = 這個步驟目前 active。開機時只有 X0 active。
// X1～X6 不是 G0 自己的動作，而是「讓 G1～G6 這幾張 Grafcet 開始運作」的開關。
static bool X0 = true, X1, X2, X3, X4, X5, X6, X7;
static uint32_t t_in;                 // 進入目前步驟的時間（millis()）
static bool init_ok, init_fail;       // X0 初始化的結果（action0 設定，grafcet0 讀取）
static const char *fault_why = "";    // 進入 X7 的原因，送給手機顯示
static uint32_t last_fault_msg;       // 上一次在 X7 送出 fault 訊息的時間；0 = 剛進入 X7
static uint32_t boot_down_since;      // BOOT 鍵開始被按下的時間
static bool boot_was_down;            // 上一輪 BOOT 鍵是否按著（偵測「剛按下」的邊緣）

// 轉移條件 fault：前方感測失效（後方失效不算 fault，由 A34 降級為「只禁止後退」）
static bool fault() { return !g_radar.valid; }

// 轉移條件 reset_req：BOOT 鍵長按 1 秒
static bool reset_req(uint32_t now) {
    bool down = digitalRead(PIN_BOOT) == LOW;            // BOOT 鍵按下時是 LOW（有內部上拉）
    if (down && !boot_was_down) boot_down_since = now;   // 剛按下：開始計時
    boot_was_down = down;
    return down && now - boot_down_since >= RESET_HOLD_MS;   // 一直按著且超過 1 秒
}

// G0 的轉移：一輪最多發生一個轉移（if / else if 串起來）
static void grafcet0(uint32_t now) {
    if (X0 && init_ok) {   // AND 分歧：同時啟動 G1～G6
        X0 = false;
        X1 = X2 = X3 = X4 = X5 = X6 = true;
        t_in = now;
    } else if (X0 && init_fail) {   // 初始化失敗（前方感測器沒有回應）→ 安全停止
        X0 = false;
        X7 = true;
        t_in = now;
        fault_why = "init_fail";
    } else if (X1 && X2 && X3 && X4 && X5 && X6 && fault()) {   // AND 匯合：六張都在跑且前方失效
        X1 = X2 = X3 = X4 = X5 = X6 = false;
        X7 = true;
        t_in = now;
        fault_why = "tof_timeout";
    } else if (X7 && reset_req(now)) {   // 使用者長按 BOOT 鍵 → 回到 X0 重新初始化
        X7 = false;
        X0 = true;
        t_in = now;
        init_ok = init_fail = false;     // 清掉上一次的結果，action0 才會重新初始化
        boot_was_down = false;
    }
}

// G0 的動作
static void action0(uint32_t now) {
    // X0：初始化只做一次（做完 init_ok 或 init_fail 會變 true，下一輪 grafcet0 就會轉移）
    if (X0 && !init_ok && !init_fail) {
        Serial.println("[G0] X0 初始化");
        motion_begin();   // 先讓馬達停止，避免初始化期間暴衝
        servo_begin();    // 伺服歸零
        remote_begin();   // WiFi AP、網頁、WebSocket（只做一次，從 X7 重置回來不會重複啟動）
        // 各張 Grafcet 回到初始步驟、清空資料
        radar_reset();
        rear_reset();
        remote_reset();
        decision_reset();
        motion_reset();
        report_reset();
        // 最後才初始化感測器：只有前方感測器失敗才算 init_fail
        if (tof_init_pair()) {
            init_ok = true;
            Serial.println("[G0] 初始化完成，進入 X1～X6");
        } else {
            init_fail = true;
            Serial.println("[G0] 初始化失敗，進入 X7 安全停止");
        }
    }
    // X7：每一輪都確保馬達停止、伺服放鬆
    if (X7) {
        motion_halt();
        servo_release();
        // 進入時送一次，之後每秒重送給新連上的手機（手機可能是在安全停止後才連上的）
        if (now - last_fault_msg >= 1000 || last_fault_msg == 0) {
            last_fault_msg = now;
            report_send_fault(fault_why);
            Serial.printf("[G0] X7 安全停止（%s），長按 BOOT 鍵 1 秒重置\r\n", fault_why);
        }
    } else {
        last_fault_msg = 0;   // 離開 X7 後歸零，下次進入 X7 時會立刻送一次
    }
}

// ---------------- 除錯輸出 ----------------

// 每秒在序列埠印一行目前狀態（config.h 的 DEBUG_SERIAL 設 0 時整段不編譯）
// 格式：[st] 模式 指令 速度 PWM | 左/前/右 後方 危險等級 | 各 Grafcet 步驟 | 掃描次數 loop 最長時間 連線數
static void debug_print(uint32_t now) {
#if DEBUG_SERIAL
    static uint32_t last;            // 上一次印出的時間（static：跨呼叫保留）
    if (now - last < 1000) return;   // 未滿 1 秒不印
    last = now;
    if (X7 || X0) return;            // 初始化與安全停止有自己的訊息，不印狀態
    Serial.printf("[st] %s%s cmd=%s spd=%u pwm=%u | L/F/R=%u/%u/%u rear=%d %s/%s | G1=X%u G2=X%u G3=X%u G33=X%u G4=X%u | "
                  "scan=%lu loop_max=%luus ws=%u\r\n",
                  g_status.mode == MODE_AUTO ? "AUTO" : "MANUAL", g_status.assist ? "+assist" : "",
                  dir_str(g_cmd.dir), (unsigned)g_cmd.speed, (unsigned)motion_pwm(), (unsigned)g_radar.sector_min[SEC_L],
                  (unsigned)g_radar.sector_min[SEC_F], (unsigned)g_radar.sector_min[SEC_R],
                  g_rear.valid ? (int)g_rear.dist_mm : -1, hazard_str(g_status.hazard_front),
                  hazard_str(g_status.hazard_rear), (unsigned)radar_step(), (unsigned)remote_step(),
                  (unsigned)decision_step(), (unsigned)avoid_step(), (unsigned)motion_step(), (unsigned long)g_radar.scan_id, (unsigned long)report_loop_max_us(),
                  (unsigned)remote_client_count());
#endif
}

// ---------------- setup／loop ----------------

// Arduino 開機時呼叫一次。真正的初始化放在 G0 X0（action0），
// 因為從 X7 重置時要能再做一次，setup() 只做「整個開機只需要一次」的事。
void setup() {
    Serial.begin(115200);              // 序列埠監看視窗要設成相同的鮑率
    pinMode(PIN_BOOT, INPUT_PULLUP);   // BOOT 鍵：內部上拉，按下時為 LOW
    Serial.println();
    Serial.println("TOF 雷達自走車 韌體啟動");
}

// Arduino 會不斷重複呼叫 loop()。每一輪都要很快結束，
// 所以所有「等待」都寫成 Grafcet 的步驟與計時條件，而不是 delay()。
void loop() {
    uint32_t t0 = micros();    // 量測這一輪花多少時間
    uint32_t now = millis();   // 這一輪所有 Grafcet 用同一個時間，判斷才一致

    // 1. 轉移：G0 先決定 X1～X6 哪些 active，再讓對應的 Grafcet 判斷自己的轉移
    grafcet0(now);
    if (X1) grafcet1(now);
    if (X2) grafcet2(now);
    if (X3) {
        grafcet3(now);
        grafcet33(now);   // G33 是 G3 底下的子 Grafcet，與 G3 同時運作
    }
    if (X4) grafcet4(now);
    if (X5) grafcet5(now);
    if (X6) grafcet6(now);

    // 2. 動作：執行每張 Grafcet 目前步驟的 Action
    action0(now);
    if (X1) action1(now);
    if (X2) action2(now);
    if (X3) {
        action3(now);
        action33(now);
    }
    if (X4) action4(now);
    if (X5) action5(now);
    if (X6) action6(now);

    report_note_loop_us(micros() - t0);   // 記錄這一輪的耗時（回報最長的一輪，檢查有沒有東西卡住）
    debug_print(now);
}
