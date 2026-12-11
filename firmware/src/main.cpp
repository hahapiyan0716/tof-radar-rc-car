// TOF 雷達避障＋手機遙控自走車：主程式與 G0 主控制器（設計文件 6.2 節、7.1 節）
//
// 執行模型：loop() 每一輪讓每張 Grafcet 各檢查一次轉移、執行一次 Action，
// 以 millis() 計時，不使用 delay()（只有 X0 初始化時有幾毫秒的等待）。
// 順序：grafcet0() → grafcet1()～grafcet6()（X3 同時 grafcet33()）→ 對應的 action()。

#include <Arduino.h>

#include "decision.h"
#include "motion.h"
#include "radar.h"
#include "rear.h"
#include "remote.h"
#include "report.h"
#include "tof.h"

// ---------------- G0 主控制器 ----------------

static bool X0 = true, X1, X2, X3, X4, X5, X6, X7;
static uint32_t t_in;
static bool init_ok, init_fail;
static const char *fault_why = "";
static uint32_t last_fault_msg;
static uint32_t boot_down_since;
static bool boot_was_down;

static bool fault() { return !g_radar.valid; }   // 前方感測失效（後方失效不算 fault，由 A34 降級）

static bool reset_req(uint32_t now) {   // BOOT 鍵長按 1 秒
    bool down = digitalRead(PIN_BOOT) == LOW;
    if (down && !boot_was_down) boot_down_since = now;
    boot_was_down = down;
    return down && now - boot_down_since >= RESET_HOLD_MS;
}

static void grafcet0(uint32_t now) {
    if (X0 && init_ok) {   // AND 分歧：同時啟動 G1～G6
        X0 = false;
        X1 = X2 = X3 = X4 = X5 = X6 = true;
        t_in = now;
    } else if (X0 && init_fail) {
        X0 = false;
        X7 = true;
        t_in = now;
        fault_why = "init_fail";
    } else if (X1 && X2 && X3 && X4 && X5 && X6 && fault()) {   // AND 匯合
        X1 = X2 = X3 = X4 = X5 = X6 = false;
        X7 = true;
        t_in = now;
        fault_why = "tof_timeout";
    } else if (X7 && reset_req(now)) {
        X7 = false;
        X0 = true;
        t_in = now;
        init_ok = init_fail = false;
        boot_was_down = false;
    }
}

static void action0(uint32_t now) {
    if (X0 && !init_ok && !init_fail) {
        Serial.println("[G0] X0 初始化");
        motion_begin();   // 先讓馬達停止，避免初始化期間暴衝
        servo_begin();    // 伺服歸零
        remote_begin();   // WiFi AP、網頁、WebSocket（只做一次）
        radar_reset();
        rear_reset();
        remote_reset();
        decision_reset();
        motion_reset();
        report_reset();
        if (tof_init_pair()) {
            init_ok = true;
            Serial.println("[G0] 初始化完成，進入 X1～X6");
        } else {
            init_fail = true;
            Serial.println("[G0] 初始化失敗，進入 X7 安全停止");
        }
    }
    if (X7) {
        motion_halt();
        servo_release();
        if (now - last_fault_msg >= 1000 || last_fault_msg == 0) {   // 進入時送一次，之後每秒重送給新連上的手機
            last_fault_msg = now;
            report_send_fault(fault_why);
            Serial.printf("[G0] X7 安全停止（%s），長按 BOOT 鍵 1 秒重置\r\n", fault_why);
        }
    } else {
        last_fault_msg = 0;
    }
}

// ---------------- 除錯輸出 ----------------

static void debug_print(uint32_t now) {
#if DEBUG_SERIAL
    static uint32_t last;
    if (now - last < 1000) return;
    last = now;
    if (X7 || X0) return;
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

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BOOT, INPUT_PULLUP);
    Serial.println();
    Serial.println("TOF 雷達自走車 韌體啟動");
}

void loop() {
    uint32_t t0 = micros();
    uint32_t now = millis();

    grafcet0(now);
    if (X1) grafcet1(now);
    if (X2) grafcet2(now);
    if (X3) {
        grafcet3(now);
        grafcet33(now);
    }
    if (X4) grafcet4(now);
    if (X5) grafcet5(now);
    if (X6) grafcet6(now);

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

    report_note_loop_us(micros() - t0);
    debug_print(now);
}
