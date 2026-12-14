// ============================================================================
// motion.cpp — A4 驅動車輛運動（G4 與 A41～A43 的 FB）
//
// L298N 的控制方式：
//   每顆馬達有兩條方向線（左 IN1/IN2、右 IN3/IN4）和一條 PWM 線（左 ENA、右 ENB）。
//   方向線決定正轉或反轉，PWM 的 duty（0～255）決定轉速。
//   兩側馬達用同一個 PWM 值，左右差速只靠方向（原地轉向）。
// ============================================================================
#include "motion.h"

#include <Arduino.h>

#include "decision.h"   // g_cmd

static bool motor_attached = false;   // LEDC 通道是否綁定成功；失敗時不呼叫 ledcWrite()
static float pwm_now;                 // 目前 PWM（浮點，讓斜率小於 1／ms 時也能累積）
static uint32_t last_ramp;            // 上一次更新 PWM 的時間，用來算經過幾 ms

// G0 X0：設定腳位，並讓馬達立即停止
void motion_begin() {
    pinMode(PIN_IN1, OUTPUT);
    pinMode(PIN_IN2, OUTPUT);
    pinMode(PIN_IN3, OUTPUT);
    pinMode(PIN_IN4, OUTPUT);
    if (!motor_attached) {   // 只綁定一次（從 X7 重置回 X0 會再呼叫）
        // 通道 2、3 共用 timer 1（1 kHz），與伺服的 timer 0（50 Hz）分開
        bool a = ledcAttachChannel(PIN_ENA, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, LEDC_CH_MOTOR_L);
        bool b = ledcAttachChannel(PIN_ENB, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, LEDC_CH_MOTOR_R);
        motor_attached = a && b;
        if (!motor_attached) Serial.println("[motor] LEDC 設定失敗");
    }
    motion_halt();
}

static bool braking;                  // 目前是否在主動煞車（ENA／ENB = BRAKE_DUTY）
static uint32_t release_ms;           // 最近一次放開煞車的時間

// 停止馬達：主動煞車（3.5 節真值表的「停止」）
//   IN1～IN4 全部 LOW、ENA／ENB = BRAKE_DUTY（255）。L298N 在 EN = 1 且 IN1 = IN2 時會把馬達兩端
//   短接到 GND，馬達的反電動勢形成電流抵抗轉動，所以停得比滑行（EN = 0）快。
//   車子靜止時沒有反電動勢，煞車不耗電。pwm_now 仍為 0：它代表「驅動」的 PWM，G6 用它判斷車子是否停止。
void motion_halt() {
    pwm_now = 0;
    motor_set_dir(DIR_STOP);   // 先把方向腳位全部歸零，再打開 EN，避免短暫出現驅動狀態
    if (motor_attached) {
        ledcWrite(PIN_ENA, BRAKE_DUTY);
        ledcWrite(PIN_ENB, BRAKE_DUTY);
    }
    braking = true;
}

// 放開煞車：ENA／ENB = 0、IN1～IN4 全部 LOW（滑行）。起步前呼叫，見 BRAKE_RELEASE_MS 的說明
static void motion_release(uint32_t now) {
    if (motor_attached) {
        ledcWrite(PIN_ENA, 0);
        ledcWrite(PIN_ENB, 0);
    }
    motor_set_dir(DIR_STOP);
    braking = false;
    release_ms = now;
}

// ---------------- A41～A43 ----------------

// A41：前一個方向不是停止、而且和下一個方向不同 → 需要換向保護
// （例如前進直接切後退，馬達會產生很大的反向電流，所以先停一下）
bool reverse_guard(Dir prev, Dir next) { return prev != DIR_STOP && prev != next; }

// A42：L298N 方向真值表（3.5 節）。馬達轉向相反時交換該馬達的兩條線，不改這張表
//   方向   IN1 IN2 IN3 IN4   左輪   右輪
//   前進    1   0   1   0    前進   前進
//   後退    0   1   0   1    後退   後退
//   左轉    0   1   1   0    後退   前進   （原地向左轉）
//   右轉    1   0   0   1    前進   後退   （原地向右轉）
//   停止    0   0   0   0    煞車   煞車   （ENA／ENB = BRAKE_DUTY，見 motion_halt()）
void motor_set_dir(Dir dir) {
    uint8_t in1 = 0, in2 = 0, in3 = 0, in4 = 0;
    switch (dir) {
    case DIR_FWD: in1 = 1; in3 = 1; break;
    case DIR_BACK: in2 = 1; in4 = 1; break;
    case DIR_LEFT: in2 = 1; in3 = 1; break;    // 左輪後退、右輪前進
    case DIR_RIGHT: in1 = 1; in4 = 1; break;   // 左輪前進、右輪後退
    default: break;                            // 停止：全部 0（搭配 EN = BRAKE_DUTY 為主動煞車、EN = 0 為滑行）
    }
    digitalWrite(PIN_IN1, in1);
    digitalWrite(PIN_IN2, in2);
    digitalWrite(PIN_IN3, in3);
    digitalWrite(PIN_IN4, in4);
}

// A43：加速依斜率漸進，減速立即生效；不超過 PWM 上限
// 每次呼叫依「距上次經過幾 ms」增加 PWM，例如斜率 1.0、經過 20 ms → 增加 20。
// 從 0 加到 PWM_MAX（160）約需 160 ms。
uint8_t motor_ramp_pwm(uint8_t target, uint32_t now) {
    uint32_t dt = now - last_ramp;   // 距上次更新經過幾 ms
    last_ramp = now;
    if (target > PWM_MAX) target = PWM_MAX;
    if (pwm_now < target) {
        pwm_now += RAMP_PWM_PER_MS * dt;      // 加速：慢慢增加
        if (pwm_now > target) pwm_now = target;
    } else {
        pwm_now = target;                     // 減速：立刻降到目標（安全優先）
    }
    uint8_t duty = (uint8_t)pwm_now;
    ledcWrite(PIN_ENA, duty);
    ledcWrite(PIN_ENB, duty);
    return duty;
}

// ---------------- G4 驅動車輛運動（6.8 節） ----------------
//
// X40 停止（主動煞車）──g_cmd 不是停止──> X41 換向保護
// X41 ──（等滿 100 ms 或不需要保護）而且煞車已放開 2 ms──> X42 輸出
// X42 ──g_cmd 變停止──> X40
// X42 ──g_cmd 方向或速度改變──> X41（再檢查一次是否需要換向保護）

static bool X40, X41, X42;      // 步驟旗標
static uint32_t t_in;           // 進入目前步驟的時間
static MotionCmd applied;       // X42 正在執行的指令
static Dir last_dir;            // 最後一次實際輸出的行進方向
static uint32_t last_move_ms;   // 最後一次輸出行進方向的時間
static bool need_guard;         // 這次進入 X41 是否需要等 REVERSE_DELAY_MS
static bool released_ok;        // X41：煞車已放開滿 BRAKE_RELEASE_MS（或本來就沒有在煞車）

// G4 的步驟轉移，進入 X41、X42 時順便做準備
static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    if (&to == &X41) {
        // 剛停下不到 100 ms 又要換方向，才需要換向保護（停超過 100 ms 時馬達已經慢下來了）
        Dir prev = (now - last_move_ms < REVERSE_DELAY_MS) ? last_dir : DIR_STOP;
        need_guard = reverse_guard(prev, g_cmd.dir);
        released_ok = false;   // 由 action4 的 X41 重新判斷煞車是否已放開
    }
    if (&to == &X42) {
        applied = g_cmd;     // 鎖定這次要執行的指令
        last_ramp = now;     // 漸進加速從現在開始計時
    }
}

// 開機或重置時回到 X40（停止）
void motion_reset() {
    X40 = true;
    X41 = X42 = false;
    t_in = millis();
    applied = MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
    last_dir = DIR_STOP;
    last_move_ms = 0;
    need_guard = false;
    braking = true;      // motion_begin() 已經煞車
    release_ms = t_in;
    released_ok = false;
}

// G4 的轉移
void grafcet4(uint32_t now) {
    bool changed = g_cmd.dir != applied.dir || g_cmd.speed != applied.speed;   // 指令是否改變
    if (X40 && g_cmd.dir != DIR_STOP) go(X40, X41, now);
    else if (X41 && (now - t_in >= REVERSE_DELAY_MS || !need_guard) && released_ok) go(X41, X42, now);
    else if (X42 && g_cmd.dir == DIR_STOP) go(X42, X40, now);
    else if (X42 && changed && g_cmd.dir != DIR_STOP) go(X42, X41, now);
}

// G4 的動作
void action4(uint32_t now) {
    if (X40) motion_halt();                  // 停止：每輪都確保在主動煞車
    if (X41) {
        if (need_guard && now - t_in < REVERSE_DELAY_MS) {
            motion_halt();                   // 換向前先煞車 100 ms
            released_ok = false;
        } else {
            if (braking) motion_release(now);   // 起步前先放開煞車（EN = 0）
            released_ok = now - release_ms >= BRAKE_RELEASE_MS;
        }
    }
    if (X42) {
        motor_set_dir(applied.dir);
        // speed（0～255）換算成實際 PWM（0～PWM_MAX）；先轉成 uint16_t 避免相乘溢位
        motor_ramp_pwm((uint8_t)((uint16_t)applied.speed * PWM_MAX / 255), now);
        last_dir = applied.dir;
        last_move_ms = now;
    }
}

// 回傳 G4 目前的步驟編號（40～42）
uint8_t motion_step() {
    if (X40) return 40;
    if (X41) return 41;
    return 42;
}

// 目前實際輸出的 PWM（0 代表馬達停止）
uint8_t motion_pwm() { return (uint8_t)pwm_now; }
