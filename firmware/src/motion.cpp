#include "motion.h"

#include <Arduino.h>

#include "decision.h"

static bool motor_attached = false;
static float pwm_now;           // 目前 PWM（浮點，讓斜率小於 1／ms 時也能累積）
static uint32_t last_ramp;

void motion_begin() {
    pinMode(PIN_IN1, OUTPUT);
    pinMode(PIN_IN2, OUTPUT);
    pinMode(PIN_IN3, OUTPUT);
    pinMode(PIN_IN4, OUTPUT);
    if (!motor_attached) {
        // 通道 2、3 共用 timer 1（1 kHz），與伺服的 timer 0（50 Hz）分開
        bool a = ledcAttachChannel(PIN_ENA, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, LEDC_CH_MOTOR_L);
        bool b = ledcAttachChannel(PIN_ENB, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, LEDC_CH_MOTOR_R);
        motor_attached = a && b;
        if (!motor_attached) Serial.println("[motor] LEDC 設定失敗");
    }
    motion_halt();
}

void motion_halt() {
    pwm_now = 0;
    if (motor_attached) {
        ledcWrite(PIN_ENA, 0);
        ledcWrite(PIN_ENB, 0);
    }
    motor_set_dir(DIR_STOP);
}

// ---------------- A41～A43 ----------------

bool reverse_guard(Dir prev, Dir next) { return prev != DIR_STOP && prev != next; }

// A42：L298N 方向真值表（3.5 節）。馬達轉向相反時交換該馬達的兩條線，不改這張表
void motor_set_dir(Dir dir) {
    uint8_t in1 = 0, in2 = 0, in3 = 0, in4 = 0;
    switch (dir) {
    case DIR_FWD: in1 = 1; in3 = 1; break;
    case DIR_BACK: in2 = 1; in4 = 1; break;
    case DIR_LEFT: in2 = 1; in3 = 1; break;    // 左輪後退、右輪前進
    case DIR_RIGHT: in1 = 1; in4 = 1; break;   // 左輪前進、右輪後退
    default: break;                            // 停止（煞車）：全部 0
    }
    digitalWrite(PIN_IN1, in1);
    digitalWrite(PIN_IN2, in2);
    digitalWrite(PIN_IN3, in3);
    digitalWrite(PIN_IN4, in4);
}

// A43：加速依斜率漸進，減速立即生效；不超過 PWM 上限
uint8_t motor_ramp_pwm(uint8_t target, uint32_t now) {
    uint32_t dt = now - last_ramp;
    last_ramp = now;
    if (target > PWM_MAX) target = PWM_MAX;
    if (pwm_now < target) {
        pwm_now += RAMP_PWM_PER_MS * dt;
        if (pwm_now > target) pwm_now = target;
    } else {
        pwm_now = target;
    }
    uint8_t duty = (uint8_t)pwm_now;
    ledcWrite(PIN_ENA, duty);
    ledcWrite(PIN_ENB, duty);
    return duty;
}

// ---------------- G4 驅動車輛運動（6.8 節） ----------------

static bool X40, X41, X42;
static uint32_t t_in;
static MotionCmd applied;       // X42 正在執行的指令
static Dir last_dir;            // 最後一次實際輸出的行進方向
static uint32_t last_move_ms;   // 最後一次輸出行進方向的時間
static bool need_guard;

static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    if (&to == &X41) {
        // 剛停下不到 100 ms 又要換方向，才需要換向保護
        Dir prev = (now - last_move_ms < REVERSE_DELAY_MS) ? last_dir : DIR_STOP;
        need_guard = reverse_guard(prev, g_cmd.dir);
    }
    if (&to == &X42) {
        applied = g_cmd;
        last_ramp = now;
    }
}

void motion_reset() {
    X40 = true;
    X41 = X42 = false;
    t_in = millis();
    applied = MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
    last_dir = DIR_STOP;
    last_move_ms = 0;
    need_guard = false;
}

void grafcet4(uint32_t now) {
    bool changed = g_cmd.dir != applied.dir || g_cmd.speed != applied.speed;
    if (X40 && g_cmd.dir != DIR_STOP) go(X40, X41, now);
    else if (X41 && (now - t_in >= REVERSE_DELAY_MS || !need_guard)) go(X41, X42, now);
    else if (X42 && g_cmd.dir == DIR_STOP) go(X42, X40, now);
    else if (X42 && changed && g_cmd.dir != DIR_STOP) go(X42, X41, now);
}

void action4(uint32_t now) {
    if (X40) motion_halt();
    if (X41 && need_guard) motion_halt();   // 換向前先煞車
    if (X42) {
        motor_set_dir(applied.dir);
        motor_ramp_pwm((uint8_t)((uint16_t)applied.speed * PWM_MAX / 255), now);
        last_dir = applied.dir;
        last_move_ms = now;
    }
}

uint8_t motion_step() {
    if (X40) return 40;
    if (X41) return 41;
    return 42;
}

uint8_t motion_pwm() { return (uint8_t)pwm_now; }
