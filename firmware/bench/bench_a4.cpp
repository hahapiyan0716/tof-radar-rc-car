// ============================================================================
// bench_a4.cpp — 分模組測試：A4 驅動車輛運動（環境 bench_a4）
//
// 硬體：L298N＋兩顆 TT 馬達，**輪子離地**，開電池（USB 供不起馬達電流）。不需要感測器。
// 這個程式扮演 A3：依序列埠指令寫入 g_cmd（MotionCmd），G4 的 grafcet4()／action4() 照常執行。
// 印出 G4 的步驟變化、換向保護時間與 PWM，對照設計文件 3.5 節的真值表確認接線。
//
// 要確認的事：
//   1. 每個方向兩輪的轉向正確（不對就交換該馬達的兩條線，不改程式）
//   2. 起步時 PWM 逐漸增加（漸進加速），停止時立刻歸零
//   3. 直接換向時（例如前進 → 後退）G4 會在 X41 停留約 100 ms
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "decision.h"   // g_cmd：這個程式直接寫入，扮演 A3
#include "motion.h"     // G4

// 開機時與輸入錯誤時印出的指令說明
static const char HELP[] =
    "  f [速度]  前進（速度 0～255，預設 150；實際 PWM = 速度 × PWM_MAX / 255）\r\n"
    "  b [速度]  後退\r\n"
    "  l [速度]  原地左轉（左輪後退、右輪前進）\r\n"
    "  r [速度]  原地右轉（左輪前進、右輪後退）\r\n"
    "  s         停止\r\n"
    "  t         自動跑一輪：前進→停→後退→停→左轉→直接右轉→直接前進→直接後退→停\r\n"
    "  安全：每個方向指令只維持 2 秒，沒有再輸入就自動停止。\r\n";

constexpr uint32_t HOLD_MS = 2000;       // 單一指令最長維持時間（等同斷線停車）
constexpr uint8_t DEFAULT_SPEED = 150;  // 沒給速度時的預設值
constexpr uint32_t PRINT_MS = 200;       // 行進中每 200 ms 印一次 PWM

// 自動序列的一步：方向與維持時間
struct SeqStep {
    Dir dir;
    uint32_t ms;
};

// 「直接」切換的三段（左→右、右→前、前→後）用來觀察 X41 換向保護的 100 ms
static const SeqStep SEQ[] = {
    {DIR_FWD, 1000}, {DIR_STOP, 500}, {DIR_BACK, 1000}, {DIR_STOP, 500},
    {DIR_LEFT, 800}, {DIR_RIGHT, 800}, {DIR_FWD, 800},  {DIR_BACK, 800}, {DIR_STOP, 300},
};
constexpr uint8_t SEQ_LEN = sizeof(SEQ) / sizeof(SEQ[0]);   // 陣列元素個數

static uint32_t cmd_at;          // 最後一次寫入 g_cmd 的時間
static int8_t seq_i = -1;        // -1：不在自動序列中
static uint32_t seq_at;          // 自動序列目前這一步開始的時間
static uint8_t last_step;        // 上一輪的 G4 步驟（偵測步驟變化）
static uint32_t step_at;         // 進入目前 G4 步驟的時間
static uint32_t last_print;      // 上一次印 PWM 的時間

// 設計文件 3.5 節的 L298N 方向真值表，用來提示「IN1～IN4 應該是什麼電位」
static const char *expected_in(Dir d) {
    switch (d) {
    case DIR_FWD: return "IN1～IN4 = 1 0 1 0，兩輪往前";
    case DIR_BACK: return "IN1～IN4 = 0 1 0 1，兩輪往後";
    case DIR_LEFT: return "IN1～IN4 = 0 1 1 0，左輪往後、右輪往前";
    case DIR_RIGHT: return "IN1～IN4 = 1 0 0 1，左輪往前、右輪往後";
    default: return "IN1～IN4 = 0 0 0 0，ENA／ENB = 0（目前是滑行停車）";
    }
}

// 寫入 g_cmd（扮演 A3 的 X34），並印出這個方向 L298N 腳位應有的電位
static void set_cmd(Dir d, uint8_t speed, uint32_t now) {
    g_cmd = MotionCmd{d, d == DIR_STOP ? (uint8_t)0 : speed, 0, SRC_MANUAL};
    cmd_at = now;
    Serial.printf("[%6lu ms] 指令 %s 速度 %u（目標 PWM %u）→ %s\r\n", (unsigned long)now, dir_str(d),
                  (unsigned)g_cmd.speed, (unsigned)((uint16_t)g_cmd.speed * PWM_MAX / 255), expected_in(d));
}

// 處理一行序列埠指令
static void handle_line(const char *line, uint32_t now) {
    int spd = bench_arg_int(line, DEFAULT_SPEED);
    // 速度限制在 0～255（g_cmd.speed 是 uint8_t）
    if (spd < 0) spd = 0;
    if (spd > 255) spd = 255;
    seq_i = -1;   // 任何指令都會中斷自動序列
    switch (line[0]) {   // 只看第一個字母
    case 'f': set_cmd(DIR_FWD, (uint8_t)spd, now); break;
    case 'b': set_cmd(DIR_BACK, (uint8_t)spd, now); break;
    case 'l': set_cmd(DIR_LEFT, (uint8_t)spd, now); break;
    case 'r': set_cmd(DIR_RIGHT, (uint8_t)spd, now); break;
    case 's': set_cmd(DIR_STOP, 0, now); break;
    case 't':
        Serial.println("自動序列開始（任何指令都會中斷）");
        seq_i = 0;
        seq_at = now;
        set_cmd(SEQ[0].dir, DEFAULT_SPEED, now);
        break;
    default: Serial.printf("不認得的指令：%s\r\n", line); Serial.print(HELP); break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);   // 等序列埠監看視窗連上
    bench_banner("A4 驅動車輛運動（L298N、馬達）", HELP);
    Serial.printf("參數：PWM_MAX = %u、加速 %.1f PWM／ms、換向延遲 %lu ms\r\n", (unsigned)PWM_MAX,
                  (double)RAMP_PWM_PER_MS, (unsigned long)REVERSE_DELAY_MS);
    motion_begin();   // 腳位、LEDC，並先停止
    motion_reset();   // G4 回到 X40
    g_cmd = MotionCmd{DIR_STOP, 0, 0, SRC_SAFETY};
    last_step = motion_step();
    step_at = millis();
}

void loop() {
    uint32_t now = millis();
    char line[48];
    if (bench_read_line(line, sizeof(line))) handle_line(line, now);

    // 自動序列：目前這一步的時間到了就換下一步
    if (seq_i >= 0 && now - seq_at >= SEQ[seq_i].ms) {
        seq_i++;
        seq_at = now;
        if (seq_i >= SEQ_LEN) {
            seq_i = -1;
            Serial.println("自動序列結束");
        } else {
            set_cmd(SEQ[seq_i].dir, DEFAULT_SPEED, now);
        }
    }
    // 安全：單一手動指令最多維持 HOLD_MS
    if (seq_i < 0 && g_cmd.dir != DIR_STOP && now - cmd_at >= HOLD_MS) {
        Serial.println("超過 2 秒沒有新指令，自動停止");
        set_cmd(DIR_STOP, 0, now);
    }

    // 實車的 G4，一行都沒改
    grafcet4(now);
    action4(now);

    // 步驟改變時印出「從哪一步到哪一步、在前一步停了多久」
    uint8_t step = motion_step();
    if (step != last_step) {
        Serial.printf("[%6lu ms] G4 X%u → X%u（在 X%u 停留 %lu ms）pwm=%u\r\n", (unsigned long)now,
                      (unsigned)last_step, (unsigned)step, (unsigned)last_step, (unsigned long)(now - step_at),
                      (unsigned)motion_pwm());
        last_step = step;
        step_at = now;
    }
    // 行進中（X42）定期印 PWM，觀察漸進加速
    if (step == 42 && now - last_print >= PRINT_MS) {
        last_print = now;
        Serial.printf("[%6lu ms]   X42 %s pwm=%u\r\n", (unsigned long)now, dir_str(g_cmd.dir), (unsigned)motion_pwm());
    }
}
