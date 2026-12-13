// ============================================================================
// bench_a6.cpp — 分模組測試：A6 感測後方距離（環境 bench_a6）
//
// 硬體：車尾 VL53L0X（XSHUT 接 GPIO7）。前方 VL53L0X 建議一起接上，順便確認 XSHUT 錯開位址（組裝文件 8.6）；
// 沒接前方也可以測：前方初始化失敗後，這個程式會放開 XSHUT，由 G6 X60 自己重試初始化車尾（降級運作的路徑）。
// G6 的 grafcet6()／action6() 照常執行，每秒印一次 RearData 的距離、有效旗標與更新週期。
//
// 要確認的事：
//   1. 0x29、0x30 兩個位址都有回應（XSHUT 錯開位址成功）
//   2. 手掌在車尾前後移動時，距離跟著變化，平均約 20～40 ms 更新一筆
//   3. 拔掉車尾感測器後 valid 變 false（禁止後退），接回後自動恢復
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "motion.h"   // motion_begin()、motion_pwm()
#include "rear.h"     // G6、g_rear
#include "tof.h"      // tof_init_pair()

// 開機時與輸入錯誤時印出的指令說明
static const char HELP[] =
    "  v     切換「每筆都印」（預設每秒印一次摘要）\r\n"
    "  i2c   檢查 0x29／0x30 有沒有回應\r\n"
    "  r     重新初始化兩顆感測器（tof_init_pair）\r\n";

constexpr uint32_t SUMMARY_MS = 1000;   // 每 1 秒印一次摘要

// 統計視窗：累計 1 秒內的資料，印完摘要後歸零
static bool verbose = false;      // true = 每一筆都印
static uint32_t last_ts;          // 上一筆 RearData.ts
static uint32_t win_at;           // 統計視窗開始時間
static uint16_t win_n, win_valid;   // 這 1 秒收到幾筆、其中幾筆 valid
static uint16_t win_min, win_max;   // 這 1 秒 valid 距離的最小、最大值
static uint32_t win_gap_max;      // 視窗內最長的更新間隔

// 開始新的統計視窗
static void reset_window(uint32_t now) {
    win_at = now;
    win_n = win_valid = 0;
    win_min = UINT16_MAX;   // 先設成最大值，第一筆就會更新
    win_max = 0;
    win_gap_max = 0;
}

// 初始化兩顆感測器（開機與輸入 r 時呼叫），並檢查 I²C 位址
static void init_sensors() {
    Serial.println("初始化感測器（tof_init_pair）…");
    bool front_ok = tof_init_pair();
    if (!front_ok) {
        // 前方沒接：tof_init_pair() 在前方失敗時就返回，XSHUT 仍是低電位（車尾關機）。
        // 放開 XSHUT，讓 G6 X60 自己重試初始化車尾
        digitalWrite(PIN_XSHUT_REAR, HIGH);
        delay(10);
        Serial.println("前方沒有回應：改為只測車尾，由 G6 X60 重試初始化（成功時會印「[rear] 車尾感測器初始化完成」）");
    }
    Serial.printf("前方：%s；車尾：%s\r\n", front_ok ? "0x30" : "沒有",
                  tof_rear_ready() ? "初始化完成（0x29）" : "尚未初始化");
    bench_i2c_check();
    Serial.println("預期：前方 0x30、車尾 0x29 都有回應。只看到 0x30、車尾初始化失敗時，先檢查 XSHUT（GPIO7）接線");
    rear_reset();   // G6 回到 X60、清空平滑器
    last_ts = 0;
    reset_window(millis());
}

void setup() {
    Serial.begin(115200);
    delay(300);
    bench_banner("A6 感測後方距離（車尾 VL53L0X、G6）", HELP);
    Serial.printf("參數：中位數 %u 筆、連續 %u 次無效判定失效、失效時每 %lu ms 重試、tof_timeout = %lu ms\r\n",
                  (unsigned)REAR_MEDIAN_N, (unsigned)REAR_INVALID_LIMIT, (unsigned long)REAR_RETRY_MS,
                  (unsigned long)TOF_TIMEOUT_MS);
    motion_begin();   // 馬達腳位先設成停止；G6 也靠 motion_pwm() = 0 才會重試初始化
    init_sensors();
}

void loop() {
    uint32_t now = millis();
    char line[48];
    if (bench_read_line(line, sizeof(line))) {
        if (strcmp(line, "v") == 0) {
            verbose = !verbose;
            Serial.printf("每筆都印：%s\r\n", verbose ? "開" : "關");
        } else if (strcmp(line, "i2c") == 0) {
            bench_i2c_check();
        } else if (strcmp(line, "r") == 0) {
            init_sensors();
        } else {
            Serial.printf("不認得的指令：%s\r\n", line);
            Serial.print(HELP);
        }
    }

    // 實車的 G6，一行都沒改
    grafcet6(now);
    action6(now);

    if (g_rear.ts != last_ts) {   // G6 X63 發布了一筆新的 RearData
        uint32_t gap = last_ts ? g_rear.ts - last_ts : 0;   // 與上一筆的間隔；第一筆沒有上一筆，記 0
        last_ts = g_rear.ts;
        win_n++;
        if (gap > win_gap_max) win_gap_max = gap;
        if (g_rear.valid) {
            win_valid++;
            if (g_rear.dist_mm < win_min) win_min = g_rear.dist_mm;
            if (g_rear.dist_mm > win_max) win_max = g_rear.dist_mm;
        }
        if (verbose) {
            Serial.printf("[%6lu ms] rear=%u mm valid=%d 間隔 %lu ms\r\n", (unsigned long)now, (unsigned)g_rear.dist_mm,
                          (int)g_rear.valid, (unsigned long)gap);
        }
    }
    // 每秒印一次摘要
    if (now - win_at >= SUMMARY_MS) {
        uint32_t span = now - win_at;
        if (win_valid) {
            Serial.printf("[%6lu ms] 後方 %u mm（這 1 秒 %u～%u）｜%u 筆，平均 %lu ms 一筆、最長間隔 %lu ms｜valid=%s\r\n",
                          (unsigned long)now, (unsigned)g_rear.dist_mm, (unsigned)win_min, (unsigned)win_max,
                          (unsigned)win_n, (unsigned long)(win_n ? span / win_n : 0), (unsigned long)win_gap_max,
                          g_rear.valid ? "true" : "false");
        } else {
            Serial.printf("[%6lu ms] 後方失效（valid=false）｜這 1 秒 %u 筆、都無效，禁止後退\r\n", (unsigned long)now,
                          (unsigned)win_n);
        }
        reset_window(now);
    }
}
