// ============================================================================
// bench_a6.cpp — 分模組測試：A6 感測後方距離（環境 bench_a6）
//
// 硬體：車尾 VL53L0X（XSHUT 接 GPIO7）。前方 VL53L0X 建議一起接上，順便確認 XSHUT 錯開位址（組裝文件 8.6）；
// 沒接前方也可以測：前方初始化失敗後，這個程式會放開 XSHUT，由 G6 X60 自己重試初始化車尾（降級運作的路徑）。
// G6 的 grafcet6()／action6() 照常執行，每秒印一次 g_rear 的距離、有效旗標與更新週期。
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

static RangeWatch watch{"後方", "禁止後退"};   // 每秒摘要（bench_common）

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
    range_watch_reset(watch, millis());
}

void setup() {
    Serial.begin(115200);
    delay(300);
    bench_banner("A6 感測後方距離（車尾 VL53L0X、G6）", HELP);
    Serial.printf("參數：中位數 %u 筆、連續 %u 次無效判定失效、失效時每 %lu ms 重試、tof_timeout = %lu ms\r\n",
                  (unsigned)RANGE_MEDIAN_N, (unsigned)RANGE_INVALID_LIMIT, (unsigned long)REAR_RETRY_MS,
                  (unsigned long)TOF_TIMEOUT_MS);
    motion_begin();   // 馬達腳位先設成停止；G6 也靠 motion_pwm() = 0 才會重試初始化
    init_sensors();
}

void loop() {
    uint32_t now = millis();
    char line[48];
    if (bench_read_line(line, sizeof(line))) {
        if (strcmp(line, "v") == 0) {
            watch.verbose = !watch.verbose;
            Serial.printf("每筆都印：%s\r\n", watch.verbose ? "開" : "關");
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

    range_watch_update(watch, g_rear, now);   // 有新的一筆就累計，每秒印摘要
}
