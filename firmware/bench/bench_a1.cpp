// ============================================================================
// bench_a1.cpp — 分模組測試：A1 感測前方距離（環境 bench_a1）
//
// 硬體：前方 VL53L0X（固定朝前）。車尾 VL53L0X 有接也沒關係，這個測試只看前方。
// G1 的 grafcet1()／action1() 照常執行，每秒印一次 g_front 的距離、有效旗標與更新週期。
// 只接 USB 就可以測；馬達腳位會先設成停止，L298N 有接也不會轉。
//
// 要確認的事：
//   1. 開機後前方初始化成功、0x30 有回應
//   2. 手掌在車頭前後移動時，距離跟著變化，平均約 20～40 ms 更新一筆、valid=true
//   3. 在已知距離（例如 30 cm）放一面牆，看「平均」和實際差多少（讀值偏差，整合測試時校正用）
//   4. 拔掉前方感測器後 valid 變 false（完整韌體會進入安全停止）
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "front.h"    // G1、g_front
#include "motion.h"   // motion_begin()
#include "tof.h"      // tof_init_pair()

// 開機時與輸入錯誤時印出的指令說明
static const char HELP[] =
    "  v     切換「每筆都印」（預設每秒印一次摘要）\r\n"
    "  i2c   檢查 0x29／0x30 有沒有回應\r\n"
    "  r     重新初始化感測器（tof_init_pair：前方改為 0x30）\r\n";

static RangeWatch watch{"前方", "完整韌體會進入安全停止"};   // 每秒摘要（bench_common）
static bool tof_ok = false;   // 前方感測器是否初始化成功；失敗時不執行 G1

// 初始化感測器（開機與輸入 r 時呼叫），並檢查 I²C 位址
static void init_sensors() {
    Serial.println("初始化感測器（tof_init_pair）…");
    tof_ok = tof_init_pair();
    Serial.printf("前方：%s；車尾：%s\r\n", tof_ok ? "成功（0x30）" : "失敗",
                  tof_rear_ready() ? "成功（0x29）" : "沒有初始化（這個測試不需要車尾）");
    bench_i2c_check();
    if (!tof_ok) Serial.println("前方初始化失敗：檢查 VIN、GND、SDA（IO8）、SCL（IO9），修好後輸入 r 重試");
    front_reset();   // G1 回到 X10、清空平滑器
    range_watch_reset(watch, millis());
}

void setup() {
    Serial.begin(115200);
    delay(300);
    bench_banner("A1 感測前方距離（前方 VL53L0X、G1）", HELP);
    Serial.printf("參數：中位數 %u 筆、連續 %u 次無效判定失效、tof_timeout = %lu ms、RANGE_MAX = %u mm\r\n",
                  (unsigned)RANGE_MEDIAN_N, (unsigned)RANGE_INVALID_LIMIT, (unsigned long)TOF_TIMEOUT_MS,
                  (unsigned)RANGE_MAX);
    motion_begin();   // 馬達腳位先設成停止，避免浮接讓 L298N 亂轉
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
    if (!tof_ok) return;   // 前方沒有初始化成功：不跑 G1，避免序列埠被 I²C 錯誤洗版

    // 實車的 G1，一行都沒改
    grafcet1(now);
    action1(now);

    range_watch_update(watch, g_front, now);   // 有新的一筆就累計，每秒印摘要
}
