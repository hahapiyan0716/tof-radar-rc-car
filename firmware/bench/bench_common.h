// ============================================================================
// bench_common.h — 分模組測試（bench）的共用工具
//
// bench/ 底下每個 bench_aN.cpp 都是一個獨立的測試主程式，取代 src/main.cpp，
// 只啟動要測的那張 Grafcet，其餘模組的程式碼照常編譯但不執行。
// 測的是實車會執行的同一份模組程式碼，燒錄方式見 README「分模組測試」。
//
// platformio.ini 的 bench_* 環境用 build_src_filter 排除 src/main.cpp，
// 再加入 bench_common.cpp 與對應的 bench_aN.cpp。
//
// 序列埠操作方式：在監看視窗輸入指令後按 Enter（不分大小寫）。
// ============================================================================
#pragma once
#include <Arduino.h>

// 非阻塞讀取序列埠的一行指令（按 Enter 結束，英文字母轉成小寫）。
// 讀到完整的一行時複製到 out 並回傳 true；空行忽略。
// 「非阻塞」：沒有完整的一行時立刻回傳 false，不會停在這裡等，loop() 照常往下跑。
bool bench_read_line(char *out, size_t cap);

// 取出指令後面的整數參數（例如 "f 120" → 120），沒有參數時回傳 def
int bench_arg_int(const char *line, int def);

// 開機時印出測試名稱與指令說明
void bench_banner(const char *title, const char *help);

// 檢查 0x29、0x30 兩個位址有沒有回應（第一次呼叫時啟動 Wire）。
// 沒有回應的位址 ESP32 核心會多印一行 [E] ... ESP_ERR_INVALID_STATE，屬於正常現象
void bench_i2c_check();

// ---------- 距離監看（bench_a1 前方、bench_a6 車尾共用） ----------
// 每次 G1／G6 發布新的一筆 RangeData 就累計，每 1 秒印一行摘要：
//   距離、這 1 秒的最小～最大與平均、筆數、平均幾 ms 一筆、最長間隔、valid
#include "types.h"   // RangeData

struct RangeWatch {
    const char *name;        // 「前方」或「後方」
    const char *fail_text;   // 失效時的影響，例如「禁止後退」
    bool verbose;            // true = 每一筆都印
    uint32_t last_ts;        // 上一筆 RangeData.ts
    uint32_t win_at;         // 統計視窗開始時間
    uint16_t n, n_valid;     // 這 1 秒收到幾筆、其中幾筆 valid
    uint16_t mn, mx;         // 這 1 秒 valid 距離的最小、最大值
    uint32_t sum;            // 這 1 秒 valid 距離的總和（算平均）
    uint32_t gap_max;        // 視窗內最長的更新間隔
};

void range_watch_reset(RangeWatch &w, uint32_t now);   // 開始新的統計（開機、重新初始化時）
// 每輪 loop() 呼叫：有新的一筆就累計（verbose 時印出），滿 1 秒印摘要
void range_watch_update(RangeWatch &w, const RangeData &d, uint32_t now);
