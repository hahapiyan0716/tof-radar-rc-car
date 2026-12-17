// ============================================================================
// bench_common.cpp — 分模組測試的共用工具（說明見 bench_common.h）
// ============================================================================
#include "bench_common.h"

#include <Wire.h>
#include <ctype.h>    // tolower()
#include <stdlib.h>   // atoi()

#include "config.h"   // PIN_SDA、PIN_SCL、I2C_FREQ、兩個 TOF 位址

constexpr size_t LINE_MAX_LEN = 48;   // 一行指令的長度上限（超過的字元直接丟掉）

bool bench_read_line(char *out, size_t cap) {
    // static：跨呼叫保留。一行可能分好幾次 loop() 才收完，收到一半的內容要先存著
    static char buf[LINE_MAX_LEN];
    static size_t n = 0;   // 目前已收到幾個字元
    while (Serial.available() > 0) {   // 把序列埠緩衝區裡的字元一次讀完
        char c = (char)Serial.read();
        // 監看視窗按 Enter 可能送 CR、LF 或 CRLF，三種都當成一行結束
        if (c == '\r' || c == '\n') {
            if (n == 0) continue;   // 空行，或 CRLF 的第二個字元
            buf[n] = '\0';
            strlcpy(out, buf, cap);
            n = 0;
            return true;
        }
        // 轉小寫後存入；保留最後一格給 '\0'
        if (n < LINE_MAX_LEN - 1) buf[n++] = (char)tolower((unsigned char)c);
    }
    return false;
}

int bench_arg_int(const char *line, int def) {
    const char *sp = strchr(line, ' ');   // 找第一個空白
    if (!sp) return def;                  // 沒有空白 = 沒有參數
    while (*sp == ' ') sp++;              // 跳過連續空白
    if (*sp == '\0') return def;          // 只有空白、沒有數字
    return atoi(sp);                      // 不是數字時 atoi 回傳 0
}

void bench_banner(const char *title, const char *help) {
    Serial.println();
    Serial.println("==================================================");
    Serial.printf("分模組測試：%s\r\n", title);
    Serial.println("==================================================");
    Serial.print(help);
    Serial.println("輸入指令後按 Enter。");
    Serial.println();
}

void bench_i2c_check() {
    static bool started = false;   // Wire 只需要啟動一次
    if (!started) {
        Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);   // 已由 tof_init_pair() 啟動過時不會重複設定
        Wire.setTimeOut(I2C_TIMEOUT_MS);
        started = true;
    }
    const uint8_t addrs[] = {TOF_ADDR_REAR, TOF_ADDR_FRONT};
    Serial.println("[i2c] 位址檢查（0x29 = 車尾或尚未改位址的前方，0x30 = 前方）：");
    for (uint8_t a : addrs) {
        // 空交易：只送位址、不送資料，看有沒有 ACK
        Wire.beginTransmission(a);
        bool ok = Wire.endTransmission() == 0;
        Serial.printf("[i2c]   0x%02X %s\r\n", a, ok ? "有回應" : "沒有回應");
    }
}

// ---------------- 距離監看 ----------------

constexpr uint32_t SUMMARY_MS = 1000;   // 每 1 秒印一次摘要

// 只清統計視窗，不清 last_ts（間隔要接續計算）
static void window_reset(RangeWatch &w, uint32_t now) {
    w.win_at = now;
    w.n = w.n_valid = 0;
    w.mn = UINT16_MAX;   // 先設成最大值，第一筆就會更新
    w.mx = 0;
    w.sum = 0;
    w.gap_max = 0;
}

void range_watch_reset(RangeWatch &w, uint32_t now) {
    w.last_ts = 0;
    window_reset(w, now);
}

void range_watch_update(RangeWatch &w, const RangeData &d, uint32_t now) {
    if (d.ts != w.last_ts) {   // G1 X13／G6 X63 發布了一筆新的 RangeData
        uint32_t gap = w.last_ts ? d.ts - w.last_ts : 0;   // 與上一筆的間隔；第一筆沒有上一筆，記 0
        w.last_ts = d.ts;
        w.n++;
        if (gap > w.gap_max) w.gap_max = gap;
        if (d.valid && d.seq > 0) {
            w.n_valid++;
            w.sum += d.dist_mm;
            if (d.dist_mm < w.mn) w.mn = d.dist_mm;
            if (d.dist_mm > w.mx) w.mx = d.dist_mm;
        }
        if (w.verbose) {
            Serial.printf("[%6lu ms] %s %u mm valid=%d 間隔 %lu ms\r\n", (unsigned long)now, w.name, (unsigned)d.dist_mm,
                          (int)d.valid, (unsigned long)gap);
        }
    }
    if (now - w.win_at < SUMMARY_MS) return;
    uint32_t span = now - w.win_at;
    if (w.n_valid) {
        Serial.printf("[%6lu ms] %s %u mm（這 1 秒 %u～%u、平均 %lu）｜%u 筆，平均 %lu ms 一筆、最長間隔 %lu ms｜valid=%s\r\n",
                      (unsigned long)now, w.name, (unsigned)d.dist_mm, (unsigned)w.mn, (unsigned)w.mx,
                      (unsigned long)(w.sum / w.n_valid), (unsigned)w.n, (unsigned long)(w.n ? span / w.n : 0),
                      (unsigned long)w.gap_max, d.valid ? "true" : "false");
    } else {
        Serial.printf("[%6lu ms] %s失效（valid=false）｜這 1 秒 %u 筆、都無效，%s\r\n", (unsigned long)now, w.name,
                      (unsigned)w.n, w.fail_text);
    }
    window_reset(w, now);
}
