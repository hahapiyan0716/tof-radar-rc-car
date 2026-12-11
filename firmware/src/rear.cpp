#include "rear.h"

#include <Arduino.h>

#include "motion.h"
#include "tof.h"

RearData g_rear;

// ---------------- A63 平滑後方距離 ----------------

static uint16_t hist[REAR_MEDIAN_N];
static uint8_t hist_n;          // 已存的有效筆數（最多 REAR_MEDIAN_N）
static uint8_t hist_pos;
static uint8_t invalid_run;     // 連續無效次數

static uint16_t median(const uint16_t *v, uint8_t n) {
    uint16_t a[REAR_MEDIAN_N];
    for (uint8_t i = 0; i < n; i++) a[i] = v[i];
    for (uint8_t i = 1; i < n; i++) {   // 最多 3 筆，插入排序即可
        uint16_t x = a[i];
        int8_t j = i - 1;
        while (j >= 0 && a[j] > x) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = x;
    }
    return a[n / 2];
}

void rear_smooth(const RangeSample &s, RearData &out, uint32_t now) {
    if (s.flag == RF_INVALID) {
        if (invalid_run < 255) invalid_run++;
        if (invalid_run >= REAR_INVALID_LIMIT) {
            out.valid = false;
            hist_n = 0;   // 恢復後重新累積，不混用失效前的舊資料
        }
    } else {
        invalid_run = 0;
        hist[hist_pos] = s.mm;
        hist_pos = (hist_pos + 1) % REAR_MEDIAN_N;
        if (hist_n < REAR_MEDIAN_N) hist_n++;
        uint16_t buf[REAR_MEDIAN_N];
        for (uint8_t i = 0; i < hist_n; i++) buf[i] = hist[i];
        out.dist_mm = median(buf, hist_n);
        out.valid = true;
    }
    out.ts = now;
}

// ---------------- G6 感測後方距離（6.10 節） ----------------

static bool X60, X61, X62, X63, X64;
static uint32_t t_in;
static uint32_t t_start;
static uint32_t last_poll;
static RangeSample sample;
static bool start_tried, start_ok, data_ready, poll_fail, read_done, marked, published;
static bool fail_reported;      // 已印過「失效」，恢復時才印「恢復」

static void go(bool &from, bool &to, uint32_t now) {
    from = false;
    to = true;
    t_in = now;
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
}

void rear_reset() {
    X60 = true;
    X61 = X62 = X63 = X64 = false;
    t_in = millis();
    start_tried = start_ok = data_ready = poll_fail = read_done = marked = published = false;
    hist_n = hist_pos = invalid_run = 0;
    fail_reported = false;
    g_rear = RearData{0, false, 0};   // 第一筆有效值出現前不允許後退
}

void grafcet6(uint32_t now) {
    if (X60 && start_tried && start_ok) go(X60, X61, now);
    else if (X60 && start_tried && !start_ok) go(X60, X64, now);   // start_fail：感測器沒有回應，不必等 60 ms 逾時
    else if (X61 && data_ready) go(X61, X62, now);
    else if (X61 && poll_fail) go(X61, X64, now);   // 量測中途斷線，不必等到 60 ms 逾時
    else if (X61 && !data_ready && now - t_in >= TOF_TIMEOUT_MS) go(X61, X64, now);
    else if (X62 && read_done) go(X62, X63, now);
    else if (X64 && marked) go(X64, X63, now);
    // 失效期間降低重試頻率：每次失敗的 I2C 交易都會讓 ESP32 核心印一行錯誤
    else if (X63 && published && (g_rear.valid || now - t_in >= REAR_RETRY_MS)) go(X63, X60, now);
}

void action6(uint32_t now) {
    if (X60 && !start_tried) {   // A61 啟動單次量測
        t_start = now;
        if (!tof_rear_ready()) {
            // 開機時車尾初始化失敗：先重試初始化，失敗就當作這次無效（start_fail），與運轉中失效相同處理。
            // 感測器接上時 init() 的校正會阻塞 loop() 約 100 ms，所以只在馬達停止（PWM = 0）時才重試，
            // 不讓車子在感測與指令都暫停的狀態下行駛
            start_ok = motion_pwm() == 0 && tof_init_rear() && tof_start(TOF_REAR);
            if (start_ok) Serial.println("[rear] 車尾感測器初始化完成，恢復量測");
        } else {
            start_ok = tof_start(TOF_REAR);
        }
        start_tried = true;
        last_poll = now;
    }
    if (X61 && now - last_poll >= 1) {   // A61 等待完成
        last_poll = now;
        data_ready = tof_data_ready(TOF_REAR);
        poll_fail = !tof_bus_ok(TOF_REAR);
    }
    if (X62 && !read_done) {   // A61、A62
        sample = validate_range(tof_read_mm(TOF_REAR), t_start);
        read_done = true;
    }
    if (X64 && !marked) {   // A62 標記無效
        sample = RangeSample{0, RF_INVALID, t_start};
        marked = true;
    }
    if (X63 && !published) {   // A63 平滑並發布
        bool was_valid = g_rear.valid;
        rear_smooth(sample, g_rear, now);
        published = true;
        // 開機時 valid 由 false 變 true 不算恢復，只在報過失效之後才印
        if (was_valid && !g_rear.valid) {
            Serial.println("[rear] 車尾感測失效，禁止後退");
            fail_reported = true;
        } else if (fail_reported && g_rear.valid) {
            Serial.printf("[rear] 車尾感測恢復（%u mm）\r\n", (unsigned)g_rear.dist_mm);
            fail_reported = false;
        }
    }
}
