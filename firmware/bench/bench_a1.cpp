// ============================================================================
// bench_a1.cpp — 分模組測試：A1 感測前方距離（環境 bench_a1）
//
// 分三個階段，對應組裝文件第 8 節：
//   1. 只接 SG90：a／sw 指令校正伺服方向與中心（8.4）
//   2. 接上前方 VL53L0X：i2c、init、m 指令確認讀得到距離（8.5）
//   3. scan 指令執行 G1（grafcet1／action1），每趟印出 9 點距離、扇區最近距離、valid 與掃描週期
// SG90 要開電池供電，USB 供不起伺服的電流。馬達腳位會先設成停止，L298N 有接也不會轉。
//
// 要確認的事：
//   1. a 80 時感測器朝右、a -80 時朝左（相反就把 config.h 的 SERVO_DIR 改號）
//   2. a 0 時感測器朝正前方（偏掉就調整舵臂的安裝角度）
//   3. m 量 10 次的讀值穩定（最大最小差距不大）
//   4. scan 每趟約 0.63 秒、valid=true，手放在某一側時對應扇區的距離變小
// ============================================================================

#include <Arduino.h>

#include "bench_common.h"
#include "motion.h"   // motion_begin()：讓馬達腳位停止
#include "radar.h"    // 伺服、G1、g_radar
#include "tof.h"      // tof_init_pair()、單次量測

// 開機時與輸入錯誤時印出的指令說明
static const char HELP[] =
    "  a <角度>  伺服轉到指定角度（-80～80，負值 = 左，0 = 正前方）\r\n"
    "  sw        伺服慢速來回掃（每 20° 停 1 秒），確認左右對稱\r\n"
    "  i2c       檢查 0x29／0x30 有沒有回應\r\n"
    "  init      初始化感測器（tof_init_pair：前方改為 0x30）\r\n"
    "  m         在目前角度連續量 10 次，印出每次讀值與最小／平均／最大\r\n"
    "  scan      執行 G1 掃描，每趟印一次結果（需要先 init，沒做會自動做）\r\n"
    "  s         停止掃描或來回掃，伺服停在目前角度\r\n";

// 測試程式目前在做什麼：閒置、慢速來回掃（sw）、執行 G1（scan）
enum BenchMode : uint8_t { BM_IDLE, BM_SWEEP, BM_SCAN };

static BenchMode mode = BM_IDLE;
static bool tof_ok = false;      // 前方感測器是否已初始化成功
static int cur_deg = 0;          // 伺服目前角度（a、sw 指令用）
static int sweep_dir = 1;        // 來回掃的方向：+1 往右、-1 往左
static uint32_t sweep_at;        // 來回掃上一次轉動的時間
static uint32_t last_scan_id;    // 上一次印出的掃描趟數（偵測新的一趟）
static uint32_t last_scan_ts;    // 上一趟的發布時間（計算掃描週期）

// 轉到指定角度，並印出脈寬與感測器應有的朝向
static void servo_to(int deg) {
    if (deg < SCAN_MIN_DEG) deg = SCAN_MIN_DEG;
    if (deg > -SCAN_MIN_DEG) deg = -SCAN_MIN_DEG;
    cur_deg = deg;
    servo_set_angle(deg);
    float us = SERVO_CENTER_US + SERVO_DIR * SERVO_US_PER_DEG * deg;   // 與 servo_set_angle() 相同的換算，只用來印出
    Serial.printf("伺服 → %+d°（脈寬約 %.0f µs）%s\r\n", deg, (double)us,
                  deg < 0 ? "，感測器應朝左" : deg > 0 ? "，感測器應朝右" : "，感測器應朝正前方");
}

// 前方感測器還沒初始化就先初始化；回傳是否可用
static bool ensure_init() {
    if (tof_ok) return true;
    Serial.println("初始化感測器（tof_init_pair）…");
    tof_ok = tof_init_pair();
    Serial.printf("前方：%s；車尾：%s\r\n", tof_ok ? "成功（0x30）" : "失敗",
                  tof_rear_ready() ? "成功（0x29）" : "沒有初始化（這個測試不需要車尾）");
    bench_i2c_check();
    return tof_ok;
}

// RangeFlag → 中文說明
static const char *flag_str(RangeFlag f) {
    switch (f) {
    case RF_OK: return "OK";
    case RF_OUT_OF_RANGE: return "超量程";
    default: return "無效";
    }
}

// 在目前角度量 10 次（阻塞式，只在測試程式使用）
static void measure_here() {
    if (!ensure_init()) return;
    uint32_t sum = 0;
    uint16_t mn = UINT16_MAX, mx = 0;
    uint8_t n_ok = 0;
    Serial.printf("在 %+d° 量 10 次：\r\n", cur_deg);
    for (uint8_t k = 0; k < 10; k++) {
        uint32_t t0 = millis();
        bool started = tof_start(TOF_FRONT);
        bool ready = false;
        // 與 G1 的 X11～X13 相同的流程，只是用 while 等待（測試程式可以阻塞）
        while (started && !ready && millis() - t0 < TOF_TIMEOUT_MS) {
            ready = tof_data_ready(TOF_FRONT);
            delay(1);
        }
        RangeSample s = ready ? validate_range(tof_read_mm(TOF_FRONT), t0) : RangeSample{0, RF_INVALID, t0};
        Serial.printf("  #%u %4u mm %s（%lu ms）%s\r\n", (unsigned)(k + 1), (unsigned)s.mm, flag_str(s.flag),
                      (unsigned long)(millis() - t0), started ? (ready ? "" : "逾時") : "啟動失敗");
        if (s.flag == RF_OK) {
            n_ok++;
            sum += s.mm;
            if (s.mm < mn) mn = s.mm;
            if (s.mm > mx) mx = s.mm;
        }
    }
    if (n_ok) {
        Serial.printf("有效 %u 筆：最小 %u、平均 %lu、最大 %u mm（差距 %u mm）\r\n", (unsigned)n_ok, (unsigned)mn,
                      (unsigned long)(sum / n_ok), (unsigned)mx, (unsigned)(mx - mn));
    } else {
        Serial.println("沒有有效讀值（超量程代表量程內沒有目標，換個 1 m 內的淺色物體再試）");
    }
}

// 印出一趟掃描結果：週期、valid、9 點距離表、三個扇區的最近距離
static void print_scan(uint32_t now) {
    const RadarData &r = g_radar;
    uint8_t invalid = 0;
    for (uint8_t i = 0; i < SCAN_POINTS; i++) {
        if (r.flag[i] == RF_INVALID) invalid++;
    }
    uint32_t period = last_scan_ts ? r.ts - last_scan_ts : 0;
    last_scan_ts = r.ts;
    Serial.printf("[%6lu ms] 第 %lu 趟  週期 %lu ms  valid=%s  無效點 %u／9\r\n", (unsigned long)now,
                  (unsigned long)r.scan_id, (unsigned long)period, r.valid ? "true" : "false（G0 會進入安全停止）",
                  (unsigned)invalid);
    Serial.print("  角度");
    for (uint8_t i = 0; i < SCAN_POINTS; i++) Serial.printf(" %5d", SCAN_MIN_DEG + SCAN_STEP_DEG * i);
    Serial.print("\r\n  距離");
    for (uint8_t i = 0; i < SCAN_POINTS; i++) {
        if (r.flag[i] == RF_INVALID) Serial.print("   ---");
        else Serial.printf(" %5u", (unsigned)r.dist_mm[i]);
    }
    Serial.printf("\r\n  扇區最近距離 左／前／右 = %u／%u／%u mm\r\n", (unsigned)r.sector_min[SEC_L],
                  (unsigned)r.sector_min[SEC_F], (unsigned)r.sector_min[SEC_R]);
}

// 處理一行序列埠指令
// 注意判斷順序："scan"、"sw" 都以 s 開頭，所以單獨的 "s" 要求整行只有一個字元
static void handle_line(const char *line, uint32_t now) {
    if (strncmp(line, "sw", 2) == 0) {
        mode = BM_SWEEP;
        sweep_dir = 1;
        sweep_at = now;
        Serial.println("來回掃開始（s 停止）");
        servo_to(SCAN_MIN_DEG);
    } else if (strncmp(line, "scan", 4) == 0) {
        if (!ensure_init()) {
            Serial.println("前方感測器初始化失敗，無法掃描。先檢查接線，或用 i2c 指令看位址");
            return;
        }
        radar_reset();   // G1 從頭開始（第一點從 -80° 開始）
        last_scan_id = 0;
        last_scan_ts = 0;
        mode = BM_SCAN;
        Serial.println("G1 掃描開始（第一點等 300 ms，之後約 0.63 秒一趟；s 停止）");
    } else if (strncmp(line, "s", 1) == 0 && line[1] == '\0') {
        if (mode == BM_SCAN) Serial.println("停止掃描，伺服停在目前角度");
        else Serial.printf("停止，伺服停在 %+d°\r\n", cur_deg);
        mode = BM_IDLE;
    } else if (strncmp(line, "i2c", 3) == 0) {
        bench_i2c_check();
    } else if (strncmp(line, "init", 4) == 0) {
        tof_ok = false;   // 強制重新初始化
        ensure_init();
    } else if (line[0] == 'm' && line[1] == '\0') {
        mode = BM_IDLE;
        measure_here();
    } else if (line[0] == 'a') {
        mode = BM_IDLE;
        servo_to(bench_arg_int(line, 0));
    } else {
        Serial.printf("不認得的指令：%s\r\n", line);
        Serial.print(HELP);
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    bench_banner("A1 感測前方距離（SG90、前方 VL53L0X、G1）", HELP);
    Serial.printf("參數：SERVO_DIR = %d、settle_ms = %lu、tof_timeout = %lu ms、RANGE_MAX = %u mm\r\n",
                  (int)SERVO_DIR, (unsigned long)SETTLE_MS, (unsigned long)TOF_TIMEOUT_MS, (unsigned)RANGE_MAX);
    motion_begin();   // 馬達腳位先設成停止，避免浮接讓 L298N 亂轉
    servo_begin();    // 伺服轉到 0°
    Serial.println("伺服已轉到 0°（正前方）");
}

void loop() {
    uint32_t now = millis();
    char line[48];
    if (bench_read_line(line, sizeof(line))) handle_line(line, now);

    // sw：每 1 秒轉 20°，到端點就反向
    if (mode == BM_SWEEP && now - sweep_at >= 1000) {
        sweep_at = now;
        int next = cur_deg + sweep_dir * SCAN_STEP_DEG;
        if (next > -SCAN_MIN_DEG || next < SCAN_MIN_DEG) {
            sweep_dir = -sweep_dir;
            next = cur_deg + sweep_dir * SCAN_STEP_DEG;
        }
        servo_to(next);
    }
    // scan：執行實車的 G1，一行都沒改；有新的一趟就印出
    if (mode == BM_SCAN) {
        grafcet1(now);
        action1(now);
        if (g_radar.scan_id != last_scan_id) {
            last_scan_id = g_radar.scan_id;
            print_scan(now);
        }
    }
}
