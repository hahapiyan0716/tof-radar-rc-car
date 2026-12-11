// 系統參數與腳位（設計文件第 0 章、2.4 節）
// 所有門檻集中在這裡，實車校正後只改這個檔案。
#pragma once
#include <stdint.h>

// ---------- 腳位（2.4 節） ----------
constexpr uint8_t PIN_SDA = 8;
constexpr uint8_t PIN_SCL = 9;
constexpr uint8_t PIN_XSHUT_REAR = 7;   // 車尾 VL53L0X 的 XSHUT
constexpr uint8_t PIN_SERVO = 18;       // SG90
constexpr uint8_t PIN_ENA = 4;          // 左馬達 PWM
constexpr uint8_t PIN_IN1 = 5;
constexpr uint8_t PIN_IN2 = 6;
constexpr uint8_t PIN_ENB = 15;         // 右馬達 PWM
constexpr uint8_t PIN_IN3 = 16;
constexpr uint8_t PIN_IN4 = 17;
constexpr uint8_t PIN_BOOT = 0;         // BOOT 鍵，長按 1 秒重置（G0 X7）

// ---------- I2C 與 VL53L0X ----------
constexpr uint32_t I2C_FREQ = 400000;         // 不穩定時改成 100000
constexpr uint16_t I2C_TIMEOUT_MS = 10;       // 單次 I2C 交易逾時，避免線路異常時卡住 loop()
constexpr uint8_t TOF_ADDR_FRONT = 0x30;      // 前方感測器開機後改成的位址
constexpr uint8_t TOF_ADDR_REAR = 0x29;       // 車尾維持預設位址
constexpr uint32_t TOF_BUDGET_US = 20000;     // 量測時間預算 20 ms
constexpr uint32_t TOF_TIMEOUT_MS = 60;       // 單次量測逾時（tof_timeout）
constexpr uint16_t RANGE_MAX = 1200;          // 有效量程上限，超量程以此值代入

// ---------- 前方掃描（1.2 節） ----------
constexpr int8_t SCAN_MIN_DEG = -80;          // 負值 = 左
constexpr int8_t SCAN_STEP_DEG = 20;
constexpr uint8_t SCAN_POINTS = 9;
constexpr uint32_t SETTLE_MS = 50;            // 伺服轉 20° 後的穩定時間
constexpr uint8_t SCAN_INVALID_LIMIT = 3;     // 一趟中無效點 ≥ 3 → RadarData.valid = false

// SG90 脈寬：0° = 1500 us，每度約 11.1 us（500～2500 us 對應 180°）
// SERVO_DIR：正角度（右）對應脈寬變小時設 -1。裝好後讓伺服轉到 +80°，確認感測器朝右；朝左就改成 +1。
constexpr uint16_t SERVO_CENTER_US = 1500;
constexpr float SERVO_US_PER_DEG = 11.1f;
constexpr int8_t SERVO_DIR = -1;

// ---------- 避障與防撞門檻（第 0 章，單位 mm） ----------
constexpr uint16_t STOP_DIST = 60;
constexpr uint16_t SIDE_STOP_DIST = 110;
constexpr uint16_t SAFE_DIST = 300;
constexpr uint16_t BLOCK_DIST = 350;
constexpr uint16_t REAR_STOP_DIST = 50;
constexpr uint16_t REAR_SAFE_DIST = 200;
constexpr uint16_t REAR_BLOCK_DIST = 250;

// ---------- 車尾平滑（A63） ----------
constexpr uint8_t REAR_MEDIAN_N = 3;
constexpr uint8_t REAR_INVALID_LIMIT = 3;     // 連續 3 次無效 → RearData.valid = false
constexpr uint32_t REAR_RETRY_MS = 100;       // 失效期間每隔多久重試一次量測（G6 X63）

// ---------- 避障動作持續時間（A333，ms） ----------
constexpr uint32_t TURN_MS = 300;
constexpr uint32_t BACK_MS = 400;
constexpr uint32_t TRAPPED_WAIT_MS = 500;
constexpr uint32_t ESCAPE_TURN_MS = 500;      // 約轉 90°，實測調整

// ---------- 決策與連線 ----------
constexpr uint32_t TICK_MS = 20;              // G3 決策週期
constexpr uint32_t LINK_TIMEOUT_MS = 500;     // 超過即判定斷線
constexpr uint32_t REPORT_PERIOD_MS = 200;    // G5 狀態回傳週期
constexpr uint32_t RESET_HOLD_MS = 1000;      // BOOT 鍵長按時間

// ---------- 速度（MotionCmd.speed 0～255） ----------
// 實際 PWM = speed × PWM_MAX / 255。PWM_MAX 依「0.2 m/s 車速上限」實測校正（8.3 節）。
constexpr uint8_t SPEED_MAX = 255;            // 手機送來的速度上限（A321）
constexpr uint8_t AUTO_SPEED = 255;           // 自動模式前進
constexpr uint8_t TURN_SPEED = 200;           // 自動模式轉向、迴轉
constexpr uint8_t BACK_SPEED = 200;           // 自動模式後退

// ---------- 馬達（A4） ----------
constexpr uint32_t MOTOR_PWM_FREQ = 1000;     // 1 kHz
constexpr uint8_t MOTOR_PWM_BITS = 8;         // 0～255
constexpr uint8_t PWM_MAX = 160;              // PWM 上限，限制車速（待實測）
constexpr float RAMP_PWM_PER_MS = 1.0f;       // 加速斜率：每 ms 增加的 PWM
constexpr uint32_t REVERSE_DELAY_MS = 100;    // 換向延遲

// ---------- LEDC 通道（2.4 節：伺服與馬達必須用不同 timer） ----------
// Arduino core 3.x 的 timer = (通道 / 2) % 4：通道 0 → timer 0，通道 2、3 → timer 1
constexpr uint8_t LEDC_CH_SERVO = 0;
constexpr uint8_t LEDC_CH_MOTOR_L = 2;
constexpr uint8_t LEDC_CH_MOTOR_R = 3;
constexpr uint32_t SERVO_PWM_FREQ = 50;
constexpr uint8_t SERVO_PWM_BITS = 14;        // ESP32-S3 LEDC 最高 14 bit

// ---------- 除錯與故障注入（8.3 節） ----------
#define DEBUG_SERIAL 1          // 每秒在序列埠印一行狀態
#define TEST_REAR_FAIL 0        // 設 1：讓車尾讀值一律回傳錯誤，測試「後方失效降級」
