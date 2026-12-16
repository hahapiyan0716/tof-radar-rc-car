// ============================================================================
// config.h — 系統參數與腳位（設計文件第 0 章、2.4 節）
//
// 所有門檻、腳位、時間常數都集中在這個檔案。實車校正時只改這裡，
// 不必到各模組的 .cpp 裡找數字。
//
// 為什麼用 constexpr 而不是 #define：
//   constexpr 有型別（uint8_t、uint16_t…），編譯器會檢查型別與範圍，
//   除錯時也看得到名稱；#define 只是文字取代。只有下方「除錯開關」
//   需要在 #if 裡判斷，才用 #define。
// ============================================================================
#pragma once            // 同一個編譯單元只引入一次，避免重複定義
#include <stdint.h>     // uint8_t、uint16_t、uint32_t 等固定寬度整數型別

// ---------- 腳位（2.4 節） ----------
// 數字是 ESP32-S3 的 GPIO 編號（不是開發板排針的順序）。
// 已避開：GPIO0 以外的 strapping 腳、GPIO19/20（USB）、GPIO35～37（Octal PSRAM）、
//         GPIO38/48（板上 RGB LED）。
constexpr uint8_t PIN_SDA = 8;          // I²C 資料線，兩顆 VL53L0X 共用
constexpr uint8_t PIN_SCL = 9;          // I²C 時脈線，兩顆 VL53L0X 共用
constexpr uint8_t PIN_XSHUT_REAR = 7;   // 車尾 VL53L0X 的 XSHUT：LOW = 關機，HIGH = 開機（錯開 I²C 位址用）
constexpr uint8_t PIN_SERVO = 14;       // SG90 伺服的訊號線（50 Hz 脈波）；底板內側 GND、5V、IO14 相鄰，SG90 接頭可直接插
constexpr uint8_t PIN_ENA = 4;          // L298N ENA：左馬達 PWM（調速）
constexpr uint8_t PIN_IN1 = 5;          // L298N IN1：左馬達方向
constexpr uint8_t PIN_IN2 = 6;          // L298N IN2：左馬達方向
constexpr uint8_t PIN_ENB = 15;         // L298N ENB：右馬達 PWM（調速）
constexpr uint8_t PIN_IN3 = 16;         // L298N IN3：右馬達方向
constexpr uint8_t PIN_IN4 = 17;         // L298N IN4：右馬達方向
constexpr uint8_t PIN_BOOT = 0;         // 開發板上的 BOOT 鍵（按下 = LOW），在 G0 X7 長按 1 秒重置

// ---------- I2C 與 VL53L0X ----------
constexpr uint32_t I2C_FREQ = 400000;         // I²C 時脈 400 kHz；線太長或雜訊大時改成 100000
constexpr uint16_t I2C_TIMEOUT_MS = 10;       // 單次 I²C 交易逾時，避免線路異常時卡住 loop()
constexpr uint8_t TOF_ADDR_FRONT = 0x30;      // 前方感測器開機後改成的位址（出廠都是 0x29，必須錯開）
constexpr uint8_t TOF_ADDR_REAR = 0x29;       // 車尾維持出廠預設位址
constexpr uint32_t TOF_BUDGET_US = 20000;     // 量測時間預算 20 ms（越長越準，但越慢）
constexpr uint32_t TOF_TIMEOUT_MS = 60;       // 單次量測逾時（tof_timeout）：發出量測後 60 ms 還沒好就判定失敗
constexpr uint16_t RANGE_MAX = 1200;          // 有效量程上限（mm），超量程時以此值代入，代表「很遠、暢通」

// ---------- 前方掃描（1.2 節） ----------
// 伺服從 -80° 掃到 +80°，每 20° 量一點，共 9 點：
//   index: 0    1    2    3   4   5    6    7    8
//   角度 : -80  -60  -40  -20  0  +20  +40  +60  +80
//   扇區 : |--- 左 (0~2) ---|- 前 (3~5) -|--- 右 (6~8) ---|
constexpr int8_t SCAN_MIN_DEG = -80;          // 起始角度，負值 = 左
constexpr int8_t SCAN_STEP_DEG = 20;          // 每點間隔角度
constexpr uint8_t SCAN_POINTS = 9;            // 一趟掃描的點數
constexpr uint32_t SETTLE_MS = 50;            // 伺服轉 20° 後的穩定時間（等它轉到位、不晃動才量）
constexpr uint8_t SCAN_INVALID_LIMIT = 3;     // 一趟中無效點 ≥ 3 → RadarData.valid = false（整趟不可信）

// SG90 脈寬：0° = 1500 us，每度約 11.1 us（500～2500 us 對應 180°）
// SERVO_DIR：正角度（右）對應脈寬變小時設 -1。裝好後讓伺服轉到 +80°，確認感測器朝右；朝左就改成 +1。
constexpr uint16_t SERVO_CENTER_US = 1500;    // 0°（正前方）的脈寬
constexpr float SERVO_US_PER_DEG = 11.1f;     // 每 1° 對應的脈寬變化 = 2000 us / 180°
constexpr int8_t SERVO_DIR = -1;              // 方向係數：+1 或 -1，依安裝方向決定

// ---------- 避障與防撞門檻（第 0 章，單位 mm） ----------
// 三段式判斷：距離 < STOP → 停止（STOP）；< SAFE → 警告（WARN）；其餘 → 安全（SAFE）。
// BLOCK 用在避障決策（G33）：扇區最小距離 < BLOCK 就當作「這個方向走不通」。
constexpr uint16_t STOP_DIST = 60;            // 前扇區 < 60 mm：危險等級 STOP（也禁止原地轉向）
constexpr uint16_t SIDE_STOP_DIST = 110;      // 左或右扇區 < 110 mm：原地轉向會擦到，禁止原地轉（spin_clear）
constexpr uint16_t SAFE_DIST = 300;           // 前扇區 < 300 mm：危險等級 WARN（只有 SAFE 才允許前進）
constexpr uint16_t BLOCK_DIST = 350;          // 扇區最小距離 < 350 mm：該方向判定受阻（A331）
constexpr uint16_t REAR_STOP_DIST = 50;       // 車尾 < 50 mm：危險等級 STOP（也禁止原地轉向）
constexpr uint16_t REAR_SAFE_DIST = 200;      // 車尾 < 200 mm：危險等級 WARN（只有 SAFE 才允許後退）
constexpr uint16_t REAR_BLOCK_DIST = 250;     // 車尾 < 250 mm（或失效）：避障時不採用「後退」

// ---------- 車尾平滑（A63） ----------
constexpr uint8_t REAR_MEDIAN_N = 3;          // 取最近 3 筆有效值的中位數，濾掉單筆跳動
constexpr uint8_t REAR_INVALID_LIMIT = 3;     // 連續 3 次無效 → RearData.valid = false
constexpr uint32_t REAR_RETRY_MS = 100;       // 失效期間每隔多久重試一次量測（G6 X63）

// ---------- 避障動作持續時間（A333，ms） ----------
constexpr uint32_t TURN_MS = 300;             // 左轉／右轉一次維持多久
constexpr uint32_t BACK_MS = 400;             // 後退一次維持多久
constexpr uint32_t TRAPPED_WAIT_MS = 500;     // 判定受困後先停多久再重新評估
constexpr uint32_t ESCAPE_TURN_MS = 500;      // 脫困迴轉：約轉 90°，實測調整

// ---------- 決策與連線 ----------
constexpr uint32_t TICK_MS = 20;              // G3 決策週期：每 20 ms 決定一次運動指令
constexpr uint32_t LINK_TIMEOUT_MS = 500;     // 超過 500 ms 沒收到手機訊息即判定斷線（G2 X23）
constexpr uint32_t REPORT_PERIOD_MS = 200;    // G5 狀態回傳週期：每 200 ms 送一次 status 給手機
constexpr uint32_t RESET_HOLD_MS = 1000;      // 安全停止後，BOOT 鍵要長按 1 秒才重置

// ---------- 速度（MotionCmd.speed 0～255） ----------
// MotionCmd.speed 是「相對速度」0～255；實際送給馬達的 PWM = speed × PWM_MAX / 255。
// PWM_MAX 依「0.2 m/s 車速上限」實測校正（8.3 節）。
constexpr uint8_t SPEED_MAX = 255;            // 手機送來的速度上限（A321 會截斷到這個值）
constexpr uint8_t AUTO_SPEED = 255;           // 自動模式前進速度
constexpr uint8_t TURN_SPEED = 200;           // 自動模式轉向、迴轉速度
constexpr uint8_t BACK_SPEED = 200;           // 自動模式後退速度

// ---------- 馬達（A4） ----------
constexpr uint32_t MOTOR_PWM_FREQ = 1000;     // 馬達 PWM 頻率 1 kHz（L298N 適用範圍內）
constexpr uint8_t MOTOR_PWM_BITS = 8;         // PWM 解析度 8 bit → duty 0～255
constexpr uint8_t PWM_MAX = 160;              // PWM 上限，限制最高車速（待實測）
constexpr float RAMP_PWM_PER_MS = 1.0f;       // 加速斜率：每 ms 最多增加 1 的 PWM（避免瞬間大電流、車輪打滑）
constexpr uint32_t REVERSE_DELAY_MS = 100;    // 換向延遲：前進↔後退之間先煞車 100 ms，保護馬達與驅動板
// 停車用主動煞車（3.5 節）：IN1～IN4 全 0、ENA／ENB = BRAKE_DUTY，L298N 把馬達兩端短接到 GND，比滑行停得快。
constexpr uint8_t BRAKE_DUTY = 255;           // 煞車時 ENA／ENB 的 duty（255 = 一直導通）
// 從煞車起步前，先放開煞車（ENA／ENB = 0）至少這麼久，再設定方向。
// LEDC 改 duty 要等目前的 PWM 週期（1 kHz → 1 ms）結束才生效；不等的話，起步瞬間 EN 仍是 255，
// 方向腳位一設好馬達就會被全速推動最多 1 ms，違反漸進加速。2 ms = 兩個 PWM 週期，保證新的 duty 已生效。
constexpr uint32_t BRAKE_RELEASE_MS = 2;

// ---------- LEDC 通道（2.4 節：伺服與馬達必須用不同 timer） ----------
// LEDC 是 ESP32 的硬體 PWM。同一個 timer 只能有一種頻率，
// 伺服要 50 Hz、馬達要 1 kHz，所以兩者必須分到不同 timer。
// Arduino core 3.x 的 timer = (通道 / 2) % 4：通道 0 → timer 0，通道 2、3 → timer 1
constexpr uint8_t LEDC_CH_SERVO = 0;          // 伺服用通道 0（timer 0）
constexpr uint8_t LEDC_CH_MOTOR_L = 2;        // 左馬達用通道 2（timer 1）
constexpr uint8_t LEDC_CH_MOTOR_R = 3;        // 右馬達用通道 3（timer 1，與左馬達同頻率可共用）
constexpr uint32_t SERVO_PWM_FREQ = 50;       // 伺服標準頻率 50 Hz（週期 20 ms）
constexpr uint8_t SERVO_PWM_BITS = 14;        // ESP32-S3 LEDC 最高 14 bit；20 ms / 16384 ≈ 1.2 us 解析度

// ---------- 除錯與故障注入（8.3 節） ----------
// 這兩個用 #define，因為程式裡要用 #if 在編譯期決定要不要編進去。
#define DEBUG_SERIAL 1          // 設 1：每秒在序列埠印一行狀態；正式展示可設 0
#define TEST_REAR_FAIL 0        // 設 1：讓車尾讀值一律回傳錯誤，測試「後方失效降級」
