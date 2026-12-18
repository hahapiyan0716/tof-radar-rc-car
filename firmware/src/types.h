// ============================================================================
// types.h — 模組之間交換資料用的介面結構體（設計文件 5.1 節）
//
// 設計原則：每個結構只有一個「寫入者」（3.8 節），其他模組只讀不寫。
//   例如 g_front 只由 A1（G1 X13）寫入，A3、A5 只能讀。
//   這樣不需要鎖（mutex），也不會出現兩個模組同時改同一筆資料的問題；
//   出錯時也很容易追到是哪個模組寫的。
//
// 列舉（enum）都指定底層型別 uint8_t，讓結構體更小、記憶體配置固定。
// ============================================================================
#pragma once
#include <stdint.h>
#include "config.h"   // 需要 RANGE_MAX 等參數

// 運動方向。DIR_LEFT／DIR_RIGHT 是「原地轉向」（左右輪反轉），不是邊走邊轉。
enum Dir : uint8_t { DIR_STOP, DIR_FWD, DIR_BACK, DIR_LEFT, DIR_RIGHT };

// 駕駛模式：手動（手機操控）或自動（車子自己避障前進）。
enum Mode : uint8_t { MODE_MANUAL, MODE_AUTO };

// 危險等級（A341 的輸出）：
//   HZ_SAFE    安全，可往這個方向走
//   HZ_WARN    太近，不允許往這個方向走
//   HZ_STOP    非常近，不允許往這個方向走，也不允許原地轉向
//   HZ_INVALID 感測器失效（只用在車尾；前方失效會直接安全停止），不允許後退
enum Hazard : uint8_t { HZ_SAFE, HZ_WARN, HZ_STOP, HZ_INVALID };

// 單筆量測的旗標（A12／A62 的輸出）：
//   RF_OK           正常讀值
//   RF_OUT_OF_RANGE 超過量程（感測器回 8190/8191），距離以 RANGE_MAX 代入，代表「很遠」
//   RF_INVALID      讀值無效（I²C 錯誤、逾時）
enum RangeFlag : uint8_t { RF_OK, RF_OUT_OF_RANGE, RF_INVALID };

// 運動指令的來源，回報給手機顯示「是誰決定這個動作」：
//   SRC_MANUAL 使用者手動、SRC_ASSIST 協助避障改寫、SRC_AUTO 自動模式、SRC_SAFETY 安全過濾強制停車
enum Source : uint8_t { SRC_MANUAL, SRC_ASSIST, SRC_AUTO, SRC_SAFETY };

// A12／A62 的輸出：一筆量測 = 距離＋旗標＋量測開始時間
struct RangeSample {
    uint16_t mm;        // 距離（mm）；超量程時為 RANGE_MAX
    RangeFlag flag;     // 這筆是否可信
    uint32_t ts;        // 量測「開始」的 millis()，用來判斷資料是否夠新
};

// 一顆固定朝向的距離感測器平滑後的結果（A13／A63 的輸出）。前方與車尾用同一個結構：
//   g_front：寫入者 A1（G1 X13），讀取者 A3、A5、G0
//   g_rear ：寫入者 A6（G6 X63），讀取者 A3、A5
struct RangeData {
    uint16_t dist_mm;    // 平滑（中位數）後的距離（mm）
    bool valid;          // false = 連續 RANGE_INVALID_LIMIT 次無效，視為感測器失效
    uint32_t ts;         // 最後一次更新時間（millis()）
    uint32_t fresh_ts;   // 中位數用到的幾筆裡最早的量測開始時間（G33 X335 用來確認是「轉完之後」才量的）
    uint32_t seq;        // 累計收到幾筆有效值；0 表示還沒有資料
};

// 操控事件種類：行駛、切換模式、切換協助避障、停車（斷線時由 G2 產生）、
// 緊急停止、恢復（手機上的緊急停止／恢復按鈕）
enum EvtType : uint8_t { EVT_DRIVE, EVT_MODE, EVT_ASSIST, EVT_STOP, EVT_ESTOP, EVT_RESUME };

// 一個操控事件。寫入者：A2（G2 X22、X24），讀取者：A3（從佇列取出）
// 欄位依 type 決定哪些有意義（類似 tagged union，但為了簡單沒有用 union）
struct RemoteEvent {
    EvtType type;
    uint32_t ts;        // 收到的時間（millis()）
    uint8_t priority;   // 優先權，0 最高（5.3 節）。目前只記錄；佇列滿時實際只特別處理 STOP（見 remote.cpp 的 evq_push）
    Dir dir;            // type == EVT_DRIVE 時有效：方向
    uint8_t speed;      // type == EVT_DRIVE 時有效：速度 0～255
    Mode mode;          // type == EVT_MODE 時有效：要切換到的模式
    bool assist;        // type == EVT_ASSIST 時有效：協助避障開或關
};

// 運動指令。寫入者：A3（G3 X34），讀取者：A4（真正去驅動馬達）
struct MotionCmd {
    Dir dir;                // 方向
    uint8_t speed;          // 相對速度 0～255（A4 再換算成實際 PWM）
    uint16_t duration_ms;   // 動作持續時間；0 表示持續到下一個指令
    Source source;          // 指令來源（回報用）
};

// 系統狀態，回報給手機顯示。寫入者：A3（G3 X31、X34），讀取者：A5
struct SystemStatus {
    Mode mode;              // 目前模式
    bool assist;            // 協助避障是否開啟
    Hazard hazard_front;    // 前方危險等級
    Hazard hazard_rear;     // 後方危險等級
    bool trapped;           // 是否受困（前後左右都走不通）
    bool paused;            // 緊急停止中（手機按「緊急停止」後為 true，按「恢復」才解除；A31 寫入）
    MotionCmd cmd;          // 目前送給馬達的指令
};

// 列舉轉成短字串，給序列埠除錯輸出與網頁 JSON 用（定義在 report.cpp）
const char *dir_str(Dir d);       // "S"／"F"／"B"／"L"／"R"
const char *hazard_str(Hazard h); // "SAFE"／"WARN"／"STOP"／"INVALID"
