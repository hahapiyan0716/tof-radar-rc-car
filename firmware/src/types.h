// ============================================================================
// types.h — 模組之間交換資料用的介面結構體（設計文件 5.1 節）
//
// 設計原則：每個結構只有一個「寫入者」（3.8 節），其他模組只讀不寫。
//   例如 g_radar 只由 A1（G1 X15）寫入，A3、A5 只能讀。
//   這樣不需要鎖（mutex），也不會出現兩個模組同時改同一筆資料的問題；
//   出錯時也很容易追到是哪個模組寫的。
//
// 列舉（enum）都指定底層型別 uint8_t，讓結構體更小、記憶體配置固定。
// ============================================================================
#pragma once
#include <stdint.h>
#include "config.h"   // 需要 SCAN_POINTS 決定陣列長度

// 運動方向。DIR_LEFT／DIR_RIGHT 是「原地轉向」（左右輪反轉），不是邊走邊轉。
enum Dir : uint8_t { DIR_STOP, DIR_FWD, DIR_BACK, DIR_LEFT, DIR_RIGHT };

// 駕駛模式：手動（手機操控）或自動（車子自己避障前進）。
enum Mode : uint8_t { MODE_MANUAL, MODE_AUTO };

// 危險等級（A341 的輸出）：
//   HZ_SAFE    安全，可往這個方向走
//   HZ_WARN    太近，不允許往這個方向走
//   HZ_STOP    非常近，不允許往這個方向走，也不允許原地轉向
//   HZ_INVALID 感測器失效（只用在車尾），不允許後退
enum Hazard : uint8_t { HZ_SAFE, HZ_WARN, HZ_STOP, HZ_INVALID };

// 單筆量測的旗標（A122／A62 的輸出）：
//   RF_OK           正常讀值
//   RF_OUT_OF_RANGE 超過量程（感測器回 8190/8191），距離以 RANGE_MAX 代入，代表「很遠」
//   RF_INVALID      讀值無效（I²C 錯誤、逾時）
enum RangeFlag : uint8_t { RF_OK, RF_OUT_OF_RANGE, RF_INVALID };

// 運動指令的來源，回報給手機顯示「是誰決定這個動作」：
//   SRC_MANUAL 使用者手動、SRC_ASSIST 協助避障改寫、SRC_AUTO 自動模式、SRC_SAFETY 安全過濾強制停車
enum Source : uint8_t { SRC_MANUAL, SRC_ASSIST, SRC_AUTO, SRC_SAFETY };

// 三個扇區在 sector_min[] 的索引：左、前、右
enum SectorIdx : uint8_t { SEC_L = 0, SEC_F = 1, SEC_R = 2 };

// A122／A62 的輸出：一筆量測 = 距離＋旗標＋量測開始時間
struct RangeSample {
    uint16_t mm;        // 距離（mm）；超量程時為 RANGE_MAX
    RangeFlag flag;     // 這筆是否可信
    uint32_t ts;        // 量測「開始」的 millis()，用來判斷資料是否夠新
};

// 前方雷達的一趟掃描結果。寫入者：A1（G1 X15），讀取者：A3、A5
struct RadarData {
    uint16_t dist_mm[SCAN_POINTS];   // 9 個角度各自的距離（index 0 = 最左 -80°）
    RangeFlag flag[SCAN_POINTS];     // 9 個角度各自的旗標
    uint16_t sector_min[3];          // 左／前／右三個扇區的最小距離（用 SEC_L/F/R 取值）
    bool valid;                      // 這一趟是否可信（無效點 < SCAN_INVALID_LIMIT）
    uint32_t scan_id;                // 第幾趟；0 表示還沒有完成過任何一趟
    uint32_t ts;                     // 發布時間（millis()）
    uint32_t f_ts;                   // 前扇區三點中最早的量測開始時間（G33 X336 用來確認是「轉完之後」才量的）
};

// 車尾距離。寫入者：A6（G6 X63），讀取者：A3、A5
struct RearData {
    uint16_t dist_mm;   // 平滑（中位數）後的距離（mm）
    bool valid;         // false = 連續多次無效，視為感測器失效
    uint32_t ts;        // 最後一次更新時間（millis()）
};

// 操控事件種類：行駛、切換模式、切換協助避障、停車（斷線時由 G2 產生）
enum EvtType : uint8_t { EVT_DRIVE, EVT_MODE, EVT_ASSIST, EVT_STOP };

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
    MotionCmd cmd;          // 目前送給馬達的指令
};

// 列舉轉成短字串，給序列埠除錯輸出與網頁 JSON 用（定義在 report.cpp）
const char *dir_str(Dir d);       // "S"／"F"／"B"／"L"／"R"
const char *hazard_str(Hazard h); // "SAFE"／"WARN"／"STOP"／"INVALID"
