// 介面結構體（設計文件 5.1 節）
// 每個結構只有一個寫入者（3.8 節），讀取者只讀不寫。
#pragma once
#include <stdint.h>
#include "config.h"

enum Dir : uint8_t { DIR_STOP, DIR_FWD, DIR_BACK, DIR_LEFT, DIR_RIGHT };
enum Mode : uint8_t { MODE_MANUAL, MODE_AUTO };
enum Hazard : uint8_t { HZ_SAFE, HZ_WARN, HZ_STOP, HZ_INVALID };
enum RangeFlag : uint8_t { RF_OK, RF_OUT_OF_RANGE, RF_INVALID };
enum Source : uint8_t { SRC_MANUAL, SRC_ASSIST, SRC_AUTO, SRC_SAFETY };
enum SectorIdx : uint8_t { SEC_L = 0, SEC_F = 1, SEC_R = 2 };

// A122／A62 的輸出：距離＋旗標＋量測開始時間
struct RangeSample {
    uint16_t mm;
    RangeFlag flag;
    uint32_t ts;
};

// 寫入者：A1（G1 X15）
struct RadarData {
    uint16_t dist_mm[SCAN_POINTS];
    RangeFlag flag[SCAN_POINTS];
    uint16_t sector_min[3];   // 左／前／右
    bool valid;
    uint32_t scan_id;         // 0 表示還沒有完成過任何一趟
    uint32_t ts;              // 發布時間
    uint32_t f_ts;            // 前扇區三點中最早的量測開始時間（G33 X336 使用）
};

// 寫入者：A6（G6 X63）
struct RearData {
    uint16_t dist_mm;
    bool valid;
    uint32_t ts;
};

enum EvtType : uint8_t { EVT_DRIVE, EVT_MODE, EVT_ASSIST, EVT_STOP };

// 寫入者：A2（G2 X22、X24），讀取者：A3
struct RemoteEvent {
    EvtType type;
    uint32_t ts;
    uint8_t priority;   // 0 最高（5.3 節）
    Dir dir;            // EVT_DRIVE
    uint8_t speed;      // EVT_DRIVE
    Mode mode;          // EVT_MODE
    bool assist;        // EVT_ASSIST
};

// 寫入者：A3（G3 X34），讀取者：A4
struct MotionCmd {
    Dir dir;
    uint8_t speed;
    uint16_t duration_ms;   // 0 表示持續
    Source source;
};

// 寫入者：A3（G3 X31、X34），讀取者：A5
struct SystemStatus {
    Mode mode;
    bool assist;
    Hazard hazard_front;
    Hazard hazard_rear;
    bool trapped;
    MotionCmd cmd;
};

const char *dir_str(Dir d);       // "S"／"F"／"B"／"L"／"R"
const char *hazard_str(Hazard h); // "SAFE"／"WARN"／"STOP"／"INVALID"
