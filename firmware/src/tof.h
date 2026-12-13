// ============================================================================
// tof.h — 兩顆 VL53L0X 共用的 FB：A121／A61、A122／A62，以及開機初始化 tof_init_pair()
//
// 為什麼不直接用函式庫的 readRangeSingleMillimeters()：
//   它會「阻塞」等到量完（約 20～30 ms），這段時間 loop() 停住，其他 Grafcet 都不能動。
//   這裡把一次量測拆成三步：tof_start() 發出 → tof_data_ready() 每輪檢查 → tof_read_mm() 讀值，
//   每一步都很快返回，讓 G1、G6 可以用步驟來等待。
// ============================================================================
#pragma once
#include "types.h"

// 感測器編號，也是 sensors[] 陣列的索引
enum TofId : uint8_t { TOF_FRONT = 0, TOF_REAR = 1 };

constexpr uint16_t TOF_ERR = 65534;   // I²C 錯誤（與函式庫逾時的 65535 一樣視為無效）

// G0 X0：依 XSHUT 順序初始化兩顆感測器（1.6 節）。前方失敗回傳 false（init_fail）；
// 車尾失敗仍回傳 true，以 tof_rear_ready() 查詢，由 G6 呼叫 tof_init_rear() 重試
bool tof_init_pair();
bool tof_rear_ready();   // 車尾感測器是否已初始化完成
bool tof_init_rear();    // 重試車尾初始化（只在車子停止時由 G6 呼叫）

// A121／A61：非阻塞的單次量測。start → 每輪輪詢 data_ready → read
bool tof_start(TofId id);         // 發出單次量測；I²C 失敗回傳 false
bool tof_data_ready(TofId id);    // 量測是否完成
uint16_t tof_read_mm(TofId id);   // 讀出距離（mm），I²C 失敗回傳 TOF_ERR
bool tof_bus_ok(TofId id);        // 上一筆 I²C 交易是否成功（感測器有回應）

// A122／A62：原始讀值 → RangeSample
//   65535、TOF_ERR       → RF_INVALID（無效）
//   8190、8191 或 > 量程 → RF_OUT_OF_RANGE，以 RANGE_MAX 代入（視為暢通）
//   其他                 → RF_OK
RangeSample validate_range(uint16_t raw, uint32_t ts);
