// 兩顆 VL53L0X 共用的 FB：A121／A61、A122／A62，以及開機初始化 tof_init_pair()
#pragma once
#include "types.h"

enum TofId : uint8_t { TOF_FRONT = 0, TOF_REAR = 1 };

constexpr uint16_t TOF_ERR = 65534;   // I2C 錯誤（與函式庫逾時的 65535 一樣視為無效）

// G0 X0：依 XSHUT 順序初始化兩顆感測器（1.6 節）。前方失敗回傳 false（init_fail）；
// 車尾失敗仍回傳 true，以 tof_rear_ready() 查詢，由 G6 呼叫 tof_init_rear() 重試
bool tof_init_pair();
bool tof_rear_ready();
bool tof_init_rear();

// A121／A61：非阻塞的單次量測。start → 每輪輪詢 data_ready → read
bool tof_start(TofId id);
bool tof_data_ready(TofId id);
uint16_t tof_read_mm(TofId id);
bool tof_bus_ok(TofId id);   // 上一筆 I2C 交易是否成功（感測器有回應）

// A122／A62：8190、8191 → 超量程（以 RANGE_MAX 代入）；65535、TOF_ERR → 無效
RangeSample validate_range(uint16_t raw, uint32_t ts);
