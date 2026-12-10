// A1 感測前方距離：G1 與 A11、A131～A133 的 FB
#pragma once
#include "types.h"

extern RadarData g_radar;   // 單一寫入者：G1 X15

void servo_begin();
void servo_set_angle(int deg);   // A11，超出 ±80° 時截斷
void servo_release();            // G0 X7：停止輸出脈波

void radar_reset();              // G0 X0：G1 回到初始步驟、清空資料
void grafcet1(uint32_t now);
void action1(uint32_t now);
uint8_t radar_step();            // 目前 active 的步驟編號（除錯用）

// A131～A133（純計算，可單獨測試）
void scan_record(RangeSample table[], uint8_t i, const RangeSample &s);
void scan_min_per_sector(const RangeSample table[], RadarData &out);
