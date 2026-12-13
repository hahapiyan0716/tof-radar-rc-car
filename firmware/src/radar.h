// ============================================================================
// radar.h — A1 感測前方距離：G1 與 A11、A131～A133 的 FB
//
// 運作方式：SG90 伺服帶著前方 VL53L0X 左右擺動，在 9 個角度各量一次距離，
// 一趟量完後整理成左／前／右三個扇區的最小距離，發布到 g_radar。
// 下一趟反方向掃描（-80 → +80，再 +80 → -80），伺服不必每趟轉回起點。
// ============================================================================
#pragma once
#include "types.h"

extern RadarData g_radar;   // 前方雷達資料。單一寫入者：G1 X15

void servo_begin();              // 綁定 LEDC 通道 0 並轉到 0°（正前方）
void servo_set_angle(int deg);   // A11：轉到指定角度（負 = 左），超出 ±80° 時截斷
void servo_release();            // G0 X7：停止輸出脈波，伺服不再出力

void radar_reset();              // G0 X0：G1 回到初始步驟、清空資料
void grafcet1(uint32_t now);     // G1 轉移條件判斷
void action1(uint32_t now);      // G1 各步驟的動作
uint8_t radar_step();            // 目前 active 的步驟編號（10～16），除錯用

// A131～A133（純計算，可單獨測試）
void scan_record(RangeSample table[], uint8_t i, const RangeSample &s);   // A131：存第 i 點
void scan_min_per_sector(const RangeSample table[], RadarData &out);       // A132、A133：算扇區最小值與 valid
