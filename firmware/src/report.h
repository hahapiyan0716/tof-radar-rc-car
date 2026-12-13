// ============================================================================
// report.h — A5 回報車輛狀態（車端）：G5 與 A51～A53 的 FB
//
// 每 200 ms（或每完成一趟掃描）把車子的狀態編成 JSON，經 WebSocket 送給手機：
//   {"t":"status",...}  模式、危險等級、扇區距離、後方距離、目前指令…
//   {"t":"scan",...}    9 個角度的距離（畫雷達圖用），只在有新掃描時送
//   {"t":"fault",...}   安全停止的原因（由 G0 X7 直接送）
// ============================================================================
#pragma once
#include "types.h"

void report_reset();             // G0 X0：G5 回到 X50
void grafcet5(uint32_t now);     // G5 轉移條件判斷
void action5(uint32_t now);      // G5 各步驟的動作

void report_send_fault(const char *why);   // G0 X7 直接呼叫 A52／A53 送出 fault
void report_note_loop_us(uint32_t us);     // 記錄 loop() 一輪花了多少 us，取最大值隨 status 回報（8.3 節）
uint32_t report_loop_max_us();             // 上一個回報週期內 loop() 最長的一輪（us）
