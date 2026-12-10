// A5 回報車輛狀態（車端）：G5 與 A51～A53 的 FB
#pragma once
#include "types.h"

void report_reset();
void grafcet5(uint32_t now);
void action5(uint32_t now);

void report_send_fault(const char *why);   // G0 X7 直接呼叫 A52／A53 送出 fault
void report_note_loop_us(uint32_t us);     // 記錄 loop() 週期，隨 status 回報（8.3 節）
uint32_t report_loop_max_us();
