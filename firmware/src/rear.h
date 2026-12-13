// ============================================================================
// rear.h — A6 感測後方距離：G6 與 A63 的 FB
//
// 車尾的 VL53L0X 固定朝後，不掃描，只是一直重複「啟動量測 → 等完成 → 讀值 → 平滑」。
// 後方失效時只會「禁止後退」，不會讓整台車進入安全停止（降級運作）。
// ============================================================================
#pragma once
#include "types.h"

extern RearData g_rear;   // 車尾距離。單一寫入者：G6 X63

void rear_reset();             // G0 X0：G6 回到 X60、清空平滑歷史，valid = false
void grafcet6(uint32_t now);   // G6 轉移條件判斷
void action6(uint32_t now);    // G6 各步驟的動作

// A63：取最近 3 筆有效值的中位數；連續 3 次無效 → valid = false，下一筆有效值出現即恢復
void rear_smooth(const RangeSample &s, RearData &out, uint32_t now);
