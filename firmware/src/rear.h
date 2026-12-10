// A6 感測後方距離：G6 與 A63 的 FB
#pragma once
#include "types.h"

extern RearData g_rear;   // 單一寫入者：G6 X63

void rear_reset();
void grafcet6(uint32_t now);
void action6(uint32_t now);

// A63：取最近 3 筆有效值的中位數；連續 3 次無效 → valid = false，下一筆有效值出現即恢復
void rear_smooth(const RangeSample &s, RearData &out, uint32_t now);
