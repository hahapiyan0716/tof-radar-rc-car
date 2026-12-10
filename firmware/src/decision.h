// A3 決定運動指令：G3、G33 與 A31～A34 的 FB
#pragma once
#include "types.h"

extern MotionCmd g_cmd;          // 單一寫入者：G3 X34
extern SystemStatus g_status;    // 單一寫入者：G3 X31、X34

void decision_reset();
void grafcet3(uint32_t now);
void action3(uint32_t now);
void grafcet33(uint32_t now);
void action33(uint32_t now);
uint8_t decision_step();
uint16_t avoid_step();           // G33 目前步驟（330～337）

// ---------- 以下為純計算的 FB，可用固定輸入單獨測試（8.3 節） ----------

// A331 的輸出：扇區與後方狀態（1.3 節）
struct AvoidState {
    bool f_block, l_block, r_block;
    bool three_block;
    bool spin_ok;      // 可原地轉向
    bool need_back;    // 前方受阻 ∧（三面受阻 ∨ ¬可原地轉向）
    bool rear_clear;   // RearData.valid ∧ dist ≥ REAR_BLOCK_DIST
    uint16_t L, F, R;
};

// A332 的輸出：避障動作
enum AvoidAction : uint8_t { AV_FWD, AV_LEFT, AV_RIGHT, AV_BACK, AV_ESCAPE, AV_TRAPPED, AV_WAIT };

// A333 的輸出：避障建議
struct Advice {
    AvoidAction action;
    Dir dir;               // 對應的運動方向（AV_WAIT、AV_TRAPPED 為 STOP）
    uint16_t duration_ms;
    bool trapped;
};

Hazard hazard_front(const RadarData &radar);
Hazard hazard_rear(const RearData &rear);
bool spin_clear(const RadarData &radar, const RearData &rear);              // A331、A341 共用
AvoidState avoid_eval(const RadarData &radar, const RearData &rear);        // A331
AvoidAction avoid_choose(const AvoidState &s);                              // A332（X330 的六個分支）
Advice avoid_duration(AvoidAction a, Dir esc_dir);                          // A333
MotionCmd manual_to_motion(Dir dir, uint8_t speed, uint8_t spd_max);        // A321
MotionCmd assist_apply(const MotionCmd &manual, const Advice &adv, Mode mode, bool assist);   // A322
MotionCmd advice_to_cmd(const Advice &adv);                                 // X33：自動模式採用建議
MotionCmd motion_filter(const MotionCmd &cand, Hazard hz_f, Hazard hz_r, bool spin_ok);       // A342
