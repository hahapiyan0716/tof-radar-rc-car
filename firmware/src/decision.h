// ============================================================================
// decision.h — A3 決定運動指令：G3、G33 與 A31～A34 的 FB（功能方塊）
//
// A3 是整台車的「大腦」：
//   輸入：g_front（前方）、g_rear（後方）、遙控事件佇列（手機）
//   輸出：g_cmd（給 A4 馬達）、g_status（給 A5 回報）
//
// 兩張 Grafcet 同時運作：
//   G3  每 20 ms 一輪，依模式產生候選指令，再經安全過濾後發布 g_cmd
//   G33 規劃避障動作（前進／原地轉向找路／後退／受困），把「建議」交給 G3
//
// 下半部的函式都是「純計算」：只看參數、不讀全域變數、不碰硬體，
// 因此可以在電腦上用固定輸入測試（bench_a3 就是這樣測的）。
// ============================================================================
#pragma once
#include "types.h"

extern MotionCmd g_cmd;          // 給 A4 的運動指令。單一寫入者：G3 X34
extern SystemStatus g_status;    // 給 A5 的系統狀態。單一寫入者：G3 X31、X34

void decision_reset();           // G0 X0：G3、G33 回到初始步驟，模式設為手動、停止
void grafcet3(uint32_t now);     // G3 轉移條件判斷（每輪 loop() 一次）
void action3(uint32_t now);      // G3 各步驟的動作
void grafcet33(uint32_t now);    // G33 轉移條件判斷
void action33(uint32_t now);     // G33 各步驟的動作
uint8_t decision_step();         // G3 目前步驟（30～34），除錯用
uint16_t avoid_step();           // G33 目前步驟（330～335），除錯與回報用

// ---------- 以下為純計算的 FB，可用固定輸入單獨測試（8.3 節） ----------

// A331 的輸出：前方與後方狀態（1.3 節）
// 前方感測器固定朝前，看不到左右，所以沒有「左邊／右邊受阻」的條件；
// 前方受阻時只能原地轉一小段再看，circled 記錄是不是已經轉了一圈還找不到路。
struct AvoidState {
    bool f_block;      // 前方距離 < BLOCK_DIST（前方走不通）
    bool spin_ok;      // 可原地轉向（前後都不是 STOP）
    bool circled;      // 這次受阻已連續轉了 MAX_TURNS 次（約一圈）
    bool rear_clear;   // 後方可退 = RangeData.valid ∧ dist ≥ REAR_BLOCK_DIST
    uint16_t F;        // 前方距離
};

// A332 的輸出：避障動作
//   AV_FWD 前進、AV_TURN 原地轉向（方向由 G33 鎖定）、AV_BACK 後退、
//   AV_TRAPPED 受困（停車等待）、AV_WAIT 等新的前方讀值（剛轉完向，舊資料已不代表現在的方向）
enum AvoidAction : uint8_t { AV_FWD, AV_TURN, AV_BACK, AV_TRAPPED, AV_WAIT };

// A333 的輸出：避障建議（G33 → G3）
struct Advice {
    AvoidAction action;    // 建議的動作
    Dir dir;               // 對應的運動方向（AV_WAIT、AV_TRAPPED 為 STOP）
    uint16_t duration_ms;  // 動作持續時間；0 表示持續
    bool trapped;          // 是否受困（回報給手機顯示）
};

Advice avoid_advice();           // G33 目前的建議（唯讀，bench_a3 檢查轉向方向用）

// A341：依距離算危險等級
Hazard hazard_front(const RangeData &front);
Hazard hazard_rear(const RangeData &rear);
// 可否原地轉向（A331、A341 共用）
bool spin_clear(const RangeData &front, const RangeData &rear);
// A331：把前方、後方距離與已轉向次數整理成 AvoidState
AvoidState avoid_eval(const RangeData &front, const RangeData &rear, uint8_t turns);
// A332：從 AvoidState 選出動作（X330 的四個分支，互斥且完整）
AvoidAction avoid_choose(const AvoidState &s);
// A333：動作 → 建議（方向、持續時間、受困旗標）；turn_dir 是 G33 鎖定的轉向方向
Advice avoid_duration(AvoidAction a, Dir turn_dir);
// A321：手機的方向與速度 → 手動指令（速度超過 spd_max 時截斷）
MotionCmd manual_to_motion(Dir dir, uint8_t speed, uint8_t spd_max);
// A322：協助避障。手動按前進且協助開啟時，依建議改寫成轉向或停車
MotionCmd assist_apply(const MotionCmd &manual, const Advice &adv, Mode mode, bool assist);
// X33：自動模式把建議換成運動指令（套用自動模式的速度）
MotionCmd advice_to_cmd(const Advice &adv);
// A342：安全過濾。緊急停止中，或候選指令的方向不安全時，一律改成 STOP（最後一道防線）
MotionCmd motion_filter(const MotionCmd &cand, Hazard hz_f, Hazard hz_r, bool spin_ok, bool paused);
