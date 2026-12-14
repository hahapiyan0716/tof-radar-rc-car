// ============================================================================
// motion.h — A4 驅動車輛運動：G4 與 A41～A43 的 FB
//
// 這是唯一能碰馬達腳位（L298N 的 ENA/ENB/IN1～IN4）的模組。
// 輸入：g_cmd（A3 發布的運動指令）
// 輸出：L298N 的方向腳位與 PWM
//
// G4 只有三個步驟：
//   X40 停止（主動煞車）→ X41 換向保護（必要時先煞車 100 ms，起步前放開煞車 2 ms）→ X42 輸出方向與 PWM（漸進加速）
// ============================================================================
#pragma once
#include "types.h"

void motion_begin();          // G0 X0：設定方向腳位為輸出、ENA/ENB 綁定 LEDC 通道，並立即停止
void motion_halt();           // G0 X7、X40、X41：主動煞車（方向腳位全部歸零、ENA／ENB = BRAKE_DUTY）
void motion_reset();          // G0 X0：G4 回到 X40
void grafcet4(uint32_t now);  // G4 轉移條件判斷
void action4(uint32_t now);   // G4 各步驟的動作
uint8_t motion_step();        // G4 目前步驟（40～42），除錯用
uint8_t motion_pwm();         // 目前實際輸出的 PWM（除錯輸出；G6 也用它判斷車子是否停止）

bool reverse_guard(Dir prev, Dir next);                       // A41：從 prev 換到 next 是否需要換向保護
void motor_set_dir(Dir dir);                                  // A42：依真值表設定 IN1～IN4
uint8_t motor_ramp_pwm(uint8_t target, uint32_t now);         // A43：PWM 漸進到 target，回傳實際 duty
