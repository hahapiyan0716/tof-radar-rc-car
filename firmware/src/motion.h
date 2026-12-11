// A4 驅動車輛運動：G4 與 A41～A43 的 FB（唯一能碰馬達腳位的模組）
#pragma once
#include "types.h"

void motion_begin();          // G0 X0：設定腳位與 LEDC
void motion_halt();           // G0 X7：PWM 歸零、方向腳位歸零
void motion_reset();
void grafcet4(uint32_t now);
void action4(uint32_t now);
uint8_t motion_step();
uint8_t motion_pwm();         // 目前 PWM（除錯輸出；G6 也用它判斷車子是否停止）

bool reverse_guard(Dir prev, Dir next);                       // A41
void motor_set_dir(Dir dir);                                  // A42
uint8_t motor_ramp_pwm(uint8_t target, uint32_t now);         // A43
