// A2 接收遠端操控（車端）：G2 與 A221～A24 的 FB，以及 WiFi AP、網頁伺服器
#pragma once
#include <stddef.h>

#include "types.h"

void remote_begin();                         // G0 X0：WiFi、HTTP、WebSocket（只執行一次）
void remote_reset();                         // G0 X0：G2 回到初始步驟、清空事件
void grafcet2(uint32_t now);
void action2(uint32_t now);
uint8_t remote_step();

bool remote_pop_event(RemoteEvent &e);       // 讀取者：A3（G3）
size_t remote_client_count();
bool remote_send_all(const char *buf, size_t len);   // A53 的 Mechanism（WebSocket 廣播）
void remote_housekeeping();                  // 清理已斷線的 WebSocket 用戶端
