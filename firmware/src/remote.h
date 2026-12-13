// ============================================================================
// remote.h — A2 接收遠端操控（車端）：G2 與 A221～A24 的 FB，以及 WiFi AP、網頁伺服器
//
// 資料流：
//   手機網頁 ──WebSocket──> on_ws_event()（AsyncTCP 的工作，另一個執行緒）
//     ──FreeRTOS Queue──> G2（在 loop() 內）解析、檢查 ──操控事件佇列──> G3
// 回報方向：A5 呼叫 remote_send_all() 把 JSON 廣播給所有連線的手機。
// ============================================================================
#pragma once
#include <stddef.h>   // size_t

#include "types.h"

void remote_begin();                         // G0 X0：啟動 WiFi AP、HTTP、WebSocket（只執行一次）
void remote_reset();                         // G0 X0：G2 回到初始步驟、清空事件
void grafcet2(uint32_t now);                 // G2 轉移條件判斷
void action2(uint32_t now);                  // G2 各步驟的動作
uint8_t remote_step();                       // G2 目前步驟（20～24），除錯用

bool remote_pop_event(RemoteEvent &e);       // 取出一個操控事件；佇列空時回傳 false。讀取者：A3（G3）
size_t remote_client_count();                // 目前連線的 WebSocket 用戶端數量
bool remote_send_all(const char *buf, size_t len);   // A53 的 Mechanism：廣播文字訊息；沒有連線時回傳 false
void remote_housekeeping();                  // 清理已斷線的 WebSocket 用戶端（釋放記憶體）
