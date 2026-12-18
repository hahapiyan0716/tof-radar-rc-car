// ============================================================================
// remote.cpp — A2 接收遠端操控（車端）：G2、A221～A24、WiFi AP 與網頁伺服器
//
// 兩個執行緒之間的資料傳遞：
//   AsyncTCP 工作（收 WebSocket）──FreeRTOS Queue（rx_queue）──> loop()（G2）
//   WebSocket callback 不在 loop() 裡執行，所以不能直接改 G2 的變數，
//   只把原始文字放進執行緒安全的 Queue，由 G2 在 loop() 中取出處理。
//
// G2 的步驟：
//   X20 等待連線 ──收到第一則訊息──> X21 等待訊息
//   X21 ──超過 500 ms 沒有訊息──> X22 產生 STOP 事件 ──> X20
//   X21 ──有新訊息──> X23 解析並檢查 ──合法──> X24 產生操控事件 ──> X21
//                                    └─不合法──> X21（丟棄）
//
// 手機送來的訊息格式（5.4 節，JSON）：
//   {"t":"drive","dir":"F","spd":200}   行駛（dir：F/B/L/R/S）
//   {"t":"mode","m":"AUTO"}             切換模式（MANUAL/AUTO）
//   {"t":"assist","on":true}            協助避障開關
//   {"t":"estop"}                       緊急停止（兩種模式都停車，按「恢復」才解除）
//   {"t":"resume"}                      恢復（解除緊急停止，照原本的模式繼續）
//   {"t":"hb"}                          心跳（每 200 ms，只用來判斷連線還在）
// ============================================================================
#include "remote.h"

#include <Arduino.h>
#include <ArduinoJson.h>         // 解析 JSON
#include <AsyncTCP.h>            // ESPAsyncWebServer 底層的非同步 TCP
#include <ESPAsyncWebServer.h>   // HTTP 伺服器與 WebSocket
#include <WiFi.h>

// WiFi 名稱與密碼放在 secrets.h（不 commit）。找不到時直接讓編譯失敗並說明原因
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "找不到 include/secrets.h：請把 include/secrets.h.example 複製一份並改名為 secrets.h，再修改密碼"
#endif

// 手機網頁（web/index.html）由 platformio.ini 的 board_build.embed_txtfiles 嵌入韌體
// 連結器會自動產生這兩個符號，分別指向檔案內容的開頭與結尾
extern const uint8_t index_html_start[] asm("_binary_web_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_web_index_html_end");

static AsyncWebServer server(80);   // HTTP 伺服器，port 80
static AsyncWebSocket ws("/ws");    // WebSocket 端點：ws://<車子 IP>/ws

// ---------------- A221 接收訊息封包 ----------------
// WebSocket callback 執行在 AsyncTCP 的工作中，只把封包放進 FreeRTOS Queue（3.8 節：唯一跨工作的資料路徑）

constexpr size_t RX_MAX_LEN = 96;   // 訊息長度上限（drive 訊息約 33 字元，留餘裕）
constexpr uint8_t RX_QUEUE_LEN = 8; // Queue 最多暫存 8 則

// Queue 中的一則訊息：固定長度的字串 + 到達時間（Queue 會整塊複製，不能放指標）
struct RxMsg {
    char text[RX_MAX_LEN];
    uint32_t ts;   // 到達時間
};

static QueueHandle_t rx_queue = nullptr;

// 在 AsyncTCP 工作中執行：把一則文字訊息放進 Queue
static void on_ws_message(const uint8_t *data, size_t len) {
    if (len == 0 || len >= RX_MAX_LEN) return;   // 超過長度上限直接丟棄
    RxMsg m;
    memcpy(m.text, data, len);
    m.text[len] = '\0';   // WebSocket 資料沒有結尾的 '\0'，自己補上才能當字串用
    m.ts = millis();
    if (xQueueSend(rx_queue, &m, 0) != pdTRUE) {   // 0 = 不等待
        RxMsg old;
        xQueueReceive(rx_queue, &old, 0);   // 佇列滿時丟棄最舊的訊息（最新的指令比較重要）
        xQueueSend(rx_queue, &m, 0);
    }
}

// WebSocket 事件處理（連線、離線、收到資料）
static void on_ws_event(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType type, void *arg,
                        uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("[ws] 用戶端 %lu 連線\r\n", (unsigned long)client->id());
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[ws] 用戶端 %lu 離線\r\n", (unsigned long)client->id());
    } else if (type == WS_EVT_DATA) {
        AwsFrameInfo *info = (AwsFrameInfo *)arg;
        // 只接受單一 frame 的完整文字訊息（分段傳送的大訊息不處理）
        if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            on_ws_message(data, len);
        }
    }
}

// 啟動 WiFi、HTTP 與 WebSocket（整個開機只做一次）
void remote_begin() {
    static bool started = false;   // 從 X7 重置回 X0 時不重複啟動
    if (started) return;
    started = true;

    rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(RxMsg));

#ifdef SIM_WOKWI
    // Wokwi 模擬器：連到虛擬的 Wokwi-GUEST，再由 wokwi.toml 轉送到電腦的 localhost
    WiFi.mode(WIFI_STA);
    WiFi.begin("Wokwi-GUEST", "", 6);   // 頻道 6：Wokwi 建議指定，連線較快
    Serial.println("[wifi] 模擬模式：連線到 Wokwi-GUEST");
#else
    // 實車：ESP32 自己當 WiFi 基地台（AP），手機直接連上，不需要路由器
    WiFi.mode(WIFI_AP);
    if (WiFi.softAP(AP_SSID, AP_PASS)) {
        Serial.printf("[wifi] AP「%s」已啟動，手機連線後開啟 http://%s/\r\n", AP_SSID,
                      WiFi.softAPIP().toString().c_str());
    } else {
        Serial.println("[wifi] AP 啟動失敗（密碼至少 8 碼）");
    }
#endif
    WiFi.setSleep(false);   // 關閉省電模式，降低操控延遲

    ws.onEvent(on_ws_event);
    server.addHandler(&ws);
    // GET / → 回傳嵌入的手機網頁
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
        size_t len = index_html_end - index_html_start - 1;   // embed_txtfiles 會在結尾多放一個 '\0'
        req->send(200, "text/html; charset=utf-8", index_html_start, len);
    });
    server.onNotFound([](AsyncWebServerRequest *req) { req->send(404, "text/plain", "not found"); });
    server.begin();
}

size_t remote_client_count() { return ws.count(); }

// 廣播給所有連線中的手機
bool remote_send_all(const char *buf, size_t len) {
    if (ws.count() == 0) return false;   // 無連線時不動作（A53）
    ws.textAll(buf, len);
    return true;
}

// 清理已斷線的用戶端，最多保留 2 個連線（超過時關掉最舊的）
void remote_housekeeping() { ws.cleanupClients(2); }

// ---------------- 操控事件佇列（G2 → G3，同一個 loop() 中） ----------------
// G2 與 G3 都在 loop() 裡執行，不跨執行緒，所以用簡單的環狀陣列即可，不需要 FreeRTOS Queue。

constexpr uint8_t EVQ_LEN = 8;
static RemoteEvent evq[EVQ_LEN];
static uint8_t evq_head, evq_count;   // head = 最舊一筆的位置，count = 目前筆數

// 放入一個事件；佇列滿時只有 STOP 與緊急停止能擠掉最舊的事件（安全相關，不能丟）
static bool evq_push(const RemoteEvent &e) {
    if (evq_count == EVQ_LEN) {
        if (e.type != EVT_STOP && e.type != EVT_ESTOP) return false;   // 佇列滿：安全事件優先寫入（擠掉最舊的）
        evq_head = (evq_head + 1) % EVQ_LEN;
        evq_count--;
    }
    evq[(evq_head + evq_count) % EVQ_LEN] = e;   // 寫在最後一筆的下一格
    evq_count++;
    return true;
}

// 取出最舊的一個事件（先進先出）
bool remote_pop_event(RemoteEvent &e) {
    if (evq_count == 0) return false;
    e = evq[evq_head];
    evq_head = (evq_head + 1) % EVQ_LEN;
    evq_count--;
    return true;
}

// ---------------- A222～A24（純計算） ----------------

// 解析結果的種類：錯誤、行駛、模式、協助、心跳、緊急停止、恢復
enum ParseKind : uint8_t { PK_ERR, PK_DRIVE, PK_MODE, PK_ASSIST, PK_HB, PK_ESTOP, PK_RESUME };

// A222 的輸出：從 JSON 取出的欄位（依 kind 決定哪些有意義）
struct CmdFields {
    ParseKind kind;
    char dir;       // 'F'/'B'/'L'/'R'/'S'
    int spd;        // 用 int 而不是 uint8_t：才能檢查出負數或 > 255 的非法值
    char mode[8];   // "MANUAL" 或 "AUTO"
    bool on;        // 協助開關
};

// A222：解析 JSON（5.4 節）。格式不對或缺欄位時回傳 kind = PK_ERR
static CmdFields msg_parse(const char *text) {
    CmdFields f{PK_ERR, 0, -1, "", false};
    JsonDocument doc;
    if (deserializeJson(doc, text)) return f;   // PARSE_ERR（回傳值非 0 代表錯誤）
    const char *t = doc["t"];                   // 訊息種類；沒有這個欄位時為 nullptr
    if (!t) return f;
    if (strcmp(t, "drive") == 0) {
        const char *d = doc["dir"];
        if (!d || !doc["spd"].is<int>()) return f;
        f.kind = PK_DRIVE;
        f.dir = d[0];   // 只取第一個字元
        f.spd = doc["spd"].as<int>();
    } else if (strcmp(t, "mode") == 0) {
        const char *m = doc["m"];
        if (!m) return f;
        f.kind = PK_MODE;
        strlcpy(f.mode, m, sizeof(f.mode));   // strlcpy 保證不會超出陣列並補 '\0'
    } else if (strcmp(t, "assist") == 0) {
        if (!doc["on"].is<bool>()) return f;
        f.kind = PK_ASSIST;
        f.on = doc["on"].as<bool>();
    } else if (strcmp(t, "hb") == 0) {
        f.kind = PK_HB;
    } else if (strcmp(t, "estop") == 0) {
        f.kind = PK_ESTOP;
    } else if (strcmp(t, "resume") == 0) {
        f.kind = PK_RESUME;
    }
    return f;   // 其他未知的 t 維持 PK_ERR
}

// A223：方向 ∈ F/B/L/R/S、速度 0～255、模式 ∈ MANUAL/AUTO
static bool cmd_validate(const CmdFields &f) {
    switch (f.kind) {
    case PK_DRIVE:
        // strchr 會把 '\0' 當成字串結尾而找到，所以要另外排除 dir == '\0'
        return strchr("FBLRS", f.dir) != nullptr && f.dir != '\0' && f.spd >= 0 && f.spd <= 255;
    case PK_MODE:
        return strcmp(f.mode, "MANUAL") == 0 || strcmp(f.mode, "AUTO") == 0;
    case PK_ASSIST:
    case PK_HB:
    case PK_ESTOP:
    case PK_RESUME:
        return true;
    default:
        return false;
    }
}

// A23：逾時 500 ms → LINK_LOST
// last_rx 是 AsyncTCP 工作（另一個執行緒）收到訊息時的 millis()，可能比 loop() 開頭取的 now 還晚。
// 用無號相減時，now - last_rx = -1 會變成 4294967295 而誤判斷線，所以轉成有號再比較。
static bool link_lost_check(uint32_t now, uint32_t last_rx) {
    return (int32_t)(now - last_rx) >= (int32_t)LINK_TIMEOUT_MS;
}

// 方向字元 → Dir；不認得的一律當停止
static Dir dir_from_char(char c) {
    switch (c) {
    case 'F': return DIR_FWD;
    case 'B': return DIR_BACK;
    case 'L': return DIR_LEFT;
    case 'R': return DIR_RIGHT;
    default: return DIR_STOP;
    }
}

// A24：合法指令 → 操控事件（優先權見 5.3 節：緊急停止 P2、模式與恢復 P3、行駛 P4）
// 回傳 false 表示這個指令不產生事件（心跳）
static bool event_make(const CmdFields &f, uint32_t ts, RemoteEvent &e) {
    e = RemoteEvent{};   // 先全部歸零
    e.ts = ts;
    switch (f.kind) {
    case PK_DRIVE:
        e.type = EVT_DRIVE;
        e.priority = 4;
        e.dir = dir_from_char(f.dir);
        e.speed = (uint8_t)f.spd;   // 已由 A223 確認在 0～255
        return true;
    case PK_MODE:
        e.type = EVT_MODE;
        e.priority = 3;
        e.mode = strcmp(f.mode, "AUTO") == 0 ? MODE_AUTO : MODE_MANUAL;
        return true;
    case PK_ASSIST:
        e.type = EVT_ASSIST;
        e.priority = 3;
        e.assist = f.on;
        return true;
    case PK_ESTOP:
        e.type = EVT_ESTOP;
        e.priority = 2;   // 與斷線 STOP 同級：安全相關
        return true;
    case PK_RESUME:
        e.type = EVT_RESUME;
        e.priority = 3;
        return true;
    default:
        return false;   // 心跳只更新到達時間，不產生事件
    }
}

// A24：斷線 → STOP 事件（優先權 P2，高於模式與行駛）
static RemoteEvent event_make_stop(uint32_t ts) {
    RemoteEvent e{};
    e.type = EVT_STOP;
    e.ts = ts;
    e.priority = 2;
    return e;
}

// ---------------- G2 接收遠端操控（6.4 節） ----------------

static bool X20, X21, X22, X23, X24;   // 步驟旗標
static uint32_t last_rx;       // 最後一則訊息的到達時間
static CmdFields fields;       // X23 解析的結果，X24 用來產生事件
static uint32_t msg_ts;        // X23 取出的訊息到達時間
static uint32_t lost_gap_ms;   // 判定斷線時距上一則訊息的時間（除錯用）
// 轉移條件（由 Action 設定，進入新步驟時清除）
static bool client_connected, link_lost, msg_arrived, event_queued, cmd_valid, cmd_invalid;

// G2 的步驟轉移：切換步驟旗標並清除所有轉移條件
static void go(bool &from, bool &to) {
    from = false;
    to = true;
    client_connected = link_lost = msg_arrived = event_queued = cmd_valid = cmd_invalid = false;
}

// 開機或重置時回到 X20，清空兩個佇列
void remote_reset() {
    X20 = true;
    X21 = X22 = X23 = X24 = false;
    client_connected = link_lost = msg_arrived = event_queued = cmd_valid = cmd_invalid = false;
    evq_head = evq_count = 0;
    if (rx_queue) xQueueReset(rx_queue);
}

// G2 的轉移
void grafcet2(uint32_t) {
    if (X20 && client_connected) go(X20, X21);
    else if (X21 && link_lost) go(X21, X22);   // 斷線優先於新訊息
    else if (X21 && msg_arrived && !link_lost) go(X21, X23);
    else if (X22 && event_queued) go(X22, X20);   // 斷線後回到等待連線
    else if (X23 && cmd_valid) go(X23, X24);
    else if (X23 && cmd_invalid) go(X23, X21);    // 不合法：丟棄，繼續等下一則
    else if (X24 && event_queued) go(X24, X21);
}

// G2 的動作
void action2(uint32_t now) {
    RxMsg m;
    if (X20) {
        // client_connected = 在 X20 期間收到任一訊息（不取出，交給 X23 處理）
        if (xQueuePeek(rx_queue, &m, 0) == pdTRUE) {   // Peek：只看不取
            last_rx = m.ts;
            client_connected = true;
        }
    }
    if (X21) {
        bool pending = xQueuePeek(rx_queue, &m, 0) == pdTRUE;
        // 以「最新的到達時間」判斷逾時：Queue 裡有更新的訊息時用它的時間
        uint32_t latest = pending && (int32_t)(m.ts - last_rx) > 0 ? m.ts : last_rx;
        link_lost = link_lost_check(now, latest);
        if (link_lost) lost_gap_ms = now - latest;
        msg_arrived = pending;
    }
    if (X22 && !event_queued) {   // A24 斷線 → STOP 事件
        evq_push(event_make_stop(now));
        Serial.printf("[remote] 連線逾時（%lu ms 沒有收到訊息），產生 STOP 事件\r\n", (unsigned long)lost_gap_ms);
        event_queued = true;
    }
    if (X23 && !cmd_valid && !cmd_invalid) {   // A221 → A222 → A223
        if (xQueueReceive(rx_queue, &m, 0) == pdTRUE) {   // 這次真的取出
            last_rx = m.ts;
            msg_ts = m.ts;
            fields = msg_parse(m.text);
            if (cmd_validate(fields)) cmd_valid = true;
            else cmd_invalid = true;
        } else {
            cmd_invalid = true;   // 理論上不會發生（X21 已確認有訊息），保險起見當成不合法
        }
    }
    if (X24 && !event_queued) {   // A24
        RemoteEvent e;
        if (event_make(fields, msg_ts, e)) evq_push(e);   // 心跳不產生事件
        event_queued = true;
    }
}

// 回傳 G2 目前的步驟編號（20～24）
uint8_t remote_step() {
    if (X20) return 20;
    if (X21) return 21;
    if (X22) return 22;
    if (X23) return 23;
    return 24;
}
