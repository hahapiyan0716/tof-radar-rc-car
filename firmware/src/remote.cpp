#include "remote.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <WiFi.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "找不到 include/secrets.h：請把 include/secrets.h.example 複製一份並改名為 secrets.h，再修改密碼"
#endif

// 手機網頁（web/index.html）由 platformio.ini 的 board_build.embed_txtfiles 嵌入韌體
extern const uint8_t index_html_start[] asm("_binary_web_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_web_index_html_end");

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

// ---------------- A221 接收訊息封包 ----------------
// WebSocket callback 執行在 AsyncTCP 的工作中，只把封包放進 FreeRTOS Queue（3.8 節：唯一跨工作的資料路徑）

constexpr size_t RX_MAX_LEN = 96;   // 訊息長度上限
constexpr uint8_t RX_QUEUE_LEN = 8;

struct RxMsg {
    char text[RX_MAX_LEN];
    uint32_t ts;   // 到達時間
};

static QueueHandle_t rx_queue = nullptr;

static void on_ws_message(const uint8_t *data, size_t len) {
    if (len == 0 || len >= RX_MAX_LEN) return;   // 超過長度上限直接丟棄
    RxMsg m;
    memcpy(m.text, data, len);
    m.text[len] = '\0';
    m.ts = millis();
    if (xQueueSend(rx_queue, &m, 0) != pdTRUE) {
        RxMsg old;
        xQueueReceive(rx_queue, &old, 0);   // 佇列滿時丟棄最舊的訊息
        xQueueSend(rx_queue, &m, 0);
    }
}

static void on_ws_event(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType type, void *arg,
                        uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("[ws] 用戶端 %lu 連線\r\n", (unsigned long)client->id());
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[ws] 用戶端 %lu 離線\r\n", (unsigned long)client->id());
    } else if (type == WS_EVT_DATA) {
        AwsFrameInfo *info = (AwsFrameInfo *)arg;
        // 只接受單一 frame 的完整文字訊息
        if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            on_ws_message(data, len);
        }
    }
}

void remote_begin() {
    static bool started = false;
    if (started) return;
    started = true;

    rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(RxMsg));

#ifdef SIM_WOKWI
    // Wokwi 模擬器：連到虛擬的 Wokwi-GUEST，再由 wokwi.toml 轉送到電腦的 localhost
    WiFi.mode(WIFI_STA);
    WiFi.begin("Wokwi-GUEST", "", 6);
    Serial.println("[wifi] 模擬模式：連線到 Wokwi-GUEST");
#else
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
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
        size_t len = index_html_end - index_html_start - 1;   // embed_txtfiles 會在結尾多放一個 '\0'
        req->send(200, "text/html; charset=utf-8", index_html_start, len);
    });
    server.onNotFound([](AsyncWebServerRequest *req) { req->send(404, "text/plain", "not found"); });
    server.begin();
}

size_t remote_client_count() { return ws.count(); }

bool remote_send_all(const char *buf, size_t len) {
    if (ws.count() == 0) return false;   // 無連線時不動作（A53）
    ws.textAll(buf, len);
    return true;
}

void remote_housekeeping() { ws.cleanupClients(2); }

// ---------------- 操控事件佇列（G2 → G3，同一個 loop() 中） ----------------

constexpr uint8_t EVQ_LEN = 8;
static RemoteEvent evq[EVQ_LEN];
static uint8_t evq_head, evq_count;

static bool evq_push(const RemoteEvent &e) {
    if (evq_count == EVQ_LEN) {
        if (e.type != EVT_STOP) return false;   // 佇列滿：STOP 事件優先寫入（擠掉最舊的）
        evq_head = (evq_head + 1) % EVQ_LEN;
        evq_count--;
    }
    evq[(evq_head + evq_count) % EVQ_LEN] = e;
    evq_count++;
    return true;
}

bool remote_pop_event(RemoteEvent &e) {
    if (evq_count == 0) return false;
    e = evq[evq_head];
    evq_head = (evq_head + 1) % EVQ_LEN;
    evq_count--;
    return true;
}

// ---------------- A222～A24（純計算） ----------------

enum ParseKind : uint8_t { PK_ERR, PK_DRIVE, PK_MODE, PK_ASSIST, PK_HB };

struct CmdFields {
    ParseKind kind;
    char dir;
    int spd;
    char mode[8];
    bool on;
};

// A222：解析 JSON（5.4 節）
static CmdFields msg_parse(const char *text) {
    CmdFields f{PK_ERR, 0, -1, "", false};
    JsonDocument doc;
    if (deserializeJson(doc, text)) return f;   // PARSE_ERR
    const char *t = doc["t"];
    if (!t) return f;
    if (strcmp(t, "drive") == 0) {
        const char *d = doc["dir"];
        if (!d || !doc["spd"].is<int>()) return f;
        f.kind = PK_DRIVE;
        f.dir = d[0];
        f.spd = doc["spd"].as<int>();
    } else if (strcmp(t, "mode") == 0) {
        const char *m = doc["m"];
        if (!m) return f;
        f.kind = PK_MODE;
        strlcpy(f.mode, m, sizeof(f.mode));
    } else if (strcmp(t, "assist") == 0) {
        if (!doc["on"].is<bool>()) return f;
        f.kind = PK_ASSIST;
        f.on = doc["on"].as<bool>();
    } else if (strcmp(t, "hb") == 0) {
        f.kind = PK_HB;
    }
    return f;
}

// A223：方向 ∈ F/B/L/R/S、速度 0～255、模式 ∈ MANUAL/AUTO
static bool cmd_validate(const CmdFields &f) {
    switch (f.kind) {
    case PK_DRIVE:
        return strchr("FBLRS", f.dir) != nullptr && f.dir != '\0' && f.spd >= 0 && f.spd <= 255;
    case PK_MODE:
        return strcmp(f.mode, "MANUAL") == 0 || strcmp(f.mode, "AUTO") == 0;
    case PK_ASSIST:
    case PK_HB:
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

static Dir dir_from_char(char c) {
    switch (c) {
    case 'F': return DIR_FWD;
    case 'B': return DIR_BACK;
    case 'L': return DIR_LEFT;
    case 'R': return DIR_RIGHT;
    default: return DIR_STOP;
    }
}

// A24：合法指令 → 操控事件（優先權見 5.3 節：模式 P3、行駛 P4）
static bool event_make(const CmdFields &f, uint32_t ts, RemoteEvent &e) {
    e = RemoteEvent{};
    e.ts = ts;
    switch (f.kind) {
    case PK_DRIVE:
        e.type = EVT_DRIVE;
        e.priority = 4;
        e.dir = dir_from_char(f.dir);
        e.speed = (uint8_t)f.spd;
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
    default:
        return false;   // 心跳只更新到達時間，不產生事件
    }
}

static RemoteEvent event_make_stop(uint32_t ts) {
    RemoteEvent e{};
    e.type = EVT_STOP;
    e.ts = ts;
    e.priority = 2;
    return e;
}

// ---------------- G2 接收遠端操控（6.4 節） ----------------

static bool X20, X21, X22, X23, X24;
static uint32_t last_rx;
static CmdFields fields;
static uint32_t msg_ts;
static uint32_t lost_gap_ms;   // 判定斷線時距上一則訊息的時間（除錯用）
// 轉移條件
static bool client_connected, link_lost, msg_arrived, event_queued, cmd_valid, cmd_invalid;

static void go(bool &from, bool &to) {
    from = false;
    to = true;
    client_connected = link_lost = msg_arrived = event_queued = cmd_valid = cmd_invalid = false;
}

void remote_reset() {
    X20 = true;
    X21 = X22 = X23 = X24 = false;
    client_connected = link_lost = msg_arrived = event_queued = cmd_valid = cmd_invalid = false;
    evq_head = evq_count = 0;
    if (rx_queue) xQueueReset(rx_queue);
}

void grafcet2(uint32_t) {
    if (X20 && client_connected) go(X20, X21);
    else if (X21 && link_lost) go(X21, X22);   // 斷線優先於新訊息
    else if (X21 && msg_arrived && !link_lost) go(X21, X23);
    else if (X22 && event_queued) go(X22, X20);
    else if (X23 && cmd_valid) go(X23, X24);
    else if (X23 && cmd_invalid) go(X23, X21);
    else if (X24 && event_queued) go(X24, X21);
}

void action2(uint32_t now) {
    RxMsg m;
    if (X20) {
        // client_connected = 在 X20 期間收到任一訊息（不取出，交給 X23 處理）
        if (xQueuePeek(rx_queue, &m, 0) == pdTRUE) {
            last_rx = m.ts;
            client_connected = true;
        }
    }
    if (X21) {
        bool pending = xQueuePeek(rx_queue, &m, 0) == pdTRUE;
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
        if (xQueueReceive(rx_queue, &m, 0) == pdTRUE) {
            last_rx = m.ts;
            msg_ts = m.ts;
            fields = msg_parse(m.text);
            if (cmd_validate(fields)) cmd_valid = true;
            else cmd_invalid = true;
        } else {
            cmd_invalid = true;
        }
    }
    if (X24 && !event_queued) {   // A24
        RemoteEvent e;
        if (event_make(fields, msg_ts, e)) evq_push(e);
        event_queued = true;
    }
}

uint8_t remote_step() {
    if (X20) return 20;
    if (X21) return 21;
    if (X22) return 22;
    if (X23) return 23;
    return 24;
}
