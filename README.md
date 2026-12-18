# TOF 雷達避障＋手機遙控自走車

嵌入式系統設計期末專題。以 **ESP32-S3** 為主控，結合 **TOF 距離感測避障**、**手機網頁遙控**與**車尾防撞**，並依 **MIAT 方法論**完成階層式系統架構設計（IDEF0 功能架構＋Grafcet 離散事件建模）。

**開發環境：PlatformIO（不是 Arduino IDE）**。韌體在 VS Code 的 PlatformIO 擴充功能中開發、建置與燒錄。程式碼用的是 Arduino 框架（`setup()`／`loop()`，Arduino core 3.3.13），但專案無法直接用 Arduino IDE 開啟：

- 程式拆成多個 `.cpp`／`.h`（`src/`、`include/`），沒有 `.ino` 檔
- 7 個建置環境（實車 `esp32s3`、`wokwi`、5 個分模組測試 `bench_*`）都寫在 `platformio.ini`，分模組測試靠 `build_src_filter` 換掉 `main.cpp`
- 函式庫由 `lib_deps` 自動下載（`^` 版本範圍，主版本不會自動升級）；手機網頁 `web/index.html` 在編譯時以 `board_build.embed_txtfiles` 嵌入韌體
- 平台使用 pioarduino 維護的 `platform-espressif32`（Arduino core 3.x）

開啟與燒錄方式見下方[第一次使用](#第一次使用)。

> 目前進度：**實車測試已通過**。2026-12-17 前方感測器改為固定朝前（不再用伺服），2026-12-18 重新完成分模組測試（`bench_a1`、`bench_a6`）、輪子離地的整合測試與地面行駛測試。下一步是記錄實測數值並調整參數，之後在車頭左右兩端加裝朝斜前方的感測器。

## 功能

| 功能 | 說明 |
|------|------|
| TOF 距離感測 | 前後各一顆固定朝向的 VL53L0X，約 22 ms 更新一筆，取 3 筆中位數（2026-12-17 由伺服掃描改為固定朝前） |
| 手機遙控 | ESP32-S3 開 WiFi 熱點，手機瀏覽器開啟網頁，透過 WebSocket 控制前後左右（不需安裝 App） |
| 手動／自動雙模式 | 手動模式由手機操控；自動模式自行避障：前方受阻時原地轉一小段、等新讀值再看，直到前方暢通；轉了一圈仍受阻才確認後方再後退 |
| 手動協助避障 | 手動按住前進遇到障礙時自動轉向繞行，放開即停；可在手機上開關（預設開啟） |
| 車尾防撞 | 第二顆 VL53L0X 裝在車尾，後方 < 200 mm 禁止後退；後方感測器失效時只禁止後退 |
| 防撞保護 | 兩種模式都經過安全過濾：前方 < 300 mm 禁止前進；原地轉向前檢查車體轉動時會掃到的前方與後方間隙（車身兩側沒有感測器） |
| 斷線停車 | 放開按鈕立即停車；連線中斷 500 ms 自動停車 |
| 緊急停止 | 手機上的紅色「緊急停止」按鈕兩種模式都能按，車子立刻停住；按「恢復」才照原本的模式繼續（之後規劃加裝碰撞開關，撞到東西時自動緊急停止） |
| 雷達畫面 | 手機即時顯示前後距離（俯視圖，依危險等級上色）、目前模式與警告狀態 |

## 硬體

| 元件 | 用途 |
|------|------|
| ESP32-S3-DevKitC-1＋GPIO 擴充底板 | 主控、WiFi 熱點、網頁伺服器；擴充底板用來固定開發板與分接排針 |
| VL53L0X ×2 | TOF 雷射測距（I²C 共用，車頭、車尾各一顆，固定朝向） |
| L298N | 直流馬達驅動 |
| 2WD 底盤＋TT 減速馬達 | 車體與左右輪 |
| 2 節 18650 鋰電池（2S，7.4 V） | 電源 |
| 總開關＋3 A 保險絲 | 切斷全車電源；電芯無保護板，防止短路 |
| LM2596 降壓模組（5 V，≥ 2 A） | 供電給 ESP32-S3 |
| 手機 | 遙控介面（瀏覽器） |

腳位規劃、電源分配與機構配置見[系統架構設計.md 第 2 章](系統架構設計.md#2-實體架構)；實際組裝、接線表與上電測試見[組裝與接線步驟.md](組裝與接線步驟.md)。

## 系統架構

### 實體架構

![實體架構](系統架構圖/實體架構.png)

### 功能架構（IDEF0 第一層）

使用者指定的功能（前方距離感測、手機遙控、車尾防撞）對應 A1、A2、A6，另外拆出 A3～A5。這樣每個模組只有一個職責，資料單向流動，模組之間沒有回饋箭頭。

| 模組 | 名稱 | 職責 |
|------|------|------|
| A1 | 感測前方距離 | 讀取車頭感測器、判斷有效性、平滑成 `g_front` |
| A2 | 接收遠端操控 | 接收並驗證手機指令、監控連線，產生操控事件 |
| A3 | 決定運動指令 | 管理模式與協助開關、規劃避障動作（手動協助與自動模式共用）、過濾前後危險指令，輸出 `MotionCmd` |
| A4 | 驅動車輛運動 | 換向保護、設定方向與 PWM 速度 |
| A5 | 回報車輛狀態 | 彙整狀態並傳回手機，繪製雷達畫面 |
| A6 | 感測後方距離 | 讀取車尾感測器、判斷有效性、平滑成 `g_rear` |

![IDEF0 A0](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A0.png)

完整分解共三層、29 個最底層功能方塊，每個方塊都列出 ICOM（Input／Control／Output／Mechanism）。

### 架構圖一覽

| 類別 | 圖 |
|------|----|
| 實體架構 | [實體架構](系統架構圖/實體架構.png) |
| IDEF0 功能架構 | [A0](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A0.png)・[A1 感測前方距離](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A1.png)・[A2 接收遠端操控](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A2.png)・[A3 決定運動指令](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A3.png)・[A4 驅動車輛運動](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A4.png)・[A5 回報車輛狀態](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A5.png)・[A6 感測後方距離](系統架構圖/IDEF0%20功能模組架構圖/IDEF0%20A6.png) |
| Grafcet 離散事件模型 | [G0 主控](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G0.png)・[G1 感測](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G1.png)・[G2 遙控](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G2.png)・[G21 手機端](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G21.png)・[G3 決策](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G3.png)・[G33 避障規劃](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G33.png)・[G4 馬達](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G4.png)・[G5 狀態回報](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G5.png)・[G6 車尾感測](系統架構圖/Grafcet%20離散事件控制邏輯/Grafcet%20G6.png) |

## 設計文件

[系統架構設計.md](系統架構設計.md) 依 MIAT 工作流程排列：

| 章 | 內容 |
|----|------|
| 0 | 需求規格（任務、I/O、時序、安全、環境限制、參數預設值） |
| 1 | 功能原理：TOF 量測、前方距離量測、避障規劃、手動協助避障、前後防撞、車尾感測器、WebSocket 與斷線停車機制、參考報告的問題與改善 |
| 2 | 實體架構：電源分配、機構配置、腳位規劃 |
| 3 | 功能架構（結構）：IDEF0、ICOM 表、建模規則／介面一致性／低耦合檢核 |
| 4 | 功能—實體映射 |
| 5 | 功能方塊（FB）、介面結構、事件優先權、WebSocket JSON 協定 |
| 6 | 功能架構（行為）：9 張 Grafcet 的步驟—動作—轉移表 |
| 7 | 軟體合成規劃 |
| 8 | 驗證規劃：模型審查清單、Token 模擬情境、整合測試標準、模擬驗證結果、實車分模組測試 |

## 避障模擬器

[2D 模擬器/index.html](2D%20模擬器/index.html) 是俯視房間的 2D 模擬網頁，依設計文件的 G1／G6 量測、G33 避障、A34 安全過濾、G4 換向保護與第 0 章參數運作，用來驗證避障邏輯與參數（2026-12-17 改為前方固定朝前的版本）。

- **開啟方式**：在檔案總管對 `2D 模擬器/index.html` 按兩下，用瀏覽器開啟即可；不需要安裝、不需要伺服器、離線也能用（離線時字型改用系統字型）。
- **可以做的事**：切換 4 個場景（客廳、窄走廊死巷、U 型陷阱、空房間）、點畫面放／移除障礙物、自動／手動模式與協助避障、注入感測器故障、用拉桿調整 `V_MAX`、各距離門檻、`TURN_MS`、`MAX_TURNS` 與 `BACK_MS`。
- 伺服掃描版本的模擬器（含新舊設計比較）留在 Git 歷史中。
- 模擬結果見[系統架構設計.md 8.4 節](系統架構設計.md)。車體尺寸為估計值，也沒有模擬輪子打滑與表面反射率，實車仍要實測。

## 韌體

[firmware/](firmware/) 是 ESP32-S3 的 PlatformIO 專案，依設計文件第 7 章合成：每張 Grafcet 寫成 `grafcetN()`（只處理轉移）與 `actionN()`（執行 Action），FB 函式與第 5 章的表格同名。

| 檔案 | 內容 |
|------|------|
| `src/main.cpp` | `setup()`、`loop()`、G0 主控制器 |
| `src/tof.*` | 兩顆 VL53L0X 共用的 FB（A11／A61、A12／A62、A13／A63）、`tof_init_pair()` |
| `src/front.*` | G1（前方距離） |
| `src/rear.*` | G6（後方距離） |
| `src/remote.*` | G2 與 A221～A24、WiFi AP、網頁伺服器、WebSocket |
| `src/decision.*` | G3、G33 與 A31～A34 |
| `src/motion.*` | G4 與 A41～A43 |
| `src/report.*` | G5 與 A51～A53 |
| `src/types.h` | 介面結構體（5.1 節） |
| `include/config.h` | 第 0 章的參數與 2.4 節的腳位 |
| `web/index.html` | 手機網頁（G21、A211、A212、A54），編譯時嵌入韌體 |

### 第一次使用

1. 在 VS Code 用「File → Open Folder」開啟 **`firmware` 資料夾**（不是整個專案資料夾），PlatformIO 才會認得這個專案。第一次開啟會自動下載平台與函式庫，需要幾分鐘。
2. 把 `firmware/include/secrets.h.example` 複製一份，改名為 `secrets.h`，修改 WiFi 密碼（至少 8 碼）。`secrets.h` 已列在 `.gitignore`，不會被 commit。
3. 開發板用 USB 線接到標示 **USB-UART** 的 Type-C 孔（序列埠輸出走這個孔，不是 MCU USB）。開發板插在擴充底板上也插得進去，燒錄時不用拆下來；車上燒錄時先關總開關，只用 USB 供電。
4. 按 PlatformIO 工具列的 →（Upload）燒錄，再按插頭圖示（Serial Monitor）看輸出，鮑率 115200。
5. 手機連上 WiFi「TOF-Car」，開啟 `http://192.168.4.1/`。

### 編譯環境

- 平台使用 pioarduino 維護的 `platform-espressif32`，鎖定 55.03.313（Arduino core 3.3.13）。PlatformIO 官方的 espressif32 平台停在 Arduino core 2.x。
- `esp32s3` 環境：實車用，開發板模組是 ESP32-S3-WROOM-1-N16R8（模組上印「MCN16R8」），Flash 是 Quad、PSRAM 是 Octal，所以設定 `memory_type = qio_opi`、`flash_size = 16MB`；設錯會開機後不停重開。換成其他型號的開發板時要跟著改（例如 N32R8V 要用 `opi_opi`）。
- `wokwi` 環境：給 Wokwi 模擬器用的 4 MB Quad Flash 設定，WiFi 改連虛擬的 `Wokwi-GUEST`。
- 校正參數（PWM 上限 `PWM_MAX`、各距離門檻、`TURN_MS`、`MAX_TURNS`）都在 `include/config.h`。

### Wokwi 模擬

不接實體板子，把編譯好的韌體放進 Wokwi 模擬的 ESP32-S3 執行。電路在 `diagram.json`：

| 實際元件 | 模擬方式 |
|----------|----------|
| VL53L0X ×2 | 自製模擬晶片 `chips/vl53l0x.chip.c`（Wokwi 沒有這個零件）。模擬期間點選晶片可拖動距離滑桿 |
| L298N 與馬達 | 6 顆 LED：IN1～IN4 看方向，ENA／ENB 的亮度看 PWM（停止時 ENA／ENB 全亮、IN 全暗＝主動煞車） |
| BOOT 鍵 | 藍色按鈕（GPIO0），長按 1 秒重置 |

前後兩顆晶片都用 `frontMm` 滑桿設定距離。滑桿拉到 2000 代表量程內沒有目標，`fail` 設 1 模擬感測器不回應。晶片的 `SERVO` 腳是伺服掃描版本留下的，現在不接（移除要重新編譯 `.wasm`）。

使用步驟：

1. VS Code 安裝擴充功能「Wokwi Simulator」，F1 → `Wokwi: Request a new License` 取得授權。
2. 模擬晶片已編譯好（`chips/vl53l0x.chip.wasm`）。修改 `vl53l0x.chip.c` 後才需要重新編譯，要用 [wokwi-cli](https://github.com/wokwi/wokwi-cli)（第一次會自動下載 WASI-SDK）：

   ```powershell
   wokwi-cli chip compile chips/vl53l0x.chip.c -o chips/vl53l0x.chip.wasm
   ```

3. 編譯韌體的 `wokwi` 環境：PlatformIO 側邊欄 → `wokwi` → Build（或 `pio run -e wokwi`）。
4. F1 → `Wokwi: Start Simulator`。序列埠輸出顯示在 VS Code 的終端機。
5. 電腦瀏覽器開 `http://localhost:8180/` 操控（`wokwi.toml` 把這個埠轉到模擬 ESP32 的 80 埠）。

模擬不到的部分：馬達實際轉速與車體運動、I²C 線路雜訊、供電壓降、WiFi 實際延遲。這些仍要靠實車測試。

### 分模組測試（實車）

完整韌體開機時一定要讀到前方 VL53L0X，否則直接進入安全停止，其他模組都不會啟動。所以組裝時先用 `bench/` 底下的測試程式，一次只測一個模組（設計文件 8.5 節）。每個測試程式取代 `src/main.cpp`，只執行要測的 Grafcet，其餘模組照常編譯，測到的就是實車會執行的程式碼。

| 環境 | 測什麼 | 要接的硬體 | 序列埠指令 |
|------|--------|------------|------------|
| `bench_a3` | A3 決策（含 A12、A13／A63）的自我測試，印出 PASS／FAIL | 不用接 | `run` 重跑 |
| `bench_a4` | A4 馬達：方向、PWM 漸進、換向保護 | L298N、馬達（輪子離地、開電池） | `f`／`b`／`l`／`r` [速度]、`s`、`t` |
| `bench_a1` | A1 前方：I²C 位址、更新週期、平滑、`valid` | 前方 VL53L0X（USB 即可） | `v`、`i2c`、`r` |
| `bench_a6` | A6 車尾：XSHUT 錯開位址、更新週期、平滑 | 車尾（建議連同前方）VL53L0X | `v`、`i2c`、`r` |
| `bench_a2a5` | A2 遙控＋A5 回報：手機網頁、事件、斷線、緊急停止／恢復按鈕、距離畫面（假資料） | 只要 ESP32 | `trap`、`rx`、`fault` |

燒錄與開啟序列埠（以 `bench_a4` 為例）：

```powershell
~/.platformio/penv/Scripts/pio.exe run -e bench_a4 -t upload
```

```powershell
~/.platformio/penv/Scripts/pio.exe device monitor -e bench_a4
```

- 也可以在 PlatformIO 側邊欄展開對應的環境，按 Upload、Monitor。
- 序列埠監看視窗會顯示自己打的字（`monitor_echo = yes`），輸入指令後按 Enter。
- 開機訊息若沒看到，按開發板的 RST 鍵重新開機。
- 測完要換回完整韌體時，燒錄 `esp32s3` 環境。
- 順序與接線步驟對照見[組裝與接線步驟.md](組裝與接線步驟.md) 第 7 節。

## 專案結構

```text
.
├── README.md
├── 系統架構設計.md                  # 架構設計文件
├── 組裝與接線步驟.md                # 組裝、接線表、上電前檢查與分段測試
├── 系統架構圖/                      # 架構圖（PNG）
│   ├── 實體架構.png
│   ├── IDEF0 功能模組架構圖/        # A0～A6
│   └── Grafcet 離散事件控制邏輯/    # G0～G6、G21、G33
├── firmware/                        # ESP32-S3 韌體（PlatformIO 專案，用 VS Code 開這個資料夾）
│   ├── platformio.ini
│   ├── wokwi.toml、diagram.json     # Wokwi 模擬器設定與電路
│   ├── chips/                       # VL53L0X 模擬晶片
│   ├── include/                     # config.h、secrets.h.example
│   ├── src/                         # Grafcet 與 FB
│   ├── bench/                       # 實車分模組測試程式（取代 main.cpp）
│   └── web/index.html               # 手機網頁
├── 2D 模擬器/
│   └── index.html                   # 2D 避障模擬網頁（瀏覽器直接開啟）
└── images/                          # 元件照片
```

架構圖的 draw.io 原始檔（`系統架構圖.drawio`）不納入此 repository，只提供匯出的 PNG。

## 後續規劃

組裝、Wokwi 模擬、分模組測試與地面行駛測試都已完成（2026-12-18），接下來：

1. 記錄實測數值：車速、停車距離、每次轉向的角度、操控延遲（設計文件 8.3 節）
2. 依實測校正 `config.h`：`PWM_MAX`、`TURN_MS`／`MAX_TURNS`、前方讀值偏差（目前約比實際多 40 mm）、`SAFE_DIST`
3. 量實際車體尺寸與感測器位置，重算 `STOP_DIST`、`REAR_STOP_DIST`
4. 在車頭左右兩端各加一顆朝斜前方約 60° 的 VL53L0X，補足看不到左右的限制（先用模擬器比較 60°／90°）
5. 碰撞開關（撞到東西時自動緊急停止）：方案已整理，暫緩中
