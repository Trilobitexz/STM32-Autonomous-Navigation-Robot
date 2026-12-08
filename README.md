# STM32-Autonomous-Navigation-Robot

基於 **STM32F446RE** 微控制器與 **麥克納姆輪 (Mecanum Wheels)** 設計的全向移動自主導航自走車專題。系統整合 **雙環串級 PID 控制（外環循跡 PD + 內環四輪速度 PID）**、**編碼器里程閉迴圈避障**、**10 秒 Flash 遙測記錄與 USB 下載**，具備黑線追蹤與全向閃避能力。

---

## ✨ 核心功能特色 (Key Features)

* **雙環串級 PID 控制架構 (Cascaded PID @ 50Hz)**：
  * **外環（循跡位置 PD）**：將 5 路紅外線狀態轉換為連續偏移誤差（$-2.5 \sim +2.5$），支援脫線方向記憶搜尋，輸出左右輪目標差速（RPM）。
  * **內環（四輪轉速 PID）**：四顆輪子各自獨立閉迴圈控制，搭配積分抗飽和；微分作用於濾波後的實際 RPM，降低目標變化時的微分突波。
  * **動態時間基準補償 (`actual_dt`)**：於超音波測距後重新擷取 `HAL_GetTick()` 計算真實時間差，消除阻塞測距造成的轉速鋸齒雜訊。
* **麥克納姆輪編碼器精準避障**：
  * 使用 STM32F4 內建 **DWT 硬體微秒計數器** 驅動 HC-SR04（不佔用任何 Timer），採「連續 2 次低於門檻」防誤觸機制。
  * 觸發後依編碼器累積脈衝執行精準圈數繞行（左橫移 $\rightarrow$ 前進 $\rightarrow$ 右橫移尋線），並內建 4 秒防卡死超時保護。
* **板載按鈕測試控制**：
  * Nucleo 藍色按鈕 **B1 (`PC13`)**（約 30ms 穩定判斷）開始 10 秒循跡測試；測試中再次按下會立即停車並保留已記錄資料。
* **10 秒 PID 測試與 MATLAB 繪圖 (USART2)**：
  * 上電後先保持停止，確認 B1 已放開後才啟用按鈕；按下 B1 開始循跡測試，10 秒後自動停車。運行中再按 B1 可提早停止。
  * 韌體每 100ms 將循跡與四輪目標／實際 RPM 暫存於 RAM，停車後寫入 STM32 內部 Flash Sector 7。之後 MATLAB 透過 USB VCP 傳送 `DUMP` 下載資料、畫圖，並以 `ACK` 確認完成；資料保留在 MATLAB 工作區變數 `pidTelemetry`，不建立 CSV 檔。
  * Flash 記錄可在斷電後保留；下一次測試前須先成功下載並確認。USART2 設為 115200 bps，測試時不要連接 ZS-040 的 RXD/TXD。

---

## 🛠️ 硬體架構 (Hardware Architecture)

* **核心微控制器**：STM32 Nucleo-F446RE
* **底盤與傳動**：4 輪麥克納姆輪全向底盤 + 4 顆 TT 減速馬達（附 A/B 雙相霍爾編碼器，實測 $585\text{ pulses/rev}$）
* **馬達驅動模組**：L298N 雙 H 橋馬達驅動板 $\times 2$（四輪獨立正反轉與 PWM 調速）
* **環境感測器**：
  * **TCRT5000** 5 路紅外線循跡感測器模組
  * **HC-SR04** 超音波測距模組
* **人機與除錯介面**：板載藍色按鈕 B1 (`PC13`)、USART2 (ST-Link Virtual COM Port, 115200 bps)
* **供電系統**：雙節 18650 鋰電池串聯（7.4V ~ 8.4V）

---

## 🔌 硬體腳位與定時器配置 (Pinout & Timer Mapping)

| 功能模組 | STM32 周邊 / 腳位 | 說明 |
| :--- | :--- | :--- |
| **左前輪 FL 馬達** | 方向：`IN1=PC0`, `IN2=PC1`；PWM/EN：`PA11` (`TIM1_CH4`) | 韌體馬達 ID 1；L298N #1 前輪板，`OUT1`/`OUT2` 接馬達 |
| **右前輪 FR 馬達** | 方向：`IN3=PC2`, `IN4=PC3`；PWM/EN：`PA10` (`TIM1_CH3`) | 韌體馬達 ID 3；L298N #1 前輪板，`OUT3`/`OUT4` 接馬達 |
| **左後輪 RL 馬達** | 方向：`IN7=PB9`, `IN8=PB8`；PWM/EN：`PA8` (`TIM1_CH1`) | 韌體馬達 ID 2；L298N #2 後輪板，`OUT1`/`OUT2` 接馬達 |
| **右後輪 RR 馬達** | 方向：`IN5=PC9`, `IN6=PC8`；PWM/EN：`PA9` (`TIM1_CH2`) | 韌體馬達 ID 4；L298N #2 後輪板，`OUT3`/`OUT4` 接馬達 |
| **左前輪編碼器 (FL Encoder)** | `TIM2_CH1/CH2` (`PA15`, `PB3`) | 硬體 Encoder Mode（TI1 & TI2 四倍頻，`ENC_DIR_FL = -1`） |
| **左後輪編碼器 (RL Encoder)** | `TIM4_CH1/CH2` (`PB6`, `PB7`) | 硬體 Encoder Mode（TI1 & TI2 四倍頻，`ENC_DIR_RL = -1`） |
| **右前輪編碼器 (FR Encoder)** | `TIM5_CH1/CH2` (`PA0`, `PA1`) | 硬體 Encoder Mode（TI1 & TI2 四倍頻，`ENC_DIR_FR = 1`） |
| **右後輪編碼器 (RR Encoder)** | `TIM3_CH1/CH2` (`PA6`, `PA7`) | 硬體 Encoder Mode（TI1 & TI2 四倍頻，`ENC_DIR_RR = 1`） |
| **5 路循跡感測器 (TCRT5000)** | `PB13`, `PB14`, `PB15`, `PB1`, `PB2` | GPIO Input，依序對應 `L2 / L1 / M / R1 / R2` |
| **超音波感測器 (HC-SR04)** | `PC10` (Trig) / `PC11` (Echo) | 搭配 DWT 微秒計時器量測回波寬度（含 25ms 超時保護） |
| **測試開始 / 急停按鈕 (B1)** | `PC13` | Nucleo-F446RE 板載按鈕為高電位觸發；放開後按下開始 10 秒測試，運行中按下可提早停車 |
| **USART2 除錯／遙測** | `PA2` TX、`PA3` RX，115200 bps | Nucleo 的 ST-Link USB 虛擬序列埠供 MATLAB 下載已完成的 Flash 測試記錄 |
| **藍牙模組 (ZS-040)** | 暫不連接 | USB 遙測測試時，請拔除 ZS-040 的 `RXD`/`TXD`，避免與 ST-Link USB VCP 共用 USART2 訊號 |

表中的 `IN1`~`IN8` 是韌體使用的邏輯輸入名稱；後輪板的韌體名稱依輪子編號對應實際 L298N 端子，例如 RL 的 `IN7/IN8` 接後輪板的 `IN1/IN2`，RR 的 `IN5/IN6` 接後輪板的 `IN3/IN4`。

早期版本曾將 `PA4`~`PA7`、`PB1`、`PB2`、`PB13`、`PB14` 用於馬達控制；這些不是目前韌體的馬達方向輸出。現行配置中，`PA6`/`PA7` 是右後輪編碼器，`PA8`~`PA11` 是馬達 PWM，`PB1`、`PB2`、`PB13`、`PB14`、`PB15` 是循跡感測器輸入。USART2 的韌體鮑率為 115200 bps；USB MATLAB 測試時，電腦使用 Nucleo 的 ST-Link Virtual COM Port。

### L298N 實體配置與供電架構

兩片 L298N 依底盤前後分工。要使用 STM32 PWM 調速，兩片板上的 `ENA`、`ENB` 跳線帽都要移除，再將對應的 STM32 PWM 腳接到 `ENA`/`ENB`：

| 板卡 | 車輪 | L298N 控制端子 | STM32 腳位 | 馬達輸出端子 |
| :--- | :--- | :--- | :--- | :--- |
| L298N #1（前輪板） | 左前 FL | `ENA` / `IN1` / `IN2` | `PA11` / `PC0` / `PC1` | `OUT1` / `OUT2` |
| L298N #1（前輪板） | 右前 FR | `ENB` / `IN3` / `IN4` | `PA10` / `PC2` / `PC3` | `OUT3` / `OUT4` |
| L298N #2（後輪板） | 左後 RL | `ENA` / `IN1` / `IN2`（韌體邏輯名 `IN7`/`IN8`） | `PA8` / `PB9` / `PB8` | `OUT1` / `OUT2` |
| L298N #2（後輪板） | 右後 RR | `ENB` / `IN3` / `IN4`（韌體邏輯名 `IN5`/`IN6`） | `PA9` / `PC9` / `PC8` | `OUT3` / `OUT4` |

供電與接地依下列方式配置：

* **馬達電源**：2S 18650 電池組（標稱 7.4 V，充飽約 8.4 V）並聯供應兩片 L298N 的馬達電源端子（板上通常標示 `+12V`/`GND`）。確認電池極性後再上電。
* **Nucleo 與邏輯電源**：Nucleo 使用一個穩壓 5 V 來源，可選其中一片 L298N 的 5 V 穩壓輸出，或獨立降壓模組的 5 V 輸出；不要把兩片 L298N 的 5 V 輸出直接並聯。接入 Nucleo 前，依 Nucleo-F446RE 的供電方式與板上跳線說明選擇正確的 5 V 輸入點。
* **感測器電源**：TCRT5000 與 HC-SR04 使用主板引出的 5 V；四組霍爾編碼器使用主板引出的 3.3 V。確認各模組訊號輸出電壓符合 STM32 GPIO 的輸入規格。
* **共地**：電池負極、兩片 L298N 的 `GND`、Nucleo `GND`、感測器 `GND` 全部相連，讓 PWM、方向與感測訊號有共同電位參考。

若使用 Nucleo USB 同時連接電腦進行 MATLAB 遙測，依開發板供電說明避免 USB 5 V 與外部 5 V 電源互相回灌；馬達電源與邏輯供電仍須共地。

### 沒有 USB-TTL 時設定 HC-05

若 ZS-040 上的藍牙模組標示為 **HC-05**，可暫用 Nucleo 的 USB 虛擬序列埠做 AT 指令橋接：

1. 在 `Core/Src/main.c` 將 `ENABLE_HC05_AT_BRIDGE` 暫改為 `1`，Build 並燒錄。
2. 暫時把模組 UART 改接到 `PC12`（UART5_TX，Nucleo CN7 pin 3）→ 模組 `RXD`、`PD2`（UART5_RX，Nucleo CN7 pin 4）← 模組 `TXD`；保留模組電源與共地。這樣不會占用 `PC7`。
3. 按住模組按鈕重新上電進入 AT 模式。用 Tera Term 開啟 Nucleo 的 ST-Link Virtual COM Port，設 `38400, 8-N-1`，送出 `AT` 確認回覆 `OK`，再送 `AT+UART=115200,0,0`。
4. 把 `ENABLE_HC05_AT_BRIDGE` 改回 `0`，重新 Build 並燒錄；再把模組接回 `PA2`/`PA3`，之後以 MATLAB 藍牙 COM 埠接收遙測。

此橋接模式只用於設定 HC-05；若模組標示為 HC-06 或其他型號，AT 指令和模式可能不同。

---

## 📂 專案軟體架構 (Project Structure)

本專案採用模組化分層設計，將硬體驅動、演算法與主控決策清晰分離：

```text
STM32-Autonomous-Navigation-Robot/
├── Core/
│   ├── Inc/
│   │   ├── main.h          # 全域腳位與系統巨集定義
│   │   ├── motor.h         # 編碼器 PPR/極性參數、四輪速度 PID 與運動控制宣告
│   │   └── sensor.h        # DWT 計時、感測器讀取與通用 PID 控制器結構體宣告
│   └── Src/
│       ├── main.c          # 雙環 PID、10 秒按鈕測試、Flash 遙測記錄與 UART 下載
│       ├── motor.c         # L298N 驅動、四輪編碼器測速、速度 PID 控制實作
│       └── sensor.c        # DWT 微秒延遲、5 路誤差加權演算法、HC-SR04 測距與 PID 核心
├── matlab/
│   └── live_pid_plot.m     # 從 USB VCP 下載記錄到 MATLAB 工作區並繪圖
└── STM32-Autonomous-Navigation-Robot.ioc  # STM32CubeMX 硬體周邊配置檔
```

---

## ⚙️ 控制參數總覽 (Control Parameters)

| 控制迴圈 / 模組 | 現行參數設定 | 備註 |
| :--- | :--- | :--- |
| **直行基準轉速 (`BASE_RPM`)** | `150.0 RPM` | 避障轉速 `AVOID_RPM = 75.0 RPM`；一般循跡目標為 `BASE_RPM ± turn_rpm`，目前未另設輪速目標上限；依 `turn_rpm` 的 ±120 RPM 限幅，理論目標範圍為 30–270 RPM |
| **外環循跡 PID (`line_pid`)** | `Kp = 40.0`, `Ki = 0.5`, `Kd = 1.0` | 輸出限幅 `±120 RPM`；需用新一輪記錄確認直線修正幅度 |
| **內環轉速 PID (`wheel_pid[4]`)** | 基準 `Kp = 4.0`, `Ki = 6.5`, `Kd = 0.02`；目前各輪倍率：`Kp=2.0`, `Ki=1.0`, `Kd=0.5` | D 項以實際 RPM 微分，含積分抗飽和與約 40 ms 轉速低通濾波 |
| **避障觸發與繞行圈數** | 距離 `< 18.0 cm` (連續 2 次) | 左移 `1.2` 圈 $\rightarrow$ 前進 `1.8` 圈 $\rightarrow$ 右移尋線上限 `2.2` 圈 |

---

## 🚀 開發環境與建置步驟 (Getting Started)

1. **開發工具**：STM32CubeIDE（需安裝 `STM32Cube MCU Package for STM32F4 series` 韌體包）與支援 `serialport` 的 MATLAB（R2019b 或更新版本）。
2. **匯入專案**：
   * 執行 `git clone https://github.com/Trilobitexz/STM32-Autonomous-Navigation-Robot.git` 下載專案。
   * 開啟 STM32CubeIDE，選擇 **File -> Import -> General -> Existing Projects into Workspace** 匯入資料夾。
3. **編碼設定**：於專案上按右鍵選擇 **Properties -> Resource**，將 **Text file encoding** 設為 `UTF-8` 以避免中文註解亂碼。
4. **編譯與燒錄**：點擊 **Build** 確認 `0 Errors`，透過 USB 連接 Nucleo-F446RE 開發板並點擊 **Run / Debug** 完成燒錄。
5. **USB 序列埠**：以 USB 連接 Nucleo-F446RE，在裝置管理員確認 ST-Link Virtual COM Port 的 COM 編號（本範例為 `COM3`）。韌體 USART2 鮑率為 `115200 bps`。

### 10 秒測試與 MATLAB PID 繪圖

1. 先 Build 並燒錄韌體。測試時拔除 ZS-040 的 `RXD`/`TXD`，避免共用 USART2。運行期間 Nucleo 必須持續有電；可先保持 USB 連接。
2. 將車放在循跡路線起點並清出前方空間。確認 B1 已放開，再按一下板載藍色 B1；車會運行 10 秒後自動停車，運行中再按 B1 可提早停車。
3. 車停下後，韌體會把記錄寫入 Flash；此時可拔除 USB，之後再接回電腦下載。確認 `matlab/live_pid_plot.m` 的 `portName`（預設 `COM3`），執行 `live_pid_plot`。
4. MATLAB 會送出 `DUMP` 下載 STM32 內部 Flash 的記錄，產生循跡誤差圖、四輪目標／實際轉速圖及 MAE/RMSE 摘要。資料放在 MATLAB 工作區的 `pidTelemetry` 變數，不會寫入 CSV 檔。

每次記錄約 100 筆、間隔 100ms。若要在 USB 拔除期間運行，Nucleo 仍需由另一個合規電源供電；單獨拔掉唯一的 USB 電源，車不會運作。STM32F446RE 的最後一個 128 KB Flash Sector 專供遙測記錄使用，linker 已將程式可用區限制在前 384 KB。MATLAB 收到完整記錄並回傳 `ACK` 後，STM32 才清除記錄並允許下一次 B1 測試。

---

## 📌 開發進度 (Roadmap)

* [x] 完成 STM32F446RE 腳位規劃與模組化程式架構（`main` / `motor` / `sensor`）
* [x] 完成兩組 L298N 與麥克納姆輪四輪獨立運動控制與腳位配對校正
* [x] 完成四輪硬體 Timer Encoder Mode 測速與左右極性統一（`585 pulses/rev`）
* [x] 實作雙環串級 PID（外環循跡 PD + 內環四輪速度 PID）
* [x] 修復超音波阻塞造成的 `dt` 時間基準誤差，實現平滑轉速收斂
* [x] 整合編碼器圈數精準避障程序與 4 秒防卡死保護
* [x] 整合板載藍色按鈕 (`PC13`) 啟動 10 秒測試與運行中急停
* [x] 加入 USART2 Flash 遙測下載與 MATLAB 離線 PID 繪圖
* [x] 完成基本循跡與正常行駛
* [ ] 實機確認 Nucleo USB VCP (COM3, 115200 bps) 與 MATLAB 遙測接收
* [ ] 完成實際場地 TCRT5000 離地高度與可變電阻黑白門檻校準
* [ ] 落地實測全賽道高速循跡與動態避障微調
