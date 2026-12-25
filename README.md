# STM32-Autonomous-Navigation-Robot

基於 **STM32F446RE** 微控制器與 **麥克納姆輪 (Mecanum Wheels)** 設計的全向移動自主導航自走車專題。系統整合 **雙環串級 PID 控制（循跡外環 PID + 四輪速度內環 PID）**、**超音波觸發的定時繞行避障**、**30 秒 Flash 遙測記錄與 USB 下載**，具備黑線追蹤與全向閃避能力。

---

## ✨ 核心功能特色 (Key Features)

* **雙環串級 PID 控制架構 (Cascaded PID @ 50Hz)**：
  * **外環（循跡 PID）**：將 5 路紅外線狀態轉換為連續偏移誤差（$-2.5 \sim +2.5$），支援脫線方向記憶搜尋，輸出左右輪目標差速（RPM）。D 項對誤差微分後使用一階指數低通濾波，時間常數固定為 40 ms；P、I 項及內環輪速 PID 不受這次修改影響。第一筆誤差只初始化微分狀態，避免從零值產生微分突波。一般循跡時輸出會記為 `line_pid_output`；轉彎、脫線恢復及避障則另以控制模式和 `turn_command_rpm` 表示。
  * **內環（四輪轉速 PID）**：四顆輪子各自獨立閉迴圈控制，搭配積分抗飽和；微分作用於濾波後的實際 RPM，降低目標變化時的微分突波。
  * **動態時間基準補償 (`actual_dt`)**：於超音波測距後重新擷取 `HAL_GetTick()` 計算真實時間差，消除阻塞測距造成的轉速鋸齒雜訊。
* **超音波觸發的麥克納姆輪繞行避障**：
  * 使用 STM32F4 內建 **DWT 硬體微秒計數器** 驅動 HC-SR04（不佔用任何 Timer），採「連續 2 次低於門檻」防誤觸機制。
  * 觸發後依設定時間執行左橫移、前進，再右橫移尋線；尋線階段有 4 秒超時保護。繞行時四輪速度仍由編碼器回授控制。
* **板載按鈕測試控制**：
  * Nucleo 藍色按鈕 **B1 (`PC13`)**（約 30ms 穩定判斷）開始 30 秒循跡測試；測試中再次按下會立即停車並保留已記錄資料。
* **30 秒 PID 測試與 MATLAB 繪圖 (USART2)**：
  * 上電後先保持停止，確認 B1 已放開後才啟用按鈕；按下 B1 開始循跡測試，30 秒後自動停車。運行中再按 B1 可提早停止。
  * 韌體以 100ms 為名目週期記錄循跡與四輪目標／實際 RPM，並在每次測試開始時保存當次 PID 參數與控制條件；實際取樣時間記在每筆資料的 `t_ms`。停車後資料寫入 STM32 內部 Flash Sector 7。MATLAB 下載資料後輸出循跡、四輪速度及編碼器里程推算軌跡三張 300 DPI PNG，並將逐筆遙測、當次參數、每輪誤差和軌跡估計追加到同一份 `pid_history.csv`。三張 PNG 與 CSV 都確認成功後才送 `ACK` 清除 Flash。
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
| **測試開始 / 急停按鈕 (B1)** | `PC13` | Nucleo-F446RE 板載按鈕為高電位觸發；放開後按下開始 30 秒測試，運行中按下可提早停車 |
| **USART2 除錯／遙測** | `PA2` TX、`PA3` RX，115200 bps | Nucleo 的 ST-Link USB 虛擬序列埠供 MATLAB 下載已完成的 Flash 測試記錄 |
| **藍牙模組 (ZS-040)** | 暫不連接 | USB 遙測測試時，請拔除 ZS-040 的 `RXD`/`TXD`，避免與 ST-Link USB VCP 共用 USART2 訊號 |

表中的 `IN1`~`IN8` 是韌體使用的邏輯輸入名稱；後輪板的韌體名稱依輪子編號對應實際 L298N 端子，例如 RL 的 `IN7/IN8` 接後輪板的 `IN1/IN2`，RR 的 `IN5/IN6` 接後輪板的 `IN3/IN4`。

USART2 的韌體鮑率為 115200 bps；USB MATLAB 測試時，電腦使用 Nucleo 的 ST-Link Virtual COM Port。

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

### 系統資料路徑與元件互動

以下將原本的大型總圖拆成四個視角：循跡控制、編碼器回授與 Flash 記錄、UART 下載協定，以及供電與共地。各圖仍保留資料流、重要腳位和控制條件；完整接線對照也列在本節後方的表格。

#### 感測、控制與馬達驅動

主要控制迴圈目標約每 20 ms 執行一次。`main.c` 根據按鈕、循跡感測和超音波距離選擇一般循跡或特殊動作，再交給四輪速度 PID 驅動馬達。

```mermaid
flowchart TB
    B1[B1 藍色按鈕<br/>PC13 GPIO] --> Main
    Track[TCRT5000 五路循跡<br/>PB13 / PB14 / PB15 / PB1 / PB2] --> Sensor
    Sensor[sensor.c<br/>循跡位元與加權線位置誤差] --> Main[main.c<br/>測試狀態與運行決策]
    Main -->|PC10 觸發脈波| Sonar
    Sonar[HC-SR04<br/>Trig PC10 / Echo PC11] --> Distance[DWT 計時<br/>Echo 脈寬換算距離]
    Distance -->|約每 80 ms 檢查距離門檻| Main
    Main -->|一般循跡| LinePID[循跡外環 PID<br/>目標週期約 20 ms]
    LinePID -->|左右差速 RPM| Targets[四輪目標 RPM<br/>FL / RL / FR / RR]
    Main -->|直角轉彎、脫線恢復或避障| Maneuver[特殊動作流程<br/>轉向或定時動作]
    Maneuver -->|動作目標 RPM| Targets
    Targets --> WheelPID[motor.c<br/>四輪速度 PID 修正]
    WheelPID --> Combine[固定前饋 PWM 200 + PID 修正<br/>限幅 0–1000]
    Combine --> Signals[TIM1 PWM + GPIO 方向<br/>PA8–PA11 / IN1–IN8]
    Signals -->|PWM 調速與正反轉| Drivers[兩片 L298N<br/>前輪板 / 後輪板]
    Drivers --> Motors[四顆麥克納姆輪馬達]
```

五路循跡感測器的 GPIO 狀態由 `sensor.c` 轉成線位置誤差，正常範圍約為 `-2` 至 `+2`；全白時使用最後循跡方向進行搜尋。外環輸出左右輪差速 RPM。直角轉彎、脫線恢復和避障會切換到特殊動作流程，直接提供四輪目標 RPM。四輪速度內環分別控制 FL、RL、FR、RR。每輪輸出以固定前饋 PWM `200/1000`（20%）為基準，再加上該輪 RPM PID 修正，最後限制在 `0–1000`；所以固定的是 PWM 基準，實際輸出會隨速度誤差調整。MATLAB 在匯出一趟資料後可輸入下一趟輪速 PID Kp/Ki/Kd 和基準 RPM；韌體從下一次 B1 測試開始套用新值。

#### 編碼器回授與 Flash 記錄

```mermaid
flowchart TB
    Motors[四輪馬達與車體移動] -.-> Track[TCRT5000 感測線狀態]
    Motors -.-> Enc[四輪霍爾編碼器<br/>A/B 正交脈波]
    Enc -->|TIM2 / TIM4 / TIM5 / TIM3 計數| RPM[編碼器差值換算<br/>四輪 RPM 與累積里程]
    RPM -->|實際 RPM 回授| WheelPID[四輪速度 PID 修正]
    Main[循跡 / 距離 / 目標 RPM] -.-> Log[名目每 100 ms 擷取遙測<br/>先存 RAM]
    RPM -.-> Log
    Log -->|停車後寫入| Flash[STM32 內部 Flash<br/>Sector 7]
```

編碼器 A/B 相脈波由硬體 Encoder Timer 計數，韌體以計數差換算實際 RPM，並累積輪軸里程；實際 RPM 回授給每顆輪子的速度 PID。循跡外環的 D 項使用一階指數低通，`LINE_D_FILTER_TAU_S=0.04 s`，係數依實際控制週期計算；控制週期為 20 ms 時，單次更新權重約為 0.393。遙測以 100 ms 為名目取樣週期，記錄循跡狀態、距離、四輪目標和實際 RPM；Flash v5 設定保存 D 濾波時間常數、PWM 前饋值與當趟 motor Kp。控制流程阻塞時，樣本間隔可能變長，請以資料列的 `t_ms` 判讀實際時間。測試進行中先保存在 RAM，停車後才寫入 Flash Sector 7；里程目前是編碼器累積計數能力，避障的橫移和前進階段仍依設定時間執行。

#### UART 遙測下載與匯出 ACK

USART2 使用 `PA2` TX、`PA3` RX，設定為 `115200 bps, 8-N-1`，經 Nucleo ST-Link USB Virtual COM Port 與 MATLAB 通訊。韌體以文字列傳送設定和遙測資料，MATLAB 工作區提供 `pidTelemetry`，輸出三張 PNG 與 `pid_history.csv`。三張 PNG 和 CSV 都成功驗證後，MATLAB 自動送出 `ACK`；收到 `#ACK_OK` 後會先用 `GET_PID` 讀取目前設定，再逐項詢問下一趟輪速 PID Kp、Ki、Kd 與基準 RPM。輸入新值後，MATLAB 透過 `SET_WHEEL_PID` 和 `SET_BASE_RPM` 套用並再次讀回確認；按 Enter 可保留各項原值。固定前饋 PWM 為 200/1000（20%），RPM 是循跡外環使用的直行基準，轉向命令會在此基準上增加／減少左右輪目標。

```mermaid
flowchart TB
    Run[測試取樣<br/>循跡 / 距離 / 四輪 RPM] -->|停車時保存| Flash[STM32 內部 Flash<br/>Sector 7]
    MATLAB[MATLAB live_pid_plot<br/>pidTelemetry / PNG / CSV] -->|DUMP 指令| VCP[Nucleo ST-Link<br/>USB Virtual COM Port]
    VCP --> UART[USART2<br/>PA2 TX / PA3 RX<br/>115200 bps, 8-N-1]
    UART --> Parser[main.c UART 命令處理<br/>DUMP / ACK / PID 調參]
    Parser -->|DUMP 時讀取記錄| Flash
    Flash -->|DUMP_BEGIN、資料列、DUMP_END| Parser
    Parser --> UART --> VCP -->|序列資料| MATLAB
    MATLAB -->|三張 PNG 與 CSV 寫入成功後自動 ACK| VCP
    VCP --> UART --> Parser
    Parser -->|收到 ACK 後清除記錄| Flash
    MATLAB -->|逐筆樣本、PID 設定與摘要| Archive[pid_history.csv]
    MATLAB -->|匯出後設定下一趟 Kp/Ki/Kd/RPM| VCP
    Parser -->|#PID_SET_OK 確認| MATLAB
```

MATLAB 先送 `DUMP`，韌體依序回傳 `#CONFIG` 設定列、`#DUMP_BEGIN,<sample_count>` 樣本數、遙測欄位標頭、逐筆資料列與 `#DUMP_END`。資料列包含循跡誤差、距離、感測器位元、控制模式、外環 PID 輸出、轉向命令，以及 FL、RL、FR、RR 的目標與實際 RPM。Flash v4 增加固定 PWM 前饋值和 motor Kp；Flash v5 再增加循跡 D 項濾波時間常數。新版仍相容讀取 v1–v4 記錄；舊版本沒有 D 濾波欄位時，MATLAB 會將該欄標為未知。舊樣本的控制模式和外環 PID 輸出無法還原，匯出時會標示為未知。MATLAB 輸出的循跡圖會畫出外環 PID 輸出和轉向 RPM 命令，四輪速度圖會畫出四輪目標 RPM 與實際 RPM；圖表標題包含當趟 PID 參數、RPM 基準和 D 濾波時間常數。軌跡圖則由四輪實際 RPM 估算，三張圖均輸出為 300 DPI PNG，另將逐樣本資料及摘要追加到 `pid_history.csv`；只有三張 PNG 和 CSV 都確認成功才自動送 `ACK`。韌體清除記錄成功後回覆 `#ACK_OK`。匯出或 CSV 追加失敗時不會送 ACK，Flash 記錄保留以便重試。收到 `#ACK_OK` 後，MATLAB 會透過 `GET_PID` 讀取目前設定，並詢問下一趟輪速 Kp/Ki/Kd 與基準 RPM；新值由 UART 套用、讀回驗證，按 Enter 則保留該項目前值。若 `DUMP` 回覆 `#DUMP_ERROR,NO_DATA`（沒有待匯出的記錄），MATLAB 會略過作圖與 ACK，直接讀取目前設定並提供下一趟調參。設定成功後請將車放回測試起點，再按 B1 啟動下一趟。

#### 供電與共同接地

```mermaid
flowchart TB
    Battery[2S 18650 電池組<br/>標稱 7.4 V / 充飽約 8.4 V] -->|馬達電源端| Drivers[L298N #1 前輪板<br/>L298N #2 後輪板]
    Battery -->|降壓模組輸入（選用）| Supply[單一穩壓 5 V 來源<br/>降壓模組]
    Drivers -.->|可取其中一片板載 5 V| Supply
    Supply --> Nucleo[Nucleo-F446RE<br/>依板上跳線選擇 5 V 輸入]
    Nucleo -->|5 V| Sensors[TCRT5000 / HC-SR04]
    Nucleo -->|3.3 V| Encoders[四組霍爾編碼器]
    Battery --- GND[共同 GND]
    Drivers --- GND
    Supply --- GND
    Nucleo --- GND
    Sensors --- GND
    Encoders --- GND
```

兩片 L298N 的馬達電源端並聯接 2S 電池。Nucleo 使用單一穩壓 5 V 來源：可選一片 L298N 的板載 5 V，或使用獨立降壓模組；不可將兩片 L298N 的 5 V 輸出並聯。TCRT5000 和 HC-SR04 使用 5 V，霍爾編碼器使用 3.3 V；確認感測器輸出符合 STM32 GPIO 電壓規格。電池負極、L298N、Nucleo 和所有感測器地線必須共地。Nucleo 連接 USB 進行 MATLAB 遙測時，也要依開發板供電方式避免 USB 5 V 與外部 5 V 電源互相回灌。

| 連線 | 傳輸方式 | 說明 |
| :--- | :--- | :--- |
| TCRT5000 → STM32 | GPIO 數位輸入 | 五路黑／白狀態組成循跡位元，供誤差計算使用 |
| HC-SR04 ↔ STM32 | Trig 脈波 / Echo 脈寬 | `PC10` 輸出觸發，`PC11` 回傳 Echo；DWT 量測脈寬換算距離 |
| 霍爾編碼器 → STM32 | A/B 正交脈波 | TIM2、TIM4、TIM5、TIM3 硬體 Encoder Mode 計數，換算四輪 RPM |
| STM32 → L298N | PWM + GPIO | TIM1 PWM 控制速度，GPIO 方向腳控制正反轉 |
| STM32 ↔ MATLAB | USART2 UART → ST-Link USB VCP | `115200, 8-N-1`；MATLAB 送 `DUMP`/`ACK`，韌體回傳文字格式遙測列 |

圖中的里程是編碼器累積計數能力；目前避障橫移與前進階段依設定時間執行，回程以循跡感測器重新找到黑線，編碼器主要用於四輪速度回授。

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
│       ├── main.c          # 雙環 PID、30 秒按鈕測試、Flash 遙測記錄與 UART 下載
│       ├── motor.c         # L298N 驅動、四輪編碼器測速、速度 PID 控制實作
│       └── sensor.c        # DWT 微秒延遲、5 路誤差加權演算法、HC-SR04 測距與 PID 核心
├── matlab/
│   └── live_pid_plot.m     # 下載記錄、繪圖並自動輸出 PNG
└── STM32-Autonomous-Navigation-Robot.ioc  # STM32CubeMX 硬體周邊配置檔
```

---

## ⚙️ 控制參數總覽 (Control Parameters)

| 控制迴圈 / 模組 | 現行參數設定 | 備註 |
| :--- | :--- | :--- |
| **直行基準轉速** | 開機預設 `150.0 RPM`；可用 UART 設為 `10–250 RPM` | 一般循跡目標為 `base_rpm ± line_pid_output`；外環輸出限幅為 ±120 RPM，因此 250 RPM 基準時輪速目標最高可達 370 RPM，實際 RPM 仍受馬達、供電和 PWM 輸出限制 |
| **外環循跡 PID (`line_pid`)** | `Kp = 40.0`, `Ki = 0.5`, `Kd = 1.0` | 輸出限幅 `±120 RPM`；感測器位置誤差範圍通常為 `-2` 至 `+2`，完全脫線時使用 `±2.5` 搜尋值 |
| **內環轉速 PID (`wheel_pid[4]`)** | 基準 `Kp = 4.0`, `Ki = 6.5`, `Kd = 0.02`；各輪倍率：`Kp=1.5`、`Kd=0.5`；FL/RL 的 `Ki=1.0`、FR/RR 的 `Ki=1.2` | 有效增益：四輪 `Kp=6.0`、`Kd=0.01`；FL/RL `Ki=6.5`、FR/RR `Ki=7.8`。D 項作用於量測 RPM，轉速低通時間常數 `40 ms` |
| **記錄與量測條件** | PID 更新目標 `20 ms`；遙測名目取樣週期 `100 ms`；測試最長 `10 s`；編碼器 `585 pulses/rev` | 當次條件會和 PID 參數一起寫入 Flash 與 CSV；阻塞可能讓實際間隔變長，請以每筆 `t_ms` 計算 |
| **避障觸發與繞行圈數** | 距離 `< 18.0 cm` (連續 2 次) | 左移 `1.2` 圈 $\rightarrow$ 前進 `1.8` 圈 $\rightarrow$ 右移尋線上限 `2.2` 圈 |

### PID 調參記錄與誤差的物理意義

每次執行 `live_pid_plot` 後，程式會將一筆測試的每個樣本追加至輸出資料夾內的 `pid_history.csv`。韌體以 100ms 為名目取樣週期；控制流程阻塞時，間隔可能變長，請用 `t_ms` 判讀實際時間。同一測試以遙測、PID 設定和底盤幾何產生穩定的 `run_id`，用來避免重試下載時重複追加。程式不再詢問人工實驗編號、路線、電池電壓或載重；為相容舊版 CSV，對應欄位保留但新列留空。`exported_at` 是匯出時間，不是實際測試開始時間。MATLAB 工作區另提供原始表格 `pidTelemetry` 與單次測試摘要 `pidRunSummary`。

CSV 包含：

* **測試識別與條件**：`run_id`、匯出時間、Flash 設定版本、測試開始時的 MCU 毫秒計數、基準 RPM、測試長度、控制週期、取樣週期、編碼器解析度與轉速濾波時間常數。舊版相容欄位 `experiment_id`、`route_id`、`battery_voltage_v`、`payload_mass_g` 會保留欄名，但新匯出列留空。板上沒有 RTC，`run_started_tick` 只代表 MCU 開機後的毫秒計數。
* **控制器設定**：循跡 PID 的 Kp/Ki/Kd、積分與輸出限幅，以及 FL/RL/FR/RR 四輪各自的有效 Kp/Ki/Kd 和限幅。參數取自測試開始時的韌體實際設定，不需手動重抄。
* **逐筆遙測**：`control_mode`／`control_mode_name`、感測器位元與循跡誤差、外環 `line_pid_output`、實際 `turn_command_rpm`、距離，以及四輪目標 RPM、實際 RPM 和 `目標 - 實際` 誤差。`line_pid_output_valid` 指出該筆是否為一般循跡外環 PID 輸出。全白時的循跡誤差是依最後循跡方向產生的找線估計值；距離 `999` 代表讀值無效或超過 160ms 未更新。舊版 Flash 沒有控制模式資訊，會以 `control_mode=0`、`unknown_legacy` 表示；原始舊欄位 `turn_rpm` 會保存在 `legacy_turn_rpm`，不應解讀為明確的外環輸出或轉向命令。
* **逐筆遙測**：`control_mode`／`control_mode_name`、感測器位元與循跡誤差、外環 `line_pid_output`、實際 `turn_command_rpm`、距離，以及四輪目標 RPM、實際 RPM 和 `目標 - 實際` 誤差。`line_pid_output_valid` 指出該筆是否為一般循跡外環 PID 輸出。全白時的循跡誤差是依最後循跡方向產生的找線估計值；距離 `999` 代表讀值無效或超過 160ms 未更新。舊版 Flash 沒有控制模式資訊，會以 `control_mode=0`、`unknown_legacy` 表示；原始舊欄位 `turn_rpm` 會保存在 `legacy_turn_rpm`，不應解讀為明確的外環輸出或轉向命令。
* **編碼器軌跡估計**：`odom_wheel_diameter_mm`、`odom_wheelbase_mm`、`odom_front_track_mm`、`odom_rear_track_mm` 保存計算使用的幾何尺寸；目前分別為 `60`、`120`、`145`、`130` mm。`odom_x_cm`、`odom_y_cm` 和 `odom_heading_deg` 是從每趟起點 `(0,0,0°)` 起算的相對姿態估計，X 朝車頭前方、Y 朝車體左側、角度逆時針為正。`odom_interval_valid` 表示該筆至下一筆的取樣時間間隔是否可用；無效間隔不積分並在軌跡圖斷線，避免把長時間缺樣直線補上。舊 CSV 的歷史列會以 NaN 表示幾何和軌跡未知，不會替舊資料假造推算值。
* **誤差摘要與取樣間隔**：保留樣本等權重 MAE/RMSE，另提供以每筆樣本到下一筆的 `t_ms` 間隔加權的 MAE/RMSE。超過名目週期 2.5 倍或非正值的間隔會排除並計入 `gap_count`；`interval_valid` 和 `sample_interval_ms` 可用來檢查。循跡 PID 專屬摘要只計算相鄰兩筆都處於 `line_pid` 模式的區間；輪速指標則依有效時間區間計算。

第一次使用新 MATLAB 欄位匯出時，若既有 `pid_history.csv` 是舊版已知格式，程式會保留舊資料、為舊列補上「未知」欄位，並在同一資料夾建立 `.pre_schema_upgrade_<時間>.csv` 備份。舊資料沒有控制模式，所以不會為它虛構 line-PID 專屬指標。

循跡誤差由樣本當下的五個感測器狀態計算，單位是感測器位置刻度，不是公分；有黑線時一般範圍約 `-2` 至 `+2`，全白時記錄依最後循跡方向估算的 `-2.5` 或 `+2.5` 找線值。循跡 Kp 的輸出單位可理解為 RPM／感測器刻度；Ki 與 Kd 分別再帶每秒與秒的時間因子。輪速誤差以 RPM 表示，輪速 PID 輸出是疊加在固定 PWM 前饋 `200/1000` 上的修正量，最終命令限制在 `0–1000`，因此輪速 Kp 代表 PWM 刻度／RPM。實際 PWM 不是全程固定 200；200 是固定基準，PID 修正依輪速誤差而變。這些增益的數值依本專案的取樣週期與運算式定義，應和目前程式版本及實驗條件一起解讀。

MATLAB 第三張圖會由四輪實際 RPM 解算車體前向速度、橫向速度和角速度，再依 `t_ms` 的取樣間隔積分成 X/Y/航向。輪序是 FL、RL、FR、RR；輪周速度以 `RPM × π × 60 mm ÷ 60` 換算。矩形底盤使用前輪幾何臂長 `(120+145)/2 = 132.5 mm`、後輪幾何臂長 `(120+130)/2 = 125 mm`，並以四輪運動學矩陣的最小平方解估計車體速度。每段有效取樣間隔以相鄰樣本輪速平均值積分，航向中點用於將車體速度轉到世界座標；過長、倒退或不合理的時間間隔會跳過並在圖上斷線，CSV 中的 `odom_interval_valid` 會標示。起點方向定義為 X 正向。此結果是**編碼器里程推算估計**：它可比較不同 PID／RPM 組別下估算路徑的差異，但不是地面真實軌跡；輪胎打滑、輪徑有效半徑、輪子安裝角度、地面不平和時間間隔內的速度變化都會造成累積誤差。若要主張真實路徑偏差或量化公分級準確度，仍需用俯視相機／影像標記、定位系統或經校正的外部量測作為參考。

建議先固定 PID 測不同速度，再固定速度比較不同 PID；每次只改一個參數組別，並盡量維持相同路線、電池、載重和起點。研究純循跡響應時以 `control_mode_name == "line_pid"` 篩選一般循跡；急彎、脫線恢復及避障可依模式分開分析。距離 `999` 代表無效讀值，需排除。每次測試可用 CSV 中的 `run_id` 和自動匯出時間識別；路線、電池與載重不寫入 CSV。

### 停車狀態下的 UART 線上調參

韌體支援透過 USART2 / ST-Link VCP 在停車狀態下調整參數，無需為每組 PID 重新燒錄。可用序列終端設定 `115200, 8-N-1`，每個命令以換行結尾：

| 命令 | 範例 | 有效範圍／用途 |
| :--- | :--- | :--- |
| `GET_PID` | `GET_PID` | 回傳基準 RPM、固定 PWM 200、motor Kp、外環增益、外環 D 濾波時間常數及四輪有效增益 |
| `SET_WHEEL_PID,<kp>,<ki>,<kd>` | `SET_WHEEL_PID,4,6.5,0.02` | 設定四輪共用基準增益，再套用既有輪別倍率；Kp `0–40`、Ki `0–65`、Kd `0–2` |
| `SET_MOTOR_KP,<kp>` | `SET_MOTOR_KP,4` | 只更新四輪共用 motor Kp `0–40`；Ki/Kd 保持現值 |
| `SET_BASE_RPM,<rpm>` | `SET_BASE_RPM,220` | 基準速度 `10–250 RPM` |
| `SET_LINE_PID,<kp>,<ki>,<kd>` | `SET_LINE_PID,40,0.5,1` | 外環：Kp `0–200`、Ki/Kd `0–20` |

直接使用序列終端時，例：`SET_WHEEL_PID,4,6.5,0.02` 調輪速 PID，`SET_BASE_RPM,220` 調直行基準 RPM，最後送 `GET_PID` 確認。參數只保存在 RAM，重開機會回到韌體預設值；每次測試開始時會把當次有效設定存入 Flash。為保護待匯出的資料，車輛運行中或 Flash 有待處理記錄時，韌體會拒絕調參。MATLAB 完成當趟 PNG/CSV 匯出並收到 `#ACK_OK` 後，會讀取目前值、詢問下一趟 Kp/Ki/Kd/RPM；所有輸入都是選填，按 Enter 保留該項設定。套用後 MATLAB 會再次送 `GET_PID` 驗證，設定只對接下來的測試生效。

---

## 🚀 開發環境與建置步驟 (Getting Started)

1. **開發工具**：STM32CubeIDE（需安裝 `STM32Cube MCU Package for STM32F4 series` 韌體包）與支援 `serialport` 的 MATLAB（R2019b 或更新版本）。
2. **匯入專案**：
   * 執行 `git clone https://github.com/Trilobitexz/STM32-Autonomous-Navigation-Robot.git` 下載專案。
   * 開啟 STM32CubeIDE，選擇 **File -> Import -> General -> Existing Projects into Workspace** 匯入資料夾。
3. **編碼設定**：於專案上按右鍵選擇 **Properties -> Resource**，將 **Text file encoding** 設為 `UTF-8` 以避免中文註解亂碼。
4. **編譯與燒錄**：點擊 **Build** 確認 `0 Errors`，透過 USB 連接 Nucleo-F446RE 開發板並點擊 **Run / Debug** 完成燒錄。
5. **USB 序列埠**：以 USB 連接 Nucleo-F446RE，在裝置管理員確認 ST-Link Virtual COM Port 的 COM 編號（本範例為 `COM3`）。韌體 USART2 鮑率為 `115200 bps`。

### 30 秒測試與 MATLAB PID 繪圖

1. 先 Build 並燒錄韌體。測試時拔除 ZS-040 的 `RXD`/`TXD`，避免共用 USART2。運行期間 Nucleo 必須持續有電；可先保持 USB 連接。
2. 若要先設定輪速 PID 與 RPM，車輛停止且沒有待匯出 Flash 記錄時，用序列終端送 `SET_WHEEL_PID,4,6.5,0.02` 與 `SET_BASE_RPM,220`，再送 `GET_PID` 確認。也可以在 MATLAB 匯出前一趟後逐項輸入下一趟 Kp/Ki/Kd/RPM。將車放在固定路線起點並清出前方空間，確認 B1 已放開後按板載藍色 B1；車會運行 30 秒後自動停車，運行中再按 B1 可提早停車。
3. 車停下後，韌體會把記錄寫入 Flash；此時可拔除 USB，之後再接回電腦下載。確認 `matlab/live_pid_plot.m` 的 `portName`（預設 `COM3`），執行 `live_pid_plot`。
4. MATLAB 會先確認輸出資料夾和既有 `pid_history.csv` 可寫，再送出 `DUMP`。若 CSV 正被其他程式占用，請先關閉該檔案再重跑；程式會在讀取 Flash 前提示，避免產生無法配對到 CSV 紀錄的圖檔。完整下載後，程式自動產生唯一 `run_id` 和匯出時間；路線、電池電壓、載重及人工實驗編號不再詢問，對應欄位留空。程式產生循跡／外環輸出圖、四輪目標／實際轉速圖、編碼器里程推算軌跡圖和時間加權摘要，輸出三張 300 DPI PNG，並追加逐筆記錄到 `pid_history.csv`。三張 PNG 和 CSV 都確認成功後，MATLAB 自動送 `ACK`；若匯出失敗，Flash 記錄會保留。收到 `#ACK_OK` 後，MATLAB 讀取韌體目前 PID/RPM 設定，逐項詢問下一趟輪速 Kp、Ki、Kd、基準 RPM，透過 UART 套用並讀回確認；任一項按 Enter 即保留原值，最後由使用者按 B1 啟動測試。

每次 30 秒記錄約 300 筆，名目取樣週期為 100ms，實際間隔請以 `t_ms` 為準。若要在 USB 拔除期間運行，Nucleo 仍需由另一個合規電源供電；單獨拔掉唯一的 USB 電源，車不會運作。STM32F446RE 的最後一個 128 KB Flash Sector 專供遙測記錄使用，linker 已將程式可用區限制在前 384 KB。新版 Flash 格式會保存每次測試的參數；韌體仍支援下載舊版 Flash 記錄，但舊記錄沒有參數欄位，CSV 會將其標示為未知。燒錄新版韌體前，請先下載任何待處理的舊記錄；新韌體可讀舊記錄，但舊版韌體無法讀取新版記錄。

---

## 📌 開發進度 (Roadmap)

* [x] 完成 STM32F446RE 腳位規劃與模組化程式架構（`main` / `motor` / `sensor`）
* [x] 完成兩組 L298N 與麥克納姆輪四輪獨立運動控制與腳位配對校正
* [x] 完成四輪硬體 Timer Encoder Mode 測速與左右極性統一（`585 pulses/rev`）
* [x] 實作雙環串級 PID（循跡外環 PID + 內環四輪速度 PID）
* [x] 修復超音波阻塞造成的 `dt` 時間基準誤差，實現平滑轉速收斂
* [x] 整合超音波觸發的定時繞行與 4 秒尋線超時保護
* [x] 整合板載藍色按鈕 (`PC13`) 啟動 30 秒測試與運行中急停
* [x] 加入 USART2 Flash 遙測下載與 MATLAB 離線 PID 繪圖
* [x] 完成基本循跡與正常行駛
* [ ] 實機確認 Nucleo USB VCP (COM3, 115200 bps) 與 MATLAB 遙測接收
* [ ] 完成實際場地 TCRT5000 離地高度與可變電阻黑白門檻校準
* [ ] 落地實測全賽道高速循跡與動態避障微調
