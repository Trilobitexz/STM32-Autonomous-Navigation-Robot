# STM32-Autonomous-Navigation-Robot

基於 **STM32F446RE** 微控制器與 **麥克納姆輪 (Mecanum Wheels)** 設計的全向移動自主導航自走車專題。系統整合 **雙環串級 PID 控制（外環循跡 PD + 內環四輪速度 PI 與前饋）**、**編碼器里程閉迴圈避障**、**即時序列埠監控** 與 **實體急停開關**，具備高穩定度的黑線追蹤與全向閃避能力。

---

## ✨ 核心功能特色 (Key Features)

* **雙環串級 PID 控制架構 (Cascaded PID @ 50Hz)**：
  * **外環（循跡位置 PD）**：將 5 路紅外線狀態轉換為連續偏移誤差（$-2.5 \sim +2.5$），支援脫線方向記憶搜尋，輸出左右輪目標差速（RPM）。
  * **內環（四輪轉速 PI + 前饋 Feedforward）**：四顆輪子各自獨立閉迴圈控制，結合前饋基準推力與積分抗飽和（Anti-Windup），有效克服電池掉壓、馬達體質差異與靜摩擦力。
  * **動態時間基準補償 (`actual_dt`)**：於超音波測距後重新擷取 `HAL_GetTick()` 計算真實時間差，消除阻塞測距造成的轉速鋸齒雜訊。
* **麥克納姆輪編碼器精準避障**：
  * 使用 STM32F4 內建 **DWT 硬體微秒計數器** 驅動 HC-SR04（不佔用任何 Timer），採「連續 2 次低於門檻」防誤觸機制。
  * 觸發後依編碼器累積脈衝執行精準圈數繞行（左橫移 $\rightarrow$ 前進 $\rightarrow$ 右橫移尋線），並內建 4 秒防卡死超時保護。
* **實體急停與恢復機制**：
  * 整合 Nucleo 板載藍色按鈕 **B1 (`PC13`)**（200ms 防彈跳），於一般循跡或避障中途皆可隨時一鍵急停並重置 PID 積分，再按一下即可平穩恢復行駛。
* **即時除錯遙測 (Tera Term / USART2)**：
  * 每 200ms 透過 115200 bps 輸出超音波距離、5 路感測器二進位狀態、偏線誤差、目標轉速與四輪即時 RPM（採純整數拆解小數輸出，免開 `nano.specs` 浮點支援）。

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
| **馬達 PWM 調速 (ENA / ENB)** | `TIM1` CH1~CH4 (`PA8`, `PA9`, `PA10`, `PA11`) | 4 路獨立 PWM 輸出至兩片 L298N（FL:`PA11`, RL:`PA8`, FR:`PA10`, RR:`PA9`） |
| **馬達方向控制 (IN1 ~ IN8)** | `PC0`~`PC3`, `PC8`, `PC9`, `PB8`, `PB9` | GPIO Output，控制 4 顆馬達正反轉與煞車 |
| **左前輪編碼器 (FL Encoder)** | `TIM2` (`PA15`, `PB3`) | 硬體 Encoder Mode (TI1 & TI2 四倍頻，`ENC_DIR_FL = -1`) |
| **左後輪編碼器 (RL Encoder)** | `TIM4` (`PB6`, `PB7`) | 硬體 Encoder Mode (TI1 & TI2 四倍頻，`ENC_DIR_RL = -1`) |
| **右前輪編碼器 (FR Encoder)** | `TIM5` (`PA0`, `PA1`) | 硬體 Encoder Mode (TI1 & TI2 四倍頻，`ENC_DIR_FR = 1`) |
| **右後輪編碼器 (RR Encoder)** | `TIM3` (`PA6`, `PA7`) | 硬體 Encoder Mode (TI1 & TI2 四倍頻，`ENC_DIR_RR = 1`) |
| **5 路循跡感測器 (TCRT5000)** | `PB13`, `PB14`, `PB15`, `PB1`, `PB2` | GPIO Input，依序對應 L2 / L1 / M / R1 / R2 |
| **超音波感測器 (HC-SR04)** | `PC10` (Trig) / `PC11` (Echo) | 搭配 DWT 微秒計時器量測回波寬度（含 25ms 超時保護） |
| **急停 / 恢復按鈕 (B1)** | `PC13` | GPIO Input，低電位觸發（內建 200ms 防彈跳） |
| **序列埠除錯 (UART)** | `USART2` (`PA2` TX / `PA3` RX) | 115200 bps 輸出即時控制狀態至 Tera Term |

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
│       ├── main.c          # 系統初始化、雙環 PID 主迴圈、避障流程、急停按鈕與 UART 遙測
│       ├── motor.c         # L298N 驅動、四輪編碼器測速、速度 PI + 前饋控制實作
│       └── sensor.c        # DWT 微秒延遲、5 路誤差加權演算法、HC-SR04 測距與 PID 核心
└── STM32-Autonomous-Navigation-Robot.ioc  # STM32CubeMX 硬體周邊配置檔
```

---

## ⚙️ 控制參數總覽 (Control Parameters)

| 控制迴圈 / 模組 | 現行參數設定 | 備註 |
| :--- | :--- | :--- |
| **直行基準轉速 (`BASE_RPM`)** | `90.0 RPM` | 避障轉速 `AVOID_RPM = 80.0 RPM` |
| **外環循跡 PID (`line_pid`)** | `Kp = 35.0`, `Ki = 0.0`, `Kd = 2.5` | 純 PD 控制，輸出差速限幅 `±90 RPM` |
| **內環轉速 PID (`wheel_pid[4]`)** | `Kp = 1.5`, `Ki = 1.5`, `Kd = 0.0` | 搭配前饋 `SPEED_FF_KF = 3.5`，抗飽和上限 `800 / Ki` |
| **避障觸發與繞行圈數** | 距離 `< 18.0 cm` (連續 2 次) | 左移 `1.2` 圈 $\rightarrow$ 前進 `1.8` 圈 $\rightarrow$ 右移尋線上限 `2.2` 圈 |

---

## 🚀 開發環境與建置步驟 (Getting Started)

1. **開發工具**：STM32CubeIDE（需安裝 `STM32Cube MCU Package for STM32F4 series` 韌體包）與 Tera Term（序列埠監控）。
2. **匯入專案**：
   * 執行 `git clone https://github.com/Trilobitexz/STM32-Autonomous-Navigation-Robot.git` 下載專案。
   * 開啟 STM32CubeIDE，選擇 **File -> Import -> General -> Existing Projects into Workspace** 匯入資料夾。
3. **編碼設定**：於專案上按右鍵選擇 **Properties -> Resource**，將 **Text file encoding** 設為 `UTF-8` 以避免中文註解亂碼。
4. **編譯與燒錄**：點擊 **Build** 確認 `0 Errors`，透過 USB 連接 Nucleo-F446RE 開發板並點擊 **Run / Debug** 完成燒錄。
5. **監控輸出**：開啟 Tera Term 選擇 ST-Link Virtual COM Port，鮑率設為 `115200 bps` 即可檢視即時數據。

---

## 📌 開發進度 (Roadmap)

* [x] 完成 STM32F446RE 腳位規劃與模組化程式架構（`main` / `motor` / `sensor`）
* [x] 完成兩組 L298N 與麥克納姆輪四輪獨立運動控制與腳位配對校正
* [x] 完成四輪硬體 Timer Encoder Mode 測速與左右極性統一（`585 pulses/rev`）
* [x] 實作雙環串級 PID（外環循跡 PD + 內環四輪速度 PI 與前饋控制）
* [x] 修復超音波阻塞造成的 `dt` 時間基準誤差，實現平滑轉速收斂
* [x] 整合編碼器圈數精準避障程序與 4 秒防卡死保護
* [x] 整合板載藍色按鈕 (`PC13`) 一鍵急停與恢復功能
* [x] 整合 USART2 即時除錯數據輸出（Tera Term）
* [ ] 完成實際場地 TCRT5000 離地高度與可變電阻黑白門檻校準
* [ ] 落地實測全賽道高速循跡與動態避障微調