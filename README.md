# STM32-Autonomous-Navigation-Robot

基於 **STM32F446RE (NUCLEO-F446RE)** 微控制器與 **麥克納姆輪 (Mecanum Wheels)** 設計的全向移動自主導航自走車專題。本儲存庫完整整合兩大競賽／研究子系統：

1. **循跡避障系統（根目錄）**：雙環串級 PID 高速循跡（外環循跡 PID + 內環四輪速度 PID）、CW/CCW 方向自動判別、零停頓高速 S 弧線超音波繞障、Flash Sector 7 遙測記錄與 MATLAB 自動繪圖分析。
2. **純底盤閉迴圈控制系統（`Mecanum-Square-PID-Experiment/`）**：完全不依賴外部循跡／超音波／IMU 感測器，僅靠四輪霍爾編碼器里程計與梯形速度剖面（Trapezoidal Velocity Profile），高精準執行 **105 cm 逆時針方形** 與 **直徑 50 cm 逆時針圓形** 軌跡。

---

## ✨ 核心功能特色 (Key Features)

### 1. 循跡避障子系統（根目錄）
* **雙環串級 PID 控制架構（50 Hz）**：
  * **外環（循跡 PID + 彎道自適應調速）**：5 路 TCRT5000 紅外線感測器轉為連續位置誤差（$-2.0 \sim +2.0$，全白脫線記憶 $\pm 2.5$）。D 項採用一階指數低通濾波（EMA, $\tau = 40\text{ ms}$）抑制感測器離散階躍雜訊；搭配 `curve_scale` 彎道自適應降速，直線推至 `245 RPM` 極速、急彎維持高均速不頓挫。
  * **內環（四輪獨立速度 PID + 硬體濾波測速）**：`TIM2~TIM5` 啟用硬體數位輸入濾波（`IC1F = IC2F = 0x0F`）搭配 60 ms 滑動視窗 M 法測速；四輪獨立 PID 含積分抗飽和與微分項一階指數低通濾波（$\tau = 30\text{ ms}$），並支援主動電磁煞車（`Car_Active_Brake`）。
* **CW / CCW 自動判別與高速 S 弧線避障**：
  * 利用 STM32F4 **DWT 硬體微秒計數器** 驅動 HC-SR04（不佔用 Timer），偵測距離 `< 24 cm` 即觸發避障。
  * 透過累積左右輪速差自動判別目前為順時針（CW）或逆時針（CCW）繞行，固定朝賽道**外側**執行三段式零停頓 S 弧線繞障（急切甩開 → 編碼器定距盲區＋壓線即接回 → 短距回正並預設找線方向），並內建 **1.5 秒避障冷卻時間** 防止二次誤觸發。
* **競賽模式 / 實驗模式一鍵切換（`COMPETITION_MODE`）**：
  * `COMPETITION_MODE = 1`（預設競賽版）：不限 30 秒、不寫 Flash 不鎖車；按板載藍色按鈕 `B1 (PC13)` 低電位觸發後 `LD2 (PA5)` 綠燈亮 0.5 秒起跑，運行中再按即電磁煞車急停。
  * `COMPETITION_MODE = 0`（實驗分析版）：運行 30 秒後將遙測寫入內部 Flash Sector 7，供 MATLAB `live_pid_plot.m` 透過 USART2（ST-Link VCP, 115200 bps）下載並自動輸出三張 300 DPI 圖表與 `pid_history.csv`。

### 2. 純底盤軌跡控制子系統（`Mecanum-Square-PID-Experiment/`）
* **零外部感測器閉迴圈控制（100 Hz）**：完全移除紅外線與超音波模組，僅以四輪編碼器 50 ms 滑動視窗測速與四輪運動學里程計進行姿態估測。
* **單鍵雙軌跡切換（`B1 / PC13` 低電位觸發）**：
  * **短按（< 1 秒）**：執行 **105 cm 逆時針方形**（採用「純直行 + 原地逆時針轉 90°」方案 B，消除麥克納姆輪橫移時的後輪偏快偏航問題；邊長 `1065 mm` 補償滑移、轉角比例 `0.90`、角點零停頓且省略最後一次多餘轉向）。
  * **長按（≥ 1 秒）**：執行 **直徑 50 cm 逆時針圓形**（採非橫移差速圓弧軌跡，切向巡航 `560 mm/s`、外側輪逼近 2S 馬達物理極限，兼顧極速與圓度）。

---

## 🛠️ 硬體架構與接線 (Hardware & Pinout)

* **主控板**：STM32 Nucleo-F446RE
* **馬達與驅動**：4 顆 TT 直流減速馬達（附 A/B 雙相霍爾編碼器，實測 `585 pulses/rev`）+ 60 mm 麥克納姆輪 + L298N 雙 H 橋驅動板 × 2（拔除 ENA/ENB 跳線帽由 `TIM1` PWM 調速）
* **感測器**：TCRT5000 5 路紅外線循跡模組（黑線=0、白底=1）、HC-SR04 超音波測距模組
* **電源**：2S 18650 鋰電池串聯（7.4 V ~ 8.4 V）並聯供應兩片 L298N；單一穩壓 5 V 供電給主板與感測器、3.3 V 供應編碼器，全系統共地（Common GND）。

| 功能模組 | STM32 腳位 | Timer / 模式 | 說明 |
| :--- | :--- | :--- | :--- |
| **左前輪 (FL)** | `PA11` / `PC0` / `PC1` | `TIM1_CH4` / GPIO | 韌體 ID 1；L298N #1 前輪板 `ENA/IN1/IN2` |
| **右前輪 (FR)** | `PA10` / `PC2` / `PC3` | `TIM1_CH3` / GPIO | 韌體 ID 3；L298N #1 前輪板 `ENB/IN3/IN4` |
| **左後輪 (RL)** | `PA8` / `PB9` / `PB8` | `TIM1_CH1` / GPIO | 韌體 ID 2；L298N #2 後輪板 `ENA/IN1/IN2` (`IN7/IN8`) |
| **右後輪 (RR)** | `PA9` / `PC9` / `PC8` | `TIM1_CH2` / GPIO | 韌體 ID 4；L298N #2 後輪板 `ENB/IN3/IN4` (`IN5/IN6`) |
| **編碼器 FL / RL** | `PA15, PB3` / `PB6, PB7` | `TIM2` / `TIM4` Encoder | 四倍頻 + 硬體濾波 `0x0F`，`ENC_DIR = -1` |
| **編碼器 FR / RR** | `PA0, PA1` / `PA6, PA7` | `TIM5` / `TIM3` Encoder | 四倍頻 + 硬體濾波 `0x0F`，`ENC_DIR = +1` |
| **5 路循跡 (TCRT5000)** | `PB13, PB14, PB15, PB1, PB2` | GPIO Input | 依序對應 `L2 / L1 / M / R1 / R2` |
| **超音波 (HC-SR04)** | `PC10` (Trig) / `PC11` (Echo) | GPIO Out / In + DWT | 微秒脈寬測距（25 ms 超時保護） |
| **按鈕 B1 / 狀態燈 LD2** | `PC13` / `PA5` | GPIO Input (`NOPULL`, 低電位觸發) / Out | 啟動、模式切換、運行中急停與心跳狀態指示 |
| **USB 遙測 (USART2)** | `PA2` (TX) / `PA3` (RX) | 115200 bps, 8N1 | ST-Link VCP，供 MATLAB 下載 Flash 遙測資料 |

---

## 📂 專案結構 (Project Structure)

```text
STM32-Autonomous-Navigation-Robot/
├── Core/
│   ├── Inc/ (main.h, motor.h, sensor.h)
│   └── Src/ (main.c, motor.c, sensor.c)       # 循跡避障系統 (50 Hz 串級 PID + S 弧避障 + Flash 遙測)
├── Mecanum-Square-PID-Experiment/
│   └── Core/
│       ├── Inc/ (main.h, motor.h, sensor.h)
│       └── Src/ (main.c, motor.c, sensor.c)   # 純底盤控制系統 (100 Hz 里程計 + 105cm 方形 & 50cm 圓形)
├── matlab/
│   └── live_pid_plot.m                        # UART 下載 Flash 記錄、繪製 300 DPI 圖表並匯出 CSV
└── STM32-Autonomous-Navigation-Robot.ioc      # STM32CubeMX 硬體配置檔
```

---

## ⚙️ 最終競賽參數總覽 (Final Competition Parameters)

### 循跡避障（`Core/Src/main.c`）
| 參數項目 | 最終設定值 | 說明 |
| :--- | :--- | :--- |
| `COMPETITION_MODE` | `1` | 競賽模式（欲用 MATLAB 錄製 30 秒波形請改為 `0`） |
| `BASE_RPM` / `curve_scale` | `245.0 RPM` / `1.0 - 0.10*|err|`（下限 `0.78`） | 直線全速、過彎維持 ~`191 RPM` 不頓挫 |
| 外環循跡 PID (`line_pid`) | `Kp = 58.0`, `Ki = 0.5`, `Kd = 3.2`, Limit `210` | D 項一階 EMA 濾波 $\tau = 40\text{ ms}$ |
| 內環輪速 PID (`wheel_pid[4]`) | `Kp = 6.0`, `Ki = 6.5`, `Kd = 0.02` | D 項一階 EMA 濾波 $\tau = 30\text{ ms}$ + 60 ms 滑動窗測速 |
| 超音波 S 弧線避障 | 觸發 `< 24 cm`、冷卻 `1500 ms` | 第一段 `220/-30 RPM (380p)` → 第二段 `230/45 RPM` 壓線接回 → 第三段 `155/65 RPM (45p)` |

### 純底盤控制（`Mecanum-Square-PID-Experiment/Core/Src/main.c`）
| 參數項目 | 最終設定值 | 說明 |
| :--- | :--- | :--- |
| 105 cm 逆時針方形（短按） | `1065 mm`、`780 mm/s`、`2400 mm/s²` | 方案 B 純直行＋原地轉 90°（`5.5 rad/s`, `scale = 0.90`），零停頓且省略第 4 次轉向 |
| 50 cm 逆時針圓形（長按） | 直徑 `500 mm`、`560 mm/s`、`2000 mm/s²` | 非橫移差速圓弧，角速度上限 `5.8 rad/s`，單輪上限 `280 RPM` |
| 內環輪速 PID | `Kp = 6.0`, `Ki = 6.5`, `Kd = 0.02` | 100 Hz 控制迴圈 + 50 ms 滑動視窗測速 + 硬體濾波 `0x0F` |

---

## 📊 MATLAB 遙測與實驗分析 (`matlab/live_pid_plot.m`)

1. 將 `Core/Src/main.c` 中的 `COMPETITION_MODE` 設為 `0` 並燒錄；按 `B1` 執行 30 秒循跡測試，停車後自動寫入 Flash Sector 7。
2. 連接 Nucleo USB 至電腦，在 MATLAB 執行 `live_pid_plot`，腳本會自動送出 `DUMP`、繪製三張 300 DPI 圖表（循跡誤差與控制量、四輪轉速追隨與 MAE/RMSE、編碼器里程計推算軌跡）、追加至 `pid_history.csv`，確認成功後自動送出 `ACK` 清除 Flash。
3. 腳本頂部提供 `enableInteractivePidConfig = false` 開關，預設匯出後直接釋放序列埠不阻塞；若需透過 UART 互動調參可改為 `true`。

---

## 📌 開發進度 (Roadmap)

* [x] STM32F446RE 模組化架構與雙 L298N／四輪霍爾編碼器硬體整合
* [x] 硬體編碼器數位濾波（`0x0F`）、滑動視窗 M 法測速與內外環 D 項指數低通濾波
* [x] USART2 Flash Sector 7 遙測系統與 MATLAB 自動化繪圖／RMSE 分析流程
* [x] 循跡避障系統：245 RPM 高速循跡、CW/CCW 自動判別、高速 S 弧線繞障與冷卻防誤觸
* [x] 純底盤控制系統：無外部感測器 105 cm 逆時針方形與 50 cm 逆時針圓形高精度控制
* [x] 完成期末競賽兩大項目實機驗證與參數定案
