"""Generate research figures and a compact report from pid_history.csv."""
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

CSV = Path(r'C:\我的\大學\大三上\自主專題\PID測試資料\pid_history.csv')
OUT = Path(__file__).parent / '研究分析圖'
OUT.mkdir(exist_ok=True)
plt.rcParams.update({'font.family': ['Microsoft JhengHei', 'Arial'], 'axes.unicode_minus': False})

df = pd.read_csv(CSV, low_memory=False)
runs = df.sort_values('sample_index').groupby('run_id', as_index=False).first()

# Fig. 1: speed vs line tracking and wheel speed errors, with run-level observations.
fig, ax = plt.subplots(1, 2, figsize=(12, 4.8))
for rpm, g in runs.groupby('base_rpm'):
    g = g.dropna(subset=['line_pid_time_weighted_rmse'])
    ax[0].scatter([rpm]*len(g), g.line_pid_time_weighted_rmse, s=45, alpha=.8)
    g2 = g.dropna(subset=['fl_time_weighted_rmse_rpm'])
    ax[1].scatter([rpm]*len(g2), g2.fl_time_weighted_rmse_rpm, s=45, alpha=.8)
summary = runs.groupby('base_rpm').agg(line=('line_pid_time_weighted_rmse','median'), wheel=('fl_time_weighted_rmse_rpm','median'))
ax[0].plot(summary.index, summary.line, 'o-', color='#173f5f', label='每速度中位數')
ax[1].plot(summary.index, summary.wheel, 'o-', color='#b44436', label='每速度中位數')
ax[0].set(xlabel='基準轉速 (RPM)', ylabel='循跡誤差時間加權 RMSE (感測器刻度)', title='基準轉速與循跡誤差')
ax[1].set(xlabel='基準轉速 (RPM)', ylabel='FL 輪速時間加權 RMSE (RPM)', title='基準轉速與左前輪速誤差')
for a in ax: a.grid(alpha=.25); a.legend()
fig.tight_layout(); fig.savefig(OUT/'01_轉速與誤差.png', dpi=220); plt.close(fig)

# Fig. 2: Kp sweep points (single runs except repeated values); error bars show within-group spread.
kp = runs.dropna(subset=['motor_kp','fl_time_weighted_rmse_rpm']).groupby('motor_kp').agg(
    wheel=('fl_time_weighted_rmse_rpm','median'), lo=('fl_time_weighted_rmse_rpm','min'), hi=('fl_time_weighted_rmse_rpm','max'), n=('run_id','size')).reset_index()
fig, ax = plt.subplots(figsize=(8, 4.8))
ax.errorbar(kp.motor_kp, kp.wheel, yerr=[kp.wheel-kp.lo, kp.hi-kp.wheel], fmt='o-', capsize=3, color='#187a72')
ax.set(xlabel='輪速 PID Kp', ylabel='FL 輪速時間加權 RMSE (RPM)', title='輪速 Kp 掃描與速度誤差'); ax.grid(alpha=.3)
fig.tight_layout(); fig.savefig(OUT/'02_Kp掃描.png', dpi=220); plt.close(fig)

# Fig. 3: measured parameter-performance map; sparse combinations are shown as points, not interpolated.
valid = runs.dropna(subset=['base_rpm','motor_kp','fl_time_weighted_rmse_rpm'])
fig = plt.figure(figsize=(9, 6.5)); ax = fig.add_subplot(111, projection='3d')
sc = ax.scatter(valid.base_rpm, valid.motor_kp, valid.fl_time_weighted_rmse_rpm,
                c=valid.fl_time_weighted_rmse_rpm, cmap='viridis_r', s=45, alpha=.9)
ax.set(xlabel='基準轉速 (RPM)', ylabel='輪速 Kp', zlabel='FL 輪速 RMSE (RPM)', title='速度、Kp 與輪速誤差（三維實測點）')
fig.colorbar(sc, ax=ax, shrink=.65, pad=.12, label='RMSE (RPM)'); fig.tight_layout(); fig.savefig(OUT/'03_三維參數性能.png', dpi=220); plt.close(fig)

# Fig. 4: representative run, plot only valid general tracking samples.
line = df[df.control_mode_name.eq('line_pid')].copy()
line['line_error'] = pd.to_numeric(line.line_error, errors='coerce')
run_id = 'f79a5ba478a77a6f7cce186681bd850f123e03773feb1ace12d3285b3adb955a'
g = line[line.run_id.eq(run_id)]
fig, ax = plt.subplots(figsize=(9, 4.5)); ax.plot(g.t_ms/1000, g.line_error, lw=1.4, color='#2a6fbb')
ax.axhline(0, color='black', lw=.8); ax.set(xlabel='時間 (s)', ylabel='循跡位置誤差 (刻度)', title='150 RPM 代表趟次循跡誤差時間序列')
ax.grid(alpha=.25); fig.tight_layout(); fig.savefig(OUT/'04_循跡誤差時間序列.png', dpi=220); plt.close(fig)

# Markdown report with cautious, traceable claims.
rpm150 = runs[runs.base_rpm.eq(150)]
rpm240 = runs[runs.base_rpm.eq(240)]
kp3 = runs[runs.motor_kp.eq(3.0)].fl_time_weighted_rmse_rpm.median()
kp65 = runs[runs.motor_kp.eq(6.5)].fl_time_weighted_rmse_rpm.median()
kp0 = runs[runs.motor_kp.eq(0.0)].fl_time_weighted_rmse_rpm.median()
good = runs.dropna(subset=['line_pid_time_weighted_rmse'])
report = f'''# 自走車 PID 實驗數據分析與研究成果

資料來源：`pid_history.csv`（{len(df):,} 筆樣本、{runs.run_id.nunique()} 趟）。分析單位以 run 為主；摘要採各趟既有的時間加權 RMSE。循跡誤差單位為感測器位置刻度，輪速誤差為 RPM。CSV 的路線標籤多為空白，電壓與載重欄位也未填，因此結果是觀察性比較，不能視為嚴格控制變因的因果證明。

## 第一章：資料與控制模式

資料含循跡、脫線恢復、轉彎及避障等控制模式。循跡性能只用 `line_pid` 區間計算；不能把全白找線估計值混進一般循跡精度。時間加權指標可減少取樣間隔不等的偏差。全資料有 {df.control_mode_name.nunique()} 種控制模式，建議不同模式分層報告。

## 第二章：基準速度對循跡性能

150 RPM 有 {len(rpm150)} 趟，循跡時間加權 RMSE 中位數為 {rpm150.line_pid_time_weighted_rmse.median():.3f} 刻度；240 RPM 有 {len(rpm240)} 趟，中位數為 {rpm240.line_pid_time_weighted_rmse.median():.3f} 刻度。現有點位顯示高速度端誤差較大，但各速度重複次數不均（部分只有 1 趟），只能視為趨勢線索。

![基準轉速與誤差](研究分析圖/01_轉速與誤差.png)

## 第三章：輪速 Kp 與速度追蹤

Kp=0 的單趟 FL 輪速 RMSE 為 {kp0:.2f} RPM；Kp=3.0 為 {kp3:.2f} RPM；Kp=6.5 為 {kp65:.2f} RPM。數據支持提高 Kp 可降低輪速追蹤誤差的初步觀察；但 Kp 組多為單次、測試條件與其他參數未完全固定，因此不能據此宣稱最佳 Kp。

![Kp 掃描](研究分析圖/02_Kp掃描.png)

## 第四章：多參數性能分布（三維）

三維散點將基準 RPM、輪速 Kp 與 FL 輪速 RMSE 同時呈現。點位稀疏且參數組合不均，圖中不做曲面插值；它適合找出下一輪實驗空缺，不能解讀成已識別的連續最佳化曲面。

![三維參數性能](研究分析圖/03_三維參數性能.png)

## 第五章：單趟循跡誤差動態

代表趟次 `f79a5ba4`（150 RPM）原先報告的線誤差 RMSE 約 0.98 刻度、包含 4 筆恢復樣本；本圖僅繪 `line_pid` 樣本，供觀察誤差波動與偏移。原有軌跡圖對此速度只挑選一趟最低誤差紀錄，故不代表 150 RPM 組平均表現。

![循跡誤差時間序列](研究分析圖/04_循跡誤差時間序列.png)

## 第六章：編碼器軌跡與研究結論

既有共路徑圖呈現 150–240 RPM 的編碼器里程推算路徑，路徑分散可能來自控制誤差、輪胎滑移、場地差異與里程累積誤差。這不是外部定位的地面真實軌跡。綜合目前資料，可形成三項研究成果：

1. 建立 STM32 雙環控制遙測資料集，逐筆保存循跡、四輪目標／實際轉速、控制模式、時間戳與里程估計。
2. 取得基準轉速與循跡／輪速誤差的初步關聯；高速組輪速誤差中位數整體較高，循跡誤差也有上升跡象。
3. 觀察到輪速 Kp 增加與 FL 追蹤誤差下降的初步關聯，並建立可供後續重複試驗的 2D/3D 分析流程。

後續建議：固定電池、載重、路線、起點與所有非研究參數；每個參數組至少重複 5 趟；同時保存外部俯視定位真值。另以四輪合併 RMSE、循跡脫線／恢復次數、完成時間與軌跡偏差作為共同指標，避免僅用單一最佳趟次下結論。

## 圖表索引

- [基準轉速與誤差](研究分析圖/01_轉速與誤差.png)
- [輪速 Kp 掃描](研究分析圖/02_Kp掃描.png)
- [三維參數性能圖](研究分析圖/03_三維參數性能.png)
- [循跡誤差時間序列](研究分析圖/04_循跡誤差時間序列.png)
- [既有共路徑圖](rpm_trajectory_overlay_150_250_selected150.png)
'''
(Path(__file__).parent/'研究成果分析報告.md').write_text(report, encoding='utf-8')
print(f'Created report and figures in {OUT}; analyzed {len(df)} samples across {runs.run_id.nunique()} runs.')
