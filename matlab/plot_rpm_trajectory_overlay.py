from pathlib import Path
import textwrap
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

CSV = Path(r'C:\我的\大學\大三上\自主專題\PID測試資料\pid_history.csv')
OUT = Path(__file__).with_name('rpm_trajectory_overlay_150_250_selected150.png')
SELECTED_150_PREFIX = 'f79a5ba478a77a6f7cce186681bd850f123e03773feb1ace12d3285b3adb955a'


def trajectory(g):
    g = g.sort_values('t_ms').reset_index(drop=True)
    x_saved = pd.to_numeric(g['odom_x_cm'], errors='coerce').to_numpy()
    y_saved = pd.to_numeric(g['odom_y_cm'], errors='coerce').to_numpy()
    if np.isfinite(x_saved).all() and np.isfinite(y_saved).all():
        return x_saved, y_saved

    # Match estimateMecanumOdometry in live_pid_plot.m; wheel order FL, RL, FR, RR.
    wheel_rpm = g[['fl_rpm', 'rl_rpm', 'fr_rpm', 'rr_rpm']].apply(pd.to_numeric, errors='coerce').to_numpy(float)
    times = pd.to_numeric(g['t_ms'], errors='coerce').to_numpy(float) / 1000.0
    geom = np.array([[1, -1, -132.5], [1, 1, -125.0], [1, 1, 132.5], [1, -1, 125.0]], dtype=float)
    inv = np.linalg.pinv(geom)
    x = np.zeros(len(g)); y = np.zeros(len(g)); heading = np.zeros(len(g))
    interval_ok = pd.to_numeric(g.get('interval_valid', pd.Series(np.ones(len(g)))), errors='coerce').fillna(0).to_numpy(bool)
    wheel_mm_s = wheel_rpm * (np.pi * 60.0 / 60.0)
    for i in range(len(g)-1):
        dt = times[i+1] - times[i]
        valid = interval_ok[i] and np.isfinite(dt) and dt > 0 and np.isfinite(wheel_mm_s[i:i+2]).all()
        x[i+1], y[i+1], heading[i+1] = x[i], y[i], heading[i]
        if not valid:
            continue
        body = inv @ np.mean(wheel_mm_s[i:i+2], axis=0)
        dh = body[2] * dt
        mid = heading[i] + dh/2
        vx = body[0]*np.cos(mid) - body[1]*np.sin(mid)
        vy = body[0]*np.sin(mid) + body[1]*np.cos(mid)
        x[i+1] += vx*dt/10.0
        y[i+1] += vy*dt/10.0
        heading[i+1] += dh
    return x, y


df = pd.read_csv(CSV, low_memory=False)
records = []
for run_id, g in df.groupby('run_id', sort=False):
    g = g.sort_values('t_ms')
    rpm = int(round(pd.to_numeric(g['base_rpm'], errors='coerce').dropna().iloc[0]))
    x, y = trajectory(g)
    finite = np.isfinite(x) & np.isfinite(y)
    x, y = x[finite], y[finite]
    if len(x) < 2:
        continue
    # Align each run to the same initial point, preserving its relative path.
    x, y = x-x[0], y-y[0]
    path_len = float(np.hypot(np.diff(x), np.diff(y)).sum())
    displacement = float(np.hypot(x[-1], y[-1]))
    straight_ratio = displacement/path_len if path_len > 0 else 1.0
    records.append({'run_id':str(run_id), 'rpm':rpm, 'x':x, 'y':y, 'path':path_len,
                    'ratio':straight_ratio, 'endx':float(x[-1]), 'endy':float(y[-1])})

# Use the same geometric screening rules as the previous cleaned plot.
candidates = [r for r in records if r['ratio'] < 0.90 and r['path'] >= 280]
center = np.median([[r['endx'], r['endy']] for r in candidates], axis=0)
retained = [r for r in candidates if np.hypot(r['endx']-center[0], r['endy']-center[1]) <= 63]
selected = next((r for r in retained if r['run_id'] == SELECTED_150_PREFIX), None)
if selected is None:
    raise RuntimeError('Selected 150 RPM run did not pass the established route filters.')
plot_runs = [r for r in retained if r['rpm'] != 150] + [selected]
plot_runs.sort(key=lambda r: r['rpm'])

rpms = sorted({r['rpm'] for r in plot_runs})
colors = plt.get_cmap('turbo')(np.linspace(0.06, 0.94, max(len(rpms), 2)))
color_by_rpm = dict(zip(rpms, colors))
fig, ax = plt.subplots(figsize=(15, 9))
fig.subplots_adjust(left=0.09, right=0.78, top=0.86, bottom=0.20)
for r in plot_runs:
    is_selected = r['run_id'] == SELECTED_150_PREFIX
    ax.plot(r['x'], r['y'], color=color_by_rpm[r['rpm']], lw=3.2 if is_selected else 2.2,
            alpha=0.95, label=f"{r['rpm']} RPM" + (' (selected run)' if is_selected else ''))
    ax.scatter(r['x'][-1], r['y'][-1], s=34, color=color_by_rpm[r['rpm']], edgecolor='white', linewidth=0.6, zorder=4)
ax.scatter(0, 0, marker='*', s=240, color='#111827', edgecolor='white', linewidth=0.8, label='Common start', zorder=5)
ax.axhline(0, color='#aab2bf', lw=0.8); ax.axvline(0, color='#aab2bf', lw=0.8)
ax.grid(True, color='#d9dee7', linewidth=0.8)
ax.set_aspect('equal', adjustable='datalim')
ax.set_xlabel('Forward X (cm)'); ax.set_ylabel('Left Y (cm)')
ax.set_title('Common-Route Trajectories by Base RPM\n150 RPM represented by the lowest line-error run')
ax.legend(title='Base RPM', bbox_to_anchor=(1.02, 1), loc='upper left', frameon=True)
footer = (f"Filtered: removed near-straight paths (end displacement/path length ≥ 0.90), paths < 280 cm, and endpoints > 63 cm from dominant endpoint center ({center[0]:.1f}, {center[1]:.1f}) cm. "
          f"At 150 RPM, only run {SELECTED_150_PREFIX[:8]} is shown (line-error RMSE 1.23; 4 recovery samples). "
          'Geometry: 60 mm wheels; 120 mm wheelbase; 145/130 mm front/rear track. Encoder odometry estimate; wheel slip is not corrected.')
fig.text(0.04, 0.035, textwrap.fill(footer, width=175),
         ha='left', va='bottom', fontsize=8, color='#465569')
fig.savefig(OUT, dpi=300, bbox_inches='tight')
print(f'Saved {OUT}')
print(f'Filtered runs: {len(retained)}; displayed runs: {len(plot_runs)}; 150 RPM count displayed: 1')
print('Displayed RPM counts:', {rpm:sum(r['rpm']==rpm for r in plot_runs) for rpm in sorted({r['rpm'] for r in plot_runs})})
print(f'150 RPM selected path={selected["path"]:.1f} cm, endpoint=({selected["endx"]:.1f}, {selected["endy"]:.1f}) cm, straightness ratio={selected["ratio"]:.3f}')
plt.close(fig)
