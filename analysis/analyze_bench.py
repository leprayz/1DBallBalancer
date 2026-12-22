"""Evaluate the benchmark log of the V1 rig.

Usage:  python analysis/analyze_bench.py [data/bench_run1.csv]
Needs:  numpy, matplotlib
Output: docs/images/bench_*.png and a printed summary (copied into docs/results.md)
"""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
src = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "data" / "bench_run1.csv"
OUT = ROOT / "docs" / "images"

ORANGE, DARK, BLUE, GREY, RED = "#E8681A", "#34373C", "#2F6DB5", "#A7ADB5", "#C2331F"
plt.rcParams.update({
    "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": "#E3E6EA", "grid.linewidth": 0.7,
    "axes.edgecolor": "#6B7078", "axes.labelcolor": DARK, "xtick.color": DARK, "ytick.color": DARK,
    "figure.dpi": 100, "savefig.dpi": 200, "savefig.bbox": "tight",
})

# ---------------------------------------------------------------- load
rows = []
for line in src.read_text(encoding="utf-8").splitlines():
    line = line.strip()
    if not line or line.startswith("#") or line.startswith("t_ms"):
        continue
    p = line.split(",")
    rows.append([float(p[0])] + [float(x) for x in p[2:]])
A = np.array(rows)
t = (A[:, 0] - A[0, 0]) / 1000.0
sp, raw, pos, vel, ff, pt, it, dterm, out, pitch = (A[:, k] for k in range(1, 11))
err = sp - pos
dts = np.diff(t)
T_STEP, T_SINE = 4.0, 10.0          # events of the bench sequence in the firmware

res = {}

# ---------------------------------------------------------------- phases
def stats(mask):
    e = err[mask]
    return dict(n=int(mask.sum()), mae=np.abs(e).mean(), rmse=np.sqrt((e ** 2).mean()),
                peak=np.abs(e).max(), bias=e.mean())

phases = {
    "all": np.ones_like(t, bool),
    "hold (0-4 s, 16 cm)": t < T_STEP,
    "step (4-10 s, 28 cm)": (t >= T_STEP) & (t < T_SINE),
    "sine (10-22 s)": t >= T_SINE,
}
res["phases"] = {k: stats(v) for k, v in phases.items()}

# ---------------------------------------------------------------- timing
res["fs"] = 1 / dts.mean()
res["dt_median"] = np.median(dts)
res["late_frames"] = int((dts > 0.06).sum())

# ---------------------------------------------------------------- limit cycle
def peak_freq(mask, sig):
    tt, s = t[mask], sig[mask]
    tu = np.arange(tt[0], tt[-1], 0.035)
    su = np.interp(tu, tt, s)
    su = (su - su.mean()) * np.hanning(len(su))
    F = np.abs(np.fft.rfft(su, 8192))
    fr = np.fft.rfftfreq(8192, 0.035)
    k = np.argmax(F * (fr > 0.25))
    return fr[k]

res["f_hold"] = peak_freq(t < T_STEP, pos)
res["f_end"] = peak_freq(t >= 15, pos)
res["hold_pp"] = pos[t < T_STEP].max() - pos[t < T_STEP].min()

# ---------------------------------------------------------------- servo lag
tu = np.arange(0, t[-1], 0.004)
o = np.interp(tu, t, out); o -= o.mean()
pch = np.interp(tu, t, pitch); pch -= pch.mean()
lags = np.arange(0, 150)
cc = np.array([np.corrcoef(o[:len(o) - L], pch[L:])[0, 1] for L in lags])
res["lag_s"] = lags[cc.argmax()] * 0.004
res["lag_corr"] = cc.max()
res["amp_ratio"] = pitch.std() / out.std()

# ---------------------------------------------------------------- static friction in the step phase
m_ss = (t >= 7) & (t < 10)
res["step_stall_pos"] = pos[m_ss].mean()
res["step_stall_sd"] = pos[m_ss].std()
res["step_stall_tilt"] = pitch[m_ss].mean()
res["step_shortfall"] = 28 - pos[m_ss].mean()
res["mu_est"] = np.sin(np.radians(pitch[m_ss].mean()))
t_rise = lambda thr: t[(t > T_STEP) & (pos >= thr)][0] - T_STEP
res["t_20"], res["t_24"] = t_rise(20), t_rise(24)

# ---------------------------------------------------------------- sensor noise by distance
resid = raw - pos
bins = [(10, 20), (20, 25), (25, 30), (30, 45)]
res["noise"] = []
for lo, hi in bins:
    mk = (pos >= lo) & (pos < hi)
    res["noise"].append((lo, hi, int(mk.sum()), resid[mk].std(), np.abs(resid[mk]).max()))
res["outliers"] = int((np.abs(resid) > 3).sum())

# ---------------------------------------------------------------- sine tracking
ms = t >= T_SINE
res["sine_peak_t"] = t[ms][np.argmax(np.abs(err[ms]))]
res["sine_peak_err"] = np.abs(err[ms]).max()
res["pos_max"] = pos.max()
res["pos_max_t"] = t[pos.argmax()]

# ---------------------------------------------------------------- controller activity
res["rms"] = dict(ff=np.sqrt((ff ** 2).mean()), p=np.sqrt((pt ** 2).mean()), d=np.sqrt((dterm ** 2).mean()))
res["chatter_deg_s"] = np.abs(np.diff(out)).mean() / dts.mean()
res["delay_phase_deg"] = 360 * res["f_hold"] * (res["lag_s"] + dts.mean())

# ================================================================ figures
OUT.mkdir(parents=True, exist_ok=True)

# --- 1: overview
fig, ax = plt.subplots(3, 1, figsize=(8.2, 7.4), sharex=True, gridspec_kw=dict(height_ratios=[2.2, 1.3, 1.3]))
for a in ax:
    a.axvspan(0, T_STEP, color="#F4F6F8", lw=0)
    a.axvspan(T_SINE, t[-1], color="#F4F6F8", lw=0)
ax[0].plot(t, raw, ".", ms=3, color=GREY, label="raw ToF")
ax[0].plot(t, pos, color=BLUE, lw=1.6, label="Kalman estimate")
ax[0].plot(t, sp, "--", color=ORANGE, lw=1.6, label="set point")
ax[0].set_ylabel("position (cm)"); ax[0].set_ylim(10, 44)
ax[0].legend(ncol=3, loc="upper left", frameon=False, bbox_to_anchor=(0.0, 0.9))
for x, s in ((2, "hold"), (7, "step"), (16, "sine")):
    ax[0].text(x, 43.3, s, ha="center", va="top", color="#6B7078", fontsize=8)
ax[1].axhline(0, color="#6B7078", lw=0.6)
ax[1].plot(t, out, "--", color=DARK, lw=1.2, label="command")
ax[1].plot(t, pitch, color=ORANGE, lw=1.5, label="IMU angle")
ax[1].set_ylabel("beam angle (deg)"); ax[1].legend(ncol=2, loc="upper center", frameon=False, bbox_to_anchor=(0.5, 1.25))
ax[2].axhline(0, color="#6B7078", lw=0.6)
ax[2].plot(t, ff, color=BLUE, lw=1.3, label="feedforward")
ax[2].plot(t, pt, color=ORANGE, lw=1.1, label="P")
ax[2].plot(t, dterm, color="#8A4FA0", lw=1.0, label="D")
ax[2].set_ylabel("terms (deg)"); ax[2].set_xlabel("time (s)")
ax[2].legend(ncol=3, loc="lower center", frameon=False, bbox_to_anchor=(0.5, 1.0))
ax[2].set_xlim(0, t[-1])
fig.savefig(OUT / "bench_overview.png"); plt.close(fig)

# --- 2: servo lag
fig, ax = plt.subplots(1, 2, figsize=(8.2, 3.2), gridspec_kw=dict(width_ratios=[1.5, 1]))
sel = (t >= 0) & (t < 4)
ax[0].plot(t[sel], out[sel], "--", color=DARK, lw=1.3, label="command")
ax[0].plot(t[sel], pitch[sel], color=ORANGE, lw=1.6, label="measured")
ax[0].plot(t[sel] - res["lag_s"], pitch[sel], color=ORANGE, lw=1.0, alpha=0.45, label=f"measured shifted by {res['lag_s']*1000:.0f} ms")
ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("beam angle (deg)")
ax[0].legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0.0, 1.32), ncol=3)
ax[1].plot(lags * 4, cc, color=BLUE, lw=1.6)
ax[1].axvline(res["lag_s"] * 1000, color=ORANGE, ls="--", lw=1.2)
ax[1].text(res["lag_s"] * 1000 + 8, cc.min() + 0.05, f"{res['lag_s']*1000:.0f} ms", color=ORANGE)
ax[1].set_xlabel("delay (ms)"); ax[1].set_ylabel("correlation")
fig.savefig(OUT / "bench_servo_lag.png"); plt.close(fig)

# --- 3: sensor noise and friction
fig, ax = plt.subplots(1, 2, figsize=(8.2, 3.2))
ax[0].plot(pos, resid, ".", ms=3, color=BLUE, alpha=0.7)
ax[0].axhline(0, color="#6B7078", lw=0.6)
centres = [(lo + min(hi, 40)) / 2 for lo, hi, *_ in res["noise"]]
ax[0].set_xlabel("ball position (cm)"); ax[0].set_ylabel("raw ToF minus estimate (cm)")
ax[0].set_title("noise grows with distance", fontsize=9, color=DARK)
m = (t >= T_STEP) & (t < T_SINE)
ax[1].plot(t[m], pos[m], color=BLUE, lw=1.6, label="position")
ax[1].plot(t[m], sp[m], "--", color=ORANGE, lw=1.4, label="set point")
ax[1].set_xlabel("time (s)"); ax[1].set_ylabel("position (cm)")
ax2 = ax[1].twinx(); ax2.spines["right"].set_visible(True); ax2.grid(False)
ax2.plot(t[m], pitch[m], color=DARK, lw=1.1, label="beam angle")
ax2.set_ylabel("beam angle (deg)")
h1, l1 = ax[1].get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
ax[1].legend(h1 + h2, l1 + l2, frameon=False, fontsize=8, loc="lower right")
ax[1].set_title("ball stalls short of the target", fontsize=9, color=DARK)
fig.savefig(OUT / "bench_noise_friction.png"); plt.close(fig)

# ================================================================ print summary
print(f"samples {len(t)}  duration {t[-1]:.2f} s  rate {res['fs']:.1f} Hz  frames > 60 ms: {res['late_frames']}")
print("\nphase                      n   MAE    RMSE   peak   bias   (cm)")
for k, v in res["phases"].items():
    print(f"{k:24s} {v['n']:4d} {v['mae']:5.2f}  {v['rmse']:5.2f}  {v['peak']:5.2f}  {v['bias']:+5.2f}")
print(f"\nhold: oscillation {res['f_hold']:.2f} Hz (period {1/res['f_hold']:.2f} s), peak-to-peak {res['hold_pp']:.1f} cm; late in the run {res['f_end']:.2f} Hz")
print(f"servo lag (command -> measured angle): {res['lag_s']*1000:.0f} ms, correlation {res['lag_corr']:.2f}, amplitude ratio {res['amp_ratio']:.2f}")
print(f"phase lag of lag+sample at the oscillation: {res['delay_phase_deg']:.0f} deg")
print(f"step: ball reaches 20 cm after {res['t_20']:.2f} s, 24 cm after {res['t_24']:.2f} s, then stalls at {res['step_stall_pos']:.1f} +- {res['step_stall_sd']:.1f} cm "
      f"({res['step_shortfall']:.1f} cm short) with the beam at {res['step_stall_tilt']:.2f} deg -> mu_r ~ {res['mu_est']:.3f}")
print("noise (raw - estimate) by distance:")
for lo, hi, n, sd, mx in res["noise"]:
    print(f"   {lo}-{hi} cm: n={n:3d}  std {sd:.2f} cm  max {mx:.2f} cm")
print(f"raw samples more than 3 cm from the estimate: {res['outliers']} of {len(t)}")
print(f"sine: worst error {res['sine_peak_err']:.1f} cm at t = {res['sine_peak_t']:.1f} s; ball peaks at {res['pos_max']:.1f} cm at t = {res['pos_max_t']:.1f} s")
print(f"rms of terms (deg): FF {res['rms']['ff']:.2f}  P {res['rms']['p']:.2f}  D {res['rms']['d']:.2f}; command activity {res['chatter_deg_s']:.1f} deg/s")
