"""Gyro pattern + gait-event detection timing for the 2026-10-10 / 10-12 sched logs.

Replays the gait FSM (fsm.py = Python port of src/gait_fsm.cpp, validated
against the online detection_count: 99.9-100 % of events within 0.5 ms) on
every logged IMU sample, cuts clean strides, and draws:
  fig1_timeseries.png    a few seconds of walking with every detection marked
  fig2_cycle_pattern.png gyro_z vs % gait cycle, median + IQR, event positions
  fig3_event_zoom.png    gyro_z aligned on each detection, with its reference point
  fig4_delays.png        detection delay vs gyro-defined reference points
  stride_table.csv       one row per clean stride
"""
import glob, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from fsm import replay, CURRENT, PREVIOUS  # noqa: E402

DATA = sys.argv[1]
OUT = HERE
FS = 100.0
DT = 1.0 / FS
HO_ONSET = -0.1  # rad/s

# palette (reference categorical slots 1-4, light mode) + text inks
C_HS, C_FF, C_HO, C_TO = "#257de0", "#f47230", "#00b894", "#f2a600"
EV_COL = {"HS": C_HS, "FF": C_FF, "HO": C_HO, "TO": C_TO}
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
RAW = "#b8b8b8"
plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
    "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.5,
    "legend.frameon": False, "figure.dpi": 130, "savefig.bbox": "tight",
})


def session_of(name):
    return "2026-10-10" if name.startswith("20261010") else "2026-10-12"


def slip_mask_times(d):
    """Times (IMU rows, both feet) where either drive had a non-zero command."""
    ts = []
    for f in ("left", "right"):
        imu = d[f"{f}_imu"]
        ts.append(imu[d[f"{f}_cmd"] != 0, 0])
    return np.sort(np.concatenate(ts))


def near(sorted_t, a, b):
    i = np.searchsorted(sorted_t, a)
    return i < len(sorted_t) and sorted_t[i] <= b


strides = []      # dicts
examples = {}     # (log, foot) -> signals for fig1
for path in sorted(glob.glob(os.path.join(DATA, "*.npz"))):
    name = os.path.basename(path)[:-4]
    d = np.load(path)
    slip_t = slip_mask_times(d)
    for foot in ("left", "right"):
        Foot = foot.capitalize()
        imu = d[f"{foot}_imu"]
        t = imu[:, 0]
        ev, (gr, gf, st) = replay(t, imu[:, 1], CURRENT, Foot, keep_signal=True)
        gr = np.asarray(gr); gf = np.asarray(gf)
        # proxy reference: the mocap-checked HS setting (drop 1.5, cap 2.5; +21 ms median vs contact)
        ev_prev, _ = replay(t, imu[:, 1], PREVIOUS, Foot)
        hs_prev = np.array([e[1] for e in ev_prev if e[0] == "HS"])
        if name.endswith("trial1") and True:
            examples[(name, Foot)] = (t, gr, gf, np.asarray(st), ev)
        hs_idx = [k for k, e in enumerate(ev) if e[0] == "HS"]
        for a, b in zip(hs_idx[:-1], hs_idx[1:]):
            seq = ev[a:b + 1]
            labels = [e[0] for e in seq]
            if labels != ["HS", "FF", "HO", "TO", "HS"]:
                continue
            hs1, ff, ho, to, hs2 = seq
            cyc = hs2[1] - hs1[1]
            if not (0.8 <= cyc <= 2.0):
                continue
            if near(slip_t, hs1[1] - 1.5, hs2[1] + 1.0):
                continue  # perturbed or recovery stride
            i_hs1, i_ff, i_ho, i_to, i_hs2 = (e[4] for e in seq)
            # swing peak and zero-cross before HS2
            seg = slice(i_to, i_hs2 + 30)
            sw = gr[i_to:i_hs2 + 1]
            i_pk = i_to + int(np.argmax(sw))
            zc = None
            for k in range(i_pk, min(i_hs2 + 30, len(gr) - 1)):
                if gr[k] >= 0 > gr[k + 1]:
                    zc = t[k] + DT * gr[k] / (gr[k] - gr[k + 1])
                    break
            # HO reference: onset of the heel-off descent = last downward crossing of
            # raw gyro_z through HO_ONSET before the HO detection (0 itself is useless:
            # the flat-foot gyro dithers around 0 by +-0.05 rad/s)
            ho_zc = None
            for k in range(i_ho, i_ff, -1):
                if gr[k - 1] >= HO_ONSET > gr[k]:
                    ho_zc = t[k - 1] + DT * (gr[k - 1] - HO_ONSET) / (gr[k - 1] - gr[k])
                    break
            # TO reference: push-off trough of the raw gyro (+-300 ms around the detection,
            # before the swing rotation starts)
            lo, hi = max(i_ho, i_to - 30), min(i_to + 30, i_hs2)
            i_tr = lo + int(np.argmin(gr[lo:hi]))
            # FF reference: start of the |raw gyro| < ff_gyro_max run that triggered FF
            j = np.searchsorted(hs_prev, hs2[1])
            cand = hs_prev[max(0, j - 1):j + 1]
            prox = cand[np.argmin(abs(cand - hs2[1]))] if len(cand) else np.nan
            strides.append(dict(
                log=name, session=session_of(name), foot=Foot,
                t_hs=hs1[1], cycle=cyc, i_hs1=i_hs1,
                ff=ff[1] - hs1[1], ho=ho[1] - hs1[1], to_detect=to[1] - hs1[1],
                to_stamp=to[2] - hs1[1], to_kind=to[3],
                hs2_why=hs2[3],
                d_hs_zero=(hs2[1] - zc) if zc is not None else np.nan,
                d_hs_peak=hs2[1] - t[i_pk],
                d_hs_proxy=(hs2[1] - prox) if abs(hs2[1] - prox) < 0.25 else np.nan,
                hs_gyro=gr[i_hs2], peak_gyro=gr[i_pk],
                d_ff_onset=ff[1] - t[i_ff - (CURRENT["stance_events"]["ff_min_ms"] // 10 - 1)],
                d_ho_zero=(ho[1] - ho_zc) if ho_zc is not None else np.nan,
                d_to_trough=to[1] - t[i_tr],
                d_tostamp_trough=to[2] - t[i_tr],
                _gr=gr, _t=t, _idx=(i_hs1, i_ff, i_ho, i_to, i_hs2, i_tr, i_pk),
            ))

S = strides
arr = lambda k, sel=None: np.array([s[k] for s in (sel if sel is not None else S)], float)

# ---------------- table -----------------
keys = ["log", "session", "foot", "t_hs", "cycle", "ff", "ho", "to_detect", "to_stamp", "to_kind",
        "hs2_why", "d_hs_zero", "d_hs_peak", "d_hs_proxy", "hs_gyro", "peak_gyro", "d_ff_onset",
        "d_ho_zero", "d_to_trough", "d_tostamp_trough"]
with open(os.path.join(OUT, "stride_table.csv"), "w") as fh:
    fh.write(",".join(keys) + "\n")
    for s in S:
        fh.write(",".join(f"{s[k]:.4f}" if isinstance(s[k], float) else str(s[k]) for k in keys) + "\n")

# ---------------- fig1: time series -----------------
# pick a 6 s window of steady walking in trial 1 with 4+ clean right strides in a row
r_tr1 = [s for s in S if s["log"].endswith("trial1") and s["foot"] == "Right"]
t0 = None
for k in range(len(r_tr1) - 4):
    if r_tr1[k + 4]["t_hs"] - r_tr1[k]["t_hs"] < 7:
        t0 = r_tr1[k]["t_hs"] - 0.3
        break
fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
for ax, Foot in zip(axes, ("Left", "Right")):
    key = [k for k in examples if k[1] == Foot][0]
    t, gr, gf, st, ev = examples[key]
    m = (t >= t0) & (t <= t0 + 6)
    tt = t[m] - t0
    # stance shading
    stm = st[m]
    edges = np.flatnonzero(np.diff(np.r_[0, stm == 0, 0]))
    for a, b in zip(edges[::2], edges[1::2]):
        ax.axvspan(tt[a], tt[min(b, len(tt) - 1)], color="#f3f3f3", lw=0, zorder=0)
    ax.plot(tt, gr[m], color=RAW, lw=1.0, label="raw gyro_z (sign-normalised)")
    ax.plot(tt, gf[m], color=INK, lw=1.5, label="MA-5 filtered (FSM input)")
    ax.axhline(0, color=INK2, lw=0.6)
    ax.axhline(CURRENT["to_threshold"], color=INK2, lw=0.8, ls=":")
    ax.text(6.02, CURRENT["to_threshold"], "to_threshold\n-1.75", color=INK2, fontsize=7, va="center")
    ax.axhline(CURRENT["hs_contact"]["contact_gyro_max"], color=INK2, lw=0.8, ls=":")
    ax.text(6.02, 1.0, "contact_gyro_max\n1.0", color=INK2, fontsize=7, va="center")
    for lab, td, te, det, i in ev:
        if not (t0 <= td <= t0 + 6) or lab not in EV_COL:
            continue
        x = td - t0
        ax.plot([x], [gr[i]], "o", ms=8, mfc=EV_COL[lab], mec="white", mew=2, zorder=5)
        ax.annotate(lab, (x, gr[i]), xytext=(0, 9 if lab in ("HS", "HO") else -14),
                    textcoords="offset points", ha="center", fontsize=8, color=INK, weight="bold")
        if lab == "TO" and abs(te - td) > 1e-6:
            ax.plot([te - t0, x], [gr[i], gr[i]], color=C_TO, lw=2)
    ax.set_ylabel(f"{Foot}  gyro_z [rad/s]")
    ax.set_xlim(0, 6)
axes[0].legend(loc="upper left", ncol=2)
axes[0].set_title("2026-10-10 trial 1, steady walking - every detection on the sample where the FSM "
                  "declared it (shaded = Stance)", loc="left", fontsize=10, color=INK)
axes[1].set_xlabel("time [s]")
fig.savefig(os.path.join(OUT, "fig1_timeseries.png"))
plt.close(fig)

# ---------------- fig2: % gait cycle -----------------
pct = np.linspace(0, 100, 201)
fig, axes = plt.subplots(2, 2, figsize=(11, 6.5), sharex=True, sharey=True)
for r, sess in enumerate(("2026-10-10", "2026-10-12")):
    for c, Foot in enumerate(("Left", "Right")):
        ax = axes[r, c]
        sel = [s for s in S if s["session"] == sess and s["foot"] == Foot]
        curves = []
        for s in sel:
            i1, *_, i2, _, _ = s["_idx"]
            x = (s["_t"][i1:i2 + 1] - s["_t"][i1]) / s["cycle"] * 100
            curves.append(np.interp(pct, x, s["_gr"][i1:i2 + 1]))
        curves = np.array(curves)
        q1, med, q3 = np.percentile(curves, [25, 50, 75], axis=0)
        ax.fill_between(pct, q1, q3, color="#d9d9d9", lw=0, label="IQR")
        ax.plot(pct, med, color=INK, lw=1.8, label="median")
        ax.axhline(0, color=INK2, lw=0.6)
        for lab, k in (("FF", "ff"), ("HO", "ho"), ("TO", "to_detect")):
            p = np.array([s[k] / s["cycle"] * 100 for s in sel])
            m = np.median(p)
            lo_, hi_ = np.percentile(p, [10, 90])
            y = -4.6
            ax.plot([lo_, hi_], [y, y], color=EV_COL[lab], lw=3, solid_capstyle="round")
            ax.plot([m], [y], "o", ms=8, mfc=EV_COL[lab], mec="white", mew=2)
            ax.axvline(m, color=EV_COL[lab], lw=1, ls="--")
            ax.text(m, y - 0.9, f"{lab}\n{m:.0f}%", ha="center", va="top", fontsize=7.5, color=INK)
        ax.text(0.5, -4.6 - 0.9, "HS\n0%", ha="left", va="top", fontsize=7.5, color=INK)
        ax.set_title(f"{sess}  {Foot}   n={len(sel)} strides, cycle "
                     f"{np.median([s['cycle'] for s in sel]):.2f} s", loc="left", fontsize=9.5)
        ax.set_ylim(-7.2, 7.5)
        if c == 0:
            ax.set_ylabel("gyro_z [rad/s]")
        if r == 1:
            ax.set_xlabel("% gait cycle (HS = 0, next HS = 100)")
axes[0, 0].legend(loc="upper left")
fig.suptitle("Gyro pattern per stride (clean strides, slips +-1.5 s excluded). Dot = median detection, "
             "bar = p10-p90", x=0.01, ha="left", fontsize=10, color=INK)
fig.savefig(os.path.join(OUT, "fig2_cycle_pattern.png"))
plt.close(fig)

# ---------------- fig3: zoom aligned on each detection -----------------
win = np.arange(-35, 21)  # samples
fig, axes = plt.subplots(1, 4, figsize=(13, 3.6), sharey=False)
specs = [
    ("HS", 4, "next HS (detect)", lambda s: s["d_hs_zero"], "gyro 0-cross"),
    ("FF", 1, "FF (detect)", lambda s: s["d_ff_onset"], "flat-run start"),
    ("HO", 2, "HO (detect)", lambda s: s["d_ho_zero"], "descent onset\n (-0.1 rad/s)"),
    ("TO", 3, "TO (detect)", lambda s: s["d_to_trough"], "push-off trough"),
]
for ax, (lab, j, title, dref, refname) in zip(axes, specs):
    segs = []
    for s in S:
        i = s["_idx"][j]
        if i + win[0] < 0 or i + win[-1] >= len(s["_gr"]):
            continue
        segs.append(s["_gr"][i + win])
    segs = np.array(segs)
    q1, med, q3 = np.percentile(segs, [25, 50, 75], axis=0)
    x = win * 10
    ax.fill_between(x, q1, q3, color="#d9d9d9", lw=0)
    ax.plot(x, med, color=INK, lw=1.8)
    ax.axvline(0, color=EV_COL[lab], lw=2)
    ax.axhline(0, color=INK2, lw=0.6)
    r = np.nanmedian([dref(s) for s in S]) * -1000
    ax.axvline(r, color=INK2, lw=1, ls="--")
    ax.text(r, ax.get_ylim()[1], f" {refname}\n {r:+.0f} ms", fontsize=7.5, va="top",
            ha="right" if r < 0 else "left", color=INK2)
    ax.set_title(f"{lab}: aligned on detection", loc="left", fontsize=9.5)
    ax.set_xlabel("ms from detection")
axes[0].set_ylabel("raw gyro_z [rad/s]")
fig.suptitle("Where each event fires on the waveform (all clean strides, both feet, both days; "
             "median + IQR)", x=0.01, ha="left", fontsize=10, color=INK)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig3_event_zoom.png"))
plt.close(fig)

# ---------------- fig4: delays -----------------
fig, axes = plt.subplots(1, 4, figsize=(13, 3.4))
dspecs = [
    ("HS", "d_hs_proxy", "HS detect - HS with drop 1.5/cap 2.5\n(mocap: that setting = contact +21 ms)"),
    ("HS", "d_hs_zero", "HS detect - gyro 0-cross\n(negative = before 0-cross)"),
    ("HO", "d_ho_zero", "HO detect - descent onset\n(raw gyro < -0.1 rad/s)"),
    ("TO", "d_to_trough", "TO detect - push-off trough\n(negative = before trough)"),
]
for ax, (lab, k, xl) in zip(axes, dspecs):
    v = arr(k) * 1000
    v = v[np.isfinite(v)]
    lo, hi = np.percentile(v, [0.5, 99.5])
    bins = np.arange(np.floor(lo / 10) * 10 - 5, np.ceil(hi / 10) * 10 + 15, 10)
    ax.hist(v, bins=bins, color=EV_COL[lab], edgecolor="white", linewidth=2)
    m = np.median(v)
    p10, p90 = np.percentile(v, [10, 90])
    ax.axvline(m, color=INK, lw=1.2)
    ax.set_title(f"median {m:+.0f} ms  (p10 {p10:+.0f}, p90 {p90:+.0f}), n={len(v)}",
                 loc="left", fontsize=8.5)
    ax.set_xlabel(xl + "  [ms]", fontsize=8)
    ax.grid(axis="x", visible=False)
axes[0].set_ylabel("strides")
fig.suptitle("Detection delay relative to gyro-defined reference points (10 ms bins = one IMU sample)",
             x=0.01, ha="left", fontsize=10, color=INK)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig4_delays.png"))
plt.close(fig)

# ---------------- text summary -----------------
def q(k, sel=None, scale=1000):
    v = arr(k, sel) * scale
    v = v[np.isfinite(v)]
    return f"{np.median(v):+7.0f} (p10 {np.percentile(v,10):+5.0f}, p90 {np.percentile(v,90):+5.0f})"

lines = [f"clean strides: {len(S)}"]
for sess in ("2026-10-10", "2026-10-12"):
    for Foot in ("Left", "Right"):
        sel = [s for s in S if s["session"] == sess and s["foot"] == Foot]
        lines.append(f"{sess} {Foot}: n={len(sel)} cycle {q('cycle', sel)}  FF {q('ff', sel)}  "
                     f"HO {q('ho', sel)}  TO {q('to_detect', sel)}  ms after HS")
for k in ("d_hs_proxy", "d_hs_zero", "d_hs_peak", "d_ff_onset", "d_ho_zero", "d_to_trough",
          "d_tostamp_trough"):
    lines.append(f"{k:18s} {q(k)} ms")
lines.append(f"hs_gyro at detection  median {np.median(arr('hs_gyro')):.2f} rad/s; swing peak {np.median(arr('peak_gyro')):.2f} rad/s")
why = [s["hs2_why"] for s in S]
lines.append(f"HS trigger: drop {why.count('drop')}  zero {why.count('zero')}")
kinds = [s["to_kind"] for s in S]
lines.append(f"TO detector: inflection {kinds.count('inflection')}  trough {kinds.count('trough')}")
open(os.path.join(OUT, "summary.txt"), "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
