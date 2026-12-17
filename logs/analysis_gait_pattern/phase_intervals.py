"""Gait-phase intervals (HS->FF->HO->TO->HS) of normal walking, from stride_table.csv
(clean strides of the 2026-10-10/12 logs, slips +-1.5 s excluded; event times = device
detections, TO = event stamp). Writes phase_intervals.csv/.md and fig5_phase_intervals.png."""
import csv, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
rows = list(csv.DictReader(open(os.path.join(HERE, "stride_table.csv"))))

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
SEG = [("Early stance\nHS→FF", "#257de0"), ("Mid stance\nFF→HO", "#f47230"),
       ("Late stance\nHO→TO", "#00b894"), ("Swing\nTO→HS", "#f2a600")]
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "figure.dpi": 130, "savefig.bbox": "tight"})


def intervals(sel):
    f = lambda k: np.array([float(r[k]) for r in sel]) * 1000
    ff, ho, to, cyc = f("ff"), f("ho"), f("to_stamp"), f("cycle")
    return {
        "HS→FF (early stance)": ff,
        "FF→HO (mid stance)": ho - ff,
        "HO→TO (late stance)": to - ho,
        "Stance HS→TO": to,
        "Swing TO→HS": cyc - to,
        "Gait cycle HS→HS": cyc,
        "_ff": ff, "_ho": ho, "_to": to, "_cyc": cyc,
    }


groups = {"Left": [r for r in rows if r["foot"] == "Left"],
          "Right": [r for r in rows if r["foot"] == "Right"],
          "Both": rows}
res = {g: intervals(s) for g, s in groups.items()}
keys = [k for k in res["Both"] if not k.startswith("_")]

# ---- table ----
with open(os.path.join(HERE, "phase_intervals.csv"), "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    w.writerow(["interval", "foot", "n", "mean_ms", "sd_ms", "mean_pct_cycle", "sd_pct_cycle"])
    for k in keys:
        for g in ("Left", "Right", "Both"):
            v = res[g][k]; p = v / res[g]["_cyc"] * 100
            w.writerow([k, g, len(v), f"{v.mean():.1f}", f"{v.std(ddof=1):.1f}",
                        f"{p.mean():.1f}", f"{p.std(ddof=1):.1f}"])
md = ["| 구간 | 왼발 (ms) | 오른발 (ms) | 양발 (ms) | 양발 (% 주기) |", "|---|---|---|---|---|"]
for k in keys:
    cells = [f"{res[g][k].mean():.0f} ± {res[g][k].std(ddof=1):.0f}" for g in ("Left", "Right", "Both")]
    p = res["Both"][k] / res["Both"]["_cyc"] * 100
    md.append(f"| {k} | " + " | ".join(cells) + f" | {p.mean():.1f} ± {p.std(ddof=1):.1f} |")
md.append(f"\nn = {len(groups['Left'])} (Left), {len(groups['Right'])} (Right) strides; mean ± SD across strides")
open(os.path.join(HERE, "phase_intervals.md"), "w", encoding="utf-8").write("\n".join(md) + "\n")
print("\n".join(md))

# ---- figure: stacked mean bars + SD whiskers at each event boundary ----
fig, ax = plt.subplots(figsize=(10, 3.4))
feet = ["Left", "Right"]
for yi, g in enumerate(feet):
    R = res[g]
    bounds = [0, R["_ff"].mean(), R["_ho"].mean(), R["_to"].mean(), R["_cyc"].mean()]
    sds = [0, R["_ff"].std(ddof=1), R["_ho"].std(ddof=1), R["_to"].std(ddof=1), R["_cyc"].std(ddof=1)]
    segs = [R["HS→FF (early stance)"], R["FF→HO (mid stance)"], R["HO→TO (late stance)"], R["Swing TO→HS"]]
    for s, ((lab, col), v) in enumerate(zip(SEG, segs)):
        ax.barh(yi, bounds[s + 1] - bounds[s], left=bounds[s], height=0.5, color=col,
                edgecolor="white", linewidth=2)
        ax.text((bounds[s] + bounds[s + 1]) / 2, yi, f"{v.mean():.0f} ± {v.std(ddof=1):.0f}",
                ha="center", va="center", fontsize=8.5, color=INK, weight="bold")
    for b, sd, ev in zip(bounds[1:], sds[1:], ("FF", "HO", "TO", "HS")):
        ax.errorbar(b, yi + 0.36, xerr=sd, fmt="none", ecolor=INK, elinewidth=1.2, capsize=3)
        ax.text(b, yi + 0.5, ev, ha="center", va="bottom", fontsize=8, color=INK2)
    ax.text(0, yi + 0.5, "HS", ha="center", va="bottom", fontsize=8, color=INK2)
ax.set_yticks(range(len(feet)))
ax.set_yticklabels([f"{g}\n(n={len(groups[g])})" for g in feet])
ax.set_ylim(-0.5, len(feet) - 0.05)
ax.invert_yaxis()
ax.set_xlabel("ms from heel strike")
ax.grid(axis="x", color=GRID, linewidth=0.6); ax.set_axisbelow(True)
handles = [plt.Rectangle((0, 0), 1, 1, color=c) for _, c in SEG]
ax.legend(handles, [l.replace("\n", " ") for l, _ in SEG], loc="upper center",
          bbox_to_anchor=(0.5, -0.22), ncol=4, frameon=False)
ax.set_title("Normal walking, 2026-10-10/12 (device-detected events). Bar = mean, label = mean ± SD of the "
             "interval (ms),\nwhisker = SD of the event time from HS", loc="left", fontsize=9.5, color=INK)
fig.savefig(os.path.join(HERE, "fig5_phase_intervals.png"))
