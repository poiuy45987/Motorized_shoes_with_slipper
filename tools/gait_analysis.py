#!/usr/bin/env python3
"""Plot IMU gyro, wheel command and motor speed with the detected gait events.

For one run folder (made by motorized_shoes_demo_app) this draws one figure per
foot, three panels sharing the time axis:

  1. IMU gyro_z as the gait FSM sees it (left foot sign-flipped), with a dot at
     every gait event the FSM detected (HS, FF, HO, TO, plus RESET / SWING).
  2. Wheel command (cmd_<foot>_velocity), with each gait event as a light
     vertical line in the same colour as its dot.
  3. Measured motor speed (motor_<foot>_velocity), with the same lines.

Stretches where no new IMU sample arrived for longer than --gap-ms (default
50 ms; normal spacing is 10 ms) are shaded light red in all three panels. They
come from imu_<foot>_msg_count in the log, which stops counting while the IMU
frames are missing.

The figures are saved in the run folder as Left_foot_data_with_gait_event.png
and Right_foot_data_with_gait_event.png and opened in zoomable windows.

Usage:
    python tools/gait_analysis.py                 # asks for the date, then the folder
    python tools/gait_analysis.py --date 20261211 --select 3 --no-show
See tools/README.md.
"""

import argparse
import csv
import re
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
DEFAULT_LOGS = REPO / "logs"
DEFAULT_COUNTS_PER_M = 230653.6   # config: 4096 * 9.73 / (pi * 0.055)

# Event colours (same as the earlier gait-pattern figures).
EVENT_STYLE = {
    "HS": ("#257de0", "Heel strike (HS)"),
    "FF": ("#f47230", "Foot flat (FF)"),
    "HO": ("#00b894", "Heel off (HO)"),
    "TO": ("#f2a600", "Toe off (TO)"),
    "RESET": ("#8a8f98", "FSM reset"),
    "SWING": ("#b07cc6", "Swing (no TO)"),
}
SIGNAL_COLOR = "#2b2f36"
LINE_ALPHA = 0.35
GAP_COLOR = "#e5484d"
GAP_ALPHA = 0.18
DEFAULT_GAP_MS = 50.0


# ---------------------------------------------------------------------------
# Data loading

def find_run_files(folder):
    """Return (log_csv, events_csv or None, summary_txt or None) of a run folder."""
    logs = sorted(folder.glob("*_log.csv"))
    if not logs:
        raise FileNotFoundError(f"no *_log.csv in {folder}")
    log = logs[0]
    prefix = log.name[: -len("_log.csv")]
    events = folder / f"{prefix}_events.csv"
    summary = folder / f"{prefix}_summary.txt"
    return log, (events if events.exists() else None), (summary if summary.exists() else None)


def load_log(path, foot):
    """Columns needed for one foot, as float arrays."""
    f = foot.lower()
    want = {
        "t": "time_s",
        "msg": f"imu_{f}_msg_count",
        "gz": f"imu_{f}_gz",
        "cmd": f"cmd_{f}_velocity",
        "motor": f"motor_{f}_velocity",
    }
    with open(path, newline="") as fh:
        header = next(csv.reader(fh))
    idx = {}
    for key, name in want.items():
        if name not in header:
            raise KeyError(f"column {name} not in {path.name}")
        idx[key] = header.index(name)
    keys = list(want)
    data = np.loadtxt(path, delimiter=",", skiprows=1, usecols=[idx[k] for k in keys], ndmin=2)
    return {k: data[:, i] for i, k in enumerate(keys)}


def load_events(path, foot):
    """Gait events of one foot: list of (label, detection time s)."""
    out = []
    if path is None:
        return out
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            if row.get("foot") != foot or not row.get("event", "").startswith("gait_"):
                continue
            out.append((row["event"][5:], float(row["time_s"])))
    return out


def counts_per_m(summary):
    """Conversion counts/s -> m/s from the run summary (default from the config)."""
    if summary is not None:
        m = re.search(r"\(([\d.]+) counts per m\)", summary.read_text(encoding="utf-8", errors="replace"))
        if m:
            return float(m.group(1))
    return DEFAULT_COUNTS_PER_M


def summary_line(summary, key):
    if summary is None:
        return ""
    for line in summary.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith(key):
            return line[len(key):].strip()
    return ""


# ---------------------------------------------------------------------------
# Plot

def imu_gaps(t_imu, t_end, gap_ms):
    """(start, end) of every stretch with no new IMU sample for > gap_ms.

    start = time of the last sample before the gap, end = time of the next
    sample (or the end of the log if none came back)."""
    if len(t_imu) == 0:
        return []
    lim = gap_ms / 1000.0
    edges = np.r_[t_imu, t_end]
    k = np.nonzero(np.diff(edges) > lim)[0]
    return [(edges[i], edges[i + 1]) for i in k]


def plot_foot(folder, foot, show, gap_ms=DEFAULT_GAP_MS):
    import matplotlib.pyplot as plt

    log_path, events_path, summary = find_run_files(folder)
    d = load_log(log_path, foot)
    events = load_events(events_path, foot)
    cpm = counts_per_m(summary)

    # IMU: the log repeats each 100 Hz sample at 1 kHz; keep one row per new sample.
    new = np.r_[True, np.diff(d["msg"]) != 0] & (d["msg"] > 0)
    t_imu = d["t"][new]
    gz = d["gz"][new] * (-1.0 if foot == "Left" else 1.0)   # as the gait FSM sees it
    gaps = imu_gaps(t_imu, d["t"][-1], gap_ms)

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(16, 9),
                             gridspec_kw={"height_ratios": [1.3, 1, 1]})
    title = f"{foot}_foot_data_with_gait_event"
    fig.suptitle(title, fontsize=14, fontweight="bold")
    mode = summary_line(summary, "assist mode:")
    speed = summary_line(summary, "speed:")
    fig.text(0.5, 0.935, f"{folder.parent.name}/{folder.name}   |   mode {mode}   |   {speed.split(',')[0]}",
             ha="center", fontsize=9, color="#555")

    # 1. IMU gyro + event dots
    ax = axes[0]
    # Break the line inside IMU gaps so it does not draw data that never came.
    t_line, gz_line = t_imu, gz
    if gaps:
        cut = np.searchsorted(t_imu, [b for _, b in gaps if b <= t_imu[-1]])
        t_line = np.insert(t_imu, cut, np.nan)
        gz_line = np.insert(gz, cut, np.nan)
    ax.plot(t_line, gz_line, color=SIGNAL_COLOR, lw=0.9, label="gyro_z")
    ax.axhline(0, color="#999", lw=0.6)
    seen = set()
    for label, t in events:
        color = EVENT_STYLE.get(label, ("#000000", label))[0]
        y = np.interp(t, t_imu, gz) if len(t_imu) else 0.0
        ax.plot(t, y, "o", ms=6, color=color, mec="white", mew=0.8, zorder=3)
        seen.add(label)
    # IMU gaps: light red bands in every panel (like the event lines, but an area).
    for ax_ in axes:
        for a, b in gaps:
            ax_.axvspan(a, b, color=GAP_COLOR, alpha=GAP_ALPHA, lw=0, zorder=0)
    # Legend above the panel (not over the data), events in gait order.
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [Line2D([], [], color=SIGNAL_COLOR, lw=1.2, label="gyro_z")]
    for label, (color, name) in EVENT_STYLE.items():
        if label in seen:
            handles.append(Line2D([], [], ls="", marker="o", ms=6, color=color, mec="white", label=name))
    if gaps:
        handles.append(Patch(color=GAP_COLOR, alpha=GAP_ALPHA * 2,
                             label=f"IMU gap > {gap_ms:g} ms"))
    ax.legend(handles=handles, loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=len(handles),
              fontsize=8, frameon=False, borderaxespad=0.2)
    ax.set_ylabel("gyro_z (rad/s)" + ("\nsign-flipped" if foot == "Left" else ""))
    ax.set_title("IMU gyro_z with detected gait events", loc="left", fontsize=10)

    # 2. command, 3. motor speed (m/s), with event lines
    panels = [
        (axes[1], d["cmd"], "Wheel command (cmd_{}_velocity)".format(foot.lower()), "command (m/s)"),
        (axes[2], d["motor"], "Measured motor speed (motor_{}_velocity)".format(foot.lower()), "motor speed (m/s)"),
    ]
    for ax, y, ttl, ylab in panels:
        for label, t in events:
            color = EVENT_STYLE.get(label, ("#000000", label))[0]
            ax.axvline(t, color=color, alpha=LINE_ALPHA, lw=1.0, zorder=1)
        ax.step(d["t"], y / cpm, where="post", color=SIGNAL_COLOR, lw=1.0, zorder=2)
        ax.axhline(0, color="#999", lw=0.6)
        ax.set_ylabel(ylab)
        ax.set_title(ttl, loc="left", fontsize=10)

    # Same y-range for command and motor so they compare directly.
    lo = min(axes[1].get_ylim()[0], axes[2].get_ylim()[0])
    hi = max(axes[1].get_ylim()[1], axes[2].get_ylim()[1])
    for ax in axes[1:]:
        ax.set_ylim(lo, hi)
    axes[2].set_xlabel("time (s, from the start of the log)")
    for ax in axes:
        ax.grid(True, color="#e6e6e6", lw=0.6)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    fig.tight_layout(rect=(0, 0, 1, 0.93))

    out = folder / f"{title}.png"
    fig.savefig(out, dpi=150)
    print(f"  saved {out}")
    if gaps:
        lens = [(b - a) * 1000 for a, b in gaps]
        print(f"  {foot}: {len(gaps)} IMU gap(s) > {gap_ms:g} ms, longest {max(lens):.0f} ms, "
              f"at " + ", ".join(f"{a:.2f}s" for a, _ in gaps))
    if not events:
        print(f"  note: no gait events found for {foot} (events file missing or empty)")
    if not show:
        plt.close(fig)
    return out


# ---------------------------------------------------------------------------
# Terminal flow

def run_folders(logs_dir, date):
    """Run folders of one day (date = YYYYMMDD).

    Layout: logs/YYYY-MM-DD/<HHMMSS_name>/<files>. Run folders left in the old
    flat layout (logs/YYYYMMDD_HHMMSS_name/) are listed too."""
    def has_log(p):
        return p.is_dir() and any(p.glob("*_log.csv"))

    day = logs_dir / f"{date[:4]}-{date[4:6]}-{date[6:]}"
    found = [p for p in day.iterdir() if has_log(p)] if day.is_dir() else []
    found += [p for p in logs_dir.iterdir() if p.name.startswith(date) and has_log(p)]
    return sorted(found, key=lambda p: (p.parent.name, p.name))


def ask(prompt):
    try:
        return input(prompt).strip()
    except (EOFError, KeyboardInterrupt):
        print()
        sys.exit(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--logs-dir", type=Path, default=DEFAULT_LOGS, help="folder with the run folders (default: logs/)")
    ap.add_argument("--date", help="experiment date YYYYMMDD (asked if omitted)")
    ap.add_argument("--select", type=int, help="folder number from the list (asked if omitted)")
    ap.add_argument("--gap-ms", type=float, default=DEFAULT_GAP_MS,
                    help=f"shade IMU gaps longer than this (ms, default {DEFAULT_GAP_MS:g})")
    ap.add_argument("--no-show", action="store_true", help="only save the figures, do not open windows")
    args = ap.parse_args()

    if not args.no_show:
        import matplotlib
        if matplotlib.get_backend().lower() == "agg":
            print("note: no GUI backend available; figures are only saved.")
            args.no_show = True
    else:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if not args.logs_dir.is_dir():
        sys.exit(f"logs folder not found: {args.logs_dir}")

    date = args.date
    while True:
        if date is None:
            date = ask("Enter the date of the experiment to analyze (YYYYMMDD): ")
        if re.fullmatch(r"\d{8}", date):
            folders = run_folders(args.logs_dir, date)
            if folders:
                break
            print(f"No data folders for {date} in {args.logs_dir}.")
        else:
            print("Please enter the date as 8 digits, YYYYMMDD (e.g. 20261211).")
        if args.date is not None:
            sys.exit(1)
        date = None

    select = args.select
    while True:
        print(f"\nData folders for {date} ({args.logs_dir}):")
        for i, p in enumerate(folders, 1):
            print(f"  {i:2d}) {p.relative_to(args.logs_dir).as_posix()}")
        if select is None:
            ans = ask("Select the data to analyze (number, q to quit): ")
            if ans.lower() in ("q", "quit", "exit", ""):
                return
            if not ans.isdigit() or not 1 <= int(ans) <= len(folders):
                print(f"Enter a number from 1 to {len(folders)}.")
                continue
            select = int(ans)
        if not 1 <= select <= len(folders):
            sys.exit(f"--select must be 1-{len(folders)}")

        folder = folders[select - 1]
        print(f"\nAnalyzing {folder.name}")
        for foot in ("Left", "Right"):
            plot_foot(folder, foot, show=not args.no_show, gap_ms=args.gap_ms)
        if not args.no_show:
            print("  close the figure windows to continue...")
            plt.show()
        if args.select is not None:
            return
        select = None


if __name__ == "__main__":
    main()
