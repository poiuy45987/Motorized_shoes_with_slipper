# tools/

| File | What it is |
|---|---|
| `gait_analysis.py` | Plots IMU gyro, wheel command and motor speed with the detected gait events for one run (below). |
| `gait_fsm_replay.cpp` | Offline replay of the gait FSM on logged IMU data (built by CMake as `gait_fsm_replay`). |
| `slip_schedule_sim.cpp` | Offline check of the slip-schedule runner (built by CMake as `slip_schedule_sim`). |
| `slip_schedule_planner.html` | Browser tool that makes the slip schedule CSV. |

## gait_analysis.py

Draws one figure per foot for a run recorded by `motorized_shoes_demo_app`. Each figure has
three panels on a shared time axis:

1. **IMU gyro_z** as the gait FSM sees it (the left foot is sign-flipped, as in the FSM),
   with a dot at each gait event the FSM detected.
2. **Wheel command** (`cmd_<foot>_velocity`). A light vertical line marks each gait event,
   in the same colour as its dot.
3. **Measured motor speed** (`motor_<foot>_velocity`), with the same event lines.

Event colours: HS blue, FF orange, HO green, TO yellow, FSM reset grey, Swing (no TO) purple.
Command and motor speed are in m/s (counts/s divided by the `counts per m` in the run's summary,
230,654 by default). The two panels share one y-range, so they compare directly.

**IMU gaps** are shaded light red in all three panels: every stretch where no new IMU sample
arrived for longer than `--gap-ms` (default 50 ms; samples normally come every 10 ms). They are
found from `imu_<foot>_msg_count`, which stops increasing while frames are missing. The band
runs from the last sample before the gap to the first one after it, and the gyro line is broken
there instead of being drawn across. The terminal also prints the number, longest length and
start times of the gaps. The demo app stops a window when the IMU is older than `imu_stale_ms`
(100 ms in the config), so a window that ends inside a red band was aborted, not ended by its
gait event.

### Requirements

Python 3 with numpy and matplotlib:

```bash
pip install numpy matplotlib
```

### Run

From the repository root:

```bash
python tools/gait_analysis.py
```

```
Enter the date of the experiment to analyze (YYYYMMDD): 20261211

Data folders for 20261211 (.../logs):
   1) 2026-12-11/170537_demo_mode1_10pct
   2) 2026-12-11/170641_demo_mode1_20pct
   ...
Select the data to analyze (number, q to quit): 1
```

- The two figures open in windows. Use the toolbar's magnifier to zoom into a region; the three
  panels zoom together. Close the windows to return to the folder list, then choose another run
  or press `q`.
- The figures are also saved in the run's own folder:
  `Left_foot_data_with_gait_event.png` and `Right_foot_data_with_gait_event.png`.

### Options

| Option | Meaning |
|---|---|
| `--date YYYYMMDD` | Skip the date question. |
| `--select N` | Skip the folder question (number from the list). |
| `--no-show` | Only save the PNGs, do not open windows (e.g. over SSH). |
| `--gap-ms MS` | Shade IMU gaps longer than MS milliseconds (default 50). |
| `--logs-dir DIR` | Look for run folders in DIR instead of `logs/`. |

Example: save the figures for run 3 of 2026-12-11 without opening windows:

```bash
python tools/gait_analysis.py --date 20261211 --select 3 --no-show
```

### What it reads

A run folder `logs/YYYY-MM-DD/<HHMMSS_name>/` (the layout the demo app saves in) with
- `<name>_log.csv`: the 1 kHz log. Used columns: `time_s`, `imu_<foot>_msg_count`, `imu_<foot>_gz`,
  `cmd_<foot>_velocity`, `motor_<foot>_velocity`.
- `<name>_events.csv`: the gait events (`gait_HS`, `gait_FF`, ...) per foot. An event is drawn at
  `time_s`, the time the app detected it (also the time the wheel command reacted).
- `<name>_summary.txt` (optional): assist mode and speed for the subtitle, and the m/s conversion.

The list shows the folders in `logs/YYYY-MM-DD/` that contain a `*_log.csv`, plus any run folder
still in the old flat layout (`logs/YYYYMMDD_HHMMSS_name/`) for that date.
Older folders without a demo-style `_events.csv` are still plotted, just without event markers.
