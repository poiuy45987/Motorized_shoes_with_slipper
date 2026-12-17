# Standalone C++ Motorized Shoe App

A C++17 control application for a motorized shoe rig with IMU-driven gait
phase detection and ELMO drive command/status over SocketCAN. No ROS
dependencies.

Implemented nodes (one source file per node):
- `src/read_can_interpret_imu_node.cpp`
- `src/gait_phase_detection_node.cpp`
- `src/send_can_command_to_elmo_node.cpp`
- `src/read_can_malfunction_from_elmo_node.cpp`

Additional app entry point:
- `src/main_imu_gait.cpp` (IMU + gait only)

Runtime behavior:
- Main loop executes at `1000 Hz`.
- A full-system snapshot row is logged on every tick (1 kHz) and flushed to
  the CSV every 10 ticks.
- Config is loaded from the local YAML file in `config/motorized_shoe_params.yaml` by default.
- On exit (q / Ctrl-C) both drives receive target velocity 0 and the Shutdown
  controlword, so a run never leaves a wheel spinning or armed.

## Build

```bash
cd /home/yoonhoshin/wrlShoe/cpp_motorized_shoe
cmake -S . -B build
cmake --build build -j
```

## Run

```bash
cd /home/yoonhoshin/wrlShoe/cpp_motorized_shoe
sudo ./build/motorized_shoe_app
```

Run IMU + gait only:

```bash
cd /home/yoonhoshin/wrlShoe/cpp_motorized_shoe
sudo ./build/motorized_shoe_imu_gait_app
```

Optional args:

```bash
sudo ./build/motorized_shoe_app \
  --config /home/yoonhoshin/wrlShoe/cpp_motorized_shoe/config/motorized_shoe_params.yaml \
  --log /tmp/motorized_shoe_log.csv
```

## CAN bring-up

Bring both interfaces up before running any of the apps. `can0` (ELMO drives)
runs at 1 Mbit/s, `can1` (IMU Teensy) at 500 kbit/s. The script also renames
the two MCP2515 channels by HAT port (spi0.0 -> can0, spi0.1 -> can1) because
the kernel probes them in the wrong order on this Pi.

```bash
./scripts/can_up.sh           # can0 @ 1 Mbit/s, can1 @ 500 kbit/s
./scripts/can_up.sh can0      # just one
CAN1_BITRATE=250000 ./scripts/can_up.sh
./scripts/can_down.sh         # tear down
```

Equivalent manual commands:

```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 500000
```

If can0 is brought up at the wrong bitrate the drives never ACK, the
controller drops to ERROR-PASSIVE and the app prints
`SYNC send failed ... errno=105: No buffer space available` on every tick.
Check with `ip -details -statistics link show can0`: state must be
ERROR-ACTIVE and RX/TX packets must count up.

## Assist demo (`motorized_shoes_demo_app`)

Interactive demo, meant to be driven over SSH: both wheels turn at a fixed speed
during one window of every stance. Source `scripts/motorized_shoes_demo.cpp`;
it reuses the nodes in `src/` unchanged and is not part of CMake.

| Mode | Window | Stance part |
|---|---|---|
| 1 | FF -> HO | mid |
| 2 | HS -> HO | early + mid |
| 3 | FF -> TO | mid + late |
| 4 | HS -> TO | whole |
| 5 | ON -> OFF | continuous: whole gait cycle (stance + swing) |

Speed presets: 5 / 10 / 20 / 30 % of 1.3 m/s, or a value typed in (m/s or `%`;
above 30 % asks for confirmation). The modes need
`gait_detection.hs_contact_detection: true` and `gait_detection.stance_events.enabled: true`.

```bash
./scripts/build_motorized_shoes_demo.sh   # -> build/motorized_shoes_demo_app
./scripts/can_up.sh
tmux new -s demo                          # a dropped SSH connection then keeps the run alive
sudo ./build/motorized_shoes_demo_app     # from the repo root (finds config/, writes logs/)
```

1. Menu: `1` run with the current settings, `2` assist mode, `3` wheel speed, `q` quit.
2. Run: the drives initialise and logging starts at once. When the console prints
   that it is ready, press **Space** = assist ON. From the next start event of the
   mode, each foot's wheel turns until the mode's end event.
3. **Space** again = assist OFF: the run ends (300 ms more of log after the stop),
   both drives get velocity 0 + Shutdown. `s` = emergency stop and end, `q` = end
   without e-stop. Ctrl-C or a dropped SSH connection also ends the run safely.
4. Save: type a folder name and a file name (Enter = default, `-` = discard). The files go to
   `logs/<YYYY-MM-DD>/<folder>/<file>_log.csv`, `_events.csv`, `_summary.txt`, the date folder
   being the day of the run; then back to the menu. Defaults: folder
   `<HHMMSS>_demo_mode<N>_<pct>pct`, file `<YYYYMMDD_HHMMSS>_demo_mode<N>_<pct>pct` (the date
   stays in the file names). A typed folder name is also the default file name.

   ```
   logs/2026-12-11/170537_demo_mode1_10pct/20261211_170537_demo_mode1_10pct_log.csv
   ```

Mode 5 drives both wheels from assist ON until assist OFF without looking at gait
events (they are still logged) and without the `--max-on-ms` limit. A stale IMU
does not stop it, since the IMU times nothing in this mode. A drive fault or the
e-stop stops the wheel, and it stays stopped until OFF (it never restarts by itself).

In modes 1-4 a window also closes early, and the console says why, when:
- another stance boundary comes first (TO, HS, swing or FSM reset), so a missed end
  event never leaves a wheel running into the next step;
- it has lasted `--max-on-ms` (default 1500 ms);
- the foot's IMU is stale (`imu_stale_ms`, 100 ms), its drive is not in
  Operation Enabled or stops answering, or the e-stop is on. This is an abort: the
  wheel gets 0 and waits for the next start event.

`_events.csv` has one row per gait event (`gait_HS` ...), `drive_start`,
`drive_stop` (with the reason and window length), `drive_abort`, `skip` (start
event while the foot was not ready) and `assist_on` / `assist_off`.
`_summary.txt` counts the windows per foot by how they ended. Plot a run with
`python tools/gait_analysis.py` (see `tools/README.md`).

Options (mode and speed are only the starting values; the menu changes them):

| Option | Default |
|---|---|
| `--mode 1-5` | 1 |
| `--speed-pct <pct>` / `--speed <m/s>` | 5 % |
| `--direction anterior\|posterior` | anterior (+velocity) |
| `--max-on-ms <ms>` | 1500 |
| `--accel <counts/s^2>` | 0 = YAML `elmo_config.profile_acceleration` |
| `--config <yaml>` / `--log-dir <dir>` | `config/motorized_shoe_params.yaml` / `logs` |

The app needs an interactive terminal (single-key control): use `ssh -t` or tmux.

## Notes

- CAN interfaces must be up before running (`can0` for ELMO, `can1` for IMU).
- Uses Linux SocketCAN (`PF_CAN`).
- Logging path defaults to `motorized_shoe_log.csv` in current working directory.
- ELMO faults: the drive's EMCY frame (`0x80+node`) is parsed as soon as it
  arrives and the CiA-402 error code (`0x603F`) is read on any fault seen via
  the statusword poll, so the console and the CSV (`status_*_error`) show WHY
  the drive tripped. Fault recovery (Fault Reset → Shutdown → target 0 →
  Switch On → Enable Operation, ~150 ms) runs on the command node's worker
  thread and never blocks the 1 kHz loop; it is retried every
  `elmo_config.fault_retry_ms` up to `elmo_config.fault_max_retries` times, then
  gives up with a message (press `s` then `r`, or restart). A slip cannot be
  armed while the slip foot's drive is faulted, disabled, or busy.
- IMU firmware: the Teensy sketch lives in `firmware/teensy_imu_can/`. It
  re-enables reports after a BNO085 reset, recovers a silent sensor after
  250 ms, sends each frame as its report arrives (gyro no longer waits for
  the other reports) and emits a 1 Hz status frame per foot (`0x11F`/`0x12F`)
  that the app logs as `imu_*_node_*` columns and reports on the console.
  The app counts samples on the gyro frame, so it works with the old sketch too.
- IMU watchdog: a foot whose newest IMU frame is older than `imu_stale_ms`
  (default 100) is reported STALE on the console (and in the `imu_*_age_ms`
  CSV columns); the slip app refuses to arm, and disarms, when the slip foot's
  IMU is stale. An IMU that sends nothing at all is reported after 3 s.
- Forward slip (mode 2) timing: the stance estimator rejects implausible
  stances/cycles, predicts from the median stance fraction times the recent
  cadence, resets after pauses / FSM resyncs / faults / emergency stops, and
  cancels the slip if the toe-off arrives before the scheduled fire (see
  `slip_perturbation` keys in the YAML and docs/slip_log_review_2026-09-12.md).
- Standalone tools (`send_zero_velocity_to_elmo`, `disable_elmo_drive`) default
  to the YAML node ids: left = 126, right = 127.
- Motor feedback (PDO): each drive streams CiA-402 position (`0x6064`),
  velocity (`0x606C`), current (`0x6078`), and the drive-internal command
  (demand) values — velocity demand (`0x606B`) and current demand (`0x6074`) —
  via two SYNC-triggered TPDOs, mapped at init (`send_can_command_to_elmo_node`
  configures the TPDOs in NMT Pre-Operational before `NMT Start`):
    - TPDO1 (`0x180+id`): position + velocity (8 B)
    - TPDO2 (`0x280+id`): current + velocity demand + current demand (8 B)
  The demand values are what the ELMO's own control loops command the motor: the
  velocity setpoint after profile shaping, and the current the controller is
  requesting. (`current_demand` maps the CiA-402 torque-demand object `0x6074`;
  on a current-mode ELMO drive torque demand is the commanded current, in the
  same per-mille-of-rated scale as the `0x6078` current actual, so the two
  compare directly as command vs. measured.) These are distinct from the
  `0x60FF` target velocity we send and from the actual feedback above, and they
  ride in TPDO2's spare bytes, so they add no extra bus traffic.
  The TPDOs are transmission type 1 (on every SYNC). `read_can_malfunction_from_elmo_node`
  emits one SYNC (`0x80`) every `elmo_config.sync_period_ms` (default 10 ms, i.e.
  every tenth 1 kHz tick), so feedback updates at 100 Hz; it parses the TPDOs into
  `motor_{left,right}_{position,velocity,current,velocity_demand,current_demand}`.
  The CSV logger writes every tick; motor columns repeat between SYNCs. Rows
  are formatted and written on the logger's own writer thread (normal
  priority); the control thread only copies and hands off batches. Two
  columns, `log_queue_depth` and `log_dropped`, show rows waiting for the SD
  card and rows dropped after a stall longer than ~5 s.
  Statusword stays on a slow SDO poll (`elmo_config.status_poll_ms`, default
  500 ms) for fault detection; EMCY frames give immediate fault notification.
  Bus cost on can0: SYNC + 2 TPDOs × 2 drives is ~5000 frames/s at 1 ms, and
  each drive must also receive the other drive's TPDOs; at that rate both drives
  reported EMCY 0x8110 (CAN overrun, logged as a warning, no recovery) about once
  a second (2026-09-15); 2 ms already produced none, and 10 ms (~500 frames/s)
  is the default. The IMU is on a separate bus (can1). No per-value
  SDO request frames. Drive temperature is not logged (no portable CiA-402
  object — needs the ELMO-specific index). PDO config is sent fresh on every
  init (volatile); it is not stored to drive flash.
- Heel-strike detection: `gait_detection.hs_contact_detection: true` switches the
  gait FSM from the trough-recovery HS (fires at foot-flat, ~250 ms after the
  first ground contact, and can run phase-inverted so an AfterHS slip fires at
  toe-off) to a swing-gated contact trigger (accel sample-to-sample change or
  gyro zero-cross); parameters in `gait_detection.hs_contact`. Default is off.
  Replay any change against logs before using it on hardware:
  `build/gait_fsm_replay config/motorized_shoe_params.yaml *_log.csv > events.csv`
  then `scripts/eval_hs_replay.py --ref-swing-min 1.5 events.csv *_log.csv`.
  The 2026-09-15 result is in `docs/hs_contact_detection_replay_2026-09-17.txt`.
  Timing fixes from the 2026-09-22 mocap sessions (`docs/gait_timing_replay_2026-09-22.txt`):
  the HS contact test is the raw gyro dropping `hs_contact.jerk_gyro_drop` (1.5 rad/s)
  off its swing peak with the accel test disabled (`jerk_threshold: 0`, the heel lands on
  wheels so there is no impact), capped by `contact_gyro_max`; `to_event_offset_ms: -30`
  moves the TO event stamp onto the mocap lift-off; and `to_inflection_detection: true`
  (default off) declares TO at the inflection of the gyro descent, ~100 ms before the
  re-cross, with the trough detector as fallback. Rollback = the yaml keys.
- Slip timing by stance phase (`motorized_shoe_slip_app`): key `1` = early stance
  (heel strike + `mode1_delay_after_hs_ms`), `3` = mid stance (foot-flat +
  `mid_stance_delay_ms`), `2` = late stance (heel-off + `late_stance_delay_ms`).
  Foot-flat (FF) and heel-off (HO) are events from the gait FSM
  (`gait_detection.stance_events`, contact HS mode only). The stance estimator no
  longer schedules slips; it prints its prediction next to the measured stance.
  Replay: `docs/stance_phase_slips_replay_2026-09-29.txt`.
- Scheduled slip experiments (`motorized_shoe_schedule_app`): runs one trial of a
  randomized schedule made with `tools/slip_schedule_planner.html` (open it in a
  browser, **Download CSV**). Each row gives foot, type (Early/Mid/Late = the
  HS/FF/HO triggers above), peak speed in m/s and the arm time; blank
  `direction` / `delay_ms` take the YAML defaults. Direction: anterior =
  +velocity, posterior = -velocity. The planner's **Condition list** design
  (preset "wrlShoe timing study") gives each condition its own trigger + delay,
  direction, magnitude and optional burst length, e.g. `5 FF+450 posterior Mid`
  or `5 FF+0 anterior Mid 500ms` (exported as `duration_ms`; blank = YAML
  `slip_duration_ms`), and splits every condition between two feet with equal
  totals per foot. Catch blocks can be a fixed number per trial with their own
  length (preset "wrlShoe protocol 2026-10-16": 55 slips, 5 trials x 11, 90 s slip
  blocks, 2 x 60 s catch). An odd number of slips in a trial puts one slip alone
  in a randomly chosen slip block. Set the m/s -> counts/s
  geometry in `slip_schedule:` first. Check a schedule without hardware, then run:

  ```bash
  ./build/motorized_shoe_schedule_app --schedule slip_schedule_seed2026_fixed.csv --trial 1 --dry-run
  sudo ./build/motorized_shoe_schedule_app --schedule slip_schedule_seed2026_fixed.csv --trial 1
  ```

  The trial clock starts by itself 15 s (`slip_schedule.start_delay_s`) after
  every drive the schedule uses is locked; a drive dropping out or `s` before
  then restarts the countdown. Keys: `s` stops the motors and pauses the clock,
  `r` resumes, `q` quits. The minimum gap is enforced between slips that actually
  fired; a slip that cannot be delivered is retried for `retry_window_s`, then
  recorded as missed; a burst cut short by a fault or e-stop is recorded as
  aborted and not repeated. Each run writes `<ts>_sched_trial<N>_log.csv`,
  `_events.csv` (every armed / fired / missed step), `_schedule.csv` (the input
  as run) and `_summary.txt` (delivered / missed per combination). Resume an
  interrupted trial with `--from-slip K`. `build/slip_schedule_sim` checks the
  scheduling logic offline against simulated slip nodes.

  Conversion: 4096 counts per motor revolution (after quadrature), 9.73:1, 55 mm
  wheel = 230,654 counts per m, so 1 m/s = 230,654 counts/s; this matches the
  speeds measured in earlier trials.
