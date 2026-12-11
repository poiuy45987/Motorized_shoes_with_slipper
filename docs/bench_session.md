# Bench session: actuator tracking (wrlshoe_bench)

Shoe on the bench, unloaded, wheels off the ground. No IMU and no gait FSM:
slip bursts fire on a timer. Each burst sends exactly what a walking slip
sends (`include/motorized_shoe/slip_burst.hpp`): the target velocity, then 0
after the burst duration. The ramp between them is the drive's native SD,
written at init from `slip_perturbation.slip_profile_acceleration` (5e6).
Writing 0x6083 alone would not change it.

## Files

- `config/bench_tests.yaml`: the test matrix (conditions c1..c8 = the
  2026-10-29 walking protocol's distinct bursts, Right drive, 5 repeats) and
  the bench settings (rest, pre-burst limits, feedback rate).
- `config/motorized_shoe_params.yaml`: CAN interface and node ids, ramp (SD),
  m/s to counts/s geometry, speed limit (`slip_schedule.max_speed_m_s`).

## Run

```bash
cmake -S . -B build && cmake --build build --target wrlshoe_bench

# 1. Check the schedule (no CAN traffic at all)
./build/wrlshoe_bench --dry-run

# 2. Bring up the ELMO bus (the app refuses to start if can0 is down)
./scripts/can_up.sh can0

# 3. Run. Wait for the "native ramp (SD) readback ... OK" line and the prompt.
sudo ./build/wrlshoe_bench
#    press g  -> start the bursts
#    press s or q, or Ctrl-C -> velocity 0 + Shutdown, log flushed, exit
```

Options: `--tests <yaml>`, `--config <params yaml>`, `--log <file.csv>`.
Only the drives named in the matrix are initialized; the other drive gets no
init, no enable and no statusword polls.

## What happens

1. The drive is initialized (NMT, fault reset, PV mode, SD, target 0, enable).
   It must be in Operation Enabled within `drive_ready_timeout_s` (20 s).
2. The app waits for `g`.
3. For each condition in order (c1, c2, ...), for each repeat:
   - Pre-burst check: drive in Operation Enabled, statusword fresh, no fault,
     command within the speed limit, fresh motor feedback, wheel at rest
     (|v| < `rest_velocity_counts`), idle current < `max_idle_current_permille`.
     If the check fails it waits; if it still fails after `check_timeout_s`, the session stops.
   - Burst: target velocity, then 0 after `duration_ms`.
   - Rest `rest_s` (3 s), counted from the velocity-0 command.
4. After the last burst, or on a stop: velocity 0 + Shutdown (the same frames
   as `disable_elmo_drive`), then the log is drained to disk.

The session stops at once on a drive fault, a drive that stops answering or
leaves Operation Enabled, `s`/`q`, or Ctrl-C. Faulted drives are not re-armed
(fault_max_retries is forced to 0 for this app). If the app itself dies,
use `./build/disable_elmo_drive --side right`.

## Output

- `<YYYYmmdd_HHMMSS>_bench_right_log.csv`: the standard DataLogger CSV, one
  row per 1 kHz control tick. Bench rows use:
  - `sched_slip` = condition x 100 + repeat (e.g. 302 = c3, 2nd repeat), from
    the burst command until the end of its rest; 0 otherwise
  - `sched_trial_time_s` = session clock from the `g` key (-1 before)
  - `slip_right_state` = 3 while the burst setpoint is on
  - `cmd_right_velocity` / `cmd_right_type` (2) = the setpoints as sent
  - `motor_right_velocity_demand` (drive's ramped setpoint) vs
    `motor_right_velocity`; `motor_right_current_demand` vs `motor_right_current`;
    `motor_right_position`. These update at the SYNC rate (`sync_period_ms`, 10 ms
    = 100 Hz) and repeat in the 1 kHz rows between updates.
  - IMU and gait columns are unused (0 / "Stance").
- `<same>_bench_right_summary.txt`: the schedule plus, per burst, start/end
  on the session clock, peak |measured velocity| and the outcome
  (completed / aborted during burst / not run).

## Range test (how fast / how hard can the drive move the wheel)

```
build/wrlshoe_bench --tests config/bench_range.yaml --dry-run   # check the plan
sudo build/wrlshoe_bench --tests config/bench_range.yaml          # Right drive
sudo build/wrlshoe_bench --tests config/bench_range.yaml --drive Left
```

Two ascending sweeps per direction, 3 repeats per level, 500 Hz feedback:

- `speed_ant` / `speed_post`: 0.4 -> 2.4 m/s at the walking ramp (21.7 m/s^2), 500 ms bursts.
- `accel_ant` / `accel_post`: 10 -> 200 m/s^2 at 1.2 m/s, 300 ms bursts. Each new ramp
  level re-initializes the drive with the motor off (~0.5 s) to write SD; the readback must
  match or the session stops.

At init the drive's limits (VH[2], VL[2], CL[1], PL[1], PL[2], MC, 0x6075, 0x6073, 0x607F,
0x6080) are read and printed. Every burst is measured online: plateau (% of command after
the ramp), 10-90 % rise acceleration, peak current / current demand, and time with the
current demand at >= 95 % of the peak limit. A level saturates when most of its repeats
fail one of those tests (thresholds in `bench:`), and the rest of that sweep is skipped.
The summary ends with, per sweep, the highest level that tracked and the first that did not.

Bench-only caps: `bench.max_speed_m_s` (2.5 here) replaces `slip_schedule.max_speed_m_s`
for the run; the code refuses anything above 3.0 m/s or 400 m/s^2.

Unloaded numbers are an upper bound: with body weight on the shoe the current needed for a
given acceleration is higher, so the loaded acceleration range will be lower.
