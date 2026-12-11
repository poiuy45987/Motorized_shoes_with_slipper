#ifndef MOTORIZED_SHOE_CONFIG_HPP
#define MOTORIZED_SHOE_CONFIG_HPP

#include <cstdint>
#include <string>
#include <unordered_map>

#include "motorized_shoe/gait_fsm.hpp"

namespace motorized_shoe {

struct IMUCanIds {
    int rotation_vector = 0;
    int accelerometer = 0;
    int gyroscope = 0;
    int magnetometer = 0;
    int status = 0;  // 1 Hz node health frame (0 = not sent by this firmware)
};

struct SlipConfig {
    bool enabled = false;
    std::string foot = "Right";          // "Left" or "Right"
    // Slip speed at the wheel contact (YAML slip_perturbation.slip_speed_m_s).
    // > 0: converted at load into slip_velocity with the slip_schedule
    // geometry; 0: slip_velocity is taken as given (legacy counts/s key).
    float slip_speed_m_s = 0.0f;
    int32_t slip_velocity = 100000;       // counts/sec sent to ELMO during slip
    int slip_duration_ms = 150;           // how long the slip lasts
    int mode1_delay_after_hs_ms = 100;    // mode 1 (AfterHS): slip starts this long after HS
    // Mode 3 (MidStance): slip starts this long after the next foot-flat (FF)
    // event, in mid_stance_slip_direction ("forward" = -velocity like the
    // late-stance slip, "backward" = +velocity like the AfterHS slip).
    int mid_stance_delay_ms = 200;
    std::string mid_stance_slip_direction = "forward";
    // Mode 2 (LateStance): forward (-velocity) slip starts this long after the
    // next heel-off (HO) event.
    int late_stance_delay_ms = 0;
    // Copied at load time: true when the gait FSM emits FF/HO (contact HS mode
    // with stance events on); modes 2 and 3 refuse to arm otherwise.
    bool stance_events_available = false;
    // DEPRECATED: the estimator-predicted BeforeTO trigger was replaced by the
    // heel-off trigger (mode 2). Parsed but unused.
    int to_slip_lead_ms = 50;
    // Stance estimator (diagnostic only since the heel-off trigger: its
    // prediction is printed when a slip fires and compared with the measured
    // stance at the next toe-off; it no longer schedules anything). Medians over the last
    // `stance_est_window` clean cycles; a sample is clean only inside the
    // stance/cycle plausibility windows; an HS gap above reset_gap_ms, an FSM
    // resync, a drive fault or an emergency stop reset it, after which
    // stance_est_warmup_cycles fresh clean stances are needed to predict.
    int stance_est_window = 3;
    int stance_est_warmup_cycles = 1;
    int stance_min_ms = 300;
    int stance_max_ms = 1500;
    int cycle_min_ms = 600;
    int cycle_max_ms = 2000;
    int stance_est_reset_gap_ms = 2500;
    int mode2_delay_after_mst_ms = 200;   // DEPRECATED: superseded by to_slip_lead_ms.
                                          // Still parsed (kept for config compatibility)
                                          // but no longer used by the slip node.
    // Profile acceleration / deceleration (counts/sec^2) written to the drive
    // when slip mode is active. The init sequence sets 1e6 by default, which
    // gives a ~150 ms ramp for a 150k slip — most of a short slip burst would
    // be spent ramping. 1e7 collapses the ramp to ~15 ms.
    int32_t slip_profile_acceleration = 10000000;
    char mode1_key = '1';
    char mode3_key = '3';
    char mode2_key = '2';
    // Copied from Config::imu_stale_ms at load time so the slip node can
    // refuse to arm on a dead slip-foot IMU.
    int imu_stale_ms = 100;
    // Set at load time to max(1500, 3 x elmo status_poll_ms): a drive whose
    // last statusword reply is older than this is treated as not responding.
    // (The command node marks a drive ready after init even when the drive
    // never answered -- 2026-10-03, left drive off the bus.)
    int drive_status_max_age_ms = 1500;
};

// Schedule-driven slips (motorized_shoe_schedule_app, slip_schedule: in the
// YAML). The schedule gives each slip's peak speed in m/s; the Elmo takes
// encoder counts/s, so speed_m_s * counts_per_m() is what is commanded.
struct SlipScheduleConfig {
    // Geometry for m/s -> counts/s: motor encoder counts per motor revolution
    // as the drive counts them (after quadrature x4), motor revolutions per
    // wheel revolution, and the wheel diameter at the contact surface.
    float encoder_counts_per_rev = 0.0f;
    float gear_ratio = 0.0f;
    float wheel_diameter_m = 0.0f;
    // Measured override (counts per metre of surface travel); > 0 wins over
    // the geometry.
    float counts_per_m_override = 0.0f;
    // Minimum time between delivered slip onsets; a slip is armed no earlier
    // than this after the previous one actually fired.
    float min_gap_s = 10.0f;
    // A slip that cannot be delivered (stance ended first, IMU stale, drive
    // fault, e-stop) is re-armed until this long after it became due, then
    // recorded as missed.
    float retry_window_s = 5.0f;
    // Wait between attempts after a refusal (stale IMU, drive unavailable).
    int refused_retry_ms = 250;
    // Safety: a schedule row faster than this is rejected at load.
    float max_speed_m_s = 1.5f;

    // Trial start: the trial clock starts on its own start_delay_s after every
    // drive the schedule uses is locked (answering on CAN, Operation Enabled).
    // A drive dropping out (or an e-stop) before then restarts the countdown.
    float start_delay_s = 15.0f;

    // 0 = not configured (the app refuses to run a schedule).
    double counts_per_m() const;
};

struct GaitThresholds {
    // Gyro negative-peak thresholds (rad/s), the only two the two-state FSM uses:
    // -80 deg/s = -1.3963 rad/s, -200 deg/s = -3.4907 rad/s
    float hs_threshold = -1.3963f;  // Heel Strike: gyro_z negative-peak threshold (was -80 deg/s)
    float to_threshold = -3.4907f;  // Toe Off: gyro_z negative-peak threshold (was -200 deg/s)
    // Minimum dwell in Swing before a heel strike may fire, so the HS peak
    // detector can't latch onto an early-swing gyro dip.
    int min_swing_dwell_ms = 150;
    // Optional HS accept gate: require a RAW |accel| impact spike during the swing
    // dwell before accepting a heel strike. Default off.
    bool hs_accel_veto = false;
    float hs_impact_threshold = 20.0f;  // m/s^2 on the RAW accel norm

    // DEPRECATED thresholds from the old six-state FSM. Kept as parseable fields
    // (config compatibility) but no longer consumed by the FSM.
    float ts_threshold = -0.5236f;       // was Toe-Strike up-cross
    float ho_threshold = -0.15f;         // was Heel-Off down-cross
    float swing_gyro_threshold = 0.8727f;  // was into-swing forward gyro
    float midstance_threshold = 3.0f;    // was midstance accel-quiet gate
};

struct Config {
    std::string can_imu_interface = "can1";
    std::string can_elmo_interface = "can0";

    IMUCanIds imu_left_can_ids{0x110, 0x111, 0x112, 0x113, 0x11F};
    IMUCanIds imu_right_can_ids{0x120, 0x121, 0x122, 0x123, 0x12F};

    // Match config/motorized_shoe_params.yaml (left 126, right 127).
    int elmo_node_left = 126;
    int elmo_node_right = 127;

    // IMU freshness watchdog: a foot whose newest IMU sample is older than
    // this is reported stale (console warning, CSV age column), and the slip
    // node refuses to arm on a stale slip foot. Both IMUs have been seen to
    // drop out mid-run (right on 2026-09-08, left on 2026-09-11).
    int imu_stale_ms = 100;

    // ELMO statusword SDO poll period (ms). Faults are additionally reported
    // immediately via the drive's EMCY frame, so this poll is the fallback.
    int status_poll_ms = 500;
    // SYNC period (ms) for the motor-feedback TPDOs. Every SYNC makes each
    // drive transmit two TPDOs, and each drive also has to receive the other
    // drive's TPDOs plus the SYNC. At 1 ms (the loop period) that was ~5000
    // frames/s on can0 and both drives reported EMCY 0x8110 (CAN overrun)
    // about once a second on 2026-09-15. 2 ms (2500 frames/s) already
    // produced none; 10 ms (100 Hz feedback, ~500 frames/s) is plenty for the
    // CSV and the stall guard. Feedback / CSV motor columns update at
    // 1000 / sync_period_ms Hz.
    int elmo_sync_period_ms = 10;
    // Fault recovery: if a drive still reports a fault this long after a
    // recovery attempt completed, the recovery is retried, up to
    // fault_max_retries times per fault episode.
    int fault_retry_ms = 1000;
    int fault_max_retries = 5;
    // Stall guard (control thread): a drive holding at least
    // stall_current_permille with |velocity| <= stall_velocity_counts and a
    // velocity demand of 0 for stall_ms is disabled (Shutdown) and logged;
    // press 's' then 'r' to re-enable. 2026-09-15: the Right drive sat at
    // ~1000 permille (its continuous limit) for 50-80 s holding a wheel that
    // never turned and tripped over-temperature (EMCY 0x4310) twice.
    // stall_ms = 0 disables the guard.
    int stall_current_permille = 800;
    int stall_velocity_counts = 500;
    int stall_ms = 2000;

    int loop_frequency_hz = 1000;

    // Not read from the YAML: the bench app sets it so every drive init also
    // reads the drive's speed / current limits (VH[2], CL[1], PL[1], ...).
    bool query_drive_limits = false;

    // ELMO profile acceleration / deceleration (counts/sec^2) written to 0x6083 /
    // 0x6084 at drive init. Defaults match the historic hardcoded 1e6 so behavior
    // is unchanged when elmo_config.profile_{accel,decel} are absent from the YAML.
    int32_t profile_acceleration = 1000000;
    int32_t profile_deceleration = 1000000;

    float gait_sampling_frequency = 120.0f;
    bool gait_use_both_feet = false;
    GaitThresholds gait_thresholds;

    // Per-state FSM resync timeout (ms). If a state dwells longer than
    // max(this, ~1.5x recent cycle period) with no event, the peak detectors and
    // cycle clocks reset so a single missed gyro peak cannot stall the machine.
    int gait_state_timeout_ms = 2000;

    // Length (samples) of the moving-average filter applied to gyro_z and the
    // free-accel norm feeding the FSM. The original used int(fs*0.05) = 6 at
    // 120 Hz. The filter's group delay of (window-1)/2 samples is compensated
    // for in the back-dated event timestamps.
    int gait_ma_window = 6;
    // Contact heel-strike detection (gait_detection.hs_contact_detection and the
    // gait_detection.hs_contact.* block); see GaitEventFSM::set_contact_hs.
    bool gait_hs_contact_detection = false;
    GaitEventFSM::ContactHsParams gait_hs_contact;
    // Contact mode only (gait_detection.to_event_offset_ms and the
    // gait_detection.to_inflection_* keys); see GaitEventFSM::set_to_event_offset_ms
    // and set_to_inflection.
    int gait_to_event_offset_ms = 0;
    bool gait_to_inflection_detection = false;
    float gait_to_inflection_ratio = 0.5f;
    int gait_to_inflection_min_armed_ms = 30;
    // Contact mode only: FF / HO stance sub-phase events
    // (gait_detection.stance_events.*); see GaitEventFSM::set_stance_events.
    bool gait_stance_events = false;
    GaitEventFSM::StanceEventParams gait_stance_event_params;
    // Number of still samples (|global accel| in [9,11] m/s^2) averaged at
    // startup to estimate the per-foot gravity vector that is subtracted to
    // produce free acceleration. ~0.5 s at 120 Hz.
    int gravity_calib_samples = 60;

    // Gait-phase velocity map for the normal-gait app. The two-state FSM emits
    // only "Stance" and "Swing" as continuous phases, so the map keys on those.
    std::unordered_map<std::string, int32_t> velocity_map{
        {"Stance", 0}, {"Swing", 200000}};

    SlipConfig slip;
    SlipScheduleConfig slip_schedule;

    bool log_imu = false;
    bool log_gait = true;
    bool log_command = true;
    bool log_status = true;
};

Config load_config(const std::string& path);

// The flat key/value map load_config() reads: nested keys joined with '.'
// ("bench.rest_s"), comments stripped, quotes removed, no lists. Used by the
// bench app for config/bench_tests.yaml.
std::unordered_map<std::string, std::string> load_yaml_key_values(const std::string& path);

}  // namespace motorized_shoe

#endif  // MOTORIZED_SHOE_CONFIG_HPP
