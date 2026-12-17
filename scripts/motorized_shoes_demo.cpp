// motorized_shoes_demo_app: interactive stance-assist demo for SSH use.
//
// The wheels of BOTH shoes are driven at a fixed speed during one window of
// every stance, chosen from four assist modes:
//
//   1  FF -> HO   foot flat ~ heel off        (mid stance)
//   2  HS -> HO   heel strike ~ heel off      (early + mid stance)
//   3  FF -> TO   foot flat ~ toe off         (mid + late stance)
//   4  HS -> TO   heel strike ~ toe off       (whole stance)
//   5  ON -> OFF  continuous: wheels turn the whole time from assist ON to
//                 assist OFF (stance and swing), gait events are only logged
//
// Speed presets are 5 / 10 / 20 / 30 % of 1.3 m/s, or any value typed in.
//
// Flow:  menu (1 run / 2 assist mode / 3 wheel speed / q quit)
//        -> run: drives initialise, logging starts, [Space] = assist ON,
//           [Space] again = assist OFF -> the run ends
//        -> name the folder / files -> files saved -> back to the menu.
//
// This file only ADDS a front end: IMU reading, the gait FSM, the ELMO drive
// handling (init, fault recovery, stall guard, e-stop) and the 1 kHz CSV log
// are the existing nodes in src/, used unchanged. The gait-phase velocity map
// is suppressed (as in the slip app) and the wheels move only through
// inject_velocity() while an assist window is open.
//
// Build (does not touch CMakeLists.txt):
//   ./scripts/build_motorized_shoes_demo.sh        -> build/motorized_shoes_demo_app
// Run (CAN up first: ./scripts/can_up.sh). Inside tmux is recommended, so a
// dropped SSH connection does not kill the run:
//   sudo ./build/motorized_shoes_demo_app [options]
// Options:
//   --config <yaml>          default config/motorized_shoe_params.yaml
//   --log-dir <dir>          default logs; a run is saved in
//                            <dir>/YYYY-MM-DD/HHMMSS_demo_mode<N>_<speed>/
//   --mode <1-5>             default assist mode (1)
//   --speed-pct <pct>        default speed, % of 1.3 m/s (5)
//   --speed <m/s>            default speed in m/s (overrides --speed-pct)
//   --direction anterior|posterior
//                            wheel direction while assisting (anterior = +velocity,
//                            the convention of the slip apps; default anterior)
//   --max-on-ms <ms>         safety: an assist window is closed after this long
//                            even if its end event never comes (default 1500)
//   --accel <counts/s^2>     drive profile acceleration/deceleration for the run
//                            (default 0 = elmo_config.profile_acceleration)

#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "motorized_shoe/config.hpp"
#include "motorized_shoe/data_bus.hpp"
#include "motorized_shoe/data_logger.hpp"
#include "motorized_shoe/gait_phase_detection_node.hpp"
#include "motorized_shoe/imu_watchdog.hpp"
#include "motorized_shoe/keyboard_input.hpp"
#include "motorized_shoe/read_can_interpret_imu_node.hpp"
#include "motorized_shoe/read_can_malfunction_from_elmo_node.hpp"
#include "motorized_shoe/realtime_utils.hpp"
#include "motorized_shoe/send_can_command_to_elmo_node.hpp"

namespace fs = std::filesystem;
using motorized_shoe::Config;
using motorized_shoe::DataBus;
using motorized_shoe::GaitPhase;
using motorized_shoe::SendCanCommandToElmoNode;
using motorized_shoe::SystemSnapshot;

namespace {

// ---------------------------------------------------------------------------
// Signals: Ctrl-C / SIGTERM / SIGHUP (SSH dropped) only set a flag.
//   menus: no SA_RESTART, so a blocked menu read returns (Ctrl-C quits; at the
//          save prompt the run is saved under the default names);
//   runs:  SA_RESTART, so CAN / SDO syscalls of the node threads are never
//          interrupted; the control loop sees the flag and ends the run safely.
std::atomic<bool> g_signal{false};

void on_signal(int) { g_signal.store(true); }

void install_signal_handlers(bool restart_syscalls) {
    struct sigaction sa {};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = restart_syscalls ? SA_RESTART : 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);
}

// ---------------------------------------------------------------------------
// Settings

constexpr double kReferenceSpeed = 1.3;            // m/s, 100 %
constexpr double kPresetPct[] = {5.0, 10.0, 20.0, 30.0};
constexpr double kConfirmAbovePct = 30.0;          // typed-in speeds above this need a 'y'

struct AssistMode {
    int id;
    const char* start;   // gait event that opens the window
    const char* end;     // gait event that closes it
    const char* label;
    bool continuous;     // true: one window from assist ON to OFF, no gait events
};

constexpr AssistMode kModes[] = {
    {1, "FF", "HO", "Foot flat ~ Heel off   (mid stance)", false},
    {2, "HS", "HO", "Heel strike ~ Heel off (early + mid stance)", false},
    {3, "FF", "TO", "Foot flat ~ Toe off    (mid + late stance)", false},
    {4, "HS", "TO", "Heel strike ~ Toe off  (whole stance)", false},
    {5, "ON", "OFF", "Continuous            (whole gait cycle, from assist ON to OFF)", true},
};
constexpr int kModeCount = static_cast<int>(sizeof(kModes) / sizeof(kModes[0]));

const AssistMode& mode_info(int id) { return kModes[(id >= 1 && id <= kModeCount) ? id - 1 : 0]; }

struct Settings {
    int mode = 1;
    double speed_m_s = kReferenceSpeed * kPresetPct[0] / 100.0;
    std::string direction = "anterior";
    int max_on_ms = 1500;
    int32_t accel = 0;   // 0 = YAML profile acceleration
};

std::string fmt(double v, int prec) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(prec) << v;
    return os.str();
}

double speed_pct(const Settings& s) { return 100.0 * s.speed_m_s / kReferenceSpeed; }

int32_t speed_counts(const Settings& s, double counts_per_m) {
    const double c = std::round(s.speed_m_s * counts_per_m);
    return static_cast<int32_t>(s.direction == "posterior" ? -c : c);
}

std::string describe_speed(const Settings& s, double counts_per_m) {
    std::ostringstream os;
    os << fmt(s.speed_m_s, 3) << " m/s (1.3 m/s의 " << fmt(speed_pct(s), 1) << "%)"
       << " = " << std::abs(speed_counts(s, counts_per_m)) << " counts/s, 방향 " << s.direction
       << (s.direction == "posterior" ? " (-)" : " (+)");
    return os.str();
}

std::string describe_mode(int id) {
    const AssistMode& m = mode_info(id);
    return std::to_string(m.id) + ") " + m.start + " -> " + m.end + "   " + m.label;
}

std::string timestamp_now() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    std::ostringstream os;
    os << std::put_time(&tm, "%Y%m%d_%H%M%S");
    return os.str();
}

std::string trim(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// Reads one line in normal (cooked) terminal mode. False on EOF or a signal.
bool read_line(const std::string& prompt, std::string& out) {
    std::cout << prompt << std::flush;
    if (!std::getline(std::cin, out)) {
        std::cin.clear();
        std::cout << '\n';
        return false;
    }
    out = trim(out);
    return true;
}

void discard_pending_input() { tcflush(STDIN_FILENO, TCIFLUSH); }

// ---------------------------------------------------------------------------
// Assist controller: opens / closes the wheel window of each foot on the
// gait events the existing FSM publishes (HS, FF, HO, TO, SWING, RESET).

class AssistController {
public:
    struct FootStats {
        int started = 0;        // windows opened
        int completed = 0;      // closed by the mode's end event
        int ended_early = 0;    // closed by another event (end event missed)
        int timeouts = 0;       // closed by max_on_ms
        int aborted = 0;        // IMU stale / drive lost / e-stop while driving
        int skipped = 0;        // start event seen but the foot was not ready
        double on_ms_sum = 0.0;
        double on_ms_sq = 0.0;
        int on_n = 0;
    };

    AssistController(const Config& cfg, const Settings& st, DataBus& bus,
                     SendCanCommandToElmoNode& cmd, std::ostream& events)
        : cfg_(cfg),
          mode_(mode_info(st.mode)),
          velocity_(speed_counts(st, cfg.slip_schedule.counts_per_m())),
          max_on_ns_(static_cast<int64_t>(st.max_on_ms) * 1000000LL),
          watchdog_(cfg.imu_stale_ms),
          bus_(bus),
          cmd_(cmd),
          events_(events) {
        feet_[0].name = "Left";
        feet_[1].name = "Right";
        events_ << "time_s,event_time_s,foot,event,detail\n";
    }

    void set_origin(int64_t ns) { origin_ns_ = ns; }
    bool enabled() const { return enabled_; }
    const FootStats& stats(int i) const { return feet_[i].stats; }
    const char* foot_name(int i) const { return feet_[i].name.c_str(); }

    // Both feet ready to be driven? `why` gets the first reason if not.
    bool ready(const SystemSnapshot& s, std::string* why) const {
        for (const Foot& f : feet_) {
            std::string w;
            if (!foot_ready(f.name, s, &w)) {
                if (why) *why = f.name + ": " + w;
                return false;
            }
        }
        return true;
    }

    void enable(int64_t now) {
        if (enabled_) return;
        enabled_ = true;
        for (Foot& f : feet_) f.state = State::Waiting;   // first window = next start event
        write(now, 0, "Both", "assist_on", std::string(mode_.start) + "->" + mode_.end +
                                                 " velocity " + std::to_string(velocity_));
        if (mode_.continuous) {   // mode 5: both wheels start now and run until OFF
            for (Foot& f : feet_) open_window(f, now, "assist on");
        }
    }

    void disable(int64_t now, const std::string& reason) {
        if (!enabled_) return;
        for (Foot& f : feet_) {
            if (f.state == State::Driving) {
                if (mode_.continuous) ++f.stats.completed;   // OFF is mode 5's end
                close_window(f, now, "assist off", nullptr);
            }
            f.state = State::Off;
        }
        enabled_ = false;
        write(now, 0, "Both", "assist_off", reason);
    }

    // Call every control tick, before the command node's tick.
    void tick(const SystemSnapshot& s) {
        const int64_t now = s.timestamp_ns;
        for (Foot& f : feet_) {
            // Consume every new gait event (also while assist is off: they go
            // to the events file and the first window waits for a NEW event).
            struct Ev {
                std::string label;
                int64_t ns;
                uint32_t count;
            };
            std::vector<Ev> evs;
            bus_.for_each_gait_event_since(f.name, f.cursor, [&](const GaitPhase& e) {
                evs.push_back({e.phase, e.timestamp_ns, e.detection_count});
            });
            for (const Ev& e : evs) {
                f.cursor = e.count;
                write(now, e.ns, f.name, "gait_" + e.label, "count " + std::to_string(e.count));
                if (enabled_ && !mode_.continuous) on_gait_event(f, e.label, now);
            }

            if (f.state != State::Driving) continue;
            std::string why;
            if (cmd_.is_emergency_stopped()) {
                abort_window(f, now, "emergency stop");
            } else if (!foot_ready(f.name, s, &why)) {
                abort_window(f, now, why);
            } else if (!mode_.continuous && now - f.start_ns > max_on_ns_) {
                ++f.stats.timeouts;
                close_window(f, now, "timeout " + std::to_string(max_on_ns_ / 1000000) + " ms", nullptr);
            }
        }
    }

private:
    enum class State { Off, Waiting, Driving };
    struct Foot {
        std::string name;
        State state = State::Off;
        uint32_t cursor = 0;
        int64_t start_ns = 0;
        FootStats stats;
        int64_t last_skip_print_ns = 0;
    };

    bool foot_ready(const std::string& foot, const SystemSnapshot& s, std::string* why) const {
        const bool left = (foot == "Left");
        const auto& imu = left ? s.imu_left : s.imu_right;
        const auto& st = left ? s.status_left : s.status_right;
        std::string w;
        if (cmd_.is_emergency_stopped()) {
            w = "emergency stop";
        } else if (!cmd_.is_drive_available(foot, &w)) {
            if (w.empty()) w = "drive not available";
        } else if (!st.valid) {
            w = "drive not answering on CAN (no statusword yet)";
        } else if (s.timestamp_ns - st.timestamp_ns >
                   static_cast<int64_t>(cfg_.slip.drive_status_max_age_ms) * 1000000LL) {
            w = "drive stopped answering on CAN";
        } else if (!st.operation_enabled) {
            w = "drive not in Operation Enabled";
        } else if (!mode_.continuous && watchdog_.is_stale(imu, s.timestamp_ns)) {
            // Mode 5 does not use the IMU to time anything, so a stale IMU
            // does not stop its wheels (still logged and reported by the watchdog).
            w = "IMU stale / not received";
        }
        if (why) *why = w;
        return w.empty();
    }

    void on_gait_event(Foot& f, const std::string& ev, int64_t now) {
        const bool is_start = (ev == mode_.start);
        // Any stance boundary also closes an open window, so a missed end
        // event can never leave a wheel running into the next step.
        const bool is_end = (ev == mode_.end) || ev == "TO" || ev == "HS" || ev == "RESET" ||
                            ev == "SWING";
        if (f.state == State::Driving && is_end) {
            if (ev == mode_.end) {
                ++f.stats.completed;
            } else {
                ++f.stats.ended_early;
            }
            close_window(f, now, ev == mode_.end ? "end" : std::string("no ") + mode_.end + ", ended by",
                         ev.c_str());
        }
        if (f.state == State::Waiting && is_start) {
            open_window(f, now, ev);
        }
    }

    void open_window(Foot& f, int64_t now, const std::string& ev) {
        const SystemSnapshot s = bus_.snapshot();
        std::string why;
        if (!foot_ready(f.name, s, &why)) {
            ++f.stats.skipped;
            write(now, 0, f.name, "skip", "at " + ev + ": " + why);
            if (now - f.last_skip_print_ns > 2000000000LL) {   // at most every 2 s
                std::cout << "[assist] " << f.name << " window skipped: " << why << '\n' << std::flush;
                f.last_skip_print_ns = now;
            }
            return;
        }
        cmd_.inject_velocity(f.name, velocity_);
        if (!cmd_.is_externally_controlled(f.name)) {   // send failed (printed by the node)
            ++f.stats.skipped;
            write(now, 0, f.name, "skip", "at " + ev + ": velocity command not sent");
            return;
        }
        f.state = State::Driving;
        f.start_ns = now;
        ++f.stats.started;
        write(now, 0, f.name, "drive_start", ev);
    }

    void close_window(Foot& f, int64_t now, const std::string& reason, const char* ev) {
        cmd_.release_external_control(f.name);   // velocity 0 (gait map suppressed)
        const double on_ms = (now - f.start_ns) / 1e6;
        f.stats.on_ms_sum += on_ms;
        f.stats.on_ms_sq += on_ms * on_ms;
        ++f.stats.on_n;
        f.state = enabled_ ? State::Waiting : State::Off;
        write(now, 0, f.name, "drive_stop",
              reason + (ev ? std::string(" ") + ev : std::string()) + " after " + fmt(on_ms, 0) + " ms");
    }

    void abort_window(Foot& f, int64_t now, const std::string& why) {
        ++f.stats.aborted;
        cmd_.release_external_control(f.name);
        // Mode 5 never restarts a stopped wheel by itself: it stays at 0 until
        // assist OFF (start a new run to drive it again).
        f.state = mode_.continuous ? State::Off : State::Waiting;
        write(now, 0, f.name, "drive_abort", why);
        std::cout << "[assist] " << f.name << " window aborted: " << why
                  << (mode_.continuous ? " (wheel stays stopped; [Space] = OFF)" : "") << '\n'
                  << std::flush;
    }

    void write(int64_t now, int64_t event_ns, const std::string& foot, const std::string& event,
               const std::string& detail) {
        std::string d = detail;
        for (char& c : d) {
            if (c == ',') c = ';';
        }
        events_ << fmt((now - origin_ns_) / 1e9, 4) << ','
                << (event_ns ? fmt((event_ns - origin_ns_) / 1e9, 4) : std::string()) << ',' << foot
                << ',' << event << ',' << d << '\n';
    }

    const Config& cfg_;
    const AssistMode mode_;
    const int32_t velocity_;
    const int64_t max_on_ns_;
    const motorized_shoe::ImuWatchdog watchdog_;
    DataBus& bus_;
    SendCanCommandToElmoNode& cmd_;
    std::ostream& events_;
    Foot feet_[2];
    bool enabled_ = false;
    int64_t origin_ns_ = 0;
};

// ---------------------------------------------------------------------------
// One run: drives + logging until assist is switched off (or s / q / signal).

struct RunResult {
    bool ok = false;               // false = the run could not start
    std::string error;
    std::string end_reason;
    double duration_s = 0.0;
    double assist_on_s = -1.0;     // log time of assist ON (-1 = never)
    double assist_off_s = -1.0;
    AssistController::FootStats stats[2];
};

RunResult run_trial(const Config& cfg, const Settings& st, const fs::path& tmp_log,
                    const fs::path& tmp_events) {
    RunResult res;
    install_signal_handlers(true);
    const AssistMode& mode = mode_info(st.mode);
    const double cpm = cfg.slip_schedule.counts_per_m();

    std::cout << "\n================ 실행 ================\n"
              << " 보조 모드 : " << describe_mode(st.mode) << '\n'
              << " 바퀴 속력 : " << describe_speed(st, cpm) << '\n'
              << " 키        : [Space] 보조 ON  ->  [Space] 보조 OFF (실행 종료 후 저장)\n"
              << "             s = 비상정지 (바퀴 0 + 드라이브 off, 실행 종료)   q = 실행 종료\n"
              << " 로그는 지금부터 기록됩니다. 드라이브 초기화 중...\n"
              << "======================================\n"
              << std::flush;

    try {
        DataBus bus;
        motorized_shoe::DataLogger logger(tmp_log.string());
        std::ofstream events(tmp_events);
        if (!events) throw std::runtime_error("cannot open " + tmp_events.string());

        SendCanCommandToElmoNode cmd_node(cfg, bus, st.accel);
        cmd_node.set_suppress_gait_velocity_commands(true);   // wheels move only in assist windows
        motorized_shoe::ReadCanMalfunctionFromElmoNode status_node(cfg, bus);
        motorized_shoe::ReadCanInterpretImuNode imu_node(cfg, bus);
        motorized_shoe::GaitPhaseDetectionNode gait_node(cfg, bus);
        motorized_shoe::ImuWatchdog imu_watchdog(cfg.imu_stale_ms);
        AssistController assist(cfg, st, bus, cmd_node, events);

        std::atomic<bool> key_toggle{false}, key_estop{false}, key_quit{false};
        motorized_shoe::KeyboardInput keyboard;
        keyboard.start([&](char c) {
            if (c == ' ') {
                key_toggle.store(true);
            } else if (c == 's' || c == 'S') {
                key_estop.store(true);
            } else if (c == 'q' || c == 'Q') {
                key_quit.store(true);
            }
        });

        const int loop_hz = (cfg.loop_frequency_hz > 0) ? cfg.loop_frequency_hz : 1000;
        const auto period = std::chrono::microseconds(1000000 / loop_hz);
        uint64_t tick_count = 0;
        uint32_t prev_log_us = 0;
        int64_t origin = 0;
        int64_t end_at = 0;              // > 0: run ends at this time (lets the stop reach the log)
        int64_t last_status_ns = 0;
        int64_t last_wait_print_ns = 0;
        bool announced_ready = false;
        auto log_s = [&](int64_t ns) { return (ns - origin) / 1e9; };
        auto begin_end = [&](int64_t now, const std::string& reason) {
            if (end_at > 0) return;
            res.end_reason = reason;
            assist.disable(now, reason);
            if (res.assist_on_s >= 0 && res.assist_off_s < 0) res.assist_off_s = log_s(now);
            end_at = now + 300000000LL;   // 300 ms more of log after the stop command
        };

        auto next_tick = std::chrono::steady_clock::now();
        while (true) {
            next_tick += period;
            const auto tick_start = std::chrono::steady_clock::now();
            imu_node.tick();
            const auto imu_end = std::chrono::steady_clock::now();
            status_node.tick();
            const auto status_end = std::chrono::steady_clock::now();
            gait_node.tick();
            const auto gait_end = std::chrono::steady_clock::now();

            const SystemSnapshot pre = bus.snapshot();
            const int64_t now = pre.timestamp_ns;
            if (origin == 0) {
                origin = now;
                assist.set_origin(now);
            }

            // --- operator keys / signals ---
            if (key_estop.exchange(false)) {
                cmd_node.request_emergency_stop(true);
                std::cout << "\n[demo] 비상정지: 바퀴 0, 드라이브 off. 실행을 종료합니다.\n" << std::flush;
                begin_end(now, "emergency stop (s)");
            }
            if (key_quit.exchange(false)) {
                std::cout << "\n[demo] 실행 종료 (q)\n" << std::flush;
                begin_end(now, "quit (q)");
            }
            if (g_signal.load()) {
                std::cout << "\n[demo] 신호 수신 (Ctrl-C / 연결 끊김): 실행을 안전하게 종료합니다.\n"
                          << std::flush;
                begin_end(now, "signal");
            }
            if (key_toggle.exchange(false) && end_at == 0) {
                if (!assist.enabled()) {
                    std::string why;
                    if (assist.ready(pre, &why)) {
                        assist.enable(now);
                        res.assist_on_s = log_s(now);
                        std::cout << "\n[demo] >>> 보조 ON  (t = " << fmt(res.assist_on_s, 1) << " s). ";
                        if (mode.continuous) {
                            std::cout << "지금부터 OFF까지 바퀴 계속 구동 (stance + swing). [Space] = OFF\n";
                        } else {
                            std::cout << "다음 " << mode.start << "부터 " << mode.start << " -> " << mode.end
                                      << " 구간에서 바퀴 구동. [Space] = OFF\n";
                        }
                        std::cout << std::flush;
                    } else {
                        std::cout << "\n[demo] 아직 보조를 켤 수 없습니다: " << why << '\n' << std::flush;
                    }
                } else {
                    std::cout << "\n[demo] <<< 보조 OFF (t = " << fmt(log_s(now), 1)
                              << " s). 실행을 종료하고 로그를 저장합니다.\n"
                              << std::flush;
                    begin_end(now, "assist off (space)");
                }
            }

            // --- readiness messages before the first ON ---
            if (!assist.enabled() && end_at == 0 && res.assist_on_s < 0) {
                std::string why;
                const bool rdy = assist.ready(pre, &why);
                if (rdy && !announced_ready) {
                    announced_ready = true;
                    std::cout << "[demo] 준비 완료 (t = " << fmt(log_s(now), 1)
                              << " s). [Space] = 보조 ON\n"
                              << std::flush;
                } else if (!rdy && now - origin > 5000000000LL &&
                           now - last_wait_print_ns > 5000000000LL) {
                    announced_ready = false;
                    last_wait_print_ns = now;
                    std::cout << "[demo] 대기 중: " << why << '\n' << std::flush;
                }
            }

            assist.tick(pre);

            const auto cmd_start = std::chrono::steady_clock::now();
            cmd_node.tick();
            const auto cmd_end = std::chrono::steady_clock::now();

            auto us = [](auto a, auto b) {
                return static_cast<uint32_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
            };
            const auto log_start = std::chrono::steady_clock::now();
            auto snapshot = bus.snapshot();
            imu_watchdog.check(snapshot);
            snapshot.imu_node_latency_us = us(tick_start, imu_end);
            snapshot.status_node_latency_us = us(imu_end, status_end);
            snapshot.gait_node_latency_us = us(status_end, gait_end);
            snapshot.command_node_latency_us = us(cmd_start, cmd_end);
            snapshot.loop_latency_us = us(tick_start, cmd_end);
            snapshot.log_latency_us = prev_log_us;
            logger.queue_snapshot(snapshot);
            if ((tick_count % 10) == 0) logger.flush();
            prev_log_us = us(log_start, std::chrono::steady_clock::now());
            ++tick_count;

            // --- periodic status line while assisting ---
            if (assist.enabled() && now - last_status_ns > 5000000000LL) {
                last_status_ns = now;
                std::cout << "[demo] t = " << fmt(log_s(now), 0) << " s | 보조 ON | ";
                if (mode.continuous) {
                    std::cout << "연속 구동 중 (모드 5)";
                } else {
                    std::cout << "구동한 stance: L " << assist.stats(0).started << ", R "
                              << assist.stats(1).started;
                }
                std::cout << " | [Space] = OFF\n" << std::flush;
            }

            if (end_at > 0 && now >= end_at) {
                res.duration_s = log_s(now);
                break;
            }

            std::this_thread::sleep_until(next_tick);
            const auto after = std::chrono::steady_clock::now();
            if (after > next_tick + period) next_tick = after;
        }

        keyboard.stop();
        cmd_node.stop_all_drives();   // velocity 0 + Shutdown on both drives
        logger.drain();
        events.flush();
        res.stats[0] = assist.stats(0);
        res.stats[1] = assist.stats(1);
        res.ok = true;
    } catch (const std::exception& e) {
        res.ok = false;
        res.error = e.what();
    }
    g_signal.store(false);   // a Ctrl-C ended this run; the menu keeps going
    install_signal_handlers(false);
    return res;
}

void write_summary(const fs::path& path, const std::string& config_path, const Config& cfg,
                   const Settings& st, const RunResult& r, const std::string& started_at) {
    std::ofstream os(path);
    const AssistMode& m = mode_info(st.mode);
    const double cpm = cfg.slip_schedule.counts_per_m();
    os << "motorized_shoes_demo_app run\n"
       << "started: " << started_at << "\n"
       << "config: " << config_path << "\n"
       << "assist mode: " << m.id << " (" << m.start << " -> " << m.end << ", " << trim(m.label) << ")\n"
       << "speed: " << fmt(st.speed_m_s, 3) << " m/s (" << fmt(speed_pct(st), 1)
       << " % of 1.3 m/s), commanded " << speed_counts(st, cpm) << " counts/s ("
       << fmt(cpm, 1) << " counts per m), direction " << st.direction << "\n"
       << "profile acceleration: "
       << (st.accel > 0 ? std::to_string(st.accel) + " (--accel)"
                        : std::to_string(cfg.profile_acceleration) + " (elmo_config)")
       << " counts/s^2\n"
       << "max window length: "
       << (m.continuous ? std::string("not used (continuous mode)") : std::to_string(st.max_on_ms) + " ms")
       << "\n"
       << "log length: " << fmt(r.duration_s, 2) << " s\n"
       << "assist ON at: " << (r.assist_on_s >= 0 ? fmt(r.assist_on_s, 3) + " s" : "never") << "\n"
       << "assist OFF at: " << (r.assist_off_s >= 0 ? fmt(r.assist_off_s, 3) + " s" : "-") << "\n"
       << "run ended by: " << r.end_reason << "\n\n"
       << (m.continuous ? "Per foot (one window from assist ON to OFF; IMU not required):\n"
                        : "Per foot (windows = stances in which the wheel was driven):\n");
    for (int i = 0; i < 2; ++i) {
        const auto& s = r.stats[i];
        const double mean = s.on_n ? s.on_ms_sum / s.on_n : 0.0;
        const double var = s.on_n > 1 ? (s.on_ms_sq - s.on_n * mean * mean) / (s.on_n - 1) : 0.0;
        os << "  " << (i == 0 ? "Left " : "Right") << ": windows " << s.started << " (closed by "
           << m.end << " " << s.completed << ", by another event " << s.ended_early << ", timeout "
           << s.timeouts << ", aborted " << s.aborted << "), skipped " << s.skipped
           << ", window length " << fmt(mean, 0) << " +/- " << fmt(std::sqrt(std::max(0.0, var)), 0)
           << " ms\n";
    }
    os << "\nFiles: *_log.csv = 1 kHz log of the existing apps (cmd_*_velocity shows the windows);\n"
       << "       *_events.csv = gait events (gait_HS/FF/HO/TO, event_time_s = FSM event time)\n"
       << "       and assist actions (assist_on/off, drive_start/stop/abort, skip), times in s of the log.\n";
}

// ---------------------------------------------------------------------------
// Saving: ask for folder / file names, move the temp files there.

bool valid_name(const std::string& n) {
    if (n.empty() || n == "." || n == ".." || n[0] == '.') return false;
    for (unsigned char c : n) {
        if (c == '/' || c == '\\' || c < 0x20) return false;
    }
    return true;
}

void move_file(const fs::path& from, const fs::path& to) {
    std::error_code ec;
    fs::rename(from, to, ec);
    if (ec) {   // e.g. different filesystem: copy then delete
        fs::copy_file(from, to, fs::copy_options::overwrite_existing);
        fs::remove(from);
    }
}

// Files go to <day_dir>/<folder>/<prefix>_{log.csv,events.csv,summary.txt}, where
// day_dir is <log dir>/<YYYY-MM-DD of the run>. Defaults: folder = HHMMSS_demo_mode..,
// prefix = YYYYMMDD_HHMMSS_demo_mode.. (the date stays in the file names, so a
// copied file still says when it was recorded). A typed folder name is also the
// default file name.
void save_run(const fs::path& day_dir, const std::string& default_folder,
              const std::string& default_prefix, const fs::path& tmp_log,
              const fs::path& tmp_events, const fs::path& tmp_summary) {
    discard_pending_input();
    std::cout << "\n---------------- 로그 저장 ----------------\n"
              << " 저장 위치: " << day_dir.string() << "/<폴더>/<파일이름>_log.csv, _events.csv, _summary.txt\n"
              << " Enter = 기본값,  '-' = 저장하지 않고 버리기\n";
    bool input_closed = false;   // e.g. SSH dropped: save under default names, never prompt again
    int retry = 0;
    while (true) {
        std::string folder, prefix, ans;
        const std::string suffix = retry > 0 ? "_" + std::to_string(retry) : std::string();
        if (input_closed) {
            folder.clear();   // defaults below
        } else if (!read_line(" 폴더 이름 [" + default_folder + "]: ", folder)) {
            input_closed = true;
            folder.clear();
            std::cout << " 입력이 끊겨 기본 이름으로 저장합니다.\n";
        } else if (folder == "-") {
            if (read_line(" 정말 이 실행의 로그를 버릴까요? (y/N): ", ans) && (ans == "y" || ans == "Y")) {
                fs::remove(tmp_log);
                fs::remove(tmp_events);
                fs::remove(tmp_summary);
                std::cout << " 버렸습니다.\n";
                return;
            }
            continue;
        } else if (!read_line(" 파일 이름 [" + (folder.empty() ? default_prefix : folder) + "]: ", prefix)) {
            input_closed = true;
            prefix.clear();
        }
        if (prefix.empty()) prefix = folder.empty() ? default_prefix + suffix : folder;
        if (folder.empty()) folder = default_folder + suffix;
        if (!valid_name(folder) || !valid_name(prefix)) {
            std::cout << " 이름에 '/', '\\', 제어문자를 쓸 수 없고 '.'으로 시작할 수 없습니다. 다시 입력하세요.\n";
            continue;
        }
        const fs::path dir = day_dir / folder;
        const fs::path dst_log = dir / (prefix + "_log.csv");
        const fs::path dst_events = dir / (prefix + "_events.csv");
        const fs::path dst_summary = dir / (prefix + "_summary.txt");
        if (fs::exists(dst_log) || fs::exists(dst_events) || fs::exists(dst_summary)) {
            if (input_closed) {
                ++retry;
                continue;
            }
            if (!read_line(" 같은 이름의 파일이 이미 있습니다. 덮어쓸까요? (y/N): ", ans) ||
                !(ans == "y" || ans == "Y")) {
                continue;
            }
        }
        try {
            fs::create_directories(dir);
            move_file(tmp_log, dst_log);
            move_file(tmp_events, dst_events);
            move_file(tmp_summary, dst_summary);
        } catch (const std::exception& e) {
            std::cout << " 저장 실패: " << e.what() << '\n';
            if (input_closed) {
                std::cout << " 임시 파일이 남아 있습니다: " << tmp_log.parent_path().string() << '\n';
                return;
            }
            std::cout << " 다른 이름으로 다시 시도하세요.\n";
            continue;
        }
        std::cout << " 저장 완료:\n   " << dst_log.string() << "\n   " << dst_events.string() << "\n   "
                  << dst_summary.string() << '\n';
        return;
    }
}

// ---------------------------------------------------------------------------
// Menus

void menu_mode(Settings& st) {
    while (true) {
        std::cout << "\n------ 보조 모드 선택 (현재 " << st.mode << ") ------\n";
        for (const AssistMode& m : kModes) std::cout << "  " << describe_mode(m.id) << '\n';
        std::cout << "  b) 돌아가기\n";
        std::string in;
        if (!read_line("선택> ", in) || in == "b" || in == "B") return;
        if (in.size() == 1 && in[0] >= '1' && in[0] < '1' + kModeCount) {
            st.mode = in[0] - '0';
            std::cout << " 보조 모드 -> " << describe_mode(st.mode) << '\n';
            return;
        }
        std::cout << " 1-" << kModeCount << " 또는 b를 입력하세요.\n";
    }
}

void menu_speed(Settings& st, double cpm) {
    while (true) {
        std::cout << "\n------ 바퀴 속력 선택 (현재 " << fmt(st.speed_m_s, 3) << " m/s) ------\n";
        for (int i = 0; i < 4; ++i) {
            Settings t = st;
            t.speed_m_s = kReferenceSpeed * kPresetPct[i] / 100.0;
            std::cout << "  " << (i + 1) << ") " << describe_speed(t, cpm) << '\n';
        }
        std::cout << "  5) 직접 입력\n  b) 돌아가기\n";
        std::string in;
        if (!read_line("선택> ", in) || in == "b" || in == "B") return;
        if (in.size() == 1 && in[0] >= '1' && in[0] <= '4') {
            st.speed_m_s = kReferenceSpeed * kPresetPct[in[0] - '1'] / 100.0;
            std::cout << " 바퀴 속력 -> " << describe_speed(st, cpm) << '\n';
            return;
        }
        if (in == "5") {
            std::string v;
            if (!read_line(" 속력 입력 (m/s, 예: 0.2 / 또는 %로, 예: 15%): ", v) || v.empty()) continue;
            const bool pct = v.back() == '%';
            if (pct) v.pop_back();
            double x = 0.0;
            try {
                size_t used = 0;
                x = std::stod(v, &used);
                if (trim(v.substr(used)).size() != 0) throw std::invalid_argument("trailing");
            } catch (const std::exception&) {
                std::cout << " 숫자를 입력하세요.\n";
                continue;
            }
            const double m_s = pct ? kReferenceSpeed * x / 100.0 : x;
            if (!(m_s > 0.0) || m_s > kReferenceSpeed) {
                std::cout << " 0보다 크고 1.3 m/s(100%) 이하로 입력하세요.\n";
                continue;
            }
            if (100.0 * m_s / kReferenceSpeed > kConfirmAbovePct) {
                std::string ans;
                if (!read_line(" " + fmt(m_s, 3) + " m/s는 30%보다 빠릅니다. 사용할까요? (y/N): ", ans) ||
                    !(ans == "y" || ans == "Y")) {
                    continue;
                }
            }
            st.speed_m_s = m_s;
            std::cout << " 바퀴 속력 -> " << describe_speed(st, cpm) << '\n';
            return;
        }
        std::cout << " 1-5 또는 b를 입력하세요.\n";
    }
}

void print_usage() {
    std::cout << "usage: motorized_shoes_demo_app [--config yaml] [--log-dir dir] [--mode 1-5]\n"
                 "         [--speed-pct pct | --speed m/s] [--direction anterior|posterior]\n"
                 "         [--max-on-ms ms] [--accel counts/s^2]\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string config_path;
    for (const char* c : {"config/motorized_shoe_params.yaml", "../config/motorized_shoe_params.yaml",
                          "../../config/motorized_shoe_params.yaml"}) {
        if (fs::exists(c)) {
            config_path = c;
            break;
        }
    }
    fs::path log_dir = "logs";
    Settings st;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            auto next = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
                return argv[++i];
            };
            if (a == "--config") {
                config_path = next();
            } else if (a == "--log-dir") {
                log_dir = next();
            } else if (a == "--mode") {
                st.mode = std::stoi(next());
                if (st.mode < 1 || st.mode > kModeCount) throw std::invalid_argument("--mode must be 1-5");
            } else if (a == "--speed-pct") {
                st.speed_m_s = kReferenceSpeed * std::stod(next()) / 100.0;
            } else if (a == "--speed") {
                st.speed_m_s = std::stod(next());
            } else if (a == "--direction") {
                st.direction = next();
                if (st.direction != "anterior" && st.direction != "posterior")
                    throw std::invalid_argument("--direction must be anterior or posterior");
            } else if (a == "--max-on-ms") {
                st.max_on_ms = std::stoi(next());
            } else if (a == "--accel") {
                st.accel = static_cast<int32_t>(std::stol(next()));
            } else if (a == "-h" || a == "--help") {
                print_usage();
                return 0;
            } else {
                throw std::invalid_argument("unknown option " + a);
            }
        }
        if (!(st.speed_m_s > 0.0) || st.speed_m_s > kReferenceSpeed)
            throw std::invalid_argument("speed must be > 0 and <= 1.3 m/s");
        if (st.max_on_ms <= 0) throw std::invalid_argument("--max-on-ms must be > 0");
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        print_usage();
        return 2;
    }

    if (!isatty(STDIN_FILENO)) {
        std::cerr << "error: run this from an interactive terminal (ssh -t, tmux); the run is "
                     "controlled with single keys.\n";
        return 2;
    }

    Config cfg;
    try {
        if (config_path.empty()) throw std::runtime_error("could not find the config; pass --config <yaml>");
        cfg = motorized_shoe::load_config(config_path);
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 1;
    }
    const double cpm = cfg.slip_schedule.counts_per_m();
    if (cpm <= 0.0) {
        std::cerr << "error: m/s -> counts/s conversion not configured (slip_schedule.encoder_counts_per_rev,"
                     " gear_ratio, wheel_diameter_m or counts_per_m in the YAML)\n";
        return 1;
    }
    if (!(cfg.gait_hs_contact_detection && cfg.gait_stance_events)) {
        std::cerr << "error: assist modes need FF/HO events: set gait_detection.hs_contact_detection and"
                     " gait_detection.stance_events.enabled to true\n";
        return 1;
    }

    install_signal_handlers(false);
    motorized_shoe::set_realtime_priority(99, "main");

    const fs::path tmp_dir = log_dir / ".demo_tmp";

    while (!g_signal.load()) {
        std::cout << "\n========== Motorized Shoes Demo ==========\n"
                  << " 보조 모드 : " << describe_mode(st.mode) << '\n'
                  << " 바퀴 속력 : " << describe_speed(st, cpm) << '\n'
                  << "------------------------------------------\n"
                  << "  1) 이 설정으로 실행\n"
                  << "  2) 보조 모드 변경\n"
                  << "  3) 바퀴 속력 변경\n"
                  << "  q) 프로그램 종료\n";
        std::string in;
        if (!read_line("선택> ", in)) break;
        if (in == "2") {
            menu_mode(st);
        } else if (in == "3") {
            menu_speed(st, cpm);
        } else if (in == "q" || in == "Q") {
            break;
        } else if (in == "1") {
            const std::string ts = timestamp_now();
            std::string speed_tag = std::fabs(speed_pct(st) - std::round(speed_pct(st))) < 1e-6
                                        ? fmt(speed_pct(st), 0) + "pct"
                                        : fmt(st.speed_m_s, 3) + "mps";
            // ts = YYYYMMDD_HHMMSS -> logs/YYYY-MM-DD/HHMMSS_demo_mode<N>_<speed>/
            const std::string run_tag = "_demo_mode" + std::to_string(st.mode) + "_" + speed_tag;
            const std::string default_prefix = ts + run_tag;
            const std::string default_folder = ts.substr(9) + run_tag;
            const fs::path day_dir =
                log_dir / (ts.substr(0, 4) + "-" + ts.substr(4, 2) + "-" + ts.substr(6, 2));
            try {
                fs::create_directories(tmp_dir);
            } catch (const std::exception& e) {
                std::cerr << "error: cannot create " << tmp_dir << ": " << e.what() << '\n';
                continue;
            }
            const fs::path tmp_log = tmp_dir / (ts + "_log.csv");
            const fs::path tmp_events = tmp_dir / (ts + "_events.csv");
            const fs::path tmp_summary = tmp_dir / (ts + "_summary.txt");

            const RunResult r = run_trial(cfg, st, tmp_log, tmp_events);
            if (!r.ok) {
                std::cerr << "\n[demo] 실행 실패: " << r.error
                          << "\n       (CAN이 올라와 있는지 확인: ./scripts/can_up.sh)\n";
                std::error_code ec;
                fs::remove(tmp_log, ec);
                fs::remove(tmp_events, ec);
                continue;
            }
            write_summary(tmp_summary, config_path, cfg, st, r, ts);
            std::cout << "\n[demo] 실행 종료: " << fmt(r.duration_s, 1) << " s 기록, 구동한 stance L "
                      << r.stats[0].started << " / R " << r.stats[1].started << '\n';
            save_run(day_dir, default_folder, default_prefix, tmp_log, tmp_events, tmp_summary);
            std::error_code ec;
            fs::remove(tmp_dir, ec);   // only if empty
        } else if (!in.empty()) {
            std::cout << " 1, 2, 3 또는 q를 입력하세요.\n";
        }
    }
    std::cout << "종료합니다.\n";
    return 0;
}
