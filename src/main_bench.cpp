// Bench actuator-tracking test: timer-driven slip bursts on an unloaded shoe.
//
//   wrlshoe_bench [--tests config/bench_tests.yaml] [--config <params.yaml>]
//                 [--drive Left|Right] [--log <file.csv>] [--dry-run]
//
// Range test (config/bench_range.yaml): conditions may set their own ramp
// (accel_m_s2 -> native SD, rewritten with the motor off between levels and
// verified by readback) and belong to a `sweep`; bench.max_speed_m_s raises
// the speed cap for the bench only. Every burst is measured online (10-90 %
// rise acceleration, plateau tracking, current against the drive's limit);
// once most repeats of a level saturate, the rest of its sweep is skipped.
//
// No IMU node, no gait FSM. Only the ELMO command node and the status/feedback
// node run on can0. Each burst is the same thing a walking slip sends
// (slip_burst.hpp: target velocity, then 0 after duration_ms; ramp = the
// drive's native SD from slip_perturbation.slip_profile_acceleration).
//
// Sequence: drive(s) init -> wait for 'g' -> for every condition, every repeat:
// pre-burst checks -> burst -> rest -> ... -> velocity 0 + Shutdown.
// 's' / 'q' / Ctrl-C, a drive fault, or a failed check stop the session the
// same way (velocity 0 + Shutdown on every enabled drive, log drained).
// Faulted drives are never re-armed automatically (fault_max_retries = 0).
//
// --dry-run prints the schedule and exits without opening any CAN socket.
// Without --dry-run the app refuses to start unless the ELMO interface (can0)
// is up.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "motorized_shoe/config.hpp"
#include "motorized_shoe/data_bus.hpp"
#include "motorized_shoe/data_logger.hpp"
#include "motorized_shoe/keyboard_input.hpp"
#include "motorized_shoe/read_can_malfunction_from_elmo_node.hpp"
#include "motorized_shoe/realtime_utils.hpp"
#include "motorized_shoe/send_can_command_to_elmo_node.hpp"
#include "motorized_shoe/slip_burst.hpp"

namespace ms = motorized_shoe;

namespace {

std::atomic<bool> g_run{true};
std::atomic<bool> g_start{false};
std::atomic<char> g_stop_key{0};

void signal_handler(int) { g_run = false; }

struct BenchSettings {
    double rest_s = 3.0;
    int repeats = 5;
    int sync_period_ms = 10;
    int rest_velocity_counts = 500;
    int max_idle_current_permille = 150;
    double check_timeout_s = 5.0;
    double drive_ready_timeout_s = 20.0;
    // Range test. max_speed_m_s > 0 replaces slip_schedule.max_speed_m_s for
    // the bench (never above kHardMaxSpeed); max_accel_m_s2 caps accel_m_s2.
    double max_speed_m_s = 0.0;
    double max_accel_m_s2 = 100.0;
    // Saturation (0 = that test off). A burst saturates when its plateau
    // (mean measured speed over the second half of the burst) is below
    // tracking_min x command, or its 10-90 % rise acceleration is below
    // accel_min_ratio x the commanded ramp, or the current demand sat at
    // >= current_limit_fraction x the drive's peak limit for current_limit_ms.
    double tracking_min = 0.0;
    double accel_min_ratio = 0.0;
    double current_limit_fraction = 0.0;
    int current_limit_ms = 10;
};

// Absolute bench ceilings, whatever the YAML says. 3.4 m/s was reached by the
// Left drive's runaway on 2026-11-05 just before it tripped short protection.
constexpr double kHardMaxSpeed = 3.0;    // m/s
constexpr double kHardMaxAccel = 400.0;  // m/s^2

struct Condition {
    int id = 0;               // N of "cN"
    std::string drive;        // "Left" / "Right"
    std::string direction;    // "anterior" (+) / "posterior" (-)
    double speed_m_s = 0.0;
    int duration_ms = 0;
    int repeats = 0;
    ms::SlipBurst burst;      // signed counts/s + duration
    double ramp_ms = 0.0;     // time to reach speed at the condition's SD
    double accel_m_s2 = 0.0;  // the condition's ramp, m/s^2
    int32_t sd = 0;           // native SD, counts/s^2
    bool own_ramp = false;    // accel_m_s2 given (else the params YAML SD)
    std::string sweep;        // "" = not part of a sweep
};

struct Burst {
    int number = 0;  // 1..N in session order
    const Condition* cond = nullptr;
    int repeat = 0;  // 1..repeats
    int tag() const { return cond->id * 100 + repeat; }  // logged in sched_slip
};

struct BurstRecord {
    Burst burst;
    double start_s = -1.0;  // session clock
    double end_s = -1.0;    // velocity 0 commanded
    int32_t peak_velocity = 0;  // max |measured velocity| from start to the end of the rest
    std::string outcome = "not run";
    // Online metrics (motor feedback samples; times from the drive feedback
    // arrival, interpolated at the 10 % / 90 % crossings). -1 = not measured.
    int64_t sd_used = -1;        // SD read back from the drive
    double t10_ms = -1.0, t90_ms = -1.0;
    double rise_accel_m_s2 = -1.0;  // 0.8 x |command| / (t90 - t10)
    double plateau_ratio = -1.0;    // mean signed-measured / |command|, second half of the burst
    double plateau_sum = 0.0;
    int plateau_n = 0;
    int peak_current = 0;            // permille, burst + 100 ms
    int peak_current_demand = 0;     // permille
    double at_limit_ms = 0.0;        // longest run with current demand at the limit
    double at_limit_run_ms = 0.0;
    std::string saturated;           // "" = tracked; else the reasons
};

std::string fmt(double v, int prec) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(prec) << v;
    return o.str();
}

// Plateau window of a burst: from max(half the burst, ramp + 20 ms) to its end.
double plateau_start_ms(const Condition& c) { return std::max(c.duration_ms / 2.0, c.ramp_ms + 20.0); }

double speed_cap_m_s(const BenchSettings& b, const ms::Config& cfg) {
    return b.max_speed_m_s > 0.0 ? b.max_speed_m_s : cfg.slip_schedule.max_speed_m_s;
}

// ---------------------------------------------------------------------------
// bench_tests.yaml

BenchSettings load_bench_settings(const std::unordered_map<std::string, std::string>& kv) {
    BenchSettings b;
    auto num = [&](const char* key, auto& out) {
        const auto it = kv.find(std::string("bench.") + key);
        if (it == kv.end()) return;
        try {
            out = static_cast<std::decay_t<decltype(out)>>(std::stod(it->second));
        } catch (const std::exception&) {
            throw std::runtime_error(std::string("bench.") + key + ": not a number: '" + it->second + "'");
        }
    };
    num("rest_s", b.rest_s);
    num("repeats", b.repeats);
    num("sync_period_ms", b.sync_period_ms);
    num("rest_velocity_counts", b.rest_velocity_counts);
    num("max_idle_current_permille", b.max_idle_current_permille);
    num("check_timeout_s", b.check_timeout_s);
    num("drive_ready_timeout_s", b.drive_ready_timeout_s);
    num("max_speed_m_s", b.max_speed_m_s);
    num("max_accel_m_s2", b.max_accel_m_s2);
    num("tracking_min", b.tracking_min);
    num("accel_min_ratio", b.accel_min_ratio);
    num("current_limit_fraction", b.current_limit_fraction);
    num("current_limit_ms", b.current_limit_ms);

    if (b.rest_s < 1.0) throw std::runtime_error("bench.rest_s must be >= 1 s");
    if (b.repeats < 1 || b.repeats > 99) throw std::runtime_error("bench.repeats must be 1..99");
    if (b.sync_period_ms < 2) {
        throw std::runtime_error("bench.sync_period_ms must be >= 2 (1 ms overran the drives' CAN receiver)");
    }
    if (b.rest_velocity_counts <= 0 || b.max_idle_current_permille <= 0) {
        throw std::runtime_error("bench.rest_velocity_counts and bench.max_idle_current_permille must be > 0");
    }
    if (b.check_timeout_s <= 0.0 || b.drive_ready_timeout_s <= 0.0) {
        throw std::runtime_error("bench.check_timeout_s and bench.drive_ready_timeout_s must be > 0");
    }
    if (b.max_speed_m_s < 0.0 || b.max_speed_m_s > kHardMaxSpeed) {
        throw std::runtime_error("bench.max_speed_m_s must be 0 (use the params YAML) .. " + fmt(kHardMaxSpeed, 1));
    }
    if (!(b.max_accel_m_s2 > 0.0) || b.max_accel_m_s2 > kHardMaxAccel) {
        throw std::runtime_error("bench.max_accel_m_s2 must be > 0 and <= " + fmt(kHardMaxAccel, 0));
    }
    if (b.tracking_min < 0.0 || b.tracking_min > 1.0 || b.accel_min_ratio < 0.0 || b.accel_min_ratio > 1.0 ||
        b.current_limit_fraction < 0.0 || b.current_limit_fraction > 1.0 || b.current_limit_ms < 1) {
        throw std::runtime_error("bench saturation settings: tracking_min / accel_min_ratio / "
                                 "current_limit_fraction must be 0..1, current_limit_ms >= 1");
    }
    return b;
}

std::vector<Condition> load_conditions(const std::unordered_map<std::string, std::string>& kv,
                                       const BenchSettings& bench, const ms::Config& cfg) {
    const double counts_per_m = cfg.slip_schedule.counts_per_m();
    if (counts_per_m <= 0.0) {
        throw std::runtime_error("slip_schedule geometry (or counts_per_m) is not set in the params YAML");
    }
    const double sd_default = cfg.slip.slip_profile_acceleration;
    const double speed_cap = speed_cap_m_s(bench, cfg);

    std::map<int, std::map<std::string, std::string>> raw;  // id -> field -> value
    const std::string prefix = "conditions.";
    for (const auto& [key, value] : kv) {
        if (key.compare(0, prefix.size(), prefix) != 0) continue;
        const std::string rest = key.substr(prefix.size());
        const size_t dot = rest.find('.');
        if (dot == std::string::npos) {
            throw std::runtime_error("bench tests: '" + key + "' is not conditions.cN.<field>");
        }
        const std::string name = rest.substr(0, dot);
        int id = 0;
        if (name.size() < 2 || name[0] != 'c' ||
            name.find_first_not_of("0123456789", 1) != std::string::npos ||
            (id = std::atoi(name.c_str() + 1)) < 1 || id > 99) {
            throw std::runtime_error("bench tests: condition name '" + name + "' must be c1..c99");
        }
        raw[id][rest.substr(dot + 1)] = value;
    }
    if (raw.empty()) throw std::runtime_error("bench tests: no conditions");

    std::vector<Condition> out;
    for (const auto& [id, f] : raw) {
        const std::string where = "condition c" + std::to_string(id) + ": ";
        auto get = [&](const char* field) -> std::string {
            const auto it = f.find(field);
            if (it == f.end()) throw std::runtime_error(where + "missing '" + field + "'");
            return it->second;
        };
        for (const auto& [field, v] : f) {
            (void)v;
            if (field != "drive" && field != "direction" && field != "speed_m_s" &&
                field != "duration_ms" && field != "repeats" && field != "accel_m_s2" && field != "sweep") {
                throw std::runtime_error(where + "unknown field '" + field + "'");
            }
        }
        Condition c;
        c.id = id;
        c.drive = get("drive");
        if (c.drive == "left" || c.drive == "L") c.drive = "Left";
        if (c.drive == "right" || c.drive == "R") c.drive = "Right";
        if (c.drive != "Left" && c.drive != "Right") {
            throw std::runtime_error(where + "drive must be Left or Right, got '" + c.drive + "'");
        }
        c.direction = get("direction");
        if (c.direction != "anterior" && c.direction != "posterior") {
            throw std::runtime_error(where + "direction must be anterior or posterior, got '" + c.direction + "'");
        }
        try {
            c.speed_m_s = std::stod(get("speed_m_s"));
            c.duration_ms = std::stoi(get("duration_ms"));
            c.repeats = f.count("repeats") ? std::stoi(f.at("repeats")) : bench.repeats;
            c.own_ramp = f.count("accel_m_s2") != 0;
            if (c.own_ramp) c.accel_m_s2 = std::stod(f.at("accel_m_s2"));
        } catch (const std::invalid_argument&) {
            throw std::runtime_error(where + "speed_m_s / duration_ms / repeats / accel_m_s2 must be numbers");
        }
        if (f.count("sweep")) c.sweep = f.at("sweep");
        // Velocity limit: the schedule app's rule, or bench.max_speed_m_s.
        if (!(c.speed_m_s > 0.0) || c.speed_m_s > speed_cap) {
            throw std::runtime_error(where + "speed_m_s " + fmt(c.speed_m_s, 2) + " outside (0, " +
                                     fmt(speed_cap, 2) + "] (" +
                                     (bench.max_speed_m_s > 0 ? "bench.max_speed_m_s" : "slip_schedule.max_speed_m_s") +
                                     ")");
        }
        if (c.own_ramp) {
            if (!(c.accel_m_s2 > 0.0) || c.accel_m_s2 > bench.max_accel_m_s2) {
                throw std::runtime_error(where + "accel_m_s2 " + fmt(c.accel_m_s2, 1) + " outside (0, " +
                                         fmt(bench.max_accel_m_s2, 1) + "] (bench.max_accel_m_s2)");
            }
            c.sd = static_cast<int32_t>(std::llround(c.accel_m_s2 * counts_per_m));
        } else {
            c.sd = static_cast<int32_t>(sd_default);
            c.accel_m_s2 = sd_default / counts_per_m;
        }
        if (c.sd <= 0) throw std::runtime_error(where + "no ramp: slip_perturbation.slip_profile_acceleration is 0");
        if (c.duration_ms < 50 || c.duration_ms > 2000) {
            throw std::runtime_error(where + "duration_ms must be 50..2000 (as in the schedule app)");
        }
        if (c.repeats < 1 || c.repeats > 99) throw std::runtime_error(where + "repeats must be 1..99");
        // m/s -> counts/s exactly as slip_schedule.cpp does it.
        const int32_t mag = static_cast<int32_t>(std::llround(c.speed_m_s * counts_per_m));
        c.burst.velocity = (c.direction == "anterior") ? mag : -mag;
        c.burst.duration_ms = c.duration_ms;
        c.ramp_ms = 1000.0 * mag / c.sd;
        out.push_back(c);
    }
    return out;
}

// ---------------------------------------------------------------------------

bool interface_is_up(const std::string& iface, std::string* why) {
    const std::filesystem::path dir = std::filesystem::path("/sys/class/net") / iface;
    if (!std::filesystem::exists(dir)) {
        *why = iface + " does not exist";
        return false;
    }
    std::ifstream flags_file(dir / "flags");
    unsigned long flags = 0;
    std::string flags_text;
    if (!(flags_file >> flags_text)) {
        *why = "cannot read " + (dir / "flags").string();
        return false;
    }
    flags = std::strtoul(flags_text.c_str(), nullptr, 0);
    std::ifstream oper_file(dir / "operstate");
    std::string oper;
    oper_file >> oper;
    if ((flags & 0x1UL) == 0 || oper == "down") {  // IFF_UP
        *why = iface + " is down (operstate " + oper + ")";
        return false;
    }
    return true;
}

void print_schedule(std::ostream& o, const std::vector<Condition>& conds, const BenchSettings& b,
                    const ms::Config& cfg, int total_bursts) {
    double total_s = 0.0;
    for (const auto& c : conds) total_s += c.repeats * (c.duration_ms / 1000.0 + b.rest_s);
    const double cpm = cfg.slip_schedule.counts_per_m();
    o << "Bench schedule: " << conds.size() << " conditions, " << total_bursts << " bursts, ~"
      << fmt(total_s / 60.0, 1) << " min (bursts + rests, not counting pre-burst checks or ramp changes)\n"
      << "  default ramp (native SD) " << cfg.slip.slip_profile_acceleration << " counts/s^2 = "
      << fmt(cfg.slip.slip_profile_acceleration / cpm, 1) << " m/s^2, " << fmt(cpm, 1)
      << " counts per m, speed limit " << fmt(speed_cap_m_s(b, cfg), 2) << " m/s"
      << (b.max_speed_m_s > 0 ? " (bench.max_speed_m_s)" : "") << ", accel limit "
      << fmt(b.max_accel_m_s2, 0) << " m/s^2\n"
      << "  rest " << fmt(b.rest_s, 1) << " s after each burst; motor feedback every "
      << b.sync_period_ms << " ms (" << 1000 / b.sync_period_ms << " Hz); before each burst |v| < "
      << b.rest_velocity_counts << " counts/s and |current| < " << b.max_idle_current_permille
      << " permille, else wait up to " << fmt(b.check_timeout_s, 1) << " s then stop\n";
    if (b.tracking_min > 0 || b.accel_min_ratio > 0 || b.current_limit_fraction > 0) {
        o << "  saturation: plateau < " << fmt(100 * b.tracking_min, 0) << "% of command, rise accel < "
          << fmt(100 * b.accel_min_ratio, 0) << "% of the ramp, current demand >= "
          << fmt(100 * b.current_limit_fraction, 0) << "% of the peak limit for " << b.current_limit_ms
          << " ms (0% = test off); most repeats of a level saturated -> rest of its sweep skipped\n";
    }
    o << "  cond  drive  direction   speed     counts/s  burst   accel m/s^2  SD counts/s^2  ramp    repeats  sched_slip  sweep\n";
    for (const auto& c : conds) {
        o << "  c" << std::left << std::setw(4) << c.id << ' ' << std::setw(6) << c.drive << ' '
          << std::setw(10) << c.direction << std::right << std::setw(5) << fmt(c.speed_m_s, 2) << " m/s"
          << std::setw(11) << c.burst.velocity << std::setw(5) << c.duration_ms << " ms"
          << std::setw(9) << fmt(c.accel_m_s2, 1) << (c.own_ramp ? "  " : " *") << std::setw(14) << c.sd
          << std::setw(6) << fmt(c.ramp_ms, 1) << " ms" << std::setw(7) << c.repeats << "     "
          << c.id * 100 + 1 << ".." << c.id * 100 + c.repeats << "  " << c.sweep;
        if (plateau_start_ms(c) >= c.duration_ms) o << "  (burst too short for the ramp: no plateau measured)";
        o << '\n';
    }
    o << "  (* = default ramp from the params YAML)\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string config_path;
    std::string tests_path;
    std::string log_path;
    bool dry_run = false;
    std::string drive_override;

    for (const char* candidate : {"config/motorized_shoe_params.yaml", "../config/motorized_shoe_params.yaml"}) {
        if (std::filesystem::exists(candidate)) {
            config_path = candidate;
            break;
        }
    }
    for (const char* candidate : {"config/bench_tests.yaml", "../config/bench_tests.yaml"}) {
        if (std::filesystem::exists(candidate)) {
            tests_path = candidate;
            break;
        }
    }
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--tests" && i + 1 < argc) {
            tests_path = argv[++i];
        } else if (arg == "--log" && i + 1 < argc) {
            log_path = argv[++i];
        } else if (arg == "--dry-run") {
            dry_run = true;
        } else if (arg == "--drive" && i + 1 < argc) {
            drive_override = argv[++i];
            if (drive_override == "left" || drive_override == "L") drive_override = "Left";
            if (drive_override == "right" || drive_override == "R") drive_override = "Right";
            if (drive_override != "Left" && drive_override != "Right") {
                std::cerr << "--drive must be Left or Right\n";
                return 2;
            }
        } else {
            std::cerr << "usage: wrlshoe_bench [--tests config/bench_tests.yaml] [--config <params.yaml>]"
                         " [--drive Left|Right] [--log <file.csv>] [--dry-run]\n";
            return 2;
        }
    }

    ms::Config cfg;
    BenchSettings bench;
    std::vector<Condition> conds;
    std::vector<BurstRecord> records;
    try {
        if (config_path.empty()) throw std::runtime_error("no params YAML found; pass --config <path>");
        if (tests_path.empty()) throw std::runtime_error("no bench tests YAML found; pass --tests <path>");
        cfg = ms::load_config(config_path);
        const auto kv = ms::load_yaml_key_values(tests_path);
        bench = load_bench_settings(kv);
        conds = load_conditions(kv, bench, cfg);
        if (!drive_override.empty()) {
            for (auto& c : conds) c.drive = drive_override;  // every condition on this drive
        }
    } catch (const std::exception& e) {
        std::cerr << "Config error: " << e.what() << '\n';
        return 2;
    }

    for (const auto& c : conds) {
        for (int r = 1; r <= c.repeats; ++r) {
            BurstRecord rec;
            rec.burst.number = static_cast<int>(records.size()) + 1;
            rec.burst.cond = &c;
            rec.burst.repeat = r;
            records.push_back(rec);
        }
    }
    const int total = static_cast<int>(records.size());
    const bool use_left = std::any_of(conds.begin(), conds.end(), [](const Condition& c) { return c.drive == "Left"; });
    const bool use_right = std::any_of(conds.begin(), conds.end(), [](const Condition& c) { return c.drive == "Right"; });

    std::cout << "Params " << config_path << ", tests " << tests_path << '\n';
    print_schedule(std::cout, conds, bench, cfg, total);
    std::cout << "  drives enabled: " << (use_left ? "Left (node " + std::to_string(cfg.elmo_node_left) + ") " : "")
              << (use_right ? "Right (node " + std::to_string(cfg.elmo_node_right) + ")" : "")
              << "; the other drive is not touched\n";
    if (dry_run) {
        std::cout << "  order:";
        for (const auto& r : records) {
            if (r.burst.repeat == 1) std::cout << "\n    c" << r.burst.cond->id << ':';
            std::cout << ' ' << r.burst.number;
        }
        std::cout << "\n--dry-run: nothing sent on CAN.\n";
        return 0;
    }

    std::string why;
    if (!interface_is_up(cfg.can_elmo_interface, &why)) {
        std::cerr << "REFUSING TO START: " << why << ". Bring it up with ./scripts/can_up.sh "
                  << cfg.can_elmo_interface << '\n';
        return 2;
    }

    // Bench overrides of the params YAML (this process only).
    if (!use_left) cfg.elmo_node_left = 0;    // never initialize / enable it
    if (!use_right) cfg.elmo_node_right = 0;
    cfg.fault_max_retries = 0;                // a faulted drive is never re-armed
    cfg.elmo_sync_period_ms = bench.sync_period_ms;
    cfg.query_drive_limits = true;            // VH / CL / PL into the console and summary

    std::string stamp;
    {
        const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::tm tm_now{};
        localtime_r(&t, &tm_now);
        std::ostringstream s;
        s << std::put_time(&tm_now, "%Y%m%d_%H%M%S");
        stamp = s.str();
    }
    const std::string drive_tag = use_left && use_right ? "both" : use_left ? "left" : "right";
    if (log_path.empty()) log_path = stamp + "_bench_" + drive_tag + "_log.csv";
    std::string summary_path = log_path;
    if (summary_path.size() > 8 && summary_path.compare(summary_path.size() - 8, 8, "_log.csv") == 0) {
        summary_path.resize(summary_path.size() - 8);
    } else if (summary_path.size() > 4 && summary_path.compare(summary_path.size() - 4, 4, ".csv") == 0) {
        summary_path.resize(summary_path.size() - 4);
    }
    summary_path += "_summary.txt";

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    ms::set_realtime_priority(99, "main");

    std::string stop_reason;
    int bursts_done = 0;
    std::map<std::string, std::vector<std::pair<std::string, std::string>>> limits_by_drive;
    std::map<std::string, int> limit_permille;  // peak current limit in the 0x6078 scale, 0 = unknown
    const double cpm = cfg.slip_schedule.counts_per_m();
    try {
        ms::DataBus bus;
        ms::DataLogger logger(log_path);
        ms::SendCanCommandToElmoNode cmd_node(cfg, bus, cfg.slip.slip_profile_acceleration);
        cmd_node.set_suppress_gait_velocity_commands(true);  // only bursts move the wheel
        ms::ReadCanMalfunctionFromElmoNode status_node(cfg, bus);

        ms::KeyboardInput keyboard;
        keyboard.start([](char c) {
            if (c == 'g' || c == 'G') {
                g_start = true;
            } else if (c == 's' || c == 'S' || c == 'q' || c == 'Q') {
                g_stop_key = c;
                g_run = false;
            }
        });

        std::vector<std::string> drives;
        if (use_left) drives.push_back("Left");
        if (use_right) drives.push_back("Right");
        const int64_t status_max_age_ns = static_cast<int64_t>(cfg.slip.drive_status_max_age_ms) * 1000000;
        const int64_t feedback_max_age_ns = static_cast<int64_t>(std::max(200, 10 * bench.sync_period_ms)) * 1000000;
        const int32_t max_counts = static_cast<int32_t>(std::llround(speed_cap_m_s(bench, cfg) * cpm));
        std::map<std::string, int64_t> drive_sd;  // SD each drive is running with (verified readback)
        std::map<int, int> saturated_count;        // per condition id
        int64_t ramp_done_ns = 0;
        // Burst measurement state.
        int64_t burst_t0_ns = 0;
        int64_t last_motor_ns = 0;
        double prev_t_ms = 0.0, prev_vs = 0.0, prev_cur_t_ms = 0.0;
        bool have_prev = false;
        int32_t last_pos = 0, last_vel = 0;  // a velocity sample = (position, velocity) changed

        auto status_of = [](const ms::SystemSnapshot& s, const std::string& d) -> const ms::ElmoStatus& {
            return d == "Left" ? s.status_left : s.status_right;
        };
        auto motor_of = [](const ms::SystemSnapshot& s, const std::string& d) -> const ms::ElmoMotorInfo& {
            return d == "Left" ? s.motor_left : s.motor_right;
        };
        // Drive enabled, answering, not faulted (any drive in use).
        auto drive_ok = [&](const ms::SystemSnapshot& s, const std::string& d, std::string* w) {
            const ms::ElmoStatus& st = status_of(s, d);
            std::string reason;
            if (!cmd_node.is_drive_available(d, &reason)) {
            } else if (ramp_done_ns != 0 && st.timestamp_ns <= ramp_done_ns) {
                reason = "no statusword since the ramp change";
            } else if (!st.valid) {
                reason = "no statusword yet";
            } else if (s.timestamp_ns - st.timestamp_ns > status_max_age_ns) {
                reason = "statusword " + std::to_string((s.timestamp_ns - st.timestamp_ns) / 1000000) + " ms old";
            } else if (!st.operation_enabled) {
                reason = "not in Operation Enabled";
            }
            if (w) *w = reason.empty() ? "" : d + ": " + reason;
            return reason.empty();
        };
        // Pre-burst checks for the burst's drive.
        auto ready_for_burst = [&](const ms::SystemSnapshot& s, const Burst& b, std::string* w) {
            const std::string& d = b.cond->drive;
            if (!drive_ok(s, d, w)) return false;
            const ms::ElmoMotorInfo& m = motor_of(s, d);
            const int32_t v = b.cond->burst.velocity;
            if (v == 0 || std::abs(v) > max_counts) {
                *w = "velocity " + std::to_string(v) + " outside the limit " + std::to_string(max_counts);
            } else if (!m.velocity_valid || !m.current_valid || s.timestamp_ns - m.timestamp_ns > feedback_max_age_ns) {
                *w = d + ": no fresh motor feedback";
            } else if (std::abs(m.velocity) >= bench.rest_velocity_counts) {
                *w = d + ": wheel not at rest (" + std::to_string(m.velocity) + " counts/s)";
            } else if (std::abs(m.current) >= bench.max_idle_current_permille) {
                *w = d + ": idle current " + std::to_string(m.current) + " permille";
            } else {
                w->clear();
                return true;
            }
            return false;
        };

        enum class Phase { WaitDrives, WaitStart, Checking, Reramping, Bursting, Resting, Done };
        Phase phase = Phase::WaitDrives;
        const auto t_launch = std::chrono::steady_clock::now();
        auto phase_since = t_launch;
        std::chrono::steady_clock::time_point session_t0{};
        bool session_started = false;
        size_t next = 0;           // index into records of the current / next burst
        int32_t last_sent = 0;     // last setpoint sent for the current burst
        int current_tag = 0;       // sched_slip value
        std::string last_wait_reason;
        bool drives_stopped = false;

        std::cout << "Logging every tick to " << log_path << "\nInitializing drive(s)...\n";
        std::cout.flush();

        const int loop_hz = (cfg.loop_frequency_hz > 0) ? cfg.loop_frequency_hz : 1000;
        const auto period = std::chrono::microseconds(1000000 / loop_hz);
        uint64_t tick_count = 0;
        uint32_t prev_log_us = 0;
        auto next_tick = std::chrono::steady_clock::now();

        while (g_run.load()) {
            next_tick += period;
            const auto tick_start = std::chrono::steady_clock::now();

            status_node.tick();
            const auto status_end = std::chrono::steady_clock::now();

            // --- Bench state machine (before cmd_node.tick(), so a fault seen
            // here stops the session before the command node reacts to it).
            const ms::SystemSnapshot s = bus.snapshot();
            const auto now = std::chrono::steady_clock::now();
            const double in_phase_s = std::chrono::duration<double>(now - phase_since).count();
            auto set_phase = [&](Phase p) {
                phase = p;
                phase_since = now;
                last_wait_reason.clear();
            };

            // Faults count once the drive has come up: a statusword from before
            // the init's fault reset must not stop the session.
            for (const auto& d : drives) {
                const ms::ElmoStatus& st = status_of(s, d);
                if (phase == Phase::WaitDrives) break;
                if ((st.valid && st.fault) || cmd_node.is_faulted(d)) {
                    std::ostringstream o;
                    o << d << " drive fault (statusword 0x" << std::hex << st.status_word << ", error 0x"
                      << st.error_code << std::dec << ")";
                    stop_reason = o.str();
                }
            }
            if (stop_reason.empty() && phase != Phase::WaitDrives && phase != Phase::Done &&
                phase != Phase::Reramping) {
                std::string w;
                for (const auto& d : drives) {
                    if (!drive_ok(s, d, &w)) {
                        stop_reason = "drive lost: " + w;
                        break;
                    }
                }
            }

            if (stop_reason.empty()) {
                switch (phase) {
                    case Phase::WaitDrives: {
                        std::string w;
                        bool all = true;
                        for (const auto& d : drives) all = all && drive_ok(s, d, &w);
                        if (all) {
                            for (const auto& d : drives) {
                                const int64_t rb = cmd_node.sd_readback(d);
                                if (rb != cfg.slip.slip_profile_acceleration) {
                                    stop_reason = d + ": SD readback " + std::to_string(rb) + " != " +
                                                  std::to_string(cfg.slip.slip_profile_acceleration) +
                                                  " (-1 = not read): ramp not verified";
                                }
                                drive_sd[d] = rb;
                                const auto lim = cmd_node.drive_limits(d);
                                limits_by_drive[d] = lim;
                                double max_cur = -1, pl = -1, rated_ma = -1;
                                for (const auto& [k, v] : lim) {
                                    if (v.empty()) continue;
                                    if (k.rfind("0x6073", 0) == 0) max_cur = std::atof(v.c_str());
                                    if (k == "PL[1]") pl = std::atof(v.c_str());
                                    if (k.rfind("0x6075", 0) == 0) rated_ma = std::atof(v.c_str());
                                }
                                int lp = 0;
                                if (max_cur > 0) lp = static_cast<int>(std::lround(max_cur));
                                else if (pl > 0 && rated_ma > 0) lp = static_cast<int>(std::lround(pl * 1e6 / rated_ma));
                                limit_permille[d] = lp;
                                std::cout << "[bench] " << d << " peak current limit "
                                          << (lp > 0 ? std::to_string(lp) + " permille of rated" : std::string("unknown"))
                                          << (lp == 0 && bench.current_limit_fraction > 0 ? " -- current-limit saturation test OFF" : "")
                                          << '\n';
                            }
                            if (!stop_reason.empty()) break;
                            std::cout << "\nDrive(s) enabled (check the SD readback line above). Press 'g' to start "
                                      << total << " bursts; 's' or 'q' stops and disables at any time.\n";
                            std::cout.flush();
                            g_start = false;  // ignore a 'g' typed during init
                            set_phase(Phase::WaitStart);
                        } else if (in_phase_s > bench.drive_ready_timeout_s) {
                            stop_reason = "drive not ready after " + fmt(bench.drive_ready_timeout_s, 0) + " s (" + w + ")";
                        }
                        break;
                    }
                    case Phase::WaitStart:
                        if (g_start.load()) {
                            session_t0 = now;
                            session_started = true;
                            std::cout << "[bench] session started\n";
                            set_phase(Phase::Checking);
                        }
                        break;
                    case Phase::Checking: {
                        const Burst& b = records[next].burst;
                        std::string w;
                        if (drive_sd[b.cond->drive] != b.cond->sd) {
                            // New ramp level: re-init the drive with the motor off.
                            if (ready_for_burst(s, b, &w) && cmd_node.request_ramp_change(b.cond->drive, b.cond->sd)) {
                                std::cout << "[bench] ramp change for c" << b.cond->id << ": " << b.cond->drive
                                          << " SD " << drive_sd[b.cond->drive] << " -> " << b.cond->sd << " ("
                                          << fmt(b.cond->accel_m_s2, 1) << " m/s^2)\n";
                                std::cout.flush();
                                ramp_done_ns = 0;
                                set_phase(Phase::Reramping);
                            } else if (in_phase_s > bench.check_timeout_s) {
                                stop_reason = "could not start the ramp change before burst " +
                                              std::to_string(b.number) + (w.empty() ? "" : ": " + w);
                            }
                            break;
                        }
                        if (ready_for_burst(s, b, &w)) {
                            BurstRecord& rec = records[next];
                            rec.start_s = std::chrono::duration<double>(now - session_t0).count();
                            rec.outcome = "started";
                            current_tag = b.tag();
                            last_sent = ms::burst_setpoint(b.cond->burst, 0);
                            rec.sd_used = drive_sd[b.cond->drive];
                            burst_t0_ns = s.timestamp_ns;
                            {
                                // The last pre-burst sample anchors the first crossing interpolation.
                                const ms::ElmoMotorInfo& m0 = motor_of(s, b.cond->drive);
                                last_motor_ns = m0.timestamp_ns;
                                last_pos = m0.position;
                                last_vel = m0.velocity;
                                prev_t_ms = (m0.timestamp_ns - burst_t0_ns) / 1e6;
                                prev_cur_t_ms = prev_t_ms;
                                prev_vs = (b.cond->burst.velocity > 0 ? 1.0 : -1.0) * m0.velocity;
                                have_prev = true;
                            }
                            std::cout << "[bench] burst " << b.number << '/' << total << " c" << b.cond->id
                                      << " rep " << b.repeat << ": " << b.cond->drive << ' ' << b.cond->direction
                                      << ' ' << fmt(b.cond->speed_m_s, 2) << " m/s (" << last_sent << " counts/s) "
                                      << b.cond->duration_ms << " ms, ramp " << fmt(b.cond->accel_m_s2, 1)
                                      << " m/s^2\n";
                            std::cout.flush();
                            cmd_node.inject_velocity(b.cond->drive, last_sent);
                            set_phase(Phase::Bursting);
                        } else {
                            if (w != last_wait_reason) {
                                std::cout << "[bench] burst " << b.number << " waiting: " << w << '\n';
                                last_wait_reason = w;
                            }
                            if (in_phase_s > bench.check_timeout_s) {
                                stop_reason = "pre-burst check failed for " + fmt(bench.check_timeout_s, 1) +
                                              " s before burst " + std::to_string(b.number) + ": " + w;
                            }
                        }
                        break;
                    }
                    case Phase::Reramping: {
                        const Burst& b = records[next].burst;
                        const std::string& d = b.cond->drive;
                        if (ramp_done_ns == 0) {
                            const int r = cmd_node.take_ramp_result(d);
                            if (r < 0) {
                                stop_reason = d + ": ramp change (re-init) failed";
                            } else if (r > 0) {
                                ramp_done_ns = s.timestamp_ns;
                                const int64_t rb = cmd_node.sd_readback(d);
                                std::cout << "[bench] " << d << " SD readback " << rb
                                          << (rb == b.cond->sd ? " OK" : " MISMATCH") << '\n';
                                if (rb != b.cond->sd) {
                                    stop_reason = d + ": SD readback " + std::to_string(rb) + " != requested " +
                                                  std::to_string(b.cond->sd) + " (-1 = not read)";
                                }
                                drive_sd[d] = rb;
                            }
                        } else {
                            std::string w;
                            if (drive_ok(s, d, &w)) {
                                ramp_done_ns = 0;
                                set_phase(Phase::Checking);
                                break;
                            }
                        }
                        if (stop_reason.empty() && in_phase_s > bench.drive_ready_timeout_s) {
                            stop_reason = d + ": not back in Operation Enabled " + fmt(bench.drive_ready_timeout_s, 0) +
                                          " s after the ramp change";
                        }
                        break;
                    }
                    case Phase::Bursting:
                    case Phase::Resting: {
                        BurstRecord& rec = records[next];
                        const Burst& b = rec.burst;
                        const ms::ElmoMotorInfo& m = motor_of(s, b.cond->drive);
                        if (m.velocity_valid) rec.peak_velocity = std::max(rec.peak_velocity, std::abs(m.velocity));
                        if (m.timestamp_ns != last_motor_ns && m.velocity_valid) {
                            // New feedback (TPDO1 position/velocity and TPDO2 currents
                            // each bump the timestamp; both arrive per SYNC).
                            last_motor_ns = m.timestamp_ns;
                            const double t = (m.timestamp_ns - burst_t0_ns) / 1e6;
                            const bool new_vel = m.position != last_pos || m.velocity != last_vel;
                            last_pos = m.position;
                            last_vel = m.velocity;
                            const double V = std::abs(static_cast<double>(b.cond->burst.velocity));
                            const double vs = (b.cond->burst.velocity > 0 ? 1.0 : -1.0) * m.velocity;
                            auto crossing = [&](double level, double& out) {
                                if (out >= 0 || vs < level) return;
                                out = (have_prev && vs > prev_vs && prev_vs < level)
                                          ? prev_t_ms + (level - prev_vs) / (vs - prev_vs) * (t - prev_t_ms)
                                          : t;
                            };
                            if (new_vel && t >= 0 && t <= b.cond->duration_ms) {
                                crossing(0.1 * V, rec.t10_ms);
                                crossing(0.9 * V, rec.t90_ms);
                                if (t >= plateau_start_ms(*b.cond)) {
                                    rec.plateau_sum += vs;
                                    ++rec.plateau_n;
                                }
                            }
                            if (t >= 0 && t <= b.cond->duration_ms + 100.0) {
                                if (m.current_valid) rec.peak_current = std::max(rec.peak_current, std::abs(static_cast<int>(m.current)));
                                if (m.current_demand_valid) {
                                    const int cd = std::abs(static_cast<int>(m.current_demand));
                                    rec.peak_current_demand = std::max(rec.peak_current_demand, cd);
                                    const int lp = limit_permille[b.cond->drive];
                                    if (lp > 0 && bench.current_limit_fraction > 0 && cd >= bench.current_limit_fraction * lp) {
                                        rec.at_limit_run_ms += t - prev_cur_t_ms;
                                        rec.at_limit_ms = std::max(rec.at_limit_ms, rec.at_limit_run_ms);
                                    } else {
                                        rec.at_limit_run_ms = 0.0;
                                    }
                                }
                            }
                            prev_cur_t_ms = t;
                            if (new_vel) {
                                prev_t_ms = t;
                                prev_vs = vs;
                                have_prev = true;
                            }
                        }
                        if (phase == Phase::Bursting) {
                            const int64_t t_ms =
                                std::chrono::duration_cast<std::chrono::milliseconds>(now - phase_since).count();
                            const int32_t sp = ms::burst_setpoint(b.cond->burst, t_ms);
                            if (sp != last_sent) {
                                cmd_node.inject_velocity(b.cond->drive, sp);
                                last_sent = sp;
                            }
                            if (t_ms >= b.cond->duration_ms) {
                                rec.end_s = std::chrono::duration<double>(now - session_t0).count();
                                rec.outcome = "completed";
                                ++bursts_done;
                                set_phase(Phase::Resting);
                            }
                        } else if (in_phase_s >= bench.rest_s) {
                            const double V = std::abs(static_cast<double>(b.cond->burst.velocity));
                            const double pct = 100.0 * rec.peak_velocity / V;
                            if (rec.t10_ms >= 0 && rec.t90_ms > rec.t10_ms) {
                                rec.rise_accel_m_s2 = 0.8 * V / ((rec.t90_ms - rec.t10_ms) / 1000.0) / cpm;
                            }
                            if (rec.plateau_n > 0) rec.plateau_ratio = rec.plateau_sum / rec.plateau_n / V;
                            std::vector<std::string> why_sat;
                            if (bench.tracking_min > 0) {
                                if (rec.t90_ms < 0) why_sat.push_back("never reached 90%");
                                else if (rec.plateau_ratio >= 0 && rec.plateau_ratio < bench.tracking_min)
                                    why_sat.push_back("plateau " + fmt(100 * rec.plateau_ratio, 0) + "%");
                            }
                            // Rise accel only when the 10-90 % rise spans >= 4 feedback samples.
                            if (bench.accel_min_ratio > 0 && rec.rise_accel_m_s2 > 0 &&
                                0.8 * b.cond->ramp_ms >= 4.0 * bench.sync_period_ms &&
                                rec.rise_accel_m_s2 < bench.accel_min_ratio * b.cond->accel_m_s2) {
                                why_sat.push_back("rise accel " + fmt(rec.rise_accel_m_s2, 1) + " m/s^2");
                            }
                            if (bench.current_limit_fraction > 0 && rec.at_limit_ms >= bench.current_limit_ms) {
                                why_sat.push_back("current at limit " + fmt(rec.at_limit_ms, 0) + " ms");
                            }
                            for (const auto& w : why_sat) rec.saturated += (rec.saturated.empty() ? "" : ", ") + w;
                            std::cout << "[bench]   peak |v| " << rec.peak_velocity << " counts/s (" << fmt(pct, 0)
                                      << "% of command), plateau "
                                      << (rec.plateau_ratio >= 0 ? fmt(100 * rec.plateau_ratio, 0) + "%" : std::string("-"))
                                      << ", rise accel "
                                      << (rec.rise_accel_m_s2 > 0 ? fmt(rec.rise_accel_m_s2, 1) + " m/s^2" : std::string("-"))
                                      << ", peak current " << rec.peak_current << " / demand " << rec.peak_current_demand
                                      << " permille" << (rec.saturated.empty() ? "" : "  SATURATED: " + rec.saturated)
                                      << '\n';
                            if (!rec.saturated.empty() && 2 * ++saturated_count[b.cond->id] > b.cond->repeats) {
                                // Edge reached: skip the rest of this level and of its sweep.
                                const std::string note = b.cond->sweep.empty()
                                                             ? "skipped (c" + std::to_string(b.cond->id) + " saturated)"
                                                             : "skipped (sweep " + b.cond->sweep + " saturated at c" +
                                                                   std::to_string(b.cond->id) + ")";
                                int skipped = 0;
                                for (size_t k = next + 1; k < records.size(); ++k) {
                                    const Condition* c = records[k].burst.cond;
                                    if (c == b.cond || (!b.cond->sweep.empty() && c->sweep == b.cond->sweep)) {
                                        records[k].outcome = note;
                                        ++skipped;
                                    }
                                }
                                std::cout << "[bench]   c" << b.cond->id << " saturated in most repeats -> " << skipped
                                          << " burst(s) " << note << '\n';
                            }
                            std::cout.flush();
                            current_tag = 0;
                            ++next;
                            while (next < records.size() && records[next].outcome != "not run") ++next;
                            if (next >= records.size()) {
                                std::cout << "[bench] all bursts done (" << bursts_done << " run, "
                                          << total - bursts_done << " skipped)\n";
                                set_phase(Phase::Done);
                                g_run = false;
                            } else {
                                set_phase(Phase::Checking);
                            }
                        }
                        break;
                    }
                    case Phase::Done:
                        break;
                }
            }

            if (!stop_reason.empty()) {
                if (phase == Phase::Bursting || phase == Phase::Resting || phase == Phase::Checking) {
                    BurstRecord& rec = records[next];
                    if (rec.outcome == "started" || rec.outcome == "completed") {
                        rec.outcome = (rec.outcome == "started") ? "aborted during burst" : "completed (session stopped in rest)";
                    }
                }
                std::cerr << "[bench] STOPPING: " << stop_reason << '\n';
                // Velocity 0 + Shutdown now, before the command node can react
                // to the fault (no recovery job is queued after this).
                cmd_node.stop_all_drives();
                drives_stopped = true;
                g_run = false;
            }

            const auto cmd_start = std::chrono::steady_clock::now();
            cmd_node.tick();
            const auto cmd_end = std::chrono::steady_clock::now();

            const auto log_start = std::chrono::steady_clock::now();
            auto snapshot = bus.snapshot();
            snapshot.status_node_latency_us = static_cast<uint32_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(status_end - tick_start).count());
            snapshot.command_node_latency_us = static_cast<uint32_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(cmd_end - cmd_start).count());
            snapshot.loop_latency_us = static_cast<uint32_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(cmd_end - tick_start).count());
            snapshot.log_latency_us = prev_log_us;
            const uint8_t slip_state = (phase == Phase::Bursting) ? 3 : 0;
            if (session_started && next < records.size()) {
                (records[next].burst.cond->drive == "Left" ? snapshot.slip_left_state : snapshot.slip_right_state) =
                    slip_state;
            }
            // Burst tag from burst start to the end of its rest, 0 otherwise.
            snapshot.sched_slip = current_tag;
            snapshot.sched_trial_time_s =
                session_started ? std::chrono::duration<double>(log_start - session_t0).count() : -1.0;
            logger.queue_snapshot(snapshot);
            if ((tick_count % 10) == 0) logger.flush();
            prev_log_us = static_cast<uint32_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - log_start)
                    .count());
            ++tick_count;

            std::this_thread::sleep_until(next_tick);
            const auto after = std::chrono::steady_clock::now();
            if (after > next_tick + period) next_tick = after;
        }

        if (stop_reason.empty() && phase != Phase::Done) {
            stop_reason = g_stop_key.load() ? std::string("'") + g_stop_key.load() + "' pressed" : "Ctrl-C / SIGTERM";
            if ((phase == Phase::Bursting || phase == Phase::Resting) && records[next].outcome == "started") {
                records[next].outcome = "aborted during burst";
            }
            std::cerr << "[bench] STOPPING: " << stop_reason << '\n';
        }
        keyboard.stop();
        if (!drives_stopped) cmd_node.stop_all_drives();  // velocity 0 + Shutdown
        logger.drain();
        std::cout << "Log: " << log_path << '\n';
    } catch (const std::exception& e) {
        std::cerr << "Fatal error: " << e.what() << '\n';
        stop_reason = std::string("fatal error: ") + e.what();
    }

    // Summary: the plan, the drive limits, what happened to each burst and
    // the online measurements (the CSV has the full traces).
    std::ofstream sum(summary_path);
    if (sum) {
        sum << "wrlshoe_bench " << stamp << "\nParams " << config_path << ", tests " << tests_path
            << "\nLog " << log_path << "\n";
        print_schedule(sum, conds, bench, cfg, total);
        for (const auto& [d, lim] : limits_by_drive) {
            sum << "  " << d << " drive limits:";
            for (const auto& [k, v] : lim) sum << "  " << k << '=' << (v.empty() ? "?" : v);
            sum << "\n  " << d << " peak current limit in the current columns' scale: "
                << (limit_permille[d] > 0 ? std::to_string(limit_permille[d]) + " permille" : std::string("unknown"))
                << '\n';
        }
        sum << "\nResult: " << bursts_done << " of " << total << " bursts completed"
            << (stop_reason.empty() ? "" : "; stopped: " + stop_reason) << "\n\n"
            << "  Per burst: plateau = mean measured speed from max(burst/2, ramp+20 ms) to the burst end, % of\n"
            << "  command; rise accel = 0.8 x command / (t90 - t10), crossings interpolated between feedback samples\n"
            << "  (host arrival times, " << bench.sync_period_ms << " ms apart); currents in permille of rated.\n"
            << "  burst  cond  rep  sched_slip  start_s   end_s   SD readback  peak_|v|  peak%  plateau%  t10_ms  t90_ms"
               "  rise_m/s^2  I_peak  Idem_peak  at_lim_ms  outcome\n";
        auto opt = [](double v, int prec) { return v >= 0 ? fmt(v, prec) : std::string("-"); };
        for (const auto& r : records) {
            const double V = std::abs(static_cast<double>(r.burst.cond->burst.velocity));
            const bool ran = r.start_s >= 0;
            sum << std::setw(7) << r.burst.number << "  c" << std::left << std::setw(4) << r.burst.cond->id
                << std::right << std::setw(3) << r.burst.repeat << std::setw(12) << r.burst.tag()
                << std::setw(9) << (ran ? fmt(r.start_s, 3) : "-") << std::setw(9)
                << (r.end_s >= 0 ? fmt(r.end_s, 3) : "-") << std::setw(13)
                << (r.sd_used >= 0 ? std::to_string(r.sd_used) : "-") << std::setw(10)
                << (ran ? std::to_string(r.peak_velocity) : "-") << std::setw(7)
                << (ran ? fmt(100.0 * r.peak_velocity / V, 0) : "-") << std::setw(10)
                << (r.plateau_ratio >= 0 ? fmt(100 * r.plateau_ratio, 0) : "-") << std::setw(8) << opt(r.t10_ms, 1)
                << std::setw(8) << opt(r.t90_ms, 1) << std::setw(12)
                << (r.rise_accel_m_s2 > 0 ? fmt(r.rise_accel_m_s2, 1) : "-") << std::setw(8)
                << (ran ? std::to_string(r.peak_current) : "-") << std::setw(11)
                << (ran ? std::to_string(r.peak_current_demand) : "-") << std::setw(11)
                << (ran ? fmt(r.at_limit_ms, 0) : "-") << "  " << r.outcome
                << (r.saturated.empty() ? "" : "; SATURATED: " + r.saturated) << '\n';
        }

        // Per condition (means over the bursts that ran).
        sum << "\n  Per condition (means over completed bursts)\n"
            << "  cond  speed   accel cmd  ran  saturated  peak_m/s  plateau%  rise_m/s^2  I_peak  Idem_peak  sweep\n";
        auto cond_stats = [&](const Condition& c, int* ran_out, int* sat_out) {
            int ran = 0, sat = 0;
            for (const auto& r : records) {
                if (r.burst.cond != &c || r.end_s < 0) continue;
                ++ran;
                if (!r.saturated.empty()) ++sat;
            }
            *ran_out = ran;
            *sat_out = sat;
        };
        for (const auto& c : conds) {
            int ran = 0, sat = 0;
            cond_stats(c, &ran, &sat);
            double pk = 0, pl = 0, ra = 0, ip = 0, id = 0;
            int npl = 0, nra = 0;
            for (const auto& r : records) {
                if (r.burst.cond != &c || r.end_s < 0) continue;
                pk += r.peak_velocity / cpm;
                ip += r.peak_current;
                id += r.peak_current_demand;
                if (r.plateau_ratio >= 0) { pl += r.plateau_ratio; ++npl; }
                if (r.rise_accel_m_s2 > 0) { ra += r.rise_accel_m_s2; ++nra; }
            }
            sum << "  c" << std::left << std::setw(4) << c.id << std::right << std::setw(5) << fmt(c.speed_m_s, 2)
                << std::setw(11) << fmt(c.accel_m_s2, 1) << std::setw(5) << ran << std::setw(11) << sat
                << std::setw(10) << (ran ? fmt(pk / ran, 2) : "-") << std::setw(10)
                << (npl ? fmt(100 * pl / npl, 0) : "-") << std::setw(12) << (nra ? fmt(ra / nra, 1) : "-")
                << std::setw(8) << (ran ? fmt(ip / ran, 0) : "-") << std::setw(11) << (ran ? fmt(id / ran, 0) : "-")
                << "  " << c.sweep << '\n';
        }

        // Per sweep: the highest level that tracked and the first that did not.
        std::vector<std::string> sweeps;
        for (const auto& c : conds) {
            if (!c.sweep.empty() && std::find(sweeps.begin(), sweeps.end(), c.sweep) == sweeps.end()) sweeps.push_back(c.sweep);
        }
        if (!sweeps.empty()) sum << "\n  Sweeps (a level saturates when most of its repeats do)\n";
        for (const auto& name : sweeps) {
            const Condition* last_ok = nullptr;
            const Condition* first_sat = nullptr;
            const Condition* last_run = nullptr;
            for (const auto& c : conds) {
                if (c.sweep != name) continue;
                int ran = 0, sat = 0;
                cond_stats(c, &ran, &sat);
                if (ran == 0) continue;
                last_run = &c;
                if (2 * sat > c.repeats) {
                    if (!first_sat) first_sat = &c;
                } else if (!first_sat) {
                    last_ok = &c;
                }
            }
            auto lvl = [](const Condition* c) {
                return "c" + std::to_string(c->id) + " (" + c->direction + ", " + fmt(c->speed_m_s, 2) + " m/s, " +
                       fmt(c->accel_m_s2, 1) + " m/s^2)";
            };
            sum << "  " << name << ": ";
            if (!last_run) {
                sum << "not run\n";
                continue;
            }
            sum << "tracked up to " << (last_ok ? lvl(last_ok) : std::string("no level"));
            if (first_sat) sum << "; saturated at " << lvl(first_sat);
            else if (last_run == last_ok) sum << " = top of the sweep, no saturation found";
            sum << '\n';
        }
        std::cout << "Summary: " << summary_path << '\n';
    }
    return (stop_reason.empty()) ? 0 : 1;
}
