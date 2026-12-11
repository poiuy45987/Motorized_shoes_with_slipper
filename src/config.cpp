#include "motorized_shoe/config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace motorized_shoe {
namespace {

struct StackEntry {
    int indent = 0;
    std::string key;
};

std::string trim(const std::string& in) {
    size_t start = 0;
    while (start < in.size() && std::isspace(static_cast<unsigned char>(in[start])) != 0) {
        ++start;
    }
    size_t end = in.size();
    while (end > start && std::isspace(static_cast<unsigned char>(in[end - 1])) != 0) {
        --end;
    }
    return in.substr(start, end - start);
}

std::string strip_quotes(const std::string& in) {
    if (in.size() >= 2 && ((in.front() == '"' && in.back() == '"') || (in.front() == '\'' && in.back() == '\''))) {
        return in.substr(1, in.size() - 2);
    }
    return in;
}

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

int parse_int(const std::string& value) {
    return std::stoi(value, nullptr, 0);
}

float parse_float(const std::string& value) {
    return std::stof(value);
}

bool parse_bool(const std::string& value) {
    const std::string lowered = to_lower(value);
    return lowered == "true" || lowered == "1";
}

std::string join_path(const std::vector<StackEntry>& stack, const std::string& key) {
    std::string path;
    for (const auto& entry : stack) {
        if (!entry.key.empty()) {
            if (!path.empty()) {
                path += '.';
            }
            path += entry.key;
        }
    }
    if (!key.empty()) {
        if (!path.empty()) {
            path += '.';
        }
        path += key;
    }
    return path;
}

std::unordered_map<std::string, std::string> parse_yaml_key_values(const std::string& path) {
    std::ifstream in(path);
    if (!in.is_open()) {
        throw std::runtime_error("Failed to open config file: " + path);
    }

    std::unordered_map<std::string, std::string> kv;
    std::vector<StackEntry> stack;
    std::string line;

    while (std::getline(in, line)) {
        const size_t comment = line.find('#');
        if (comment != std::string::npos) {
            line = line.substr(0, comment);
        }
        if (trim(line).empty()) {
            continue;
        }

        int indent = 0;
        while (indent < static_cast<int>(line.size()) && line[static_cast<size_t>(indent)] == ' ') {
            ++indent;
        }

        const std::string content = trim(line);
        const size_t colon = content.find(':');
        if (colon == std::string::npos) {
            continue;
        }

        std::string key = trim(content.substr(0, colon));
        std::string value = trim(content.substr(colon + 1));

        while (!stack.empty() && indent <= stack.back().indent) {
            stack.pop_back();
        }

        if (value.empty()) {
            stack.push_back({indent, key});
            continue;
        }

        value = strip_quotes(value);
        const std::string path_key = join_path(stack, key);
        kv[path_key] = value;
    }

    return kv;
}

std::string find_value(const std::unordered_map<std::string, std::string>& kv, const std::string& suffix) {
    for (const auto& item : kv) {
        if (item.first == suffix) {
            return item.second;
        }
        if (item.first.size() > suffix.size() + 1 &&
            item.first.compare(item.first.size() - suffix.size(), suffix.size(), suffix) == 0) {
            return item.second;
        }
    }
    return "";
}

void apply_int(const std::unordered_map<std::string, std::string>& kv, const std::string& key, int& out) {
    const std::string value = find_value(kv, key);
    if (!value.empty()) {
        out = parse_int(value);
    }
}

void apply_float(const std::unordered_map<std::string, std::string>& kv, const std::string& key, float& out) {
    const std::string value = find_value(kv, key);
    if (!value.empty()) {
        out = parse_float(value);
    }
}

void apply_bool(const std::unordered_map<std::string, std::string>& kv, const std::string& key, bool& out) {
    const std::string value = find_value(kv, key);
    if (!value.empty()) {
        out = parse_bool(value);
    }
}

void apply_string(const std::unordered_map<std::string, std::string>& kv, const std::string& key, std::string& out) {
    const std::string value = find_value(kv, key);
    if (!value.empty()) {
        out = value;
    }
}

}  // namespace

std::unordered_map<std::string, std::string> load_yaml_key_values(const std::string& path) {
    return parse_yaml_key_values(path);
}

double SlipScheduleConfig::counts_per_m() const {
    if (counts_per_m_override > 0.0f) {
        return counts_per_m_override;
    }
    if (encoder_counts_per_rev <= 0.0f || gear_ratio <= 0.0f || wheel_diameter_m <= 0.0f) {
        return 0.0;
    }
    // One wheel revolution = gear_ratio motor revolutions = pi * D of travel.
    return static_cast<double>(encoder_counts_per_rev) * gear_ratio / (M_PI * wheel_diameter_m);
}

Config load_config(const std::string& path) {
    Config cfg;
    const auto kv = parse_yaml_key_values(path);

    apply_string(kv, "can_imu_interface", cfg.can_imu_interface);
    apply_string(kv, "can_elmo_interface", cfg.can_elmo_interface);

    apply_int(kv, "imu_left_can_ids.rotation_vector", cfg.imu_left_can_ids.rotation_vector);
    apply_int(kv, "imu_left_can_ids.accelerometer", cfg.imu_left_can_ids.accelerometer);
    apply_int(kv, "imu_left_can_ids.gyroscope", cfg.imu_left_can_ids.gyroscope);
    apply_int(kv, "imu_left_can_ids.magnetometer", cfg.imu_left_can_ids.magnetometer);
    apply_int(kv, "imu_left_can_ids.status", cfg.imu_left_can_ids.status);

    apply_int(kv, "imu_right_can_ids.rotation_vector", cfg.imu_right_can_ids.rotation_vector);
    apply_int(kv, "imu_right_can_ids.accelerometer", cfg.imu_right_can_ids.accelerometer);
    apply_int(kv, "imu_right_can_ids.gyroscope", cfg.imu_right_can_ids.gyroscope);
    apply_int(kv, "imu_right_can_ids.magnetometer", cfg.imu_right_can_ids.magnetometer);
    apply_int(kv, "imu_right_can_ids.status", cfg.imu_right_can_ids.status);

    apply_int(kv, "elmo_node_ids.left", cfg.elmo_node_left);
    apply_int(kv, "elmo_node_ids.right", cfg.elmo_node_right);

    apply_int(kv, "loop_frequency", cfg.loop_frequency_hz);
    apply_int(kv, "imu_stale_ms", cfg.imu_stale_ms);
    apply_int(kv, "elmo_config.status_poll_ms", cfg.status_poll_ms);
    apply_int(kv, "elmo_config.sync_period_ms", cfg.elmo_sync_period_ms);
    apply_int(kv, "elmo_config.fault_retry_ms", cfg.fault_retry_ms);
    apply_int(kv, "elmo_config.fault_max_retries", cfg.fault_max_retries);
    apply_int(kv, "elmo_config.stall_current_permille", cfg.stall_current_permille);
    apply_int(kv, "elmo_config.stall_velocity_counts", cfg.stall_velocity_counts);
    apply_int(kv, "elmo_config.stall_ms", cfg.stall_ms);

    {
        int v = cfg.profile_acceleration;
        apply_int(kv, "elmo_config.profile_acceleration", v);
        cfg.profile_acceleration = static_cast<int32_t>(v);
    }
    {
        int v = cfg.profile_deceleration;
        apply_int(kv, "elmo_config.profile_deceleration", v);
        cfg.profile_deceleration = static_cast<int32_t>(v);
    }

    apply_float(kv, "gait_detection.sampling_frequency", cfg.gait_sampling_frequency);
    apply_bool(kv, "gait_detection.use_both_feet", cfg.gait_use_both_feet);

    apply_float(kv, "gait_detection.thresholds.hs_threshold", cfg.gait_thresholds.hs_threshold);
    apply_float(kv, "gait_detection.thresholds.to_threshold", cfg.gait_thresholds.to_threshold);
    apply_int(kv, "gait_detection.thresholds.min_swing_dwell_ms", cfg.gait_thresholds.min_swing_dwell_ms);
    apply_bool(kv, "gait_detection.thresholds.hs_accel_veto", cfg.gait_thresholds.hs_accel_veto);
    apply_float(kv, "gait_detection.thresholds.hs_impact_threshold", cfg.gait_thresholds.hs_impact_threshold);
    // Deprecated thresholds (parsed for config compatibility, unused by the FSM).
    apply_float(kv, "gait_detection.thresholds.ts_threshold", cfg.gait_thresholds.ts_threshold);
    apply_float(kv, "gait_detection.thresholds.ho_threshold", cfg.gait_thresholds.ho_threshold);
    apply_float(kv, "gait_detection.thresholds.swing_gyro_threshold", cfg.gait_thresholds.swing_gyro_threshold);
    apply_float(kv, "gait_detection.thresholds.midstance_threshold", cfg.gait_thresholds.midstance_threshold);

    apply_int(kv, "gait_detection.state_timeout_ms", cfg.gait_state_timeout_ms);
    apply_int(kv, "gait_detection.ma_window", cfg.gait_ma_window);
    apply_bool(kv, "gait_detection.hs_contact_detection", cfg.gait_hs_contact_detection);
    apply_float(kv, "gait_detection.hs_contact.swing_gyro_min", cfg.gait_hs_contact.swing_gyro_min);
    apply_int(kv, "gait_detection.hs_contact.swing_min_ms", cfg.gait_hs_contact.swing_min_ms);
    apply_float(kv, "gait_detection.hs_contact.jerk_threshold", cfg.gait_hs_contact.jerk_threshold);
    apply_float(kv, "gait_detection.hs_contact.jerk_gyro_drop", cfg.gait_hs_contact.jerk_gyro_drop);
    apply_float(kv, "gait_detection.hs_contact.contact_gyro_max", cfg.gait_hs_contact.contact_gyro_max);
    apply_int(kv, "gait_detection.hs_contact.jerk_holdoff_ms", cfg.gait_hs_contact.jerk_holdoff_ms);
    apply_float(kv, "gait_detection.hs_contact.flat_gyro_max", cfg.gait_hs_contact.flat_gyro_max);
    apply_int(kv, "gait_detection.hs_contact.flat_min_ms", cfg.gait_hs_contact.flat_min_ms);
    apply_int(kv, "gait_detection.hs_contact.settle_timeout_ms", cfg.gait_hs_contact.settle_timeout_ms);
    apply_int(kv, "gait_detection.hs_contact.flat_reset_ms", cfg.gait_hs_contact.flat_reset_ms);
    apply_int(kv, "gait_detection.to_event_offset_ms", cfg.gait_to_event_offset_ms);
    apply_bool(kv, "gait_detection.to_inflection_detection", cfg.gait_to_inflection_detection);
    apply_float(kv, "gait_detection.to_inflection_ratio", cfg.gait_to_inflection_ratio);
    apply_int(kv, "gait_detection.to_inflection_min_armed_ms", cfg.gait_to_inflection_min_armed_ms);
    apply_bool(kv, "gait_detection.stance_events.enabled", cfg.gait_stance_events);
    apply_float(kv, "gait_detection.stance_events.ff_gyro_max", cfg.gait_stance_event_params.ff_gyro_max);
    apply_int(kv, "gait_detection.stance_events.ff_min_ms", cfg.gait_stance_event_params.ff_min_ms);
    apply_float(kv, "gait_detection.stance_events.ff_slap_min", cfg.gait_stance_event_params.ff_slap_min);
    apply_float(kv, "gait_detection.stance_events.ff_fast_gyro_max", cfg.gait_stance_event_params.ff_fast_gyro_max);
    apply_int(kv, "gait_detection.stance_events.ff_fast_min_ms", cfg.gait_stance_event_params.ff_fast_min_ms);
    apply_float(kv, "gait_detection.stance_events.ho_gyro_threshold", cfg.gait_stance_event_params.ho_gyro_threshold);
    apply_int(kv, "gait_detection.stance_events.ho_min_ms", cfg.gait_stance_event_params.ho_min_ms);
    apply_int(kv, "gait_detection.stance_events.ho_min_after_ff_ms", cfg.gait_stance_event_params.ho_min_after_ff_ms);
    apply_int(kv, "gait_detection.stance_events.ho_max_after_hs_ms", cfg.gait_stance_event_params.ho_max_after_hs_ms);
    apply_int(kv, "gait_detection.gravity_calib_samples", cfg.gravity_calib_samples);

    for (const char* phase : {"Stance", "Swing"}) {
        const std::string key = std::string("gait_detection.velocity_map.") + phase;
        const std::string value = find_value(kv, key);
        if (!value.empty()) {
            cfg.velocity_map[phase] = parse_int(value);
        }
    }

    apply_bool(kv, "slip_perturbation.enabled", cfg.slip.enabled);
    apply_string(kv, "slip_perturbation.foot", cfg.slip.foot);
    apply_float(kv, "slip_perturbation.slip_speed_m_s", cfg.slip.slip_speed_m_s);
    {
        // Legacy counts/s key; slip_speed_m_s wins when both are set.
        int v = cfg.slip.slip_velocity;
        apply_int(kv, "slip_perturbation.slip_velocity", v);
        cfg.slip.slip_velocity = static_cast<int32_t>(v);
    }
    apply_int(kv, "slip_perturbation.slip_duration_ms", cfg.slip.slip_duration_ms);
    apply_int(kv, "slip_perturbation.mode1_delay_after_hs_ms", cfg.slip.mode1_delay_after_hs_ms);
    apply_int(kv, "slip_perturbation.to_slip_lead_ms", cfg.slip.to_slip_lead_ms);
    apply_int(kv, "slip_perturbation.mid_stance_delay_ms", cfg.slip.mid_stance_delay_ms);
    apply_string(kv, "slip_perturbation.mid_stance_slip_direction", cfg.slip.mid_stance_slip_direction);
    apply_int(kv, "slip_perturbation.late_stance_delay_ms", cfg.slip.late_stance_delay_ms);
    apply_int(kv, "slip_perturbation.stance_est_window", cfg.slip.stance_est_window);
    apply_int(kv, "slip_perturbation.stance_est_warmup_cycles", cfg.slip.stance_est_warmup_cycles);
    apply_int(kv, "slip_perturbation.stance_min_ms", cfg.slip.stance_min_ms);
    apply_int(kv, "slip_perturbation.stance_max_ms", cfg.slip.stance_max_ms);
    apply_int(kv, "slip_perturbation.cycle_min_ms", cfg.slip.cycle_min_ms);
    apply_int(kv, "slip_perturbation.cycle_max_ms", cfg.slip.cycle_max_ms);
    apply_int(kv, "slip_perturbation.stance_est_reset_gap_ms", cfg.slip.stance_est_reset_gap_ms);
    // Deprecated: superseded by to_slip_lead_ms. Parsed but unused.
    apply_int(kv, "slip_perturbation.mode2_delay_after_mst_ms", cfg.slip.mode2_delay_after_mst_ms);
    {
        int v = cfg.slip.slip_profile_acceleration;
        apply_int(kv, "slip_perturbation.slip_profile_acceleration", v);
        cfg.slip.slip_profile_acceleration = static_cast<int32_t>(v);
    }
    {
        std::string s;
        apply_string(kv, "slip_perturbation.mode1_key", s);
        if (!s.empty()) cfg.slip.mode1_key = s.front();
        s.clear();
        apply_string(kv, "slip_perturbation.mode2_key", s);
        if (!s.empty()) cfg.slip.mode2_key = s.front();
        s.clear();
        apply_string(kv, "slip_perturbation.mode3_key", s);
        if (!s.empty()) cfg.slip.mode3_key = s.front();
    }

    cfg.slip.imu_stale_ms = cfg.imu_stale_ms;
    cfg.slip.drive_status_max_age_ms = std::max(1500, 3 * cfg.status_poll_ms);
    cfg.slip.stance_events_available = cfg.gait_hs_contact_detection && cfg.gait_stance_events;

    apply_float(kv, "slip_schedule.encoder_counts_per_rev", cfg.slip_schedule.encoder_counts_per_rev);
    apply_float(kv, "slip_schedule.gear_ratio", cfg.slip_schedule.gear_ratio);
    apply_float(kv, "slip_schedule.wheel_diameter_m", cfg.slip_schedule.wheel_diameter_m);
    apply_float(kv, "slip_schedule.counts_per_m", cfg.slip_schedule.counts_per_m_override);
    apply_float(kv, "slip_schedule.min_gap_s", cfg.slip_schedule.min_gap_s);
    apply_float(kv, "slip_schedule.retry_window_s", cfg.slip_schedule.retry_window_s);
    apply_int(kv, "slip_schedule.refused_retry_ms", cfg.slip_schedule.refused_retry_ms);
    apply_float(kv, "slip_schedule.max_speed_m_s", cfg.slip_schedule.max_speed_m_s);
    apply_float(kv, "slip_schedule.start_delay_s", cfg.slip_schedule.start_delay_s);

    // Keyboard slip speed: m/s -> counts/s with the same geometry (and the
    // same safety limit) as the schedule rows.
    if (cfg.slip.slip_speed_m_s > 0.0f) {
        const double counts_per_m = cfg.slip_schedule.counts_per_m();
        if (counts_per_m <= 0.0) {
            throw std::runtime_error(
                "slip_perturbation.slip_speed_m_s needs slip_schedule.encoder_counts_per_rev, "
                "gear_ratio and wheel_diameter_m (or counts_per_m) in the YAML");
        }
        if (cfg.slip.slip_speed_m_s > cfg.slip_schedule.max_speed_m_s) {
            throw std::runtime_error(
                "slip_perturbation.slip_speed_m_s " + std::to_string(cfg.slip.slip_speed_m_s) +
                " is above slip_schedule.max_speed_m_s " + std::to_string(cfg.slip_schedule.max_speed_m_s));
        }
        cfg.slip.slip_velocity = static_cast<int32_t>(std::lround(cfg.slip.slip_speed_m_s * counts_per_m));
    }

    apply_bool(kv, "logging.imu_data_log", cfg.log_imu);
    apply_bool(kv, "logging.gait_phase_log", cfg.log_gait);
    apply_bool(kv, "logging.elmo_command_log", cfg.log_command);
    apply_bool(kv, "logging.elmo_status_log", cfg.log_status);

    return cfg;
}

}  // namespace motorized_shoe
