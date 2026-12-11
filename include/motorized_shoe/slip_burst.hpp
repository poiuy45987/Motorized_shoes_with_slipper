#ifndef MOTORIZED_SHOE_SLIP_BURST_HPP
#define MOTORIZED_SHOE_SLIP_BURST_HPP

#include <cstdint>

namespace motorized_shoe {

// One slip burst as commanded to an ELMO drive: a signed target velocity held
// for duration_ms, then 0. Shared by the walking slip node (fired on a gait
// event) and the bench app (fired on a timer) so both send the same setpoints.
//
// The ramp is NOT generated here. The drive's PV profiler ramps between our
// setpoints with its native SD parameter, which SendCanCommandToElmoNode
// writes at init from slip_perturbation.slip_profile_acceleration via the
// 0x1023 OS command (0x6083/0x6084 are stored but ignored, see
// canopen_utils.hpp). With 5e6 counts/s^2 that is 37 ms to reach 0.8 m/s.
struct SlipBurst {
    int32_t velocity = 0;  // counts/s, + = anterior, - = posterior
    int duration_ms = 0;
};

// Target velocity t_ms after the burst started: `velocity` while
// 0 <= t_ms < duration_ms, 0 before and after.
inline int32_t burst_setpoint(const SlipBurst& burst, int64_t t_ms) {
    return (t_ms >= 0 && t_ms < burst.duration_ms) ? burst.velocity : 0;
}

}  // namespace motorized_shoe

#endif  // MOTORIZED_SHOE_SLIP_BURST_HPP
