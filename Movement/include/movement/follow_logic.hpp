// Follow-person control math, ported unchanged from Lisa's Src/follow_person.cpp.
// No ROS and no MAVSDK in here, so it is unit-testable without either.
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace movement {

constexpr double kPi = 3.14159265358979323846;

// Follow and search defaults.
constexpr double kDefaultDistanceM = 6.0;
constexpr double kMinDistanceM = 4.0;
constexpr double kMaxDistanceM = 9.0;
constexpr double kMaxForwardSpeedMps = 0.7;
constexpr double kMaxYawRateDegS = 45.0;
constexpr double kDefaultSearchYawRateDegS = 25.0;
constexpr double kTargetCenterDeadband = 0.03;
constexpr double kDistanceHoldDeadbandM = 0.3;
// Latency allowed for before braking starts (perception + tracking + command path), used to cap
// the approach speed so the drone can stop before min_distance_m (see stoppingSpeedCap).
constexpr double kStopReactionS = 0.5;

// Controller gains.
constexpr double kForwardGain = 0.35;        // m/s per metre of distance error
// Hard caps. Parameters can tighten these but never loosen them.
// 8 m/s lets config/pursuit.yaml chase a running person (~6 m/s); the default stays 0.7 m/s.
constexpr double kForwardSpeedCeilingMps = 8.0;
constexpr double kYawRateCeilingDegS = 90.0;
constexpr double kMinDistanceFloorM = 2.0;
constexpr double kMaxDistanceCeilingM = 30.0;

// Orbit mode (off by default). One lap takes `period_s`, so the sideways speed is
// 2 pi r / period_s: 1.26 m/s for 6 m in 30 s. Orbit has its own speed cap and hard ceiling.
constexpr double kDefaultOrbitPeriodS = 30.0;
constexpr double kOrbitPeriodFloorS = 5.0;
constexpr double kOrbitPeriodCeilingS = 600.0;
constexpr double kDefaultOrbitSpeedMps = 1.5;
constexpr double kOrbitSpeedCeilingMps = 2.0;
constexpr double kDefaultPersonHeightM = 1.75;
constexpr double kDefaultHeadClearanceM = 2.0;
constexpr double kDefaultVerticalGain = 0.4;
constexpr double kDefaultVerticalDeadbandM = 0.5;
constexpr double kDefaultMaxVerticalSpeedMps = 0.3;
constexpr double kMaxVerticalSpeedCeilingMps = 0.5;
constexpr double kDefaultMaxVerticalAccelMps2 = 0.25;
constexpr double kMaxVerticalAccelCeilingMps2 = 1.0;
constexpr double kMaxBodyDownSpeedMps = 0.75;
// Orbit yaw is closed-loop on the pixel offset: proportional (the follow gain) plus an integral
// term that removes the steady offset a constant turn rate would otherwise leave.
constexpr double kOrbitYawIntegralGain = 30.0;  // deg/s per (normalised offset * second)

// Search around the last known direction (off by default: 0 s), then continue scanning in place.
constexpr double kDefaultLastKnownSearchS = 0.0;
constexpr double kDefaultLastKnownSweepDeg = 60.0;
constexpr double kDefaultLastKnownRateDegS = 20.0;
constexpr double kLastKnownSearchCeilingS = 60.0;
constexpr double kLastKnownSweepCeilingDeg = 180.0;

// Tunable gains (defaults are the values above) and their hard ceilings.
constexpr double kYawGain = 1.0;                 // fraction of max yaw rate at the frame edge
constexpr double kForwardGainCeiling = 2.0;
constexpr double kYawGainCeiling = 2.0;
constexpr double kOrbitYawIntegralGainCeiling = 120.0;
// Acceleration limits that smooth the commands. 0 = off (a command may jump), as originally.
constexpr double kDefaultAccelLimit = 0.0;
constexpr double kForwardAccelCeilingMps2 = 5.0;
constexpr double kStrafeAccelCeilingMps2 = 5.0;
constexpr double kYawAccelCeilingDegS2 = 360.0;
// Low-pass time constant (s) applied after the acceleration limit, so acceleration itself changes
// smoothly (bounded jerk) instead of stepping. 0 = off. It only lags the command, never exceeds it.
constexpr double kDefaultCommandSmoothingS = 0.0;
// Follow mode: image offset (0..1 of the half width) at which the approach speed has faded to
// zero. 0 = turn in place until the person is centred, then move (the original behaviour).
constexpr double kDefaultApproachOffsetLimit = 0.0;
constexpr double kApproachOffsetLimitCeiling = 1.0;
// Deceleration (m/s^2) the approach is planned around so the drone arrives at the safe distance
// without overshooting it. 0 = off: the approach speed is the plain gain * range error.
constexpr double kDefaultHoldBrakeAccelMps2 = 0.0;
constexpr double kCommandSmoothingCeilingS = 2.0;

struct FollowParams {
    double safe_distance_m{kDefaultDistanceM};
    double min_distance_m{kMinDistanceM};
    double max_distance_m{kMaxDistanceM};
    double max_forward_m_s{kMaxForwardSpeedMps};
    double max_yaw_rate_deg_s{kMaxYawRateDegS};
    double search_yaw_rate_deg_s{kDefaultSearchYawRateDegS};
    // Controller gains.
    double forward_gain{kForwardGain};                       // m/s per metre of range error
    double yaw_gain{kYawGain};                               // fraction of max yaw at the edge
    double orbit_yaw_ki{kOrbitYawIntegralGain};              // deg/s per normalised offset * s
    // Last-known-direction search; last_known_search_s = 0 starts the yaw scan immediately.
    double last_known_search_s{kDefaultLastKnownSearchS};
    double last_known_sweep_deg{kDefaultLastKnownSweepDeg};
    double last_known_rate_deg_s{kDefaultLastKnownRateDegS};
    // Smoothing: limits on how fast each command may change. 0 = no limit.
    double max_forward_accel_m_s2{kDefaultAccelLimit};
    double max_strafe_accel_m_s2{kDefaultAccelLimit};
    double max_yaw_accel_deg_s2{kDefaultAccelLimit};
    double command_smoothing_s{kDefaultCommandSmoothingS};   // low-pass time constant, 0 = off
    double approach_offset_limit{kDefaultApproachOffsetLimit};  // 0 = turn first, then move
    double hold_brake_accel_m_s2{kDefaultHoldBrakeAccelMps2};   // 0 = no arrival braking plan
    double person_height_m{kDefaultPersonHeightM};
    double head_clearance_m{kDefaultHeadClearanceM};
    double vertical_gain{kDefaultVerticalGain};  // down m/s per metre of altitude error
    double vertical_deadband_m{kDefaultVerticalDeadbandM};
    double max_vertical_speed_m_s{kDefaultMaxVerticalSpeedMps};
    double max_vertical_accel_m_s2{kDefaultMaxVerticalAccelMps2};
};

struct OrbitParams {
    bool enabled{false};
    bool clockwise{false};  // seen from above; false = counter-clockwise
    double period_s{kDefaultOrbitPeriodS};
    double max_speed_m_s{kDefaultOrbitSpeedMps};
};

// Memory of the orbit's yaw controller. Reset it whenever the target is lost.
struct OrbitState {
    double yaw_integral{0.0};  // normalised offset * seconds, bounded
};

// Body-frame velocity command. Forward and right in m/s, yaw rate in deg/s (+ clockwise).
struct VelocityCommand {
    double forward_m_s{0.0};
    double right_m_s{0.0};
    double yawspeed_deg_s{0.0};
    double down_m_s{0.0};
};

struct CameraGeometry {
    double center_x_px{0.0};  // principal point, K[2]
    double width_px{0.0};
    double focal_x_px{0.0};   // K[0]
};

[[nodiscard]] inline double clamp(double value, double min_value, double max_value) {
    return std::min(max_value, std::max(min_value, value));
}

[[nodiscard]] inline bool isFinite(double value) { return std::isfinite(value); }

// What the original camera_info callback accepted.
[[nodiscard]] inline bool isUsable(const CameraGeometry& c) {
    return isFinite(c.center_x_px) && isFinite(c.focal_x_px) && c.focal_x_px > 0.0 &&
           c.width_px > 0.0;
}

// Forces every limit into its hard bounds, whatever the parameters said. A non-finite value
// falls back to the original default.
[[nodiscard]] inline FollowParams sanitize(const FollowParams& in) {
    const auto fin = [](double v, double fallback) { return isFinite(v) ? v : fallback; };
    FollowParams p = in;
    p.min_distance_m = clamp(fin(p.min_distance_m, kMinDistanceM), kMinDistanceFloorM,
                             kMaxDistanceCeilingM);
    p.max_distance_m = clamp(fin(p.max_distance_m, kMaxDistanceM), p.min_distance_m,
                             kMaxDistanceCeilingM);
    p.safe_distance_m = clamp(fin(p.safe_distance_m, kDefaultDistanceM), p.min_distance_m,
                              p.max_distance_m);
    p.max_forward_m_s = clamp(fin(p.max_forward_m_s, kMaxForwardSpeedMps), 0.0,
                              kForwardSpeedCeilingMps);
    p.max_yaw_rate_deg_s = clamp(fin(p.max_yaw_rate_deg_s, kMaxYawRateDegS), 0.0,
                                 kYawRateCeilingDegS);
    p.search_yaw_rate_deg_s = clamp(fin(p.search_yaw_rate_deg_s, kDefaultSearchYawRateDegS),
                                    -p.max_yaw_rate_deg_s, p.max_yaw_rate_deg_s);
    p.forward_gain = clamp(fin(p.forward_gain, kForwardGain), 0.0, kForwardGainCeiling);
    p.yaw_gain = clamp(fin(p.yaw_gain, kYawGain), 0.0, kYawGainCeiling);
    p.orbit_yaw_ki = clamp(fin(p.orbit_yaw_ki, kOrbitYawIntegralGain), 0.0,
                           kOrbitYawIntegralGainCeiling);
    p.last_known_search_s = clamp(fin(p.last_known_search_s, kDefaultLastKnownSearchS), 0.0,
                                  kLastKnownSearchCeilingS);
    p.last_known_sweep_deg = clamp(fin(p.last_known_sweep_deg, kDefaultLastKnownSweepDeg), 0.0,
                                   kLastKnownSweepCeilingDeg);
    p.last_known_rate_deg_s = clamp(fin(p.last_known_rate_deg_s, kDefaultLastKnownRateDegS), 0.0,
                                    p.max_yaw_rate_deg_s);
    p.max_forward_accel_m_s2 = clamp(fin(p.max_forward_accel_m_s2, kDefaultAccelLimit), 0.0,
                                     kForwardAccelCeilingMps2);
    p.max_strafe_accel_m_s2 = clamp(fin(p.max_strafe_accel_m_s2, kDefaultAccelLimit), 0.0,
                                    kStrafeAccelCeilingMps2);
    p.max_yaw_accel_deg_s2 = clamp(fin(p.max_yaw_accel_deg_s2, kDefaultAccelLimit), 0.0,
                                   kYawAccelCeilingDegS2);
    p.command_smoothing_s = clamp(fin(p.command_smoothing_s, kDefaultCommandSmoothingS), 0.0,
                                  kCommandSmoothingCeilingS);
    p.approach_offset_limit = clamp(fin(p.approach_offset_limit, kDefaultApproachOffsetLimit),
                                    0.0, kApproachOffsetLimitCeiling);
    p.hold_brake_accel_m_s2 = clamp(fin(p.hold_brake_accel_m_s2, kDefaultHoldBrakeAccelMps2),
                                    0.0, kForwardAccelCeilingMps2);
    p.person_height_m = clamp(fin(p.person_height_m, kDefaultPersonHeightM), 0.5, 3.0);
    p.head_clearance_m = clamp(fin(p.head_clearance_m, kDefaultHeadClearanceM), 0.0, 10.0);
    p.vertical_gain = clamp(fin(p.vertical_gain, kDefaultVerticalGain), 0.0, 1.0);
    p.vertical_deadband_m = clamp(fin(p.vertical_deadband_m, kDefaultVerticalDeadbandM), 0.0, 2.0);
    p.max_vertical_speed_m_s =
        clamp(fin(p.max_vertical_speed_m_s, kDefaultMaxVerticalSpeedMps), 0.0,
              kMaxVerticalSpeedCeilingMps);
    p.max_vertical_accel_m_s2 =
        clamp(fin(p.max_vertical_accel_m_s2, kDefaultMaxVerticalAccelMps2), 0.0,
              kMaxVerticalAccelCeilingMps2);
    return p;
}

// Forces the orbit values into their hard bounds; non-finite falls back to the defaults.
[[nodiscard]] inline OrbitParams sanitize(const OrbitParams& in) {
    const auto fin = [](double v, double fallback) { return isFinite(v) ? v : fallback; };
    OrbitParams o = in;
    o.period_s = clamp(fin(o.period_s, kDefaultOrbitPeriodS), kOrbitPeriodFloorS,
                       kOrbitPeriodCeilingS);
    o.max_speed_m_s = clamp(fin(o.max_speed_m_s, kDefaultOrbitSpeedMps), 0.0,
                            kOrbitSpeedCeilingMps);
    return o;
}

// Sideways speed for one lap of `radius_m` in `period_s`, capped by max_speed_m_s.
// `o` must come from sanitize().
[[nodiscard]] inline double orbitSpeed(double radius_m, const OrbitParams& o) {
    return std::min(2.0 * kPi * radius_m / o.period_s, o.max_speed_m_s);
}

// Horizontal pixel offset of the target from the image centre, scaled to [-1, 1].
[[nodiscard]] inline double normalizedOffset(double target_x_px, const CameraGeometry& c) {
    return clamp((target_x_px - c.center_x_px) / (c.width_px * 0.5), -1.0, 1.0);
}

// Fastest approach speed from which the drone can still stop before min_distance_m: it keeps
// closing at v for kStopReactionS (perception, tracking and command latency), then brakes at
// max_forward_accel_m_s2, so v * t + v^2 / (2 a) <= distance - min_distance. With no
// acceleration limit set (0, the default) the limiter does not model braking: max_forward_m_s.
[[nodiscard]] inline double stoppingSpeedCap(double distance_m, const FollowParams& p) {
    const double a = p.max_forward_accel_m_s2;
    if (!(a > 0.0) || !isFinite(distance_m)) {
        return p.max_forward_m_s;
    }
    const double room_m = std::max(0.0, distance_m - p.min_distance_m);
    const double t = kStopReactionS;
    const double v = a * (-t + std::sqrt(t * t + 2.0 * room_m / a));
    return std::min(p.max_forward_m_s, v);
}

// Fastest approach speed from which the drone can still stop AT the safe distance, braking at
// hold_brake_accel_m_s2 after kStopReactionS of latency. A plain gain * error asks for more
// braking than the acceleration limit allows when it arrives fast, and the drone then sails
// past the hold point (and can lose the person under the camera). 0 = off: no cap.
[[nodiscard]] inline double holdArrivalSpeedCap(double distance_m, const FollowParams& p) {
    const double a = p.hold_brake_accel_m_s2;
    if (!(a > 0.0) || !isFinite(distance_m)) {
        return p.max_forward_m_s;
    }
    const double room_m = std::max(0.0, distance_m - p.safe_distance_m);
    const double t = kStopReactionS;
    return std::min(p.max_forward_m_s, a * (-t + std::sqrt(t * t + 2.0 * room_m / a)));
}

// Approach (positive forward) speed capped so the drone can stop short of min_distance_m and,
// when hold_brake_accel_m_s2 is set, arrive at the safe distance without overshooting.
[[nodiscard]] inline double capApproach(double forward_m_s, double distance_m,
                                        const FollowParams& p) {
    return forward_m_s > 0.0
               ? std::min({forward_m_s, stoppingSpeedCap(distance_m, p),
                           holdArrivalSpeedCap(distance_m, p)})
               : forward_m_s;
}

// Share (0..1) of the range speed allowed while the target is `offset` (|normalised|, 0..1) off
// the image centre. Inside the centre deadband: all of it. Outside, with approach_offset_limit
// 0: none (turn in place first); otherwise it fades linearly to zero at the limit, so the drone
// keeps moving while it turns instead of stopping every time the person drifts off centre.
[[nodiscard]] inline double approachShare(double offset, const FollowParams& p) {
    if (offset <= kTargetCenterDeadband) {
        return 1.0;
    }
    if (!(p.approach_offset_limit > 0.0)) {
        return 0.0;
    }
    return clamp(1.0 - offset / p.approach_offset_limit, 0.0, 1.0);
}

// Target in view: turn toward the target and approach or retreat to the safe distance. Deadbands
// avoid chasing pixel and range noise around the hold point. The range speed is scaled by
// approachShare: by default the drone turns in place until the target is centred, then moves.
[[nodiscard]] inline VelocityCommand computeFollowCommand(
    double target_x_px, std::optional<double> distance_m, const CameraGeometry& camera,
    const FollowParams& p) {
    VelocityCommand cmd;
    const double normalized = normalizedOffset(target_x_px, camera);
    if (std::abs(normalized) > kTargetCenterDeadband) {
        cmd.yawspeed_deg_s = clamp(normalized * p.yaw_gain * p.max_yaw_rate_deg_s,
                                   -p.max_yaw_rate_deg_s, p.max_yaw_rate_deg_s);
    }
    const double share = approachShare(std::abs(normalized), p);
    if (distance_m && share > 0.0) {
        const double d = clamp(*distance_m, p.min_distance_m, p.max_distance_m);
        const double distance_error = d - p.safe_distance_m;  // + = too far = move forward
        if (std::abs(distance_error) > kDistanceHoldDeadbandM) {
            cmd.forward_m_s = capApproach(
                share * clamp(distance_error * p.forward_gain, -p.max_forward_m_s,
                              p.max_forward_m_s),
                d, p);
        }
    }
    return cmd;
}

// Tracking estimates the person's centre. Convert the requested head clearance to a drone
// altitude, then return a bounded NED-down velocity (positive down, negative up).
[[nodiscard]] inline double computeHeadClearanceDownVelocity(
    double drone_altitude_m, double person_altitude_m, const FollowParams& p) {
    if (!isFinite(drone_altitude_m) || !isFinite(person_altitude_m)) {
        return 0.0;
    }
    const double target_altitude_m =
        person_altitude_m + p.person_height_m * 0.5 + p.head_clearance_m;
    const double error_m = drone_altitude_m - target_altitude_m;
    if (std::abs(error_m) <= p.vertical_deadband_m) {
        return 0.0;
    }
    return clamp(error_m * p.vertical_gain, -p.max_vertical_speed_m_s,
                 p.max_vertical_speed_m_s);
}

// Compensate body-frame forward/right velocity for vehicle tilt so the commanded down axis
// produces the requested NED vertical component.
[[nodiscard]] inline double bodyDownVelocityForWorldDown(
    double world_down_m_s, double forward_m_s, double right_m_s, double roll_deg,
    double pitch_deg) {
    if (!isFinite(world_down_m_s) || !isFinite(forward_m_s) || !isFinite(right_m_s) ||
        !isFinite(roll_deg) || !isFinite(pitch_deg)) {
        return 0.0;
    }
    const double roll = roll_deg * kPi / 180.0;
    const double pitch = pitch_deg * kPi / 180.0;
    const double denominator = std::cos(roll) * std::cos(pitch);
    if (std::abs(denominator) < 0.5) {
        return 0.0;
    }
    const double body_down =
        (world_down_m_s + std::sin(pitch) * forward_m_s -
         std::sin(roll) * std::cos(pitch) * right_m_s) /
        denominator;
    return clamp(body_down, -kMaxBodyDownSpeedMps, kMaxBodyDownSpeedMps);
}

// Target in view, orbit mode: circle the person at `safe_distance_m`. The sideways speed sets the
// lap time and the forward term holds the radius. The nose is never driven open-loop: yaw comes
// only from where the person is in the image (proportional + integral on the pixel offset), so the
// camera keeps the person centred wherever they are, even if they move or the circle is not
// perfect. (Facing a fixed point while circling it means the heading turns once per lap; that
// follows from the geometry and the controller finds the rate by itself.) Without a valid range
// the radius cannot be held, so it only keeps the person centred. `p` and `o` must come from
// sanitize(); `dt_s` is the time since the previous call.
[[nodiscard]] inline VelocityCommand computeOrbitCommand(
    double target_x_px, std::optional<double> distance_m, const CameraGeometry& camera,
    const FollowParams& p, const OrbitParams& o, OrbitState& state, double dt_s) {
    VelocityCommand cmd;
    const double normalized = normalizedOffset(target_x_px, camera);
    const double integral_limit =
        p.orbit_yaw_ki > 0.0 ? p.max_yaw_rate_deg_s / p.orbit_yaw_ki : 0.0;
    if (isFinite(dt_s) && dt_s > 0.0) {
        state.yaw_integral = clamp(state.yaw_integral + normalized * dt_s, -integral_limit,
                                   integral_limit);
    }
    const double yaw = normalized * p.yaw_gain * p.max_yaw_rate_deg_s +
                       p.orbit_yaw_ki * state.yaw_integral;
    cmd.yawspeed_deg_s = clamp(yaw, -p.max_yaw_rate_deg_s, p.max_yaw_rate_deg_s);
    if (!distance_m) {
        return cmd;
    }
    const double d = clamp(*distance_m, p.min_distance_m, p.max_distance_m);
    cmd.forward_m_s = capApproach(clamp((d - p.safe_distance_m) * p.forward_gain,
                                        -p.max_forward_m_s, p.max_forward_m_s),
                                  d, p);
    // Moving right circles the person counter-clockwise (seen from above); clockwise is left.
    const double direction = o.clockwise ? -1.0 : 1.0;
    cmd.right_m_s = clamp(direction * orbitSpeed(p.safe_distance_m, o), -kOrbitSpeedCeilingMps,
                          kOrbitSpeedCeilingMps);
    return cmd;
}

// Target lost, last-known search: hold position and turn the nose back and forth around the
// direction the person was last seen. `first_direction` is +1 (clockwise, to the right) or -1: the
// side the person was drifting toward when they vanished. The sweep goes that way to +sweep_deg,
// across to -sweep_deg, and back to the start, repeating; the rate is open loop but the pattern
// is symmetric, so the nose stays within +-sweep_deg of where it began. Only yaw is commanded.
// `p` must come from sanitize().
[[nodiscard]] inline VelocityCommand computeLastKnownSearchCommand(double elapsed_s,
                                                                   double first_direction,
                                                                   const FollowParams& p) {
    VelocityCommand cmd;
    if (!(p.last_known_rate_deg_s > 0.0) || !(p.last_known_sweep_deg > 0.0) ||
        !isFinite(elapsed_s) || elapsed_s < 0.0) {
        return cmd;
    }
    const double quarter_s = p.last_known_sweep_deg / p.last_known_rate_deg_s;
    const double phase = std::fmod(elapsed_s, 4.0 * quarter_s);
    const bool outward_or_home = phase < quarter_s || phase >= 3.0 * quarter_s;
    const double direction = first_direction < 0.0 ? -1.0 : 1.0;
    cmd.yawspeed_deg_s = (outward_or_home ? direction : -direction) * p.last_known_rate_deg_s;
    return cmd;
}

// True while the last-known search is still allowed to run.
[[nodiscard]] inline bool lastKnownSearchActive(double elapsed_s, const FollowParams& p) {
    return p.last_known_search_s > 0.0 && elapsed_s <= p.last_known_search_s;
}

// Target lost: scan in place by yawing. `p` must come from sanitize().
[[nodiscard]] inline VelocityCommand computeSearchCommand(const FollowParams& p) {
    VelocityCommand cmd;
    cmd.yawspeed_deg_s = p.search_yaw_rate_deg_s;
    return cmd;
}

// Smooths a command stream: each component may change by at most limit * dt per step, so a
// target that jumps across the frame does not jerk the vehicle. A limit of 0 leaves that
// component untouched. Then an optional first-order low-pass (command_smoothing_s) rounds off the
// acceleration steps: the result is a convex blend of in-bound values and a low-pass of a
// rate-limited signal is rate-limited by the same amount, so no speed or acceleration limit is
// ever exceeded. Starts from rest; call reset() when offboard (re)starts.
class CommandLimiter {
public:
    void reset() { last_ = VelocityCommand{}; out_ = VelocityCommand{}; }
    [[nodiscard]] VelocityCommand apply(const VelocityCommand& wanted, const FollowParams& p,
                                        double dt_s) {
        if (!isFinite(dt_s) || dt_s <= 0.0) {
            return out_ = last_ = wanted;
        }
        limit(wanted, p, dt_s);
        if (p.command_smoothing_s <= 0.0) {
            return out_ = last_;
        }
        const double alpha = dt_s / (p.command_smoothing_s + dt_s);
        out_.forward_m_s += alpha * (last_.forward_m_s - out_.forward_m_s);
        out_.right_m_s += alpha * (last_.right_m_s - out_.right_m_s);
        out_.yawspeed_deg_s += alpha * (last_.yawspeed_deg_s - out_.yawspeed_deg_s);
        out_.down_m_s += alpha * (last_.down_m_s - out_.down_m_s);
        return out_;
    }

private:
    void limit(const VelocityCommand& wanted, const FollowParams& p, double dt_s) {
        last_.forward_m_s = step(last_.forward_m_s, wanted.forward_m_s,
                                 p.max_forward_accel_m_s2 * dt_s);
        last_.right_m_s = step(last_.right_m_s, wanted.right_m_s, p.max_strafe_accel_m_s2 * dt_s);
        last_.yawspeed_deg_s = step(last_.yawspeed_deg_s, wanted.yawspeed_deg_s,
                                    p.max_yaw_accel_deg_s2 * dt_s);
        last_.down_m_s = step(last_.down_m_s, wanted.down_m_s,
                              p.max_vertical_accel_m_s2 * dt_s);
    }

    // max_change <= 0 means unlimited.
    static double step(double from, double to, double max_change) {
        return max_change > 0.0 ? from + clamp(to - from, -max_change, max_change) : to;
    }
    VelocityCommand last_;  // after the acceleration limit
    VelocityCommand out_;   // after the low-pass: what is sent
};

}  // namespace movement
