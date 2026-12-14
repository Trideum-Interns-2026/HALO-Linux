#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <string>
#include <algorithm>
#include <limits>
#include <vector>

#include "movement/follow_logic.hpp"

using namespace movement;

namespace {

CameraGeometry camera() {
    CameraGeometry c;
    c.center_x_px = 960.0;
    c.width_px = 1920.0;
    c.focal_x_px = 1000.0;
    return c;
}

const FollowParams kP = sanitize(FollowParams{});

}  // namespace

// ---------- defaults ----------

TEST(Defaults, MatchTheOriginalController) {
    const FollowParams p;
    EXPECT_DOUBLE_EQ(p.safe_distance_m, 6.0);
    EXPECT_DOUBLE_EQ(p.min_distance_m, 4.0);
    EXPECT_DOUBLE_EQ(p.max_distance_m, 9.0);
    EXPECT_DOUBLE_EQ(p.max_forward_m_s, 0.7);
    EXPECT_DOUBLE_EQ(p.max_yaw_rate_deg_s, 45.0);
    EXPECT_DOUBLE_EQ(p.search_yaw_rate_deg_s, 25.0);
}

TEST(Defaults, SanitizeLeavesTheDefaultsUntouched) {
    const FollowParams s = sanitize(FollowParams{});
    const FollowParams p;
    EXPECT_DOUBLE_EQ(s.safe_distance_m, p.safe_distance_m);
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, p.max_forward_m_s);
    EXPECT_DOUBLE_EQ(s.max_yaw_rate_deg_s, p.max_yaw_rate_deg_s);
    EXPECT_DOUBLE_EQ(s.search_yaw_rate_deg_s, p.search_yaw_rate_deg_s);
}

// ---------- pursuit settings (config/pursuit.yaml) ----------

static FollowParams pursuitParams() {
    FollowParams p;
    p.max_forward_m_s = 6.5;
    p.forward_gain = 0.8;
    p.max_distance_m = 20.0;
    p.max_yaw_rate_deg_s = 60.0;
    p.max_vertical_speed_m_s = 0.5;
    p.max_forward_accel_m_s2 = 2.0;
    p.command_smoothing_s = 0.1;
    return sanitize(p);
}

TEST(Pursuit, SettingsFitInsideTheHardCeilings) {
    const FollowParams s = pursuitParams();
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, 6.5);
    EXPECT_DOUBLE_EQ(s.forward_gain, 0.8);
    EXPECT_DOUBLE_EQ(s.max_distance_m, 20.0);
    EXPECT_DOUBLE_EQ(s.max_yaw_rate_deg_s, 60.0);
    EXPECT_DOUBLE_EQ(s.max_vertical_speed_m_s, 0.5);
}

TEST(Pursuit, FarCentredRunnerIsChasedAtTheSpeedCapNeverAbove) {
    const FollowParams s = pursuitParams();
    // 0.8 * (20 - 6) = 11.2 m/s wanted; capped at 6.5 (stopping room at 20 m allows more).
    EXPECT_DOUBLE_EQ(computeFollowCommand(960.0, 20.0, camera(), s).forward_m_s, 6.5);
    EXPECT_DOUBLE_EQ(computeFollowCommand(960.0, 500.0, camera(), s).forward_m_s, 6.5);
    // Keeping pace with a 5.9 m/s runner needs 5.9 * 0.5 + 5.9^2 / (2 * 2) = 11.65 m of
    // stopping room: 15.65 m back. Closer than that, the stopping cap holds it below 5.9.
    EXPECT_GE(computeFollowCommand(960.0, 15.7, camera(), s).forward_m_s, 5.9);
    EXPECT_LT(computeFollowCommand(960.0, 15.0, camera(), s).forward_m_s, 5.9);
}

TEST(StoppingCap, ExactAtTheRoomAndZeroAtMinDistance) {
    const FollowParams s = pursuitParams();
    EXPECT_DOUBLE_EQ(stoppingSpeedCap(s.min_distance_m, s), 0.0);
    EXPECT_DOUBLE_EQ(stoppingSpeedCap(1.0, s), 0.0);  // inside min distance: no approach
    const double v = stoppingSpeedCap(12.0, s);
    EXPECT_NEAR(v * kStopReactionS + v * v / (2.0 * s.max_forward_accel_m_s2),
                12.0 - s.min_distance_m, 1e-9);
}

TEST(StoppingCap, OffWithoutAnAccelLimitAndNeverCapsBackingAway) {
    FollowParams p = pursuitParams();
    p.max_forward_accel_m_s2 = 0.0;
    EXPECT_DOUBLE_EQ(stoppingSpeedCap(5.0, sanitize(p)), sanitize(p).max_forward_m_s);
    const FollowParams s = pursuitParams();
    EXPECT_DOUBLE_EQ(capApproach(-3.0, 4.0, s), -3.0);
}

TEST(StoppingCap, DefaultControllerIsUnchanged) {
    // Defaults have no accel limit, so the original follow law is untouched.
    EXPECT_DOUBLE_EQ(computeFollowCommand(960.0, 9.0, camera(), kP).forward_m_s, 0.7);
}

// Closed loop: a runner sprints away at 5.9 m/s, then stops dead. Ranges reach the controller
// 0.3 s late (latency); the drone's speed is the limited command. The drone must keep up and
// must never come inside min_distance_m.
TEST(Pursuit, RunnerStopsDeadAndTheDroneStopsOutsideMinDistance) {
    const FollowParams s = pursuitParams();
    constexpr double kDt = 0.1;
    constexpr int kLatencyTicks = 3;
    double runner = 10.0;
    double drone = 0.0;
    std::vector<double> ranges(kLatencyTicks + 1, runner - drone);
    CommandLimiter limiter;
    double closest = 1e9;
    double farthest_while_running = 0.0;
    for (int i = 0; i < 600; ++i) {  // 60 s: run 30 s, then stand still
        const bool running = i < 300;
        runner += running ? 5.9 * kDt : 0.0;
        const double seen = ranges.front();
        ranges.erase(ranges.begin());
        const VelocityCommand cmd =
            limiter.apply(computeFollowCommand(960.0, seen, camera(), s), s, kDt);
        ASSERT_LE(cmd.forward_m_s, s.max_forward_m_s + 1e-9);
        drone += cmd.forward_m_s * kDt;
        const double range = runner - drone;
        ranges.push_back(range);
        closest = std::min(closest, range);
        if (running && i > 150) {
            farthest_while_running = std::max(farthest_while_running, range);
        }
    }
    EXPECT_GE(closest, s.min_distance_m);
    EXPECT_LE(farthest_while_running, s.max_distance_m);  // kept up: never out of range
    EXPECT_NEAR(runner - drone, s.safe_distance_m, 1.0);   // settles back at the hold distance
}

TEST(Pursuit, ForwardSpeedNeverExceedsTheCodeCeiling) {
    FollowParams wild = pursuitParams();
    wild.max_forward_m_s = 100.0;
    wild.forward_gain = 100.0;
    const FollowParams s = sanitize(wild);
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, kForwardSpeedCeilingMps);
    EXPECT_LE(computeFollowCommand(960.0, 30.0, camera(), s).forward_m_s,
              kForwardSpeedCeilingMps);
}

// ---------- follow: turn in place to centre ----------

struct OffsetCase {
    double x_px;
    double yaw_deg_s;
};

class Offset : public ::testing::TestWithParam<OffsetCase> {};

TEST_P(Offset, TurnsTowardTargetWithoutStrafing) {
    const OffsetCase c = GetParam();
    const VelocityCommand v = computeFollowCommand(c.x_px, 6.0, camera(), kP);
    EXPECT_NEAR(v.yawspeed_deg_s, c.yaw_deg_s, 1e-9);
    EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
}

INSTANTIATE_TEST_SUITE_P(
    Frame, Offset,
    ::testing::Values(
        OffsetCase{960.0, 0.0},      // centred
        OffsetCase{1440.0, 22.5},   // half way to the right edge
        OffsetCase{480.0, -22.5},
        OffsetCase{1920.0, 45.0},   // right edge: full yaw
        OffsetCase{0.0, -45.0},
        OffsetCase{5000.0, 45.0},   // beyond the frame clamps
        OffsetCase{-5000.0, -45.0}));

TEST(Follow, TargetRightOfCentreYawsClockwiseWithoutStrafing) {
    const VelocityCommand v = computeFollowCommand(1200.0, 6.0, camera(), kP);
    EXPECT_GT(v.yawspeed_deg_s, 0.0);
    EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
}

TEST(VerticalFollow, HoldsTwoMetresAboveTheEstimatedHead) {
    FollowParams p;
    p.vertical_deadband_m = 0.0;
    p.vertical_gain = 0.2;
    p.max_vertical_speed_m_s = 0.5;
    p = sanitize(p);
    const double target_altitude = 10.0 + p.person_height_m * 0.5 + 2.0;

    EXPECT_DOUBLE_EQ(computeHeadClearanceDownVelocity(target_altitude, 10.0, p), 0.0);
    EXPECT_NEAR(computeHeadClearanceDownVelocity(target_altitude - 0.5, 10.0, p), -0.1, 1e-12);
    EXPECT_NEAR(computeHeadClearanceDownVelocity(target_altitude + 0.5, 10.0, p), 0.1, 1e-12);
}

TEST(VerticalFollow, BoundsSpeedAndIgnoresInvalidAltitudes) {
    FollowParams p;
    p.vertical_deadband_m = 0.0;
    p = sanitize(p);
    const double target_altitude = p.person_height_m * 0.5 + p.head_clearance_m;

    EXPECT_DOUBLE_EQ(
        computeHeadClearanceDownVelocity(target_altitude + 100.0, 0.0, p),
        p.max_vertical_speed_m_s);
    EXPECT_DOUBLE_EQ(
        computeHeadClearanceDownVelocity(target_altitude - 100.0, 0.0, p),
        -p.max_vertical_speed_m_s);
    EXPECT_DOUBLE_EQ(
        computeHeadClearanceDownVelocity(std::numeric_limits<double>::quiet_NaN(), 0.0, p), 0.0);
}

TEST(VerticalFollow, CompensatesBodyDownForTiltAndBoundsTheCommand) {
    const double pitch_deg = 15.0;
    const double forward_m_s = 0.5;
    const double world_down_m_s = 0.2;
    const double body_down = bodyDownVelocityForWorldDown(
        world_down_m_s, forward_m_s, 0.0, 0.0, pitch_deg);
    const double projected_world_down =
        -std::sin(pitch_deg * kPi / 180.0) * forward_m_s +
        std::cos(pitch_deg * kPi / 180.0) * body_down;

    EXPECT_NEAR(projected_world_down, world_down_m_s, 1e-12);
    EXPECT_DOUBLE_EQ(bodyDownVelocityForWorldDown(100.0, 0.0, 0.0, 0.0, 0.0),
                     kMaxBodyDownSpeedMps);
    EXPECT_DOUBLE_EQ(bodyDownVelocityForWorldDown(0.2, 0.0, 0.0,
                                                  std::numeric_limits<double>::quiet_NaN(), 0.0),
                     0.0);
}

// ---------- follow: distance ----------

struct DistanceCase {
    double distance_m;
    double forward_m_s;
};

class Distance : public ::testing::TestWithParam<DistanceCase> {};

TEST_P(Distance, ForwardSpeedFollowsTheOriginalFormula) {
    const DistanceCase c = GetParam();
    const VelocityCommand v = computeFollowCommand(960.0, c.distance_m, camera(), kP);
    EXPECT_NEAR(v.forward_m_s, c.forward_m_s, 1e-9);
}

INSTANTIATE_TEST_SUITE_P(
    Range, Distance,
    ::testing::Values(
        DistanceCase{6.0, 0.0},            // at the safe distance
        DistanceCase{7.0, 0.35},           // 1 m too far
        DistanceCase{5.0, -0.35},          // 1 m too close
        DistanceCase{9.0, 0.7},            // 3 m * 0.35 = 1.05, capped at max forward
        DistanceCase{4.0, -0.7},
        DistanceCase{100.0, 0.7},          // distance is clamped to [min, max] first
        DistanceCase{0.5, -0.7}));

TEST(Follow, NoRangeMeansNoForwardMotion) {
    const VelocityCommand v = computeFollowCommand(1440.0, std::nullopt, camera(), kP);
    EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
    EXPECT_GT(v.yawspeed_deg_s, 0.0);  // still centres
}

TEST(Follow, EveryOutputStaysWithinTheConfiguredLimits) {
    for (double x = -500.0; x <= 2500.0; x += 37.0) {
        for (double d = 0.1; d <= 60.0; d += 1.3) {
            const VelocityCommand v = computeFollowCommand(x, d, camera(), kP);
            EXPECT_LE(std::abs(v.forward_m_s), kP.max_forward_m_s + 1e-12);
            EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
            EXPECT_LE(std::abs(v.yawspeed_deg_s), kP.max_yaw_rate_deg_s + 1e-12);
        }
    }
}

TEST(Follow, TighterLimitsAreHonoured) {
    FollowParams p;
    p.max_forward_m_s = 0.2;
    p.max_yaw_rate_deg_s = 10.0;
    p = sanitize(p);
    const VelocityCommand v = computeFollowCommand(1920.0, 9.0, camera(), p);
    EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.yawspeed_deg_s, 10.0);
}

TEST(Follow, HoldsDistanceWithinTheDeadband) {
    EXPECT_DOUBLE_EQ(computeFollowCommand(960.0, 6.29, camera(), kP).forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(computeFollowCommand(960.0, 5.71, camera(), kP).forward_m_s, 0.0);
    EXPECT_GT(computeFollowCommand(960.0, 6.31, camera(), kP).forward_m_s, 0.0);
    EXPECT_LT(computeFollowCommand(960.0, 5.69, camera(), kP).forward_m_s, 0.0);
}

TEST(Follow, PixelNoiseInsideTheCenterDeadbandDoesNotCauseYaw) {
    const double inside = 960.0 + kTargetCenterDeadband * 960.0 * 0.9;
    const double outside = 960.0 + kTargetCenterDeadband * 960.0 * 1.1;
    EXPECT_DOUBLE_EQ(computeFollowCommand(inside, 7.0, camera(), kP).yawspeed_deg_s, 0.0);
    EXPECT_GT(computeFollowCommand(outside, 7.0, camera(), kP).yawspeed_deg_s, 0.0);
}

// ---------- search: yaw in place ----------

TEST(Search, TurnsWithoutTranslating) {
    const VelocityCommand v = computeSearchCommand(kP);
    EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.yawspeed_deg_s, 25.0);
}

TEST(Search, ScanOnlyCommandsYaw) {
    for (int step = 0; step < 20; ++step) {
        const VelocityCommand v = computeSearchCommand(kP);
        EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
        EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
        EXPECT_DOUBLE_EQ(v.yawspeed_deg_s, 25.0);
    }
}

TEST(Search, RateCannotExceedTheYawLimit) {
    FollowParams p;
    p.search_yaw_rate_deg_s = 500.0;
    p = sanitize(p);
    const VelocityCommand v = computeSearchCommand(p);
    EXPECT_DOUBLE_EQ(v.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(v.right_m_s, 0.0);
    EXPECT_LE(std::abs(v.yawspeed_deg_s), p.max_yaw_rate_deg_s);
}

// ---------- hard caps ----------

TEST(Sanitize, EveryLimitIsEnforced) {
    FollowParams wild;
    wild.min_distance_m = 0.1;
    wild.max_distance_m = 500.0;
    wild.safe_distance_m = 1000.0;
    wild.max_forward_m_s = 50.0;
    wild.max_yaw_rate_deg_s = 5000.0;
    const FollowParams s = sanitize(wild);
    EXPECT_DOUBLE_EQ(s.min_distance_m, kMinDistanceFloorM);
    EXPECT_DOUBLE_EQ(s.max_distance_m, kMaxDistanceCeilingM);
    EXPECT_DOUBLE_EQ(s.safe_distance_m, kMaxDistanceCeilingM);
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, kForwardSpeedCeilingMps);
    EXPECT_DOUBLE_EQ(s.max_yaw_rate_deg_s, kYawRateCeilingDegS);
}

TEST(Sanitize, NegativeLimitsBecomeZeroNotReversed) {
    FollowParams p;
    p.max_forward_m_s = -1.0;
    p.max_yaw_rate_deg_s = -1.0;
    const FollowParams s = sanitize(p);
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(s.max_yaw_rate_deg_s, 0.0);
}

TEST(Sanitize, NonFiniteValuesFallBackToTheDefaults) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    FollowParams p;
    p.max_forward_m_s = nan;
    p.safe_distance_m = nan;
    p.search_yaw_rate_deg_s = std::numeric_limits<double>::infinity();
    const FollowParams s = sanitize(p);
    EXPECT_DOUBLE_EQ(s.max_forward_m_s, kMaxForwardSpeedMps);
    EXPECT_DOUBLE_EQ(s.safe_distance_m, kDefaultDistanceM);
    EXPECT_DOUBLE_EQ(s.search_yaw_rate_deg_s, kDefaultSearchYawRateDegS);
}

TEST(Sanitize, DistancesStayOrdered) {
    FollowParams p;
    p.min_distance_m = 12.0;
    p.max_distance_m = 5.0;
    p.safe_distance_m = 1.0;
    const FollowParams s = sanitize(p);
    EXPECT_LE(s.min_distance_m, s.safe_distance_m);
    EXPECT_LE(s.safe_distance_m, s.max_distance_m);
}

// ---------- camera geometry ----------

TEST(Camera, UsableOnlyWithFiniteCentreAndPositiveFocalLengthAndWidth) {
    EXPECT_TRUE(isUsable(camera()));
    CameraGeometry c = camera();
    c.focal_x_px = 0.0;
    EXPECT_FALSE(isUsable(c));
    c = camera();
    c.width_px = 0.0;
    EXPECT_FALSE(isUsable(c));
    c = camera();
    c.center_x_px = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(isUsable(c));
}

// ---------- orbit mode ----------

namespace {
const OrbitParams kO = sanitize(OrbitParams{true, false, 30.0, 1.5});
constexpr double kLapSpeed = 2.0 * kPi * 6.0 / 30.0;  // one lap in 30 s at 6 m
constexpr double kDt = 0.1;                            // the node's 100 ms loop

VelocityCommand orbitOnce(double x_px, std::optional<double> d, const OrbitParams& o = kO,
                          OrbitState* state = nullptr) {
    OrbitState fresh;
    return computeOrbitCommand(x_px, d, camera(), kP, o, state != nullptr ? *state : fresh, kDt);
}

// Kinematic model of the drone circling a person at the origin with a fixed forward camera.
// x east, y north, heading clockwise from north (so a positive yaw rate turns right).
struct Sim {
    double x{0.0}, y{-6.0}, heading_deg{0.0};
    double distance() const { return std::hypot(x, y); }
    double bearing_deg() const {  // + = person to the right of the camera axis
        double b = std::atan2(-x, -y) * 180.0 / kPi - heading_deg;
        while (b > 180.0) b -= 360.0;
        while (b < -180.0) b += 360.0;
        return b;
    }
    double pixel_x() const {
        return camera().center_x_px + camera().focal_x_px * std::tan(bearing_deg() * kPi / 180.0);
    }
    void step(const VelocityCommand& c, double dt) {
        const double h = heading_deg * kPi / 180.0;
        x += (c.forward_m_s * std::sin(h) + c.right_m_s * std::cos(h)) * dt;
        y += (c.forward_m_s * std::cos(h) - c.right_m_s * std::sin(h)) * dt;
        heading_deg += c.yawspeed_deg_s * dt;
    }
};
}  // namespace

TEST(Orbit, DefaultsAreOffThirtySecondsCounterClockwise) {
    const OrbitParams o;
    EXPECT_FALSE(o.enabled);
    EXPECT_FALSE(o.clockwise);
    EXPECT_DOUBLE_EQ(o.period_s, 30.0);
    EXPECT_DOUBLE_EQ(o.max_speed_m_s, 1.5);
}

TEST(Orbit, SpeedIsCircumferenceOverPeriod) {
    EXPECT_NEAR(orbitSpeed(6.0, kO), kLapSpeed, 1e-12);
    EXPECT_NEAR(orbitSpeed(4.0, kO), 2.0 * kPi * 4.0 / 30.0, 1e-12);
}

TEST(Orbit, SpeedIsCappedAndTheLapSlowsDown) {
    const OrbitParams capped = sanitize(OrbitParams{true, false, 5.0, 1.0});
    EXPECT_DOUBLE_EQ(orbitSpeed(9.0, capped), 1.0);  // would be 11.3 m/s uncapped
}

TEST(Orbit, CounterClockwiseStrafesRightAndClockwiseLeft) {
    EXPECT_NEAR(orbitOnce(960.0, 6.0).right_m_s, kLapSpeed, 1e-9);
    OrbitParams cw = kO;
    cw.clockwise = true;
    EXPECT_NEAR(orbitOnce(960.0, 6.0, cw).right_m_s, -kLapSpeed, 1e-9);
}

TEST(Orbit, YawComesOnlyFromThePixelOffsetNotFromAGuessedTurnRate) {
    const VelocityCommand centred = orbitOnce(960.0, 6.0);
    EXPECT_DOUBLE_EQ(centred.yawspeed_deg_s, 0.0);  // person centred: no turning command at all
    const VelocityCommand right = orbitOnce(1440.0, 6.0);  // half way to the right edge
    EXPECT_NEAR(right.yawspeed_deg_s, 22.5 + kOrbitYawIntegralGain * 0.5 * kDt, 1e-9);
    EXPECT_GT(orbitOnce(1440.0, 6.0).yawspeed_deg_s, 0.0);   // turn toward the person
    EXPECT_LT(orbitOnce(480.0, 6.0).yawspeed_deg_s, 0.0);
}

TEST(Orbit, IntegralTermAccumulatesAndIsBounded) {
    OrbitState state;
    for (int i = 0; i < 1000; ++i) {
        (void)orbitOnce(1920.0, 6.0, kO, &state);  // person stuck at the right edge
    }
    EXPECT_LE(std::abs(state.yaw_integral), kP.max_yaw_rate_deg_s / kOrbitYawIntegralGain + 1e-12);
    EXPECT_NEAR(orbitOnce(1920.0, 6.0, kO, &state).yawspeed_deg_s, kP.max_yaw_rate_deg_s, 1e-9);
}

TEST(Orbit, BadTimeStepLeavesTheIntegralAlone) {
    OrbitState state;
    for (double dt : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        (void)computeOrbitCommand(1440.0, 6.0, camera(), kP, kO, state, dt);
        EXPECT_DOUBLE_EQ(state.yaw_integral, 0.0);
    }
}

TEST(Orbit, HoldsTheRadiusLikeFollowDoes) {
    EXPECT_NEAR(orbitOnce(960.0, 7.0).forward_m_s, 0.35, 1e-9);
    EXPECT_NEAR(orbitOnce(960.0, 5.0).forward_m_s, -0.35, 1e-9);
    EXPECT_NEAR(orbitOnce(960.0, 100.0).forward_m_s, 0.7, 1e-9);  // follow's forward limit applies
}

TEST(Orbit, WithoutARangeItOnlyKeepsTheTargetCentred) {
    const VelocityCommand c = orbitOnce(1440.0, std::nullopt);
    EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(c.right_m_s, 0.0);
    EXPECT_GT(c.yawspeed_deg_s, 0.0);
}

TEST(Orbit, EveryOutputStaysWithinItsLimits) {
    for (double x : {-5000.0, 0.0, 960.0, 1920.0, 9000.0}) {
        for (double d : {0.1, 4.0, 6.0, 9.0, 500.0}) {
            for (bool cw : {false, true}) {
                const OrbitParams o = sanitize(OrbitParams{true, cw, 0.0, 1e9});  // hostile
                OrbitState state;
                for (int i = 0; i < 200; ++i) {
                    const VelocityCommand c =
                        computeOrbitCommand(x, d, camera(), kP, o, state, kDt);
                    ASSERT_LE(std::abs(c.forward_m_s), kP.max_forward_m_s + 1e-9);
                    ASSERT_LE(std::abs(c.right_m_s), kOrbitSpeedCeilingMps + 1e-9);
                    ASSERT_LE(std::abs(c.yawspeed_deg_s), kP.max_yaw_rate_deg_s + 1e-9);
                }
            }
        }
    }
}

TEST(Orbit, SanitizeEnforcesTheHardBounds) {
    const OrbitParams low = sanitize(OrbitParams{true, false, 0.0, -3.0});
    EXPECT_DOUBLE_EQ(low.period_s, kOrbitPeriodFloorS);
    EXPECT_DOUBLE_EQ(low.max_speed_m_s, 0.0);
    const OrbitParams high = sanitize(OrbitParams{true, false, 1e9, 1e9});
    EXPECT_DOUBLE_EQ(high.period_s, kOrbitPeriodCeilingS);
    EXPECT_DOUBLE_EQ(high.max_speed_m_s, kOrbitSpeedCeilingMps);
}

TEST(Orbit, SanitizeReplacesNonFiniteValuesWithTheDefaults) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const OrbitParams o = sanitize(OrbitParams{true, false, nan, nan});
    EXPECT_DOUBLE_EQ(o.period_s, kDefaultOrbitPeriodS);
    EXPECT_DOUBLE_EQ(o.max_speed_m_s, kDefaultOrbitSpeedMps);
}

// The closed-loop checks: drive the controller against a model of the drone and camera.

class OrbitLoop : public ::testing::TestWithParam<bool> {};

TEST_P(OrbitLoop, CameraKeepsThePersonCentredAtTheRadiusAroundTheWholeLap) {
    OrbitParams o = kO;
    o.clockwise = GetParam();
    Sim sim;
    OrbitState state;
    double worst_bearing = 0.0, worst_radius_error = 0.0, travelled_deg = 0.0;
    const double start_angle = std::atan2(-sim.x, -sim.y);
    double last_angle = start_angle;
    const int steps = static_cast<int>(60.0 / kDt);  // two laps
    for (int i = 0; i < steps; ++i) {
        const VelocityCommand c = computeOrbitCommand(sim.pixel_x(), sim.distance(), camera(), kP,
                                                      o, state, kDt);
        sim.step(c, kDt);
        if (i * kDt > 10.0) {  // after the transient
            worst_bearing = std::max(worst_bearing, std::abs(sim.bearing_deg()));
            worst_radius_error = std::max(worst_radius_error, std::abs(sim.distance() - 6.0));
        }
        double a = std::atan2(-sim.x, -sim.y);
        double delta = a - last_angle;
        while (delta > kPi) delta -= 2.0 * kPi;
        while (delta < -kPi) delta += 2.0 * kPi;
        travelled_deg += delta * 180.0 / kPi;
        last_angle = a;
    }
    EXPECT_LT(worst_bearing, 3.0) << "person drifted away from the image centre";
    EXPECT_LT(worst_radius_error, 0.6) << "radius not held";
    // Two laps in 60 s, in the requested direction (the angle seen from the person grows
    // clockwise-from-north for a clockwise orbit).
    EXPECT_NEAR(std::abs(travelled_deg), 720.0, 60.0);
    EXPECT_EQ(travelled_deg > 0.0, GetParam() == true);
}

INSTANTIATE_TEST_SUITE_P(BothDirections, OrbitLoop, ::testing::Bool());

TEST(OrbitLoop, PersonThatMovesStaysCentred) {
    Sim sim;
    OrbitState state;
    double worst_bearing = 0.0;
    double px = 0.0, py = 0.0;  // the person walks east at 0.5 m/s
    for (int i = 0; i < static_cast<int>(40.0 / kDt); ++i) {
        const double dx = px - sim.x, dy = py - sim.y;
        // Camera view of a person at (px, py): rebuild the bearing from the offset.
        double b = std::atan2(dx, dy) * 180.0 / kPi - sim.heading_deg;
        while (b > 180.0) b -= 360.0;
        while (b < -180.0) b += 360.0;
        const double x_px = camera().center_x_px +
                            camera().focal_x_px * std::tan(b * kPi / 180.0);
        const VelocityCommand c = computeOrbitCommand(x_px, std::hypot(dx, dy), camera(), kP, kO,
                                                      state, kDt);
        sim.step(c, kDt);
        px += 0.5 * kDt;
        if (i * kDt > 15.0) worst_bearing = std::max(worst_bearing, std::abs(b));
    }
    EXPECT_LT(worst_bearing, 8.0);
}

// ---------- tunable gains and command smoothing ----------

TEST(Gains, DefaultsAreTheOriginalControllersNumbers) {
    const FollowParams p;
    EXPECT_DOUBLE_EQ(p.forward_gain, 0.35);
    EXPECT_DOUBLE_EQ(p.yaw_gain, 1.0);
    EXPECT_DOUBLE_EQ(p.orbit_yaw_ki, 30.0);
    EXPECT_DOUBLE_EQ(p.max_forward_accel_m_s2, 0.0);  // smoothing is off unless asked for
    EXPECT_DOUBLE_EQ(p.max_strafe_accel_m_s2, 0.0);
    EXPECT_DOUBLE_EQ(p.max_yaw_accel_deg_s2, 0.0);
}

TEST(Gains, FollowUsesTheParameterisedGains) {
    FollowParams p;
    p.forward_gain = 0.5;
    p.yaw_gain = 0.5;
    p = sanitize(p);
    const VelocityCommand turn = computeFollowCommand(1440.0, 7.0, camera(), p);
    EXPECT_DOUBLE_EQ(turn.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(turn.right_m_s, 0.0);
    EXPECT_NEAR(turn.yawspeed_deg_s, 0.5 * 0.5 * 45.0, 1e-9);
    const VelocityCommand approach = computeFollowCommand(960.0, 7.0, camera(), p);
    EXPECT_NEAR(approach.forward_m_s, 0.5, 1e-9);
    EXPECT_DOUBLE_EQ(approach.yawspeed_deg_s, 0.0);
}

TEST(Gains, SanitizeEnforcesCeilingsAndFloors) {
    FollowParams p;
    p.forward_gain = 99.0;
    p.yaw_gain = 99.0;
    p.orbit_yaw_ki = 1e9;
    p.max_forward_accel_m_s2 = 99.0;
    p.max_strafe_accel_m_s2 = 99.0;
    p.max_yaw_accel_deg_s2 = 1e9;
    const FollowParams hi = sanitize(p);
    EXPECT_DOUBLE_EQ(hi.forward_gain, kForwardGainCeiling);
    EXPECT_DOUBLE_EQ(hi.yaw_gain, kYawGainCeiling);
    EXPECT_DOUBLE_EQ(hi.orbit_yaw_ki, kOrbitYawIntegralGainCeiling);
    EXPECT_DOUBLE_EQ(hi.max_forward_accel_m_s2, kForwardAccelCeilingMps2);
    EXPECT_DOUBLE_EQ(hi.max_strafe_accel_m_s2, kStrafeAccelCeilingMps2);
    EXPECT_DOUBLE_EQ(hi.max_yaw_accel_deg_s2, kYawAccelCeilingDegS2);
    p.forward_gain = -1.0;
    p.yaw_gain = -1.0;
    p.max_forward_accel_m_s2 = -2.0;
    const FollowParams lo = sanitize(p);
    EXPECT_DOUBLE_EQ(lo.forward_gain, 0.0);
    EXPECT_DOUBLE_EQ(lo.yaw_gain, 0.0);
    EXPECT_DOUBLE_EQ(lo.max_forward_accel_m_s2, 0.0);
}

TEST(Gains, NonFiniteGainsFallBackToTheDefaults) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    FollowParams p;
    p.forward_gain = nan;
    p.yaw_gain = nan;
    p.orbit_yaw_ki = nan;
    const FollowParams s = sanitize(p);
    EXPECT_DOUBLE_EQ(s.forward_gain, 0.35);
    EXPECT_DOUBLE_EQ(s.yaw_gain, 1.0);
    EXPECT_DOUBLE_EQ(s.orbit_yaw_ki, 30.0);
}

TEST(Limiter, OffByDefaultPassesCommandsStraightThrough) {
    CommandLimiter l;
    const VelocityCommand c = l.apply({0.7, -0.45, 45.0}, kP, 0.1);
    EXPECT_DOUBLE_EQ(c.forward_m_s, 0.7);
    EXPECT_DOUBLE_EQ(c.right_m_s, -0.45);
    EXPECT_DOUBLE_EQ(c.yawspeed_deg_s, 45.0);
}

TEST(Limiter, EachComponentChangesByAtMostLimitTimesDt) {
    FollowParams p;
    p.max_forward_accel_m_s2 = 1.0;
    p.max_strafe_accel_m_s2 = 2.0;
    p.max_yaw_accel_deg_s2 = 100.0;
    p = sanitize(p);
    CommandLimiter l;
    VelocityCommand c = l.apply({0.7, 0.45, 45.0}, p, 0.1);
    EXPECT_NEAR(c.forward_m_s, 0.1, 1e-12);
    EXPECT_NEAR(c.right_m_s, 0.2, 1e-12);
    EXPECT_NEAR(c.yawspeed_deg_s, 10.0, 1e-12);
    for (int i = 0; i < 100; ++i) c = l.apply({0.7, 0.45, 45.0}, p, 0.1);
    EXPECT_NEAR(c.forward_m_s, 0.7, 1e-12);  // reaches the target and stops there, no overshoot
    EXPECT_NEAR(c.right_m_s, 0.45, 1e-12);
    EXPECT_NEAR(c.yawspeed_deg_s, 45.0, 1e-12);
}

TEST(Limiter, RampsDownAndAcrossZeroAtTheSameRate) {
    FollowParams p;
    p.max_forward_accel_m_s2 = 1.0;
    p = sanitize(p);
    CommandLimiter l;
    for (int i = 0; i < 20; ++i) (void)l.apply({0.5, 0.0, 0.0}, p, 0.1);
    VelocityCommand c = l.apply({-0.5, 0.0, 0.0}, p, 0.1);
    EXPECT_NEAR(c.forward_m_s, 0.4, 1e-12);
}

TEST(Limiter, ResetStartsFromRestAndBadDtPassesThrough) {
    FollowParams p;
    p.max_forward_accel_m_s2 = 1.0;
    p = sanitize(p);
    CommandLimiter l;
    for (int i = 0; i < 50; ++i) (void)l.apply({0.7, 0.0, 0.0}, p, 0.1);
    l.reset();
    EXPECT_NEAR(l.apply({0.7, 0.0, 0.0}, p, 0.1).forward_m_s, 0.1, 1e-12);
    EXPECT_DOUBLE_EQ(l.apply({0.7, 0.0, 0.0}, p, 0.0).forward_m_s, 0.7);
}

TEST(Smoothing, OffByDefaultAndSanitizeClampsIt) {
    EXPECT_DOUBLE_EQ(FollowParams{}.command_smoothing_s, 0.0);
    FollowParams p;
    p.command_smoothing_s = 99.0;
    EXPECT_DOUBLE_EQ(sanitize(p).command_smoothing_s, kCommandSmoothingCeilingS);
    p.command_smoothing_s = -1.0;
    EXPECT_DOUBLE_EQ(sanitize(p).command_smoothing_s, 0.0);
    p.command_smoothing_s = std::nan("");
    EXPECT_DOUBLE_EQ(sanitize(p).command_smoothing_s, kDefaultCommandSmoothingS);
}

TEST(Smoothing, LagsAFirstStepAndApproachesTheTargetWithoutOvershoot) {
    FollowParams p;
    p.command_smoothing_s = 0.5;
    p = sanitize(p);
    CommandLimiter l;
    VelocityCommand c = l.apply({0.7, 0.0, 0.0}, p, 0.1);
    EXPECT_GT(c.forward_m_s, 0.0);
    EXPECT_LT(c.forward_m_s, 0.7 * 0.5);  // alpha = 0.1 / 0.6, so well short of the demand
    double previous = c.forward_m_s;
    for (int i = 0; i < 100; ++i) {
        c = l.apply({0.7, 0.0, 0.0}, p, 0.1);
        EXPECT_GE(c.forward_m_s, previous);  // monotonic: no overshoot or ringing
        EXPECT_LE(c.forward_m_s, 0.7 + 1e-12);
        previous = c.forward_m_s;
    }
    EXPECT_NEAR(c.forward_m_s, 0.7, 1e-6);
}

TEST(Smoothing, NeverExceedsTheAccelerationLimitAndBoundsTheJerk) {
    FollowParams p;
    p.max_forward_accel_m_s2 = 0.3;
    p.max_yaw_accel_deg_s2 = 30.0;
    p.command_smoothing_s = 0.4;
    p = sanitize(p);
    constexpr double dt = 0.1;
    CommandLimiter l;
    VelocityCommand prev;
    double prev_accel = 0.0;
    double max_jerk = 0.0;
    for (int i = 0; i < 400; ++i) {
        // Square wave demand, the harshest input: full forward, then full reverse.
        const double sign = ((i / 50) % 2 == 0) ? 1.0 : -1.0;
        const VelocityCommand c = l.apply({0.7 * sign, 0.0, 45.0 * sign}, p, dt);
        const double accel = (c.forward_m_s - prev.forward_m_s) / dt;
        EXPECT_LE(std::abs(accel), 0.3 + 1e-9);
        EXPECT_LE(std::abs(c.yawspeed_deg_s - prev.yawspeed_deg_s) / dt, 30.0 + 1e-9);
        EXPECT_LE(std::abs(c.forward_m_s), 0.7 + 1e-12);
        max_jerk = std::max(max_jerk, std::abs(accel - prev_accel) / dt);
        prev_accel = accel;
        prev = c;
    }
    // Without the low-pass, acceleration steps by the full limit in one tick: 0.3 / 0.1 = 3 m/s^3.
    EXPECT_LT(max_jerk, 0.5 * 0.3 / dt);
}

TEST(Smoothing, ResetAndBadDtBehaveAsWithoutIt) {
    FollowParams p;
    p.command_smoothing_s = 0.5;
    p = sanitize(p);
    CommandLimiter l;
    for (int i = 0; i < 100; ++i) (void)l.apply({0.7, 0.0, 0.0}, p, 0.1);
    l.reset();
    EXPECT_LT(l.apply({0.7, 0.0, 0.0}, p, 0.1).forward_m_s, 0.7 * 0.5);  // starts from rest
    EXPECT_DOUBLE_EQ(l.apply({0.7, 0.0, 0.0}, p, 0.0).forward_m_s, 0.7);  // bad dt: pass through
}

// ---------- search around the last known direction ----------

namespace {
FollowParams searchParams(double search_s = 8.0, double sweep = 60.0, double rate = 20.0) {
    FollowParams p;
    p.last_known_search_s = search_s;
    p.last_known_sweep_deg = sweep;
    p.last_known_rate_deg_s = rate;
    return sanitize(p);
}
}  // namespace

TEST(LastKnown, OffByDefaultSoTheOriginalSpiralRuns) {
    const FollowParams p = sanitize(FollowParams{});
    EXPECT_DOUBLE_EQ(p.last_known_search_s, 0.0);
    EXPECT_FALSE(lastKnownSearchActive(0.0, p));
    EXPECT_FALSE(lastKnownSearchActive(5.0, p));
}

TEST(LastKnown, ActiveOnlyUntilItsTimeLimit) {
    const FollowParams p = searchParams(8.0);
    EXPECT_TRUE(lastKnownSearchActive(0.0, p));
    EXPECT_TRUE(lastKnownSearchActive(8.0, p));
    EXPECT_FALSE(lastKnownSearchActive(8.01, p));
}

TEST(LastKnown, HoldsPositionAndOnlyTurns) {
    const FollowParams p = searchParams();
    for (double t = 0.0; t < 20.0; t += 0.1) {
        const VelocityCommand c = computeLastKnownSearchCommand(t, 1.0, p);
        EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0);
        EXPECT_DOUBLE_EQ(c.right_m_s, 0.0);
        EXPECT_DOUBLE_EQ(std::abs(c.yawspeed_deg_s), 20.0);
    }
}

TEST(LastKnown, FirstTurnsTowardTheSideThePersonWasLast) {
    const FollowParams p = searchParams();
    EXPECT_GT(computeLastKnownSearchCommand(0.0, 1.0, p).yawspeed_deg_s, 0.0);    // right
    EXPECT_LT(computeLastKnownSearchCommand(0.0, -1.0, p).yawspeed_deg_s, 0.0);   // left
}

TEST(LastKnown, SweepStaysWithinTheArcAndCoversBothSides) {
    const FollowParams p = searchParams(60.0, 60.0, 20.0);
    const double dt = 0.01;
    double angle = 0.0, lo = 0.0, hi = 0.0;
    for (double t = 0.0; t < 24.0; t += dt) {  // two full sweeps (12 s each)
        angle += computeLastKnownSearchCommand(t, 1.0, p).yawspeed_deg_s * dt;
        lo = std::min(lo, angle);
        hi = std::max(hi, angle);
    }
    EXPECT_NEAR(hi, 60.0, 0.5);
    EXPECT_NEAR(lo, -60.0, 0.5);
    EXPECT_NEAR(angle, 0.0, 0.5);  // back where it started after whole sweeps
}

TEST(LastKnown, SweepArcAndRateAreParameters) {
    const FollowParams p = searchParams(60.0, 30.0, 10.0);
    double angle = 0.0, hi = 0.0;
    for (double t = 0.0; t < 12.0; t += 0.01) {
        angle += computeLastKnownSearchCommand(t, 1.0, p).yawspeed_deg_s * 0.01;
        hi = std::max(hi, angle);
    }
    EXPECT_NEAR(hi, 30.0, 0.5);
    EXPECT_DOUBLE_EQ(std::abs(computeLastKnownSearchCommand(1.0, 1.0, p).yawspeed_deg_s), 10.0);
}

TEST(LastKnown, SanitizeBoundsTheSearchAndNeverExceedsTheYawLimit) {
    FollowParams p;
    p.last_known_search_s = 1e9;
    p.last_known_sweep_deg = 1e9;
    p.last_known_rate_deg_s = 1e9;
    const FollowParams s = sanitize(p);
    EXPECT_DOUBLE_EQ(s.last_known_search_s, kLastKnownSearchCeilingS);
    EXPECT_DOUBLE_EQ(s.last_known_sweep_deg, kLastKnownSweepCeilingDeg);
    EXPECT_LE(s.last_known_rate_deg_s, s.max_yaw_rate_deg_s);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    p.last_known_search_s = nan;
    p.last_known_rate_deg_s = -5.0;
    const FollowParams f = sanitize(p);
    EXPECT_DOUBLE_EQ(f.last_known_search_s, 0.0);
    EXPECT_DOUBLE_EQ(f.last_known_rate_deg_s, 0.0);
}

TEST(LastKnown, ZeroRateOrArcOrBadTimeCommandsNothing) {
    EXPECT_DOUBLE_EQ(computeLastKnownSearchCommand(1.0, 1.0, searchParams(8.0, 60.0, 0.0))
                         .yawspeed_deg_s, 0.0);
    EXPECT_DOUBLE_EQ(computeLastKnownSearchCommand(1.0, 1.0, searchParams(8.0, 0.0, 20.0))
                         .yawspeed_deg_s, 0.0);
    EXPECT_DOUBLE_EQ(computeLastKnownSearchCommand(-1.0, 1.0, searchParams()).yawspeed_deg_s, 0.0);
    EXPECT_DOUBLE_EQ(computeLastKnownSearchCommand(std::numeric_limits<double>::quiet_NaN(), 1.0,
                                                   searchParams()).yawspeed_deg_s, 0.0);
}

// ---------- approach share while off centre (approach_offset_limit) ----------

namespace {
// Pixel column of a target whose normalised offset is `offset` (camera(): half width 960 px).
double pixelAt(double offset) { return 960.0 + 960.0 * offset; }

FollowParams limitParams(double limit) {
    FollowParams p;
    p.approach_offset_limit = limit;
    return sanitize(p);
}
}  // namespace

TEST(ApproachShare, DefaultIsZeroAndSanitizeKeepsIt) {
    EXPECT_DOUBLE_EQ(FollowParams{}.approach_offset_limit, 0.0);
    EXPECT_DOUBLE_EQ(kDefaultApproachOffsetLimit, 0.0);
    EXPECT_DOUBLE_EQ(sanitize(FollowParams{}).approach_offset_limit, 0.0);
}

TEST(ApproachShare, FullInsideAndExactlyAtTheDeadbandForAnyLimit) {
    for (double limit : {0.0, 0.1, 0.5, 1.0}) {
        const FollowParams p = limitParams(limit);
        EXPECT_DOUBLE_EQ(approachShare(0.0, p), 1.0);
        EXPECT_DOUBLE_EQ(approachShare(kTargetCenterDeadband * 0.5, p), 1.0);
        EXPECT_DOUBLE_EQ(approachShare(kTargetCenterDeadband, p), 1.0);
    }
}

TEST(ApproachShare, ZeroOutsideTheDeadbandWhenTheLimitIsZero) {
    const FollowParams p = limitParams(0.0);
    for (double offset : {kTargetCenterDeadband + 1e-9, 0.05, 0.25, 0.5, 1.0}) {
        EXPECT_DOUBLE_EQ(approachShare(offset, p), 0.0) << offset;
    }
}

TEST(ApproachShare, FadesLinearlyToZeroAtTheLimit) {
    const FollowParams p = limitParams(0.5);
    EXPECT_NEAR(approachShare(0.25, p), 0.5, 1e-12);
    EXPECT_NEAR(approachShare(0.125, p), 0.75, 1e-12);
    EXPECT_NEAR(approachShare(0.375, p), 0.25, 1e-12);
    EXPECT_DOUBLE_EQ(approachShare(0.5, p), 0.0);
    EXPECT_DOUBLE_EQ(approachShare(0.75, p), 0.0);
    EXPECT_DOUBLE_EQ(approachShare(1.0, p), 0.0);
}

TEST(ApproachShare, AlwaysWithinZeroAndOneAndNeverIncreasesWithOffset) {
    for (double limit : {0.0, 0.02, 0.05, 0.5, 1.0}) {
        const FollowParams p = limitParams(limit);
        double previous = 1.0;
        for (int i = 0; i <= 200; ++i) {
            const double s = approachShare(i / 200.0, p);
            EXPECT_GE(s, 0.0);
            EXPECT_LE(s, 1.0);
            EXPECT_LE(s, previous + 1e-12);
            previous = s;
        }
    }
    // A limit inside the deadband still gives a non-negative share just outside it.
    EXPECT_DOUBLE_EQ(approachShare(0.04, limitParams(0.02)), 0.0);
}

TEST(ApproachShare, SanitizeClampsTheLimit) {
    FollowParams p;
    p.approach_offset_limit = -3.0;
    EXPECT_DOUBLE_EQ(sanitize(p).approach_offset_limit, 0.0);
    p.approach_offset_limit = 99.0;
    EXPECT_DOUBLE_EQ(sanitize(p).approach_offset_limit, kApproachOffsetLimitCeiling);
    EXPECT_DOUBLE_EQ(kApproachOffsetLimitCeiling, 1.0);
    p.approach_offset_limit = std::numeric_limits<double>::quiet_NaN();
    EXPECT_DOUBLE_EQ(sanitize(p).approach_offset_limit, kDefaultApproachOffsetLimit);
    p.approach_offset_limit = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(sanitize(p).approach_offset_limit, kDefaultApproachOffsetLimit);
    p.approach_offset_limit = 0.5;
    EXPECT_DOUBLE_EQ(sanitize(p).approach_offset_limit, 0.5);
}

TEST(ApproachFollow, LimitZeroKeepsTheLegacyTurnInPlaceBehaviour) {
    const FollowParams p = limitParams(0.0);
    for (double offset : {-1.0, -0.5, -0.05, 0.05, 0.5, 1.0}) {
        const VelocityCommand c = computeFollowCommand(pixelAt(offset), 7.0, camera(), p);
        EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0) << offset;
        EXPECT_DOUBLE_EQ(c.right_m_s, 0.0);
        EXPECT_NE(c.yawspeed_deg_s, 0.0);
    }
    // Centred: moves as before.
    EXPECT_NEAR(computeFollowCommand(960.0, 7.0, camera(), p).forward_m_s, 0.35, 1e-12);
}

TEST(ApproachFollow, OffCentreTargetGetsYawAndAScaledForwardSpeed) {
    const FollowParams p = limitParams(0.5);
    const double centred = computeFollowCommand(960.0, 7.0, camera(), p).forward_m_s;
    ASSERT_NEAR(centred, 0.35, 1e-12);
    const VelocityCommand c = computeFollowCommand(pixelAt(0.25), 7.0, camera(), p);
    EXPECT_NEAR(c.forward_m_s, 0.5 * centred, 1e-12);
    EXPECT_NEAR(c.yawspeed_deg_s, 0.25 * p.yaw_gain * p.max_yaw_rate_deg_s, 1e-9);
    EXPECT_DOUBLE_EQ(c.right_m_s, 0.0);
    for (double offset : {0.1, 0.2, 0.3, 0.4}) {
        const VelocityCommand s = computeFollowCommand(pixelAt(offset), 7.0, camera(), p);
        EXPECT_NEAR(s.forward_m_s, approachShare(offset, p) * centred, 1e-12) << offset;
        EXPECT_GT(s.yawspeed_deg_s, 0.0);
    }
}

TEST(ApproachFollow, ForwardIsZeroAtAndBeyondTheLimitButYawContinues) {
    const FollowParams p = limitParams(0.5);
    for (double offset : {0.5, 0.75, 1.0}) {
        const VelocityCommand c = computeFollowCommand(pixelAt(offset), 9.0, camera(), p);
        EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0) << offset;
        EXPECT_GT(c.yawspeed_deg_s, 0.0);
    }
}

TEST(ApproachFollow, LeftAndRightAreMirrorImages) {
    const FollowParams p = limitParams(0.5);
    for (double offset : {0.05, 0.2, 0.4, 0.6}) {
        const VelocityCommand r = computeFollowCommand(pixelAt(offset), 8.0, camera(), p);
        const VelocityCommand l = computeFollowCommand(pixelAt(-offset), 8.0, camera(), p);
        EXPECT_NEAR(r.forward_m_s, l.forward_m_s, 1e-12);
        EXPECT_NEAR(r.yawspeed_deg_s, -l.yawspeed_deg_s, 1e-12);
        EXPECT_GT(r.yawspeed_deg_s, 0.0);
    }
}

TEST(ApproachFollow, RetreatWhenTooCloseIsScaledToo) {
    const FollowParams p = limitParams(0.5);
    const double centred = computeFollowCommand(960.0, 4.0, camera(), p).forward_m_s;
    ASSERT_LT(centred, 0.0);
    const VelocityCommand c = computeFollowCommand(pixelAt(0.25), 4.0, camera(), p);
    EXPECT_NEAR(c.forward_m_s, 0.5 * centred, 1e-12);
    EXPECT_DOUBLE_EQ(computeFollowCommand(pixelAt(0.5), 4.0, camera(), p).forward_m_s, 0.0);
}

TEST(ApproachFollow, InsideTheDistanceHoldDeadbandForwardStaysZero) {
    const FollowParams p = limitParams(0.5);
    for (double offset : {0.0, 0.1, 0.25}) {
        for (double d : {5.8, 6.0, 6.2, 6.0 + kDistanceHoldDeadbandM}) {
            EXPECT_DOUBLE_EQ(computeFollowCommand(pixelAt(offset), d, camera(), p).forward_m_s,
                             0.0) << offset << " " << d;
        }
    }
}

TEST(ApproachFollow, NoDistanceMeansYawOnly) {
    const FollowParams p = limitParams(0.5);
    const VelocityCommand c = computeFollowCommand(pixelAt(0.25), std::nullopt, camera(), p);
    EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0);
    EXPECT_DOUBLE_EQ(c.right_m_s, 0.0);
    EXPECT_GT(c.yawspeed_deg_s, 0.0);
}

TEST(ApproachFollow, CentredPixelNoiseStillGivesNoYaw) {
    const FollowParams p = limitParams(0.5);
    const VelocityCommand c =
        computeFollowCommand(pixelAt(kTargetCenterDeadband), 7.0, camera(), p);
    EXPECT_DOUBLE_EQ(c.yawspeed_deg_s, 0.0);
    EXPECT_NEAR(c.forward_m_s, 0.35, 1e-12);
}

TEST(ApproachFollow, SpeedNeverExceedsTheForwardLimitOrTheStoppingCap) {
    FollowParams raw;
    raw.approach_offset_limit = 1.0;
    raw.forward_gain = 2.0;
    raw.max_forward_m_s = 3.0;
    raw.safe_distance_m = 4.0;
    raw.min_distance_m = 4.0;
    raw.max_forward_accel_m_s2 = 2.0;
    const FollowParams p = sanitize(raw);
    for (double limit : {0.0, 0.3, 0.5, 1.0}) {
        FollowParams q = p;
        q.approach_offset_limit = limit;
        for (int i = -20; i <= 20; ++i) {
            for (double d : {4.0, 4.5, 5.0, 6.0, 9.0}) {
                const VelocityCommand c =
                    computeFollowCommand(pixelAt(i / 20.0), d, camera(), q);
                const double dc = clamp(d, q.min_distance_m, q.max_distance_m);
                EXPECT_LE(c.forward_m_s, q.max_forward_m_s + 1e-12);
                EXPECT_GE(c.forward_m_s, -q.max_forward_m_s - 1e-12);
                EXPECT_LE(c.forward_m_s, stoppingSpeedCap(dc, q) + 1e-12)
                    << limit << " " << i << " " << d;
            }
        }
    }
    // The cap really bites: 0.5 m of room allows ~0.73 m/s although the gain asks for 1 m/s.
    FollowParams q = p;
    q.approach_offset_limit = 0.5;
    const VelocityCommand c = computeFollowCommand(960.0, 4.5, camera(), q);
    EXPECT_NEAR(c.forward_m_s, stoppingSpeedCap(4.5, q), 1e-12);
    EXPECT_LT(stoppingSpeedCap(4.5, q), 1.0);
}

// ---------- arrival braking (hold_brake_accel_m_s2, holdArrivalSpeedCap) ----------

namespace {

FollowParams brakeParams(double brake_accel, double safe_m = 10.0) {
    FollowParams p;
    p.safe_distance_m = safe_m;
    p.max_distance_m = 30.0;
    p.max_forward_m_s = 6.5;
    p.forward_gain = 0.8;
    p.max_forward_accel_m_s2 = 2.0;
    p.command_smoothing_s = 0.1;
    p.hold_brake_accel_m_s2 = brake_accel;
    return sanitize(p);
}

double holdCapFormula(double distance_m, const FollowParams& p) {
    const double a = p.hold_brake_accel_m_s2;
    const double room = std::max(0.0, distance_m - p.safe_distance_m);
    const double t = kStopReactionS;
    return std::min(p.max_forward_m_s, a * (-t + std::sqrt(t * t + 2.0 * room / a)));
}

}  // namespace

TEST(HoldBrake, IsOffByDefault) {
    EXPECT_DOUBLE_EQ(kDefaultHoldBrakeAccelMps2, 0.0);
    EXPECT_DOUBLE_EQ(FollowParams{}.hold_brake_accel_m_s2, 0.0);
    EXPECT_DOUBLE_EQ(sanitize(FollowParams{}).hold_brake_accel_m_s2, 0.0);
}

TEST(HoldBrake, SanitizeClampsToZeroAndTheAccelCeiling) {
    FollowParams p;
    p.hold_brake_accel_m_s2 = -1.0;
    EXPECT_DOUBLE_EQ(sanitize(p).hold_brake_accel_m_s2, 0.0);
    p.hold_brake_accel_m_s2 = 99.0;
    EXPECT_DOUBLE_EQ(sanitize(p).hold_brake_accel_m_s2, kForwardAccelCeilingMps2);
    p.hold_brake_accel_m_s2 = std::numeric_limits<double>::quiet_NaN();
    EXPECT_DOUBLE_EQ(sanitize(p).hold_brake_accel_m_s2, kDefaultHoldBrakeAccelMps2);
    p.hold_brake_accel_m_s2 = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(sanitize(p).hold_brake_accel_m_s2, kDefaultHoldBrakeAccelMps2);
    p.hold_brake_accel_m_s2 = 1.5;
    EXPECT_DOUBLE_EQ(sanitize(p).hold_brake_accel_m_s2, 1.5);
}

TEST(HoldBrake, CapIsMaxForwardWhenOff) {
    const FollowParams p = brakeParams(0.0);
    for (double d : {0.0, 5.0, 10.0, 12.0, 30.0}) {
        EXPECT_DOUBLE_EQ(holdArrivalSpeedCap(d, p), p.max_forward_m_s) << d;
    }
}

TEST(HoldBrake, CapIsMaxForwardForANonFiniteDistance) {
    const FollowParams p = brakeParams(1.5);
    EXPECT_DOUBLE_EQ(holdArrivalSpeedCap(std::numeric_limits<double>::quiet_NaN(), p),
                     p.max_forward_m_s);
    EXPECT_DOUBLE_EQ(holdArrivalSpeedCap(std::numeric_limits<double>::infinity(), p),
                     p.max_forward_m_s);
    EXPECT_DOUBLE_EQ(holdArrivalSpeedCap(-std::numeric_limits<double>::infinity(), p),
                     p.max_forward_m_s);
}

TEST(HoldBrake, CapIsZeroAtAndInsideTheSafeDistance) {
    const FollowParams p = brakeParams(1.5);
    EXPECT_NEAR(holdArrivalSpeedCap(p.safe_distance_m, p), 0.0, 1e-12);
    EXPECT_NEAR(holdArrivalSpeedCap(p.safe_distance_m - 0.01, p), 0.0, 1e-12);
    EXPECT_NEAR(holdArrivalSpeedCap(p.safe_distance_m - 5.0, p), 0.0, 1e-12);
    EXPECT_NEAR(holdArrivalSpeedCap(0.0, p), 0.0, 1e-12);
    EXPECT_NEAR(holdArrivalSpeedCap(-3.0, p), 0.0, 1e-12);
}

TEST(HoldBrake, CapMatchesTheFormulaAtSeveralDistances) {
    const FollowParams p = brakeParams(1.5);
    for (double d : {10.1, 10.5, 11.0, 12.0, 14.0, 17.0, 20.0, 25.0, 30.0}) {
        EXPECT_NEAR(holdArrivalSpeedCap(d, p), holdCapFormula(d, p), 1e-12) << d;
    }
    // Hand-computed: room 2 m, a 1.5, t 0.5 -> 1.5 * (-0.5 + sqrt(0.25 + 8/3)).
    EXPECT_NEAR(holdArrivalSpeedCap(12.0, p), 1.5 * (-0.5 + std::sqrt(0.25 + 4.0 / 1.5)), 1e-12);
}

TEST(HoldBrake, CapIsMonotonicNonDecreasingInDistance) {
    const FollowParams p = brakeParams(1.5);
    double prev = holdArrivalSpeedCap(0.0, p);
    for (double d = 0.0; d <= 40.0; d += 0.05) {
        const double v = holdArrivalSpeedCap(d, p);
        EXPECT_GE(v, prev - 1e-12) << d;
        prev = v;
    }
}

TEST(HoldBrake, CapNeverExceedsMaxForwardAndSaturatesFarAway) {
    for (double a : {0.1, 0.5, 1.5, 3.0, 5.0}) {
        const FollowParams p = brakeParams(a);
        for (double d = 0.0; d <= 100.0; d += 0.5) {
            const double v = holdArrivalSpeedCap(d, p);
            EXPECT_LE(v, p.max_forward_m_s) << a << " " << d;
            EXPECT_GE(v, 0.0) << a << " " << d;
        }
        EXPECT_DOUBLE_EQ(holdArrivalSpeedCap(1000.0, p), p.max_forward_m_s);
    }
}

TEST(HoldBrake, CappedSpeedCanStopWithinTheRoomAfterTheReactionTime) {
    for (double a : {0.2, 0.5, 1.0, 1.5, 2.0, 3.5, 5.0}) {
        const FollowParams p = brakeParams(a);
        for (double d = p.safe_distance_m; d <= 30.0; d += 0.1) {
            const double v = holdArrivalSpeedCap(d, p);
            const double room = d - p.safe_distance_m;
            EXPECT_LE(v * kStopReactionS + v * v / (2.0 * a), room + 1e-9) << a << " " << d;
        }
    }
}

TEST(HoldBrake, CapApproachUnchangedWithDefaultParams) {
    const FollowParams p = sanitize(FollowParams{});
    for (double d : {0.0, 4.0, 4.5, 6.0, 9.0, 20.0}) {
        for (double v : {-0.7, 0.0, 0.1, 0.4, 0.7}) {
            const double old_value = v > 0.0 ? std::min(v, stoppingSpeedCap(d, p)) : v;
            EXPECT_DOUBLE_EQ(capApproach(v, d, p), old_value) << d << " " << v;
        }
    }
}

TEST(HoldBrake, CapApproachIsBelowBothCapsWhenOn) {
    const FollowParams p = brakeParams(1.5);
    for (double d = 4.0; d <= 30.0; d += 0.25) {
        const double out = capApproach(p.max_forward_m_s, d, p);
        EXPECT_LE(out, stoppingSpeedCap(d, p) + 1e-12) << d;
        EXPECT_LE(out, holdArrivalSpeedCap(d, p) + 1e-12) << d;
        EXPECT_NEAR(out, std::min(stoppingSpeedCap(d, p), holdArrivalSpeedCap(d, p)), 1e-12);
        // A smaller wanted speed passes unchanged when it is under both caps.
        const double low = 0.5 * out;
        EXPECT_DOUBLE_EQ(capApproach(low, d, p), low);
    }
}

TEST(HoldBrake, CapApproachLeavesRetreatSpeedsUntouched) {
    const FollowParams p = brakeParams(1.5);
    for (double d : {0.0, 4.0, 9.0, 10.0, 20.0}) {
        for (double v : {-6.5, -2.0, -0.1, 0.0}) {
            EXPECT_DOUBLE_EQ(capApproach(v, d, p), v) << d << " " << v;
        }
    }
}

TEST(HoldBrake, FollowForwardNeverExceedsTheArrivalCap) {
    const FollowParams p = brakeParams(1.5);
    bool capped_somewhere = false;
    for (double d = 4.0; d <= 30.0; d += 0.1) {
        const VelocityCommand c = computeFollowCommand(960.0, d, camera(), p);
        EXPECT_LE(c.forward_m_s, holdArrivalSpeedCap(d, p) + 1e-12) << d;
        EXPECT_LE(c.forward_m_s, stoppingSpeedCap(d, p) + 1e-12) << d;
        const double plain = std::clamp((d - p.safe_distance_m) * p.forward_gain,
                                        -p.max_forward_m_s, p.max_forward_m_s);
        if (d > p.safe_distance_m + kDistanceHoldDeadbandM &&
            c.forward_m_s < plain - 1e-9) {
            capped_somewhere = true;
        }
    }
    EXPECT_TRUE(capped_somewhere);
}

TEST(HoldBrake, FollowForwardIsStillZeroInsideTheDistanceDeadband) {
    const FollowParams p = brakeParams(1.5);
    for (double off : {-0.29, -0.1, 0.0, 0.1, 0.29}) {
        const VelocityCommand c = computeFollowCommand(960.0, p.safe_distance_m + off, camera(), p);
        EXPECT_DOUBLE_EQ(c.forward_m_s, 0.0) << off;
    }
}

TEST(HoldBrake, FollowRetreatIsUnchangedByTheCap) {
    const FollowParams on = brakeParams(1.5);
    const FollowParams off = brakeParams(0.0);
    for (double d : {4.0, 5.0, 7.0, 9.5}) {
        const VelocityCommand a = computeFollowCommand(960.0, d, camera(), on);
        const VelocityCommand b = computeFollowCommand(960.0, d, camera(), off);
        EXPECT_LT(a.forward_m_s, 0.0) << d;
        EXPECT_DOUBLE_EQ(a.forward_m_s, b.forward_m_s) << d;
    }
}

TEST(HoldBrake, OrbitForwardNeverExceedsTheArrivalCap) {
    const FollowParams p = brakeParams(1.5);
    const OrbitParams o = sanitize(OrbitParams{});
    for (double d = 4.0; d <= 30.0; d += 0.1) {
        OrbitState state;
        const VelocityCommand c = computeOrbitCommand(960.0, d, camera(), p, o, state, 0.05);
        EXPECT_LE(c.forward_m_s, holdArrivalSpeedCap(d, p) + 1e-12) << d;
        EXPECT_LE(c.forward_m_s, stoppingSpeedCap(d, p) + 1e-12) << d;
    }
    OrbitState state;
    const VelocityCommand at = computeOrbitCommand(960.0, p.safe_distance_m, camera(), p, o,
                                                   state, 0.05);
    EXPECT_NEAR(at.forward_m_s, 0.0, 1e-12);
}

// ---------- closed loop: arriving fast at the hold distance ----------

namespace {

struct ArrivalResult {
    double min_distance_m;
    double final_distance_m;
    double max_speed_m_s;
};

// Point-mass drone closing on a stationary person. Starts at 20 m moving at 2 m/s (a handover in
// flight). The controller runs every 50 ms, its limited command reaches the vehicle after 0.3 s.
ArrivalResult simulateArrival(double brake_accel) {
    FollowParams p;
    p.safe_distance_m = 10.0;
    p.max_distance_m = 30.0;
    p.max_forward_m_s = 6.5;
    p.forward_gain = 0.8;
    p.max_forward_accel_m_s2 = 2.0;
    p.command_smoothing_s = 0.1;
    p.hold_brake_accel_m_s2 = brake_accel;
    p = sanitize(p);

    constexpr double kDt = 0.05;
    constexpr double kDelayS = 0.3;
    constexpr double kEndS = 90.0;
    constexpr double kStartSpeed = 2.0;
    const size_t delay_steps = static_cast<size_t>(std::lround(kDelayS / kDt));

    CommandLimiter limiter;
    VelocityCommand start;
    start.forward_m_s = kStartSpeed;
    (void)limiter.apply(start, p, 0.0);  // dt 0: start from the current speed instead of rest
    std::vector<double> in_flight(delay_steps, kStartSpeed);  // commands not yet applied
    size_t head = 0;

    double distance = 20.0;
    ArrivalResult r{distance, distance, 0.0};
    for (double time = 0.0; time < kEndS; time += kDt) {
        const VelocityCommand wanted = computeFollowCommand(960.0, distance, camera(), p);
        const VelocityCommand sent = limiter.apply(wanted, p, kDt);
        const double speed = in_flight[head];  // what was sent kDelayS ago
        in_flight[head] = sent.forward_m_s;
        head = (head + 1) % in_flight.size();
        distance -= speed * kDt;
        r.min_distance_m = std::min(r.min_distance_m, distance);
        r.max_speed_m_s = std::max(r.max_speed_m_s, speed);
    }
    r.final_distance_m = distance;
    return r;
}

}  // namespace

TEST(HoldBrakeClosedLoop, CappedArrivalOvershootsByLessThanOneMetreAndSettles) {
    const ArrivalResult on = simulateArrival(1.5);
    RecordProperty("min_distance_capped_m", std::to_string(on.min_distance_m));
    RecordProperty("final_distance_capped_m", std::to_string(on.final_distance_m));
    std::cout << "[ numbers  ] cap on : min " << on.min_distance_m << " m, final "
              << on.final_distance_m << " m, peak speed " << on.max_speed_m_s << " m/s\n";
    EXPECT_GE(on.min_distance_m, 9.0);
    EXPECT_NEAR(on.final_distance_m, 10.0, 0.5);
}

TEST(HoldBrakeClosedLoop, CapOvershootsNoMoreThanWithoutIt) {
    const ArrivalResult on = simulateArrival(1.5);
    const ArrivalResult off = simulateArrival(0.0);
    std::cout << "[ numbers  ] cap off: min " << off.min_distance_m << " m, final "
              << off.final_distance_m << " m, peak speed " << off.max_speed_m_s << " m/s\n";
    EXPECT_GE(on.min_distance_m, off.min_distance_m);
}
