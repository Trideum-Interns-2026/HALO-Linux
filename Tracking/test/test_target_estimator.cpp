#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "tracking/target_estimator.hpp"

TEST(TargetEstimator, ProjectsCenteredPersonUsingPx4NedAttitude) {
    const tracking::DetectionBox detection{0.9, 270.0, 190.0, 370.0, 290.0};
    const tracking::CameraIntrinsics camera{500.0, 500.0, 320.0, 240.0};
    const tracking::GeodeticPosition drone{0.0, 0.0, 100.0};
    const std::array<double, 3> drone_error{0.3, 0.3, 0.3};
    const tracking::Quaternion identity{1.0, 0.0, 0.0, 0.0};

    const auto estimate = tracking::estimateTarget(
        detection, camera, drone, drone_error, identity,
        1.75, 0.15, 2.0, 0.0, 0.0, 0.0, 0.5);

    EXPECT_NEAR(estimate.range_m, 8.75, 1e-12);
    EXPECT_GT(estimate.position.latitude_deg, drone.latitude_deg);
    EXPECT_NEAR(estimate.position.longitude_deg, drone.longitude_deg, 1e-8);
    EXPECT_NEAR(estimate.position.altitude_m, drone.altitude_m, 1e-4);
    EXPECT_GT(estimate.error_ecef_3sigma_m[0], 0.0);
    EXPECT_GT(estimate.error_ecef_3sigma_m[1], 0.0);
    EXPECT_GT(estimate.error_ecef_3sigma_m[2], 0.0);
}

TEST(TargetEstimator, DownwardCameraMountEstimatesTargetBelowTheDrone) {
    const tracking::DetectionBox detection{0.9, 270.0, 190.0, 370.0, 290.0};
    const tracking::CameraIntrinsics camera{500.0, 500.0, 320.0, 240.0};
    const tracking::GeodeticPosition drone{0.0, 0.0, 100.0};
    const std::array<double, 3> drone_error{0.3, 0.3, 0.3};
    const tracking::Quaternion identity{1.0, 0.0, 0.0, 0.0};

    const auto estimate = tracking::estimateTarget(
        detection, camera, drone, drone_error, identity,
        1.75, 0.15, 2.0, 0.0, -15.0 * tracking::kPi / 180.0, 0.0, 0.5);

    EXPECT_LT(estimate.position.altitude_m, drone.altitude_m);
}

TEST(TargetEstimator, RejectsInvalidAndLowConfidenceBoxes) {
    const tracking::CameraIntrinsics camera{500.0, 500.0, 320.0, 240.0};
    const tracking::GeodeticPosition drone{34.7, -86.6, 200.0};
    const std::array<double, 3> error{1.0, 1.0, 1.0};
    const tracking::Quaternion identity{1.0, 0.0, 0.0, 0.0};
    EXPECT_THROW(
        tracking::estimateTarget(
            {0.4, 270.0, 190.0, 370.0, 290.0}, camera, drone, error,
            identity, 1.75, 0.15, 2.0, 0.0, 0.0, 0.0, 0.5),
        std::invalid_argument);
    EXPECT_THROW(
        tracking::estimateTarget(
            {0.9, 270.0, 290.0, 370.0, 190.0}, camera, drone, error,
            identity, 1.75, 0.15, 2.0, 0.0, 0.0, 0.0, 0.5),
        std::invalid_argument);
}

TEST(TargetEstimator, RotatesPx4NedVectorToEast) {
    const tracking::Quaternion yaw_ninety_degrees{
        std::sqrt(0.5), 0.0, 0.0, std::sqrt(0.5)};
    const auto east = tracking::nedToEnu(
        tracking::rotate(yaw_ninety_degrees, {1.0, 0.0, 0.0}));
    EXPECT_NEAR(east[0], 1.0, 1e-12);
    EXPECT_NEAR(east[1], 0.0, 1e-12);
}

struct EdgeCase {
    double y_min;
    double y_max;
    double height;
    double margin;
    bool clipped;
};

class FrameEdgeTest : public ::testing::TestWithParam<EdgeCase> {};

TEST_P(FrameEdgeTest, MatchesExpected) {
    const auto c = GetParam();
    EXPECT_EQ(
        tracking::boxTouchesVerticalFrameEdge(c.y_min, c.y_max, c.height, c.margin), c.clipped);
}

static const double kNaN = std::numeric_limits<double>::quiet_NaN();
static const double kInf = std::numeric_limits<double>::infinity();

INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, FrameEdgeTest,
    ::testing::Values(
        EdgeCase{190.0, 290.0, 480.0, 2.0, false},   // mid-frame
        EdgeCase{2.0, 290.0, 480.0, 2.0, true},      // top exactly at margin
        EdgeCase{2.5, 290.0, 480.0, 2.0, false},     // top just inside
        EdgeCase{1.0, 290.0, 480.0, 2.0, true},      // top beyond margin
        EdgeCase{190.0, 478.0, 480.0, 2.0, true},    // bottom exactly at margin
        EdgeCase{190.0, 477.5, 480.0, 2.0, false},   // bottom just inside
        EdgeCase{190.0, 480.0, 480.0, 2.0, true},    // bottom at image edge
        EdgeCase{0.0, 290.0, 480.0, 0.0, true},      // margin 0, top at edge
        EdgeCase{190.0, 480.0, 480.0, 0.0, true},    // margin 0, bottom at edge
        EdgeCase{0.5, 479.5, 480.0, 0.0, false},     // margin 0, just inside
        EdgeCase{0.0, 480.0, 0.0, 2.0, false},       // unknown height 0
        EdgeCase{0.0, 480.0, -5.0, 2.0, false},      // negative height
        EdgeCase{0.0, 480.0, kNaN, 2.0, false},      // NaN height
        EdgeCase{0.0, 480.0, kInf, 2.0, false},      // infinite height
        EdgeCase{kNaN, 290.0, 480.0, 2.0, true},     // non-finite box
        EdgeCase{190.0, kNaN, 480.0, 2.0, true},
        EdgeCase{190.0, kInf, 480.0, 2.0, true},
        EdgeCase{-kInf, 290.0, 480.0, 2.0, true}));

TEST(TargetEstimator, SanitizesFrameEdgeMargin) {
    EXPECT_DOUBLE_EQ(tracking::sanitizeFrameEdgeMargin(2.0), 2.0);
    EXPECT_DOUBLE_EQ(tracking::sanitizeFrameEdgeMargin(0.0), 0.0);
    EXPECT_DOUBLE_EQ(tracking::sanitizeFrameEdgeMargin(-3.0), 0.0);
    EXPECT_DOUBLE_EQ(
        tracking::sanitizeFrameEdgeMargin(1e9), tracking::kMaxFrameEdgeMarginPx);
    EXPECT_DOUBLE_EQ(
        tracking::sanitizeFrameEdgeMargin(kNaN), tracking::kDefaultFrameEdgeMarginPx);
    EXPECT_DOUBLE_EQ(
        tracking::sanitizeFrameEdgeMargin(kInf), tracking::kDefaultFrameEdgeMarginPx);
}

namespace {

constexpr double kDeg = tracking::kPi / 180.0;

double ecefDistance(
    const tracking::GeodeticPosition& a, const tracking::GeodeticPosition& b) {
    const auto pa = tracking::geodeticToEcef(a);
    const auto pb = tracking::geodeticToEcef(b);
    return std::sqrt(
        std::pow(pa[0] - pb[0], 2.0) + std::pow(pa[1] - pb[1], 2.0) +
        std::pow(pa[2] - pb[2], 2.0));
}

// Two unit quaternions are the same rotation when their dot product is +-1.
double quaternionAgreement(const tracking::Quaternion& a, const tracking::Quaternion& b) {
    return std::abs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
}

void expectSameRotation(const tracking::Quaternion& a, const tracking::Quaternion& b) {
    const std::array<std::array<double, 3>, 3> axes{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    for (const auto& axis : axes) {
        const auto ra = tracking::rotate(a, axis);
        const auto rb = tracking::rotate(b, axis);
        for (std::size_t i = 0; i < 3; ++i) {
            EXPECT_NEAR(ra[i], rb[i], 1e-12);
        }
    }
}

}  // namespace

struct YawFlagCase {
    std::uint16_t flags;
    bool earth_frame;
};

class GimbalYawFrameTest : public ::testing::TestWithParam<YawFlagCase> {};

TEST_P(GimbalYawFrameTest, MatchesExpected) {
    EXPECT_EQ(tracking::gimbalYawInEarthFrame(GetParam().flags), GetParam().earth_frame);
}

// Every combination of lock (16), vehicle frame (32) and earth frame (64), with and without
// unrelated bits (retract 1, neutral 2, roll lock 4, pitch lock 8, and a high bit).
INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, GimbalYawFrameTest,
    ::testing::Values(
        YawFlagCase{0, false},                // none: follows the vehicle
        YawFlagCase{16, true},                // lock only: from north (older rule)
        YawFlagCase{32, false},               // vehicle frame only
        YawFlagCase{48, false},               // vehicle frame beats lock
        YawFlagCase{64, true},                // earth frame only
        YawFlagCase{80, true},                // earth + lock
        YawFlagCase{96, true},                // earth beats vehicle
        YawFlagCase{112, true},               // all three: earth wins
        YawFlagCase{1 | 2 | 4 | 8, false},    // unrelated bits only
        YawFlagCase{1 | 2 | 4 | 8 | 16, true},
        YawFlagCase{1 | 2 | 4 | 8 | 32, false},
        YawFlagCase{1 | 2 | 4 | 8 | 48, false},
        YawFlagCase{1 | 2 | 4 | 8 | 64, true},
        YawFlagCase{1 | 2 | 4 | 8 | 112, true},
        YawFlagCase{0x8000, false},
        YawFlagCase{0x8000 | 16, true},
        YawFlagCase{0x8000 | 32, false},
        YawFlagCase{0xFFFF, true}));

TEST(TargetEstimator, GimbalFlagValuesMatchMavlink) {
    EXPECT_EQ(tracking::kGimbalFlagRetract, 1);
    EXPECT_EQ(tracking::kGimbalFlagYawLock, 16);
    EXPECT_EQ(tracking::kGimbalFlagYawInVehicleFrame, 32);
    EXPECT_EQ(tracking::kGimbalFlagYawInEarthFrame, 64);
}

TEST(TargetEstimator, GimbalRetractedOnlyWhenRetractBitSet) {
    EXPECT_FALSE(tracking::gimbalRetracted(0));
    EXPECT_TRUE(tracking::gimbalRetracted(1));
    EXPECT_TRUE(tracking::gimbalRetracted(1 | 16 | 64));
    EXPECT_TRUE(tracking::gimbalRetracted(0xFFFF));
    EXPECT_FALSE(tracking::gimbalRetracted(2 | 4 | 8 | 16 | 32 | 64));
    EXPECT_FALSE(tracking::gimbalRetracted(0xFFFE));
}

TEST(TargetEstimator, NormalizedGivesUnitQuaternionAndKeepsDirection) {
    const auto q = tracking::normalized({2.0, 0.0, 0.0, 0.0});
    EXPECT_DOUBLE_EQ(q.w, 1.0);
    EXPECT_DOUBLE_EQ(q.x, 0.0);
    const auto scaled = tracking::normalized({3.0, -4.0, 0.0, 0.0});
    EXPECT_NEAR(scaled.w, 0.6, 1e-15);
    EXPECT_NEAR(scaled.x, -0.8, 1e-15);
    const auto unit = tracking::eulerQuaternion(0.1, 0.2, 0.3);
    const auto again = tracking::normalized(
        {unit.w * 7.0, unit.x * 7.0, unit.y * 7.0, unit.z * 7.0});
    EXPECT_NEAR(again.w, unit.w, 1e-12);
    EXPECT_NEAR(again.x, unit.x, 1e-12);
    EXPECT_NEAR(again.y, unit.y, 1e-12);
    EXPECT_NEAR(again.z, unit.z, 1e-12);
}

TEST(TargetEstimator, NormalizedThrowsOnZeroAndNonFinite) {
    EXPECT_THROW(tracking::normalized({0.0, 0.0, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(tracking::normalized({kNaN, 0.0, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(tracking::normalized({1.0, 0.0, kNaN, 0.0}), std::invalid_argument);
    EXPECT_THROW(tracking::normalized({kInf, 0.0, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(tracking::normalized({1.0, 0.0, 0.0, -kInf}), std::invalid_argument);
}

TEST(TargetEstimator, MultiplyIdentityLeavesQuaternionUnchanged) {
    const tracking::Quaternion identity{1.0, 0.0, 0.0, 0.0};
    const auto q = tracking::eulerQuaternion(0.3, -0.4, 1.2);
    for (const auto& product : {tracking::multiply(identity, q), tracking::multiply(q, identity)}) {
        EXPECT_NEAR(product.w, q.w, 1e-15);
        EXPECT_NEAR(product.x, q.x, 1e-15);
        EXPECT_NEAR(product.y, q.y, 1e-15);
        EXPECT_NEAR(product.z, q.z, 1e-15);
    }
}

TEST(TargetEstimator, MultiplyKnownProduct) {
    // i * j = k, j * k = i, k * i = j, i * i = -1.
    const tracking::Quaternion i{0.0, 1.0, 0.0, 0.0};
    const tracking::Quaternion j{0.0, 0.0, 1.0, 0.0};
    const tracking::Quaternion k{0.0, 0.0, 0.0, 1.0};
    const auto ij = tracking::multiply(i, j);
    EXPECT_DOUBLE_EQ(ij.w, 0.0);
    EXPECT_DOUBLE_EQ(ij.x, 0.0);
    EXPECT_DOUBLE_EQ(ij.y, 0.0);
    EXPECT_DOUBLE_EQ(ij.z, 1.0);
    const auto jk = tracking::multiply(j, k);
    EXPECT_DOUBLE_EQ(jk.x, 1.0);
    const auto ki = tracking::multiply(k, i);
    EXPECT_DOUBLE_EQ(ki.y, 1.0);
    EXPECT_DOUBLE_EQ(tracking::multiply(i, i).w, -1.0);
    // Two 90 degree yaws make a 180 degree yaw.
    const auto yaw90 = tracking::eulerQuaternion(0.0, 0.0, 90.0 * kDeg);
    const auto yaw180 = tracking::multiply(yaw90, yaw90);
    EXPECT_NEAR(yaw180.w, 0.0, 1e-15);
    EXPECT_NEAR(std::abs(yaw180.z), 1.0, 1e-15);
}

TEST(TargetEstimator, MultiplyIsNotCommutative) {
    const auto roll = tracking::eulerQuaternion(90.0 * kDeg, 0.0, 0.0);
    const auto yaw = tracking::eulerQuaternion(0.0, 0.0, 90.0 * kDeg);
    const auto a = tracking::multiply(roll, yaw);
    const auto b = tracking::multiply(yaw, roll);
    EXPECT_LT(quaternionAgreement(a, b), 0.99);
    const std::array<double, 3> forward{1.0, 0.0, 0.0};
    const auto va = tracking::rotate(a, forward);
    const auto vb = tracking::rotate(b, forward);
    EXPECT_GT(std::abs(va[0] - vb[0]) + std::abs(va[1] - vb[1]) + std::abs(va[2] - vb[2]), 0.5);
}

struct AttitudePair {
    tracking::Quaternion a;
    tracking::Quaternion b;
};

class MultiplyRotateTest : public ::testing::TestWithParam<AttitudePair> {};

TEST_P(MultiplyRotateTest, AgreesWithSuccessiveRotations) {
    const auto& p = GetParam();
    const auto product = tracking::multiply(p.a, p.b);
    for (const std::array<double, 3> v : {std::array<double, 3>{1.0, 0.0, 0.0},
             std::array<double, 3>{0.0, 1.0, 0.0}, std::array<double, 3>{0.3, -2.0, 5.0}}) {
        const auto direct = tracking::rotate(product, v);
        const auto stepwise = tracking::rotate(p.a, tracking::rotate(p.b, v));
        for (std::size_t i = 0; i < 3; ++i) {
            EXPECT_NEAR(direct[i], stepwise[i], 1e-12);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, MultiplyRotateTest,
    ::testing::Values(
        AttitudePair{tracking::eulerQuaternion(0.0, 0.0, 1.0),
                     tracking::eulerQuaternion(0.0, -0.3, 0.0)},
        AttitudePair{tracking::eulerQuaternion(0.4, 0.2, -2.0),
                     tracking::eulerQuaternion(-0.5, 0.6, 0.7)},
        AttitudePair{tracking::eulerQuaternion(0.0, 0.0, 0.0),
                     tracking::eulerQuaternion(1.0, 1.0, 1.0)},
        AttitudePair{tracking::eulerQuaternion(3.0, -1.0, 2.5),
                     tracking::eulerQuaternion(0.0, 0.0, 3.1)}));

class HeadingTest : public ::testing::TestWithParam<double> {};

TEST_P(HeadingTest, PureYawGivesThatHeading) {
    const double yaw = GetParam() * kDeg;
    EXPECT_NEAR(tracking::headingRad(tracking::eulerQuaternion(0.0, 0.0, yaw)), yaw, 1e-12);
}

TEST_P(HeadingTest, UnaffectedByScale) {
    const double yaw = GetParam() * kDeg;
    const auto q = tracking::eulerQuaternion(0.0, 0.0, yaw);
    EXPECT_NEAR(
        tracking::headingRad({q.w * 5.0, q.x * 5.0, q.y * 5.0, q.z * 5.0}), yaw, 1e-12);
    EXPECT_NEAR(
        tracking::headingRad({-q.w, -q.x, -q.y, -q.z}), yaw, 1e-12);
}

TEST_P(HeadingTest, IgnoresRollAndPitch) {
    const double yaw = GetParam() * kDeg;
    for (const double roll_deg : {-30.0, 0.0, 20.0}) {
        for (const double pitch_deg : {-25.0, 0.0, 30.0}) {
            const auto q = tracking::eulerQuaternion(roll_deg * kDeg, pitch_deg * kDeg, yaw);
            EXPECT_NEAR(tracking::headingRad(q), yaw, 1e-12);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, HeadingTest,
    ::testing::Values(0.0, 30.0, 90.0, -90.0, 135.0, -135.0, 179.0, -179.0, 179.99, -179.99));

TEST(TargetEstimator, HeadingNearPlusMinusPiStaysOnTheRightSide) {
    EXPECT_GT(tracking::headingRad(tracking::eulerQuaternion(0.0, 0.0, 179.0 * kDeg)), 3.0);
    EXPECT_LT(tracking::headingRad(tracking::eulerQuaternion(0.0, 0.0, -179.0 * kDeg)), -3.0);
}

TEST(TargetEstimator, HeadingThrowsOnInvalidQuaternion) {
    EXPECT_THROW(tracking::headingRad({0.0, 0.0, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(tracking::headingRad({kNaN, 0.0, 0.0, 0.0}), std::invalid_argument);
}

TEST(TargetEstimator, GimbalPlatformEarthFrameReturnsNormalisedGimbalWhateverTheVehicleDoes) {
    const auto gimbal = tracking::eulerQuaternion(0.1, -0.3, 2.0);
    const tracking::Quaternion scaled{
        gimbal.w * 4.0, gimbal.x * 4.0, gimbal.y * 4.0, gimbal.z * 4.0};
    for (const auto& vehicle : {tracking::Quaternion{1.0, 0.0, 0.0, 0.0},
             tracking::eulerQuaternion(0.4, -0.5, 1.0),
             tracking::eulerQuaternion(-0.5, 0.5, -3.0)}) {
        const auto platform = tracking::gimbalPlatformToNed(vehicle, scaled, true);
        EXPECT_NEAR(platform.w, gimbal.w, 1e-12);
        EXPECT_NEAR(platform.x, gimbal.x, 1e-12);
        EXPECT_NEAR(platform.y, gimbal.y, 1e-12);
        EXPECT_NEAR(platform.z, gimbal.z, 1e-12);
    }
}

struct Tilt {
    double roll_deg;
    double pitch_deg;
    double heading_deg;
};

class GimbalPlatformTiltTest : public ::testing::TestWithParam<Tilt> {};

TEST_P(GimbalPlatformTiltTest, IdentityGimbalGivesLevelPlatformAtVehicleHeading) {
    const auto& t = GetParam();
    const auto vehicle = tracking::eulerQuaternion(
        t.roll_deg * kDeg, t.pitch_deg * kDeg, t.heading_deg * kDeg);
    const auto platform = tracking::gimbalPlatformToNed(vehicle, {1.0, 0.0, 0.0, 0.0}, false);
    expectSameRotation(
        platform, tracking::eulerQuaternion(0.0, 0.0, t.heading_deg * kDeg));
    // The platform's forward axis stays horizontal.
    EXPECT_NEAR(tracking::rotate(platform, {1.0, 0.0, 0.0})[2], 0.0, 1e-12);
}

TEST_P(GimbalPlatformTiltTest, GimbalPitchIsAgainstTheHorizonNotTheVehicle) {
    const auto& t = GetParam();
    const auto vehicle = tracking::eulerQuaternion(
        t.roll_deg * kDeg, t.pitch_deg * kDeg, t.heading_deg * kDeg);
    const auto platform = tracking::gimbalPlatformToNed(
        vehicle, tracking::eulerQuaternion(0.0, -15.0 * kDeg, 0.0), false);
    expectSameRotation(
        platform, tracking::eulerQuaternion(0.0, -15.0 * kDeg, t.heading_deg * kDeg));
    // Forward points 15 degrees below the horizon whatever the vehicle's tilt.
    EXPECT_NEAR(tracking::rotate(platform, {1.0, 0.0, 0.0})[2], std::sin(15.0 * kDeg), 1e-12);
}

INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, GimbalPlatformTiltTest,
    ::testing::Values(
        Tilt{0.0, 0.0, 0.0}, Tilt{20.0, 0.0, 0.0}, Tilt{0.0, 25.0, 45.0},
        Tilt{20.0, 30.0, 90.0}, Tilt{-25.0, -30.0, -120.0}, Tilt{30.0, -20.0, 179.0},
        Tilt{-20.0, 20.0, -179.0}));

TEST(TargetEstimator, GimbalPlatformPitchMinus15AtHeading90) {
    const auto platform = tracking::gimbalPlatformToNed(
        tracking::eulerQuaternion(0.0, 0.0, 90.0 * kDeg),
        tracking::eulerQuaternion(0.0, -15.0 * kDeg, 0.0), false);
    const auto expected = tracking::eulerQuaternion(0.0, -15.0 * kDeg, 90.0 * kDeg);
    EXPECT_NEAR(quaternionAgreement(platform, expected), 1.0, 1e-12);
    expectSameRotation(platform, expected);
    // Forward points east and 15 degrees down in NED.
    const auto forward = tracking::rotate(platform, {1.0, 0.0, 0.0});
    EXPECT_NEAR(forward[0], 0.0, 1e-12);
    EXPECT_NEAR(forward[1], std::cos(15.0 * kDeg), 1e-12);
    EXPECT_NEAR(forward[2], std::sin(15.0 * kDeg), 1e-12);
}

TEST(TargetEstimator, GimbalPlatformRelativeYawAddsToVehicleHeading) {
    const auto platform = tracking::gimbalPlatformToNed(
        tracking::eulerQuaternion(0.2, 0.1, 30.0 * kDeg),
        tracking::eulerQuaternion(0.0, 0.0, 20.0 * kDeg), false);
    EXPECT_NEAR(tracking::headingRad(platform), 50.0 * kDeg, 1e-12);
}

TEST(TargetEstimator, GimbalPlatformThrowsOnInvalidGimbalQuaternion) {
    const tracking::Quaternion vehicle{1.0, 0.0, 0.0, 0.0};
    for (const bool earth : {false, true}) {
        EXPECT_THROW(
            tracking::gimbalPlatformToNed(vehicle, {0.0, 0.0, 0.0, 0.0}, earth),
            std::invalid_argument);
        EXPECT_THROW(
            tracking::gimbalPlatformToNed(vehicle, {kNaN, 0.0, 0.0, 0.0}, earth),
            std::invalid_argument);
        EXPECT_THROW(
            tracking::gimbalPlatformToNed(vehicle, {1.0, kInf, 0.0, 0.0}, earth),
            std::invalid_argument);
    }
}

TEST(TargetEstimator, GimbalPlatformThrowsOnInvalidVehicleQuaternionInVehicleFrame) {
    EXPECT_THROW(
        tracking::gimbalPlatformToNed({0.0, 0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}, false),
        std::invalid_argument);
}

struct GimbalEstimateCase {
    Tilt tilt;
    double gimbal_pitch_deg;
};

class GimbalEstimateTest : public ::testing::TestWithParam<GimbalEstimateCase> {
protected:
    tracking::DetectionBox detection{0.9, 300.0, 200.0, 400.0, 310.0};
    tracking::CameraIntrinsics camera{500.0, 500.0, 320.0, 240.0};
    tracking::GeodeticPosition drone{34.7, -86.6, 200.0};
    std::array<double, 3> drone_error{0.3, 0.3, 0.3};

    tracking::Estimate estimate(
        const tracking::Quaternion& base, double camera_pitch_rad) const {
        return tracking::estimateTarget(
            detection, camera, drone, drone_error, base, 1.75, 0.15, 2.0, 0.0,
            camera_pitch_rad, 0.0, 0.5);
    }
};

TEST_P(GimbalEstimateTest, TiltedVehicleWithLevelGimbalEqualsFixedMountOnLevelVehicle) {
    const auto& c = GetParam();
    const double pitch = c.gimbal_pitch_deg * kDeg;
    const auto vehicle = tracking::eulerQuaternion(
        c.tilt.roll_deg * kDeg, c.tilt.pitch_deg * kDeg, c.tilt.heading_deg * kDeg);
    const auto platform = tracking::gimbalPlatformToNed(
        vehicle, tracking::eulerQuaternion(0.0, pitch, 0.0), false);
    const auto with_gimbal = estimate(platform, 0.0);
    const auto fixed_level = estimate(
        tracking::eulerQuaternion(0.0, 0.0, c.tilt.heading_deg * kDeg), pitch);

    EXPECT_LT(ecefDistance(with_gimbal.position, fixed_level.position), 1e-6);
    EXPECT_NEAR(with_gimbal.range_m, fixed_level.range_m, 1e-12);
    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_NEAR(
            with_gimbal.error_ecef_3sigma_m[i], fixed_level.error_ecef_3sigma_m[i], 1e-9);
    }
}

TEST_P(GimbalEstimateTest, DiffersFromEstimateThatWronglyUsesTheTiltedVehicleAttitude) {
    const auto& c = GetParam();
    const double pitch = c.gimbal_pitch_deg * kDeg;
    const auto vehicle = tracking::eulerQuaternion(
        c.tilt.roll_deg * kDeg, c.tilt.pitch_deg * kDeg, c.tilt.heading_deg * kDeg);
    const auto platform = tracking::gimbalPlatformToNed(
        vehicle, tracking::eulerQuaternion(0.0, pitch, 0.0), false);
    const auto right = estimate(platform, 0.0);
    const auto wrong = estimate(vehicle, pitch);
    EXPECT_GT(ecefDistance(right.position, wrong.position), 0.5);
}

INSTANTIATE_TEST_SUITE_P(
    TargetEstimator, GimbalEstimateTest,
    ::testing::Values(
        GimbalEstimateCase{Tilt{20.0, 0.0, 0.0}, -15.0},
        GimbalEstimateCase{Tilt{0.0, 25.0, 90.0}, -15.0},
        GimbalEstimateCase{Tilt{20.0, 30.0, 45.0}, -30.0},
        GimbalEstimateCase{Tilt{-25.0, -30.0, -120.0}, -10.0},
        GimbalEstimateCase{Tilt{30.0, -20.0, 179.0}, -45.0},
        GimbalEstimateCase{Tilt{-20.0, 20.0, -179.0}, 0.0}));
