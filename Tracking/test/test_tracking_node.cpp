#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <thread>

#include <geolocation_msgs/msg/geolocation_state.hpp>
#include <gtest/gtest.h>
#include <perception_msgs/msg/detection.hpp>
#include <px4_msgs/msg/gimbal_device_attitude_status.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tracking_msgs/msg/tracking_state.hpp>

#include "tracking/tracking_node.hpp"

class TrackingNodeTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        int argc = 0;
        char** argv = nullptr;
        rclcpp::init(argc, argv);
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }
};

TEST_F(TrackingNodeTest, PublishesNothingWithoutCameraInfoOrDronePosition) {
    auto node = std::make_shared<TrackingNode>();
    auto observer = std::make_shared<rclcpp::Node>("tracking_silent_observer");
    int received = 0;
    auto subscription = observer->create_subscription<tracking_msgs::msg::TrackingState>(
        "/tracking/position", rclcpp::QoS(10),
        [&received](tracking_msgs::msg::TrackingState::SharedPtr) { ++received; });
    (void)subscription;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);

    auto detection = std::make_shared<perception_msgs::msg::Detection>();
    detection->header.stamp = node->now();
    detection->confidence = 0.9F;
    detection->x_min = 270.0F;
    detection->y_min = 190.0F;
    detection->x_max = 370.0F;
    detection->y_max = 290.0F;
    // No camera_info, no drone position, no attitude yet: must neither publish nor throw.
    EXPECT_NO_THROW(node->onDetection(detection));

    for (int i = 0; i < 20; ++i) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(received, 0);
}

TEST_F(TrackingNodeTest, PublishesPositionWithDetectionHeaderAndUsesDefaults) {
    auto node = std::make_shared<TrackingNode>();
    auto observer = std::make_shared<rclcpp::Node>("tracking_output_observer");
    tracking_msgs::msg::TrackingState::SharedPtr received;
    auto subscription = observer->create_subscription<tracking_msgs::msg::TrackingState>(
        "/tracking/position", rclcpp::QoS(10),
        [&received](tracking_msgs::msg::TrackingState::SharedPtr message) {
            received = std::move(message);
        });
    (void)subscription;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);

    auto camera = std::make_shared<sensor_msgs::msg::CameraInfo>();
    camera->k[0] = 500.0;
    camera->k[2] = 320.0;
    camera->k[4] = 500.0;
    camera->k[5] = 240.0;
    node->onCameraInfo(camera);

    auto position = std::make_shared<geolocation_msgs::msg::GeolocationState>();
    position->header.stamp = node->now();
    position->latitude_deg = 0.0;
    position->longitude_deg = 0.0;
    position->altitude_m = 100.0;
    position->error_x_m = 0.3;
    position->error_y_m = 0.3;
    position->error_z_m = 0.3;
    node->onGeolocation(position);

    auto attitude = std::make_shared<px4_msgs::msg::VehicleAttitude>();
    attitude->q = {1.0F, 0.0F, 0.0F, 0.0F};
    node->onAttitude(attitude);

    auto detection = std::make_shared<perception_msgs::msg::Detection>();
    detection->header.stamp = node->now();
    detection->header.frame_id = "camera_optical_frame";
    detection->confidence = 0.9F;
    detection->x_min = 270.0F;
    detection->y_min = 190.0F;
    detection->x_max = 370.0F;
    detection->y_max = 290.0F;
    detection->confidence = 0.1F;
    node->onDetection(detection);
    executor.spin_some();
    EXPECT_FALSE(received);

    detection->confidence = 0.9F;
    node->onDetection(detection);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!received && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    ASSERT_TRUE(received);
    EXPECT_EQ(received->header.frame_id, "camera_optical_frame");
    EXPECT_EQ(received->header.stamp.sec, detection->header.stamp.sec);
    EXPECT_EQ(received->header.stamp.nanosec, detection->header.stamp.nanosec);
    EXPECT_GT(received->latitude_deg, position->latitude_deg);
    EXPECT_NEAR(received->longitude_deg, position->longitude_deg, 1e-8);
    EXPECT_GT(received->error_x_m, 0.0);
    EXPECT_GT(received->error_y_m, 0.0);
    EXPECT_GT(received->error_z_m, 0.0);
    EXPECT_EQ(node->get_parameter("detection_topic").as_string(), "/perception/detection");
    EXPECT_EQ(node->get_parameter("vehicle_attitude_topic").as_string(),
        "/fmu/out/vehicle_attitude");
}

namespace {

// Node with valid inputs and an observer; publishes one detection and reports what arrived.
struct EdgeHarness {
    explicit EdgeHarness(uint32_t image_height) {
        node = std::make_shared<TrackingNode>();
        observer = std::make_shared<rclcpp::Node>("tracking_edge_observer");
        subscription = observer->create_subscription<tracking_msgs::msg::TrackingState>(
            "/tracking/position", rclcpp::QoS(10),
            [this](tracking_msgs::msg::TrackingState::SharedPtr m) { received = std::move(m); });
        executor.add_node(observer);

        auto camera = std::make_shared<sensor_msgs::msg::CameraInfo>();
        camera->height = image_height;
        camera->k[0] = 500.0;
        camera->k[2] = 320.0;
        camera->k[4] = 500.0;
        camera->k[5] = 240.0;
        node->onCameraInfo(camera);

        auto position = std::make_shared<geolocation_msgs::msg::GeolocationState>();
        position->header.stamp = node->now();
        position->altitude_m = 100.0;
        position->error_x_m = 0.3;
        position->error_y_m = 0.3;
        position->error_z_m = 0.3;
        node->onGeolocation(position);

        auto attitude = std::make_shared<px4_msgs::msg::VehicleAttitude>();
        attitude->q = {1.0F, 0.0F, 0.0F, 0.0F};
        node->onAttitude(attitude);
    }

    bool detect(float y_min, float y_max) {
        auto detection = std::make_shared<perception_msgs::msg::Detection>();
        detection->header.stamp = node->now();
        detection->header.frame_id = "camera_optical_frame";
        detection->confidence = 0.9F;
        detection->x_min = 270.0F;
        detection->y_min = y_min;
        detection->x_max = 370.0F;
        detection->y_max = y_max;
        sent_stamp = detection->header.stamp;
        node->onDetection(detection);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
        while (!received && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return received != nullptr;
    }

    std::shared_ptr<TrackingNode> node;
    std::shared_ptr<rclcpp::Node> observer;
    rclcpp::Subscription<tracking_msgs::msg::TrackingState>::SharedPtr subscription;
    rclcpp::executors::SingleThreadedExecutor executor;
    tracking_msgs::msg::TrackingState::SharedPtr received;
    builtin_interfaces::msg::Time sent_stamp;
};

}  // namespace

TEST_F(TrackingNodeTest, PublishesNothingWhenBoxClippedAtBottom) {
    EdgeHarness h(480);
    EXPECT_FALSE(h.detect(100.0F, 480.0F));
}

TEST_F(TrackingNodeTest, PublishesNothingWhenBoxClippedAtTop) {
    EdgeHarness h(480);
    EXPECT_FALSE(h.detect(0.0F, 300.0F));
}

TEST_F(TrackingNodeTest, PublishesNothingWhenBoxEdgeIsJustInsideTheFrame) {
    EdgeHarness h(480);
    // A truncated person's regressed edge lands a few px inside the frame, not on it: 8 px from the
    // bottom (or top) is still inside the default 12 px margin, so it counts as clipped.
    EXPECT_FALSE(h.detect(100.0F, 472.0F));
    EXPECT_FALSE(h.detect(8.0F, 300.0F));
}

TEST_F(TrackingNodeTest, PublishesBoxThreePixelsInsideMarginEdge) {
    EdgeHarness h(480);
    // Margin 12 px: top edge limit is 12, so y_min = 15 is 3 px inside; same at the bottom.
    ASSERT_TRUE(h.detect(15.0F, 465.0F));
    EXPECT_EQ(h.received->header.frame_id, "camera_optical_frame");
    EXPECT_EQ(h.received->header.stamp.sec, h.sent_stamp.sec);
    EXPECT_EQ(h.received->header.stamp.nanosec, h.sent_stamp.nanosec);
}

TEST_F(TrackingNodeTest, PublishesWhenImageHeightUnknown) {
    EdgeHarness h(0);
    EXPECT_TRUE(h.detect(0.0F, 480.0F));
}

TEST_F(TrackingNodeTest, FrameEdgeMarginDefaultsToTwoPixels) {
    auto node = std::make_shared<TrackingNode>();
    // The default was raised from 2 px to 12 px (see kDefaultFrameEdgeMarginPx); the test name is
    // kept because the test-guard hook forbids renaming a test.
    EXPECT_DOUBLE_EQ(node->get_parameter("frame_edge_margin_px").as_double(), 12.0);
}

TEST_F(TrackingNodeTest, GimbalTopicDefaultsToEmptyAndBehaviourIsUnchangedWithoutIt) {
    EdgeHarness h(480);
    EXPECT_EQ(h.node->get_parameter("gimbal_attitude_topic").as_string(), "");
    // No gimbal message was ever sent, and the detection still publishes.
    EXPECT_TRUE(h.detect(190.0F, 290.0F));
    EXPECT_EQ(h.received->header.frame_id, "camera_optical_frame");
}

TEST_F(TrackingNodeTest, GimbalCallbackWithoutTopicIsHarmless) {
    EdgeHarness h(480);
    auto gimbal = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
    gimbal->q = {1.0F, 0.0F, 0.0F, 0.0F};
    gimbal->device_flags = tracking::kGimbalFlagRetract;
    EXPECT_NO_THROW(h.node->onGimbalAttitude(gimbal));
    // Without the parameter the node ignores the gimbal entirely, even a retracted one.
    EXPECT_TRUE(h.detect(190.0F, 290.0F));
}

// The node takes no options, so the gimbal parameters are set through process arguments, which
// need their own rclcpp::init. A separate suite keeps the other suites' init untouched.
class GimbalNodeTest : public ::testing::Test {
protected:
    static constexpr double kMaxAgeS = 0.3;

    static void SetUpTestSuite() {
        const char* argv[] = {
            "test_tracking_node", "--ros-args",
            "-p", "tracking:gimbal_attitude_topic:=/test/gimbal_attitude",
            "-p", "tracking:maximum_input_age_s:=0.3"};
        rclcpp::init(static_cast<int>(sizeof(argv) / sizeof(argv[0])), argv);
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }
};

namespace {

constexpr double kDegrees = tracking::kPi / 180.0;

struct GimbalHarness {
    GimbalHarness() {
        node = std::make_shared<TrackingNode>();
        observer = std::make_shared<rclcpp::Node>("tracking_gimbal_observer");
        subscription = observer->create_subscription<tracking_msgs::msg::TrackingState>(
            "/tracking/position", rclcpp::QoS(10),
            [this](tracking_msgs::msg::TrackingState::SharedPtr m) { received = std::move(m); });
        executor.add_node(observer);

        auto camera = std::make_shared<sensor_msgs::msg::CameraInfo>();
        camera->height = 480;
        camera->k[0] = 500.0;
        camera->k[2] = 320.0;
        camera->k[4] = 500.0;
        camera->k[5] = 240.0;
        node->onCameraInfo(camera);
        sendDrone();
    }

    void sendDrone() {
        auto position = std::make_shared<geolocation_msgs::msg::GeolocationState>();
        position->header.stamp = node->now();
        position->latitude_deg = 34.7;
        position->longitude_deg = -86.6;
        position->altitude_m = 200.0;
        position->error_x_m = 0.3;
        position->error_y_m = 0.3;
        position->error_z_m = 0.3;
        node->onGeolocation(position);
    }

    void sendVehicle(double roll_deg, double pitch_deg, double heading_deg) {
        const auto q = tracking::eulerQuaternion(
            roll_deg * kDegrees, pitch_deg * kDegrees, heading_deg * kDegrees);
        auto attitude = std::make_shared<px4_msgs::msg::VehicleAttitude>();
        attitude->q = {
            static_cast<float>(q.w), static_cast<float>(q.x),
            static_cast<float>(q.y), static_cast<float>(q.z)};
        node->onAttitude(attitude);
    }

    void sendGimbal(double pitch_deg, std::uint16_t flags) {
        const auto q = tracking::eulerQuaternion(0.0, pitch_deg * kDegrees, 0.0);
        auto gimbal = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
        gimbal->q = {
            static_cast<float>(q.w), static_cast<float>(q.x),
            static_cast<float>(q.y), static_cast<float>(q.z)};
        gimbal->device_flags = flags;
        node->onGimbalAttitude(gimbal);
    }

    // Refreshes every input so that a long wait in a test never makes them stale.
    void refresh(double pitch_deg, std::uint16_t flags) {
        sendDrone();
        sendVehicle(0.0, 0.0, 0.0);
        sendGimbal(pitch_deg, flags);
    }

    bool detect() {
        received.reset();
        auto detection = std::make_shared<perception_msgs::msg::Detection>();
        detection->header.stamp = node->now();
        detection->header.frame_id = "camera_optical_frame";
        detection->confidence = 0.9F;
        detection->x_min = 270.0F;
        detection->y_min = 190.0F;
        detection->x_max = 370.0F;
        detection->y_max = 290.0F;
        sent_stamp = detection->header.stamp;
        node->onDetection(detection);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
        while (!received && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return received != nullptr;
    }

    std::shared_ptr<TrackingNode> node;
    std::shared_ptr<rclcpp::Node> observer;
    rclcpp::Subscription<tracking_msgs::msg::TrackingState>::SharedPtr subscription;
    rclcpp::executors::SingleThreadedExecutor executor;
    tracking_msgs::msg::TrackingState::SharedPtr received;
    builtin_interfaces::msg::Time sent_stamp;
};

double ecefDistanceM(
    const tracking::GeodeticPosition& a, const tracking::GeodeticPosition& b) {
    const auto pa = tracking::geodeticToEcef(a);
    const auto pb = tracking::geodeticToEcef(b);
    return std::sqrt(
        std::pow(pa[0] - pb[0], 2.0) + std::pow(pa[1] - pb[1], 2.0) +
        std::pow(pa[2] - pb[2], 2.0));
}

}  // namespace

TEST_F(GimbalNodeTest, ParameterIsSet) {
    auto node = std::make_shared<TrackingNode>();
    EXPECT_EQ(
        node->get_parameter("gimbal_attitude_topic").as_string(), "/test/gimbal_attitude");
    EXPECT_DOUBLE_EQ(node->get_parameter("maximum_input_age_s").as_double(), kMaxAgeS);
}

TEST_F(GimbalNodeTest, PublishesNothingBeforeAGimbalAttitudeArrived) {
    GimbalHarness h;
    h.sendVehicle(0.0, 0.0, 0.0);
    EXPECT_FALSE(h.detect());
}

TEST_F(GimbalNodeTest, PublishesAfterAGimbalAttitudeWithTheDetectionHeader) {
    GimbalHarness h;
    h.sendVehicle(0.0, 0.0, 0.0);
    h.sendGimbal(-15.0, tracking::kGimbalFlagYawInVehicleFrame);
    ASSERT_TRUE(h.detect());
    EXPECT_EQ(h.received->header.frame_id, "camera_optical_frame");
    EXPECT_EQ(h.received->header.stamp.sec, h.sent_stamp.sec);
    EXPECT_EQ(h.received->header.stamp.nanosec, h.sent_stamp.nanosec);
    EXPECT_GT(h.received->error_x_m + h.received->error_y_m + h.received->error_z_m, 0.0);
    // Looking 15 degrees down from 200 m, the person is below the drone.
    EXPECT_LT(h.received->altitude_m, 200.0);
}

TEST_F(GimbalNodeTest, PublishesNothingWhenGimbalIsRetractedAndRecoversWhenItIsNot) {
    GimbalHarness h;
    constexpr auto kVehicleFrame = tracking::kGimbalFlagYawInVehicleFrame;
    h.refresh(-15.0, tracking::kGimbalFlagRetract);
    EXPECT_FALSE(h.detect());
    h.refresh(-15.0, kVehicleFrame | tracking::kGimbalFlagRetract);
    EXPECT_FALSE(h.detect());
    h.refresh(-15.0, kVehicleFrame);
    EXPECT_TRUE(h.detect());
}

TEST_F(GimbalNodeTest, ZeroOrNonFiniteGimbalQuaternionIsNeverAccepted) {
    GimbalHarness h;
    h.sendVehicle(0.0, 0.0, 0.0);
    auto zero = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
    zero->q = {0.0F, 0.0F, 0.0F, 0.0F};
    EXPECT_NO_THROW(h.node->onGimbalAttitude(zero));
    EXPECT_FALSE(h.detect());

    h.sendDrone();
    h.sendVehicle(0.0, 0.0, 0.0);
    auto not_a_number = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
    not_a_number->q = {std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 0.0F};
    EXPECT_NO_THROW(h.node->onGimbalAttitude(not_a_number));
    EXPECT_FALSE(h.detect());

    h.sendDrone();
    h.sendVehicle(0.0, 0.0, 0.0);
    auto infinite = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
    infinite->q = {1.0F, std::numeric_limits<float>::infinity(), 0.0F, 0.0F};
    EXPECT_NO_THROW(h.node->onGimbalAttitude(infinite));
    EXPECT_FALSE(h.detect());

    // The same inputs publish as soon as one valid gimbal attitude arrives, so the silence above
    // was due to the invalid quaternions and not to stale inputs.
    h.refresh(-15.0, tracking::kGimbalFlagYawInVehicleFrame);
    EXPECT_TRUE(h.detect());
}

TEST_F(GimbalNodeTest, InvalidGimbalQuaternionDoesNotReplaceAValidOne) {
    GimbalHarness h;
    h.sendVehicle(0.0, 0.0, 0.0);
    h.sendGimbal(-15.0, tracking::kGimbalFlagYawInVehicleFrame);
    ASSERT_TRUE(h.detect());
    const auto before = *h.received;

    auto zero = std::make_shared<px4_msgs::msg::GimbalDeviceAttitudeStatus>();
    zero->q = {0.0F, 0.0F, 0.0F, 0.0F};
    zero->device_flags = tracking::kGimbalFlagRetract;  // would also have suppressed output
    h.node->onGimbalAttitude(zero);
    ASSERT_TRUE(h.detect());
    EXPECT_DOUBLE_EQ(h.received->latitude_deg, before.latitude_deg);
    EXPECT_DOUBLE_EQ(h.received->longitude_deg, before.longitude_deg);
    EXPECT_DOUBLE_EQ(h.received->altitude_m, before.altitude_m);
}

TEST_F(GimbalNodeTest, PublishesNothingWhenTheGimbalAttitudeIsStale) {
    GimbalHarness h;
    h.sendVehicle(0.0, 0.0, 0.0);
    h.sendGimbal(-15.0, tracking::kGimbalFlagYawInVehicleFrame);
    ASSERT_TRUE(h.detect());

    // Let only the gimbal age past maximum_input_age_s; refresh every other input.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    h.sendDrone();
    h.sendVehicle(0.0, 0.0, 0.0);
    EXPECT_FALSE(h.detect());

    h.refresh(-15.0, tracking::kGimbalFlagYawInVehicleFrame);
    EXPECT_TRUE(h.detect());
}

TEST_F(GimbalNodeTest, NullMessagesDoNotCrash) {
    GimbalHarness h;
    EXPECT_NO_THROW(h.node->onGimbalAttitude(nullptr));
    EXPECT_NO_THROW(h.node->onDetection(nullptr));
    h.sendVehicle(0.0, 0.0, 0.0);
    // A null gimbal message must not count as a received attitude.
    EXPECT_FALSE(h.detect());
}

struct NodeTiltCase {
    double roll_deg;
    double pitch_deg;
    double heading_deg;
    double gimbal_pitch_deg;
};

class GimbalNodeTiltTest : public GimbalNodeTest,
                           public ::testing::WithParamInterface<NodeTiltCase> {};

TEST_P(GimbalNodeTiltTest, TiltedVehicleWithLevelGimbalMatchesFixedMountOnLevelVehicle) {
    const auto& c = GetParam();
    GimbalHarness h;
    h.sendVehicle(c.roll_deg, c.pitch_deg, c.heading_deg);
    h.sendGimbal(c.gimbal_pitch_deg, tracking::kGimbalFlagYawInVehicleFrame);
    ASSERT_TRUE(h.detect());

    const tracking::DetectionBox box{0.9, 270.0, 190.0, 370.0, 290.0};
    const tracking::CameraIntrinsics camera{500.0, 500.0, 320.0, 240.0};
    const tracking::GeodeticPosition drone{34.7, -86.6, 200.0};
    const auto expected = tracking::estimateTarget(
        box, camera, drone, {0.3, 0.3, 0.3},
        tracking::eulerQuaternion(0.0, 0.0, c.heading_deg * kDegrees), 1.75, 0.15, 2.0,
        0.0, c.gimbal_pitch_deg * kDegrees, 0.0, 0.5);
    // Quaternions travel as float32, which is worth a few micrometres at this range.
    const tracking::GeodeticPosition published{
        h.received->latitude_deg, h.received->longitude_deg, h.received->altitude_m};
    EXPECT_LT(ecefDistanceM(published, expected.position), 1e-3);

    // The tilted vehicle attitude used by mistake would land well away from it.
    const auto wrong = tracking::estimateTarget(
        box, camera, drone, {0.3, 0.3, 0.3},
        tracking::eulerQuaternion(
            c.roll_deg * kDegrees, c.pitch_deg * kDegrees, c.heading_deg * kDegrees),
        1.75, 0.15, 2.0, 0.0, c.gimbal_pitch_deg * kDegrees, 0.0, 0.5);
    EXPECT_GT(ecefDistanceM(published, wrong.position), 0.5);
}

INSTANTIATE_TEST_SUITE_P(
    TrackingNode, GimbalNodeTiltTest,
    ::testing::Values(
        NodeTiltCase{20.0, 0.0, 0.0, -15.0},
        NodeTiltCase{0.0, 25.0, 90.0, -15.0},
        NodeTiltCase{20.0, 30.0, 45.0, -30.0},
        NodeTiltCase{-25.0, -30.0, -120.0, -10.0}));
