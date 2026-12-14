"""Node tests: real ROS messages, fake HTTP poster. Needs the workspace sourced."""
import threading

import pytest
import rclpy
from geolocation_msgs.msg import GeolocationState
from px4_msgs.msg import BatteryStatus, VehicleLandDetected, VehicleStatus
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from tracking_msgs.msg import TrackingState

from ui.ui_bridge_node import UiBridgeNode


class FakePoster:
    def __init__(self, error=None):
        self.payloads = []
        self.error = error
        self.event = threading.Event()

    def post(self, payload):
        self.payloads.append(payload)
        self.event.set()
        if self.error:
            raise self.error

    def post_bytes(self, payload, content_type):
        self.payloads.append(payload)
        self.event.set()
        if self.error:
            raise self.error


@pytest.fixture
def make_node():
    rclpy.init()
    nodes = []

    def make(poster, **params):
        node = UiBridgeNode(poster=poster, parameter_overrides=[
            Parameter(k, value=v) for k, v in params.items()])
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.shutdown()
        node.destroy_node()
    rclpy.shutdown()


def now_stamp(node, msg):
    msg.header.stamp = node.get_clock().now().to_msg()
    return msg


def drone_msg(node):
    msg = now_stamp(node, GeolocationState())
    msg.latitude_deg, msg.longitude_deg, msg.altitude_m = 34.73, -86.58, 120.0
    return msg


def person_msg(node):
    msg = now_stamp(node, TrackingState())
    msg.latitude_deg, msg.longitude_deg, msg.altitude_m = 34.7301, -86.5801, 118.5
    return msg


def test_defaults(make_node):
    node = make_node(FakePoster())
    assert node.get_parameter("geolocation_topic").value == "/geolocation/position"
    assert node.get_parameter("tracking_topic").value == "/tracking/position"
    assert node.get_parameter("api_url").value == "http://127.0.0.1:8000/api/telemetry"
    assert node.get_parameter("camera_topic").value == "/perception/debug_image/compressed"
    assert node.get_parameter("camera_api_url").value == "http://127.0.0.1:8000/api/camera/frame"
    assert node.get_parameter("camera_post_rate_hz").value == 10.0
    assert node.get_parameter("battery_status_topic").value == "/fmu/out/battery_status_v1"
    assert node.get_parameter("vehicle_status_topic").value == "/fmu/out/vehicle_status_v4"
    assert node.get_parameter("land_detected_topic").value == "/fmu/out/vehicle_land_detected"
    assert node.get_parameter("post_rate_hz").value == 2.0
    assert node.get_parameter("maximum_input_age_s").value == 2.0


def test_posts_drone_and_person(make_node):
    poster = FakePoster()
    node = make_node(poster)
    node._on_drone(drone_msg(node))
    node._on_person(person_msg(node))
    node._on_timer()
    assert poster.event.wait(2.0)
    assert poster.payloads[0] == {
        "latitude": 34.73, "longitude": -86.58, "altitude_m": 120.0,
        "target_latitude": 34.7301, "target_longitude": -86.5801, "target_altitude_m": 118.5,
        "target_distance_m": pytest.approx(14.5, abs=0.2)}


def test_posts_only_valid_battery_percentage_and_time_remaining(make_node):
    node = make_node(FakePoster())
    node._on_drone(drone_msg(node))
    battery = BatteryStatus()
    battery.connected = True
    battery.remaining = 0.84
    battery.time_remaining_s = 900.0
    node._on_battery(battery)
    payload = node.build_payload()
    assert payload["battery_percent"] == pytest.approx(84.0)
    assert payload["battery_time_remaining_s"] == pytest.approx(900.0)
    assert "battery_voltage_v" not in payload
    assert "flight_mode" not in payload


def test_invalid_battery_sentinels_are_omitted(make_node):
    node = make_node(FakePoster())
    node._on_drone(drone_msg(node))
    battery = BatteryStatus()
    battery.remaining = -1.0
    battery.time_remaining_s = float("nan")
    node._on_battery(battery)
    payload = node.build_payload()
    assert "battery_percent" not in payload
    assert "battery_time_remaining_s" not in payload


def test_flight_time_uses_px4_timestamps_and_freezes_when_landed(make_node):
    node = make_node(FakePoster())
    node._on_drone(drone_msg(node))
    landed = VehicleLandDetected()
    landed.landed = False
    node._on_land_detected(landed)
    vehicle = VehicleStatus()
    vehicle.takeoff_time = 10_000_000
    vehicle.timestamp = 11_250_000
    node._on_vehicle_status(vehicle)
    assert node.build_payload()["flight_time_s"] == pytest.approx(1.25)

    landed.landed = True
    node._on_land_detected(landed)
    vehicle.timestamp = 20_000_000
    node._on_vehicle_status(vehicle)
    assert node.build_payload()["flight_time_s"] == pytest.approx(1.25)


WALL_CLOCK_US = 1_797_274_615_000_000        # December 2026, as the uXRCE-DDS agent stamps it


def test_flight_time_counts_on_the_node_clock_when_px4_timestamp_is_wall_clock(make_node):
    node = make_node(FakePoster())
    clock = {"now": 100.0}
    node._now_s = lambda: clock["now"]
    node._on_drone(drone_msg(node))
    landed = VehicleLandDetected()
    landed.landed = False
    node._on_land_detected(landed)
    vehicle = VehicleStatus()
    vehicle.takeoff_time = 10_000_000             # time since boot
    vehicle.timestamp = WALL_CLOCK_US
    node._on_vehicle_status(vehicle)
    node._drone = (clock["now"], node._drone[1])
    assert node.build_payload()["flight_time_s"] == pytest.approx(0.0)

    clock["now"] = 112.5
    vehicle.timestamp = WALL_CLOCK_US + 12_500_000
    node._on_vehicle_status(vehicle)
    node._drone = (clock["now"], node._drone[1])
    assert node.build_payload()["flight_time_s"] == pytest.approx(12.5)

    landed.landed = True                          # frozen once landed
    node._on_land_detected(landed)
    clock["now"] = 150.0
    node._on_vehicle_status(vehicle)
    node._drone = (clock["now"], node._drone[1])
    assert node.build_payload()["flight_time_s"] == pytest.approx(12.5)

    landed.landed = False                         # a new takeoff starts again from zero
    node._on_land_detected(landed)
    vehicle.takeoff_time = 70_000_000
    node._on_vehicle_status(vehicle)
    node._drone = (clock["now"], node._drone[1])
    assert node.build_payload()["flight_time_s"] == pytest.approx(0.0)


def test_stale_battery_data_is_not_posted(make_node):
    node = make_node(FakePoster(), maximum_input_age_s=0.5)
    node._on_drone(drone_msg(node))
    battery = BatteryStatus()
    battery.connected = True
    node._on_battery(battery)
    node._battery = (node._battery[0] - 10.0, node._battery[1])
    assert "battery_percent" not in node.build_payload()


def test_nothing_posted_without_inputs(make_node):
    poster = FakePoster()
    node = make_node(poster)
    node._on_timer()
    assert not poster.event.wait(0.2)


def test_posts_compressed_camera_frame(make_node):
    poster = FakePoster()
    node = make_node(poster)
    frame = CompressedImage()
    frame.format = "jpeg"
    frame.data = b"\xff\xd8\xff\xd9"
    node._on_camera(frame)
    node._on_camera_timer()
    assert poster.event.wait(2.0)
    assert poster.payloads == [b"\xff\xd8\xff\xd9"]


def test_person_only_posts_nothing(make_node):
    poster = FakePoster()
    node = make_node(poster)
    node._on_person(person_msg(node))
    node._on_timer()
    assert not poster.event.wait(0.2)


def test_stale_person_is_left_out(make_node):
    poster = FakePoster()
    node = make_node(poster, maximum_input_age_s=0.5)
    node._on_drone(drone_msg(node))
    node._on_person(person_msg(node))
    node._person = (node._person[0] - 10.0, node._person[1])   # received 10 s ago
    assert node.build_payload() == {
        "latitude": 34.73, "longitude": -86.58, "altitude_m": 120.0}


def test_stale_drone_posts_nothing(make_node):
    node = make_node(FakePoster(), maximum_input_age_s=0.5)
    node._on_drone(drone_msg(node))
    node._drone = (node._drone[0] - 10.0, node._drone[1])   # received 10 s ago
    assert node.build_payload() is None


def test_post_failure_does_not_crash_and_next_post_still_runs(make_node):
    poster = FakePoster(error=OSError("connection refused"))
    node = make_node(poster)
    node._on_drone(drone_msg(node))
    node._on_timer()
    assert poster.event.wait(2.0)
    for _ in range(100):  # wait for the worker to clear the in-flight flag
        if not node._in_flight:
            break
        threading.Event().wait(0.02)
    assert not node._in_flight
    poster.event.clear()
    node._on_timer()
    assert poster.event.wait(2.0)
    assert len(poster.payloads) == 2


def test_non_http_api_url_is_rejected_at_startup():
    rclpy.init()
    try:
        with pytest.raises(ValueError):
            UiBridgeNode(parameter_overrides=[Parameter("api_url", value="file:///etc/passwd")])
    finally:
        rclpy.shutdown()


def test_shutdown_waits_for_a_post_in_flight(make_node):
    release = threading.Event()

    class SlowPoster(FakePoster):
        def post(self, payload):
            super().post(payload)
            release.wait(2.0)

    poster = SlowPoster()
    node = make_node(poster)
    node._on_drone(drone_msg(node))
    node._on_timer()
    assert poster.event.wait(2.0)
    assert node._in_flight
    threading.Timer(0.2, release.set).start()
    node.shutdown()
    assert not node._in_flight


def test_second_tick_is_skipped_while_a_post_is_in_flight(make_node):
    release = threading.Event()

    class SlowPoster(FakePoster):
        def post(self, payload):
            super().post(payload)
            release.wait(2.0)

    poster = SlowPoster()
    node = make_node(poster)
    node._on_drone(drone_msg(node))
    node._on_timer()
    assert poster.event.wait(2.0)
    node._on_timer()
    node._on_timer()
    release.set()
    node.shutdown()
    assert len(poster.payloads) == 1


def test_sim_time_stamps_are_accepted_without_use_sim_time(make_node):
    # In the sim, header stamps are seconds since sim start (e.g. 27 s) while the node clock is
    # wall time. Freshness counts from arrival, so the bridge still posts.
    poster = FakePoster()
    node = make_node(poster)
    drone = drone_msg(node)
    drone.header.stamp.sec, drone.header.stamp.nanosec = 27, 0
    person = person_msg(node)
    person.header.stamp.sec, person.header.stamp.nanosec = 27, 0
    node._on_drone(drone)
    node._on_person(person)
    payload = node.build_payload()
    assert payload["latitude"] == 34.73
    assert payload["target_latitude"] == 34.7301
