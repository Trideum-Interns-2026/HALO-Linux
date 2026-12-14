"""UI bridge: ROS position and PX4 status data -> JSON -> ground-station web API (HTTP).

The UI never talks to ROS or the drone directly; this node is the translation layer and never
commands the vehicle.
"""
import math
import threading
from typing import Optional

import rclpy
from geolocation_msgs.msg import GeolocationState
from px4_msgs.msg import BatteryStatus, VehicleLandDetected, VehicleStatus
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from tracking_msgs.msg import TrackingState

from ui.http_poster import HttpPoster
from ui.telemetry_mapper import build_telemetry, is_fresh, same_px4_clock

DEFAULT_API_URL = "http://127.0.0.1:8000/api/telemetry"
DEFAULT_CAMERA_TOPIC = "/perception/debug_image/compressed"
DEFAULT_CAMERA_API_URL = "http://127.0.0.1:8000/api/camera/frame"
DEFAULT_CAMERA_POST_RATE_HZ = 10.0
DEFAULT_BATTERY_TOPIC = "/fmu/out/battery_status_v1"
DEFAULT_VEHICLE_STATUS_TOPIC = "/fmu/out/vehicle_status_v4"
DEFAULT_LAND_DETECTED_TOPIC = "/fmu/out/vehicle_land_detected"
LOG_THROTTLE_S = 5.0
SHUTDOWN_MARGIN_S = 0.5


class UiBridgeNode(Node):
    def __init__(self, poster=None, **kwargs):
        super().__init__("ui_bridge", **kwargs)
        self._drone_topic = self.declare_parameter(
            "geolocation_topic", "/geolocation/position").value
        self._person_topic = self.declare_parameter(
            "tracking_topic", "/tracking/position").value
        self._battery_topic = self.declare_parameter(
            "battery_status_topic", DEFAULT_BATTERY_TOPIC).value
        self._vehicle_status_topic = self.declare_parameter(
            "vehicle_status_topic", DEFAULT_VEHICLE_STATUS_TOPIC).value
        self._land_detected_topic = self.declare_parameter(
            "land_detected_topic", DEFAULT_LAND_DETECTED_TOPIC).value
        self._api_url = self.declare_parameter("api_url", DEFAULT_API_URL).value
        self._camera_topic = self.declare_parameter(
            "camera_topic", DEFAULT_CAMERA_TOPIC).value
        self._camera_api_url = self.declare_parameter(
            "camera_api_url", DEFAULT_CAMERA_API_URL).value
        self._post_rate_hz = float(self.declare_parameter("post_rate_hz", 2.0).value)
        self._camera_post_rate_hz = float(
            self.declare_parameter("camera_post_rate_hz", DEFAULT_CAMERA_POST_RATE_HZ).value)
        self._max_age_s = float(self.declare_parameter("maximum_input_age_s", 2.0).value)
        self._timeout_s = float(self.declare_parameter("http_timeout_s", 1.0).value)

        self._poster = poster or HttpPoster(self._api_url, self._timeout_s)
        self._camera_poster = (
            poster if hasattr(poster, "post_bytes") else
            HttpPoster(self._camera_api_url, self._timeout_s)
        )
        # (received_s, (lat, lon, alt)). Age is counted from when the message arrived on this
        # node's clock, as Movement and Tracking do, so it works with or without use_sim_time.
        self._drone = None
        self._person = None
        self._battery = None
        self._vehicle_status = None
        self._landed = None
        self._takeoff_time_us = None
        self._takeoff_seen_s = 0.0      # node clock when that takeoff was first seen
        self._flight_time_s = None
        self._lock = threading.Lock()
        self._in_flight = False
        self._worker = None
        self._latest_camera = None
        self._camera_in_flight = False
        self._camera_worker = None
        self._camera_lock = threading.Lock()

        # Inputs are other services' outputs (reliable, depth 10), not sensors: match that QoS.
        self.create_subscription(GeolocationState, self._drone_topic, self._on_drone, 10)
        self.create_subscription(TrackingState, self._person_topic, self._on_person, 10)
        self.create_subscription(
            BatteryStatus, self._battery_topic, self._on_battery,
            rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(
            VehicleStatus, self._vehicle_status_topic, self._on_vehicle_status,
            rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(
            VehicleLandDetected, self._land_detected_topic, self._on_land_detected,
            rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(
            CompressedImage, self._camera_topic, self._on_camera, 10)
        self._timer = self.create_timer(1.0 / max(self._post_rate_hz, 1e-3), self._on_timer)
        self._camera_timer = self.create_timer(
            1.0 / max(self._camera_post_rate_hz, 1e-3), self._on_camera_timer)
        self.get_logger().info(
            f"ui_bridge: {self._drone_topic}, {self._person_topic}, "
            f"{self._battery_topic}, {self._vehicle_status_topic}, "
            f"{self._land_detected_topic} -> {self._api_url} "
            f"at {self._post_rate_hz} Hz, camera={self._camera_topic} "
            f"-> {self._camera_api_url} at {self._camera_post_rate_hz} Hz")

    def _on_drone(self, msg: GeolocationState) -> None:
        self._drone = (self._now_s(), (msg.latitude_deg, msg.longitude_deg, msg.altitude_m))

    def _on_person(self, msg: TrackingState) -> None:
        self._person = (self._now_s(), (msg.latitude_deg, msg.longitude_deg, msg.altitude_m))

    def _on_battery(self, msg: BatteryStatus) -> None:
        values = {}
        if math.isfinite(msg.remaining) and 0.0 <= msg.remaining <= 1.0:
            values["battery_percent"] = float(msg.remaining) * 100.0
        if math.isfinite(msg.time_remaining_s) and msg.time_remaining_s >= 0.0:
            values["battery_time_remaining_s"] = float(msg.time_remaining_s)
        self._battery = (self._now_s(), values)

    def _on_vehicle_status(self, msg: VehicleStatus) -> None:
        takeoff_time_us = int(msg.takeoff_time)
        timestamp_us = int(msg.timestamp)
        if takeoff_time_us > 0 and not same_px4_clock(timestamp_us, takeoff_time_us):
            # The timestamp is on another clock than takeoff_time (see same_px4_clock), so
            # count on this node's clock from when this takeoff was first seen.
            now_s = self._now_s()
            if self._takeoff_time_us != takeoff_time_us:
                self._takeoff_time_us = takeoff_time_us
                self._takeoff_seen_s = now_s
                self._flight_time_s = 0.0
            elif self._landed is not True:
                self._flight_time_s = max(0.0, now_s - self._takeoff_seen_s)
        elif takeoff_time_us > 0 and timestamp_us >= takeoff_time_us:
            if self._takeoff_time_us != takeoff_time_us or self._landed is not True:
                self._takeoff_time_us = takeoff_time_us
                self._flight_time_s = (timestamp_us - takeoff_time_us) / 1_000_000.0
        values = (
            {"flight_time_s": self._flight_time_s}
            if self._flight_time_s is not None else {})
        self._vehicle_status = (self._now_s(), values)

    def _on_land_detected(self, msg: VehicleLandDetected) -> None:
        self._landed = bool(msg.landed)

    def _on_camera(self, msg: CompressedImage) -> None:
        format_name = msg.format.lower()
        if "jpeg" not in format_name and "jpg" not in format_name:
            return
        with self._camera_lock:
            self._latest_camera = bytes(msg.data)

    def _on_camera_timer(self) -> None:
        with self._camera_lock:
            frame = self._latest_camera
            if frame is None or self._camera_in_flight:
                return
            self._camera_in_flight = True
        self._camera_worker = threading.Thread(
            target=self._send_camera, args=(frame,), daemon=True)
        self._camera_worker.start()

    def _send_camera(self, frame: bytes) -> None:
        try:
            self._camera_poster.post_bytes(frame, "image/jpeg")
        except Exception as error:
            self.get_logger().warning(
                f"could not post camera frame to {self._camera_api_url}: {error}",
                throttle_duration_sec=LOG_THROTTLE_S)
        finally:
            with self._camera_lock:
                self._camera_in_flight = False

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _fresh_position(self, entry, now_s: float):
        if entry is None or not is_fresh(entry[0], now_s, self._max_age_s):
            return None
        return entry[1]

    def build_payload(self) -> Optional[dict]:
        now_s = self._now_s()
        return build_telemetry(self._fresh_position(self._drone, now_s),
                               self._fresh_position(self._person, now_s),
                               self._fresh_values(self._battery, now_s),
                               self._flight_time(
                                   self._fresh_values(self._vehicle_status, now_s)))

    def _flight_time(self, vehicle: Optional[dict]) -> Optional[float]:
        if vehicle is None:
            return None
        return vehicle.get("flight_time_s")

    def _fresh_values(self, entry, now_s: float):
        if entry is None or not is_fresh(entry[0], now_s, self._max_age_s):
            return None
        return entry[1]

    def _on_timer(self) -> None:
        payload = self.build_payload()
        if payload is None:
            return  # nothing fresh to show: publish nothing
        with self._lock:
            if self._in_flight:
                return  # previous POST still running; never block or queue up
            self._in_flight = True
        self._worker = threading.Thread(target=self._send, args=(payload,), daemon=True)
        self._worker.start()

    def _send(self, payload: dict) -> None:
        try:
            self._poster.post(payload)
        except Exception as error:  # web API down must never crash the bridge
            self.get_logger().warning(
                f"could not post to {self._api_url}: {error}",
                throttle_duration_sec=LOG_THROTTLE_S)
        finally:
            with self._lock:
                self._in_flight = False

    def shutdown(self) -> None:
        """Stop posting and wait for a POST in flight, so it cannot log on a destroyed node."""
        self._timer.cancel()
        self._camera_timer.cancel()
        if self._worker is not None:
            self._worker.join(timeout=self._timeout_s + SHUTDOWN_MARGIN_S)
        if self._camera_worker is not None:
            self._camera_worker.join(timeout=self._timeout_s + SHUTDOWN_MARGIN_S)


def main(args=None):
    rclpy.init(args=args)
    node = UiBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
