"""Pure functions that turn ROS telemetry into the web API's JSON.

No ROS calls in here, so it is unit-testable without ROS. Inputs are plain tuples
(latitude_deg, longitude_deg, altitude_m).
"""
import json
import math
from typing import Optional, Tuple

Position = Tuple[float, float, float]
WGS84_SEMI_MAJOR_AXIS_M = 6_378_137.0
WGS84_INVERSE_FLATTENING = 298.257223563
WGS84_ECCENTRICITY_SQUARED = (
    (1.0 / WGS84_INVERSE_FLATTENING) *
    (2.0 - 1.0 / WGS84_INVERSE_FLATTENING)
)


# Microseconds. A PX4 boot clock stays far below this (31 years of uptime); a wall-clock time
# (since 1970) has been above it since 2001.
BOOT_CLOCK_LIMIT_US = 1_000_000_000_000_000


def same_px4_clock(timestamp_us: int, takeoff_time_us: int) -> bool:
    """True when a VehicleStatus timestamp and its takeoff_time count from the same zero.

    takeoff_time is always PX4's time since boot. With uXRCE-DDS time synchronisation on (the
    default) the client rewrites `timestamp` to the agent's wall clock, and the two are then
    decades apart, so their difference is not a flight time.
    """
    return (timestamp_us >= BOOT_CLOCK_LIMIT_US) == (takeoff_time_us >= BOOT_CLOCK_LIMIT_US)


def is_valid_position(position: Position) -> bool:
    """True if latitude/longitude are in range and every value is finite."""
    latitude, longitude, altitude = position
    if not all(math.isfinite(v) for v in position):
        return False
    return -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0


def is_fresh(stamp_s: float, now_s: float, max_age_s: float) -> bool:
    """True if the stamp is no older than max_age_s (and not from the future by > max_age_s)."""
    return abs(now_s - stamp_s) <= max_age_s


def position_distance_m(first: Position, second: Position) -> float:
    """Return straight-line distance between two WGS84 LLA positions in metres."""
    def to_ecef(position: Position) -> Tuple[float, float, float]:
        latitude, longitude, altitude = position
        latitude_rad = math.radians(latitude)
        longitude_rad = math.radians(longitude)
        sin_latitude = math.sin(latitude_rad)
        cos_latitude = math.cos(latitude_rad)
        prime_vertical_radius = WGS84_SEMI_MAJOR_AXIS_M / math.sqrt(
            1.0 - WGS84_ECCENTRICITY_SQUARED * sin_latitude * sin_latitude
        )
        return (
            (prime_vertical_radius + altitude) * cos_latitude * math.cos(longitude_rad),
            (prime_vertical_radius + altitude) * cos_latitude * math.sin(longitude_rad),
            (prime_vertical_radius * (1.0 - WGS84_ECCENTRICITY_SQUARED) + altitude)
            * sin_latitude,
        )

    first_ecef = to_ecef(first)
    second_ecef = to_ecef(second)
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first_ecef, second_ecef)))


def build_telemetry(
    drone: Optional[Position],
    person: Optional[Position],
    battery: Optional[dict] = None,
    flight_time_s: Optional[float] = None,
) -> Optional[dict]:
    """Build the API payload. None when there is no valid drone position (the API requires one).

    Person fields are left out when no valid person position is available. Optional battery and
    flight-time values are included when supplied by the bridge.
    """
    if drone is None or not is_valid_position(drone):
        return None
    payload = {"latitude": drone[0], "longitude": drone[1], "altitude_m": drone[2]}
    if person is not None and is_valid_position(person):
        payload["target_latitude"] = person[0]
        payload["target_longitude"] = person[1]
        payload["target_altitude_m"] = person[2]
        payload["target_distance_m"] = position_distance_m(drone, person)
    if battery:
        payload.update(battery)
    if flight_time_s is not None:
        payload["flight_time_s"] = flight_time_s
    return payload


def encode_payload(payload: dict) -> bytes:
    return json.dumps(payload).encode("utf-8")
