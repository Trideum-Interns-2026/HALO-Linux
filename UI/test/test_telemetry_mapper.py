import math

import pytest

from ui.telemetry_mapper import (
    BOOT_CLOCK_LIMIT_US,
    build_telemetry,
    encode_payload,
    is_fresh,
    is_valid_position,
    position_distance_m,
    same_px4_clock,
)

DRONE = (34.73, -86.58, 120.0)
PERSON = (34.7301, -86.5801, 118.5)


@pytest.mark.parametrize("position,expected", [
    ((0.0, 0.0, 0.0), True),
    ((90.0, 180.0, 5.0), True),      # exact limits are valid
    ((-90.0, -180.0, 5.0), True),
    ((90.0001, 0.0, 0.0), False),
    ((0.0, -180.0001, 0.0), False),
    ((math.nan, 0.0, 0.0), False),
    ((0.0, 0.0, math.inf), False),
])
def test_is_valid_position(position, expected):
    assert is_valid_position(position) is expected


@pytest.mark.parametrize("stamp,now,expected", [
    (10.0, 10.5, True),
    (10.0, 12.0, True),    # exactly at the limit is fresh
    (10.0, 12.001, False),
    (12.5, 10.0, False),   # far in the future is not fresh either
])
def test_is_fresh(stamp, now, expected):
    assert is_fresh(stamp, now, 2.0) is expected


def test_drone_and_person():
    payload = build_telemetry(DRONE, PERSON)
    assert payload is not None
    assert {
        key: value for key, value in payload.items() if key != "target_distance_m"
    } == {
        "latitude": 34.73, "longitude": -86.58, "altitude_m": 120.0,
        "target_latitude": 34.7301, "target_longitude": -86.5801, "target_altitude_m": 118.5}
    assert payload["target_distance_m"] == pytest.approx(14.5, abs=0.2)


def test_drone_only_leaves_target_out():
    payload = build_telemetry(DRONE, None)
    assert payload == {"latitude": 34.73, "longitude": -86.58, "altitude_m": 120.0}


@pytest.mark.parametrize("timestamp_us, takeoff_us, same", [
    (11_250_000, 10_000_000, True),                              # both since boot
    (1_797_274_615_000_000, 10_000_000, False),                  # wall clock against boot
    (1_797_274_615_000_000, 1_797_274_600_000_000, True),        # both wall clock
    (BOOT_CLOCK_LIMIT_US - 1, 10_000_000, True),                 # just under the limit
    (BOOT_CLOCK_LIMIT_US, 10_000_000, False),                    # exactly at it
])
def test_same_px4_clock(timestamp_us, takeoff_us, same):
    assert same_px4_clock(timestamp_us, takeoff_us) is same


def test_battery_and_flight_time_are_included_without_extra_health_fields():
    battery = {"battery_percent": 80.0}
    assert build_telemetry(DRONE, None, battery, 125.0) == {
        "latitude": 34.73, "longitude": -86.58, "altitude_m": 120.0,
        "battery_percent": 80.0, "flight_time_s": 125.0}


def test_distance_includes_altitude_and_horizontal_separation():
    assert position_distance_m(
        (34.0, -86.0, 100.0), (34.0, -86.0, 125.0)) == pytest.approx(25.0)
    assert position_distance_m((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)) == pytest.approx(
        111_318.08, abs=0.02)


def test_nothing_without_a_drone():
    assert build_telemetry(None, PERSON) is None


def test_invalid_drone_gives_nothing_and_invalid_person_is_dropped():
    assert build_telemetry((95.0, 0.0, 0.0), PERSON) is None
    assert "target_latitude" not in build_telemetry(DRONE, (0.0, 200.0, 0.0))


def test_encode_round_trip():
    import json
    payload = build_telemetry(DRONE, PERSON)
    assert json.loads(encode_payload(payload)) == payload
