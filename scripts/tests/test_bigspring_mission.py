"""Logic tests for scripts/bigspring_mission.py: the pure functions, the limits, every leg the
mission can command, the person's script, and the argument handling of --plan. The script is
loaded as a module and never run; no sim, ROS, pymavlink or gz is needed (the module imports
those only inside functions)."""
import ast
import copy
import importlib.util
import math
import os
import re
import socket
import sys
import threading
import types

import pytest
import yaml

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "bigspring_mission.py")


def load():
    spec = importlib.util.spec_from_file_location("bigspring_mission", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bm = load()

LAUNCH = bm.LAUNCH_XYZ[:2]
PATH = bm.PersonPath()
LEAD_M, LOOP_M = PATH.lead_m, PATH.loop_m
ROUTE_LEN = LEAD_M
ALL_POINTS = tuple(bm.PERSON_ROUTE) + tuple(bm.PERSON_LOOP)
# How far inside the fence the person's path must stay (the fence values are checked last).
FENCE_MARGIN_M = 9.0


def dense(*corners, step=5.0):
    """A polyline through the (x, y) corners with a point every `step` m or less, flat (z = 0)."""
    out = [(corners[0][0], corners[0][1], 0.0)]
    for a, b in zip(corners[:-1], corners[1:]):
        n = max(1, round(math.dist(a, b) / step))
        for i in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, 0.0))
    return tuple(out)


# A small path for the logic tests, whose numbers can be worked out by hand: 400 m east then
# north with one right-angle bend at 200 m (stretch 198 to 202), then a 320 m closed lap (150 m
# east, a U-turn of two corners 10 m apart, 150 m west, a U-turn back to the start).
SYN_LEAD = dense((0.0, 0.0), (200.0, 0.0), (200.0, 200.0))
SYN_LOOP = dense((200.0, 200.0), (350.0, 200.0), (350.0, 210.0), (200.0, 210.0),
                 (200.0, 200.0))[:-1]
SPATH = bm.PersonPath(lead=SYN_LEAD, loop=SYN_LOOP)
SLEAD_M, SLOOP_M = SPATH.lead_m, SPATH.loop_m
OPEN_SYN = bm.PersonPath(lead=SYN_LEAD, loop=())             # the same lead-in, no laps
# The real route with a lap of 120 x 20 m made up at its end, for the tests of the real route
# together with laps (the real tables have none).
_END = PATH.lead[-1]
_IN = 120.0 if _END[0] < sum(bm.FENCE_X) / 2 else -120.0         # towards the middle of the map
_UP = 20.0 if _END[1] < sum(bm.FENCE_Y) / 2 else -20.0
LOOP_TABLE = tuple((x, y, _END[2]) for x, y, _ in dense(
    (_END[0], _END[1]), (_END[0] + _IN, _END[1]), (_END[0] + _IN, _END[1] + _UP),
    (_END[0], _END[1] + _UP), (_END[0], _END[1]))[:-1])
LOOPED_PATH = bm.PersonPath(lead=bm.PERSON_ROUTE, loop=LOOP_TABLE)
ALL_PATHS = [SPATH, OPEN_SYN, LOOPED_PATH, PATH]
ALL_IDS = ["synthetic-laps", "synthetic-open", "real-route-with-laps", "real-route"]
BOTH = pytest.mark.parametrize("path", ALL_PATHS, ids=ALL_IDS)
LAPS = pytest.mark.parametrize("path", [SPATH, LOOPED_PATH],
                               ids=["synthetic-laps", "real-route-with-laps"])
OPEN = pytest.mark.parametrize("path", [OPEN_SYN, PATH], ids=["synthetic-open", "real-route"])
MOVEMENT_MIN_DISTANCE_M = 4.0      # kMinDistanceM in Movement/include/movement/follow_logic.hpp


def dist_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


# ---- coordinates and geometry -------------------------------------------------------------------

@pytest.mark.parametrize("xy", [(0.0, 0.0), (164.0, 100.0), (-60.0, -55.0), (36.0, 29.0),
                                (123.456, -7.89)])
def test_world_ne_round_trip(xy):
    assert bm.ne_to_world(bm.world_to_ne(xy)) == pytest.approx(xy)
    assert bm.world_to_ne(bm.ne_to_world(xy)) == pytest.approx(xy)


def test_world_to_ne_is_north_east_from_the_launch_point():
    assert bm.world_to_ne(LAUNCH) == (0.0, 0.0)
    assert bm.world_to_ne((LAUNCH[0] + 7.0, LAUNCH[1] + 3.0)) == pytest.approx((3.0, 7.0))
    assert bm.world_to_ne((LAUNCH[0] - 2.0, LAUNCH[1] - 5.0)) == pytest.approx((-5.0, -2.0))
    assert bm.ne_to_world((0.0, 0.0)) == LAUNCH
    assert bm.world_to_ne((10.0, 20.0), (1.0, 2.0, 99.0)) == (18.0, 9.0)   # custom launch point


@pytest.mark.parametrize("a, b, expected", [
    ((0, 0), (0, 5), 0.0),                     # north
    ((0, 0), (5, 0), math.pi / 2),             # east, clockwise positive
    ((0, 0), (0, -5), math.pi),                # south
    ((0, 0), (-5, 0), -math.pi / 2),           # west
    ((10, 10), (20, 20), math.pi / 4),
    ((10, 10), (0, 0), -3 * math.pi / 4),
])
def test_heading_rad_compass(a, b, expected):
    assert bm.heading_rad(a, b) == pytest.approx(expected)


def test_heading_west_constant():
    assert bm.HEADING_WEST_RAD == -math.pi / 2
    assert bm.heading_rad((50.0, 5.0), (40.0, 5.0)) == bm.HEADING_WEST_RAD


@pytest.mark.parametrize("north, east", [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (-30.0, 40.0),
                                         (500.0, -500.0)])
@pytest.mark.parametrize("lat, lon", [(34.73, -86.58), (0.0, 0.0), (-45.0, 170.0), (60.0, 10.0)])
def test_offset_latlon_round_trips_through_latlon_range(lat, lon, north, east):
    lat2, lon2 = bm.offset_latlon(lat, lon, north, east)
    assert bm.latlon_range_m((lat, lon), (lat2, lon2)) == pytest.approx(
        math.hypot(north, east), abs=0.5, rel=1e-3)
    if north:
        assert (lat2 > lat) == (north > 0)
    else:
        assert lat2 == lat
    if east:
        assert (lon2 > lon) == (east > 0)
    else:
        assert lon2 == lon


def test_offset_latlon_one_degree_of_latitude_and_the_east_scale():
    lat2, _ = bm.offset_latlon(10.0, 20.0, math.radians(1.0) * bm.EARTH_RADIUS_M, 0.0)
    assert lat2 == pytest.approx(11.0)
    _, lon_eq = bm.offset_latlon(0.0, 0.0, 0.0, 1000.0)
    _, lon_60 = bm.offset_latlon(60.0, 0.0, 0.0, 1000.0)
    assert lon_60 == pytest.approx(2 * lon_eq)           # 1 / cos(60 deg)


def test_latlon_range_m():
    assert bm.latlon_range_m((34.0, -86.0), (34.0, -86.0)) == 0.0
    assert bm.latlon_range_m((0.0, 0.0), (1.0, 0.0)) == pytest.approx(111319.49, rel=1e-6)
    assert bm.latlon_range_m((0.0, 0.0), (0.0, 1.0)) == pytest.approx(111319.49, rel=1e-6)
    a, b = (34.7, -86.6), (34.701, -86.601)
    assert bm.latlon_range_m(a, b) == pytest.approx(bm.latlon_range_m(b, a), rel=1e-3)
    assert bm.latlon_range_m((34.0, -86.0, 100.0), (34.0, -86.0, 900.0)) == 0.0   # horizontal


@pytest.mark.parametrize("xy, inside", [
    ((bm.FENCE_X[0], bm.FENCE_Y[0]), True), ((bm.FENCE_X[1], bm.FENCE_Y[1]), True),
    ((bm.FENCE_X[0], bm.FENCE_Y[1]), True), ((bm.FENCE_X[1], bm.FENCE_Y[0]), True),
    ((0.0, 0.0), True),
    ((bm.FENCE_X[0] - 0.01, 0.0), False), ((bm.FENCE_X[1] + 0.01, 0.0), False),
    ((0.0, bm.FENCE_Y[0] - 0.01), False), ((0.0, bm.FENCE_Y[1] + 0.01), False),
    ((bm.FENCE_X[0] + 0.01, bm.FENCE_Y[0] + 0.01), True),
    ((bm.FENCE_X[1] - 0.01, bm.FENCE_Y[1] - 0.01), True),
    ((1e6, 1e6), False), ((-1e6, 0.0), False),
])
def test_inside_fence_edges(xy, inside):
    assert bm.inside_fence(xy) is inside


# ---- check_leg: every limit refuses, the exact limits pass --------------------------------------

def leg(from_xy=(0.0, 0.0), to_xy=(50.0, 0.0), height_m=12.0, speed_mps=3.0):
    return bm.check_leg(from_xy, to_xy, height_m, speed_mps)


def test_check_leg_accepts_a_normal_leg():
    assert leg() is None


@pytest.mark.parametrize("over", [
    {"from_xy": (float("nan"), 0.0)}, {"from_xy": (0.0, float("inf"))},
    {"to_xy": (float("nan"), 0.0)}, {"to_xy": (0.0, -float("inf"))},
    {"height_m": float("nan")}, {"height_m": float("inf")},
    {"speed_mps": float("nan")}, {"speed_mps": float("inf")},
])
def test_check_leg_refuses_non_finite_values(over):
    with pytest.raises(ValueError, match="finite"):
        leg(**over)


@pytest.mark.parametrize("to_xy", [
    (bm.FENCE_X[0] - 0.01, 0.0), (bm.FENCE_X[1] + 0.01, 0.0),
    (0.0, bm.FENCE_Y[0] - 0.01), (0.0, bm.FENCE_Y[1] + 0.01), (1000.0, 1000.0)])
def test_check_leg_refuses_an_end_outside_the_fence(to_xy):
    with pytest.raises(ValueError, match="fence"):
        leg(from_xy=(0.0, 0.0), to_xy=to_xy)


@pytest.mark.parametrize("to_xy", [(bm.FENCE_X[0], 0.0), (bm.FENCE_X[1], 0.0),
                                   (0.0, bm.FENCE_Y[0]), (0.0, bm.FENCE_Y[1])])
def test_check_leg_accepts_an_end_exactly_on_the_fence(to_xy):
    assert leg(from_xy=to_xy, to_xy=to_xy) is None


def test_check_leg_length_limit():
    start = (bm.FENCE_X[0], 0.0)
    assert leg(from_xy=start, to_xy=(start[0] + bm.MAX_LEG_M, 0.0)) is None
    with pytest.raises(ValueError, match="longer"):
        leg(from_xy=start, to_xy=(start[0] + bm.MAX_LEG_M + 0.01, 0.0))
    diagonal = bm.MAX_LEG_M / math.sqrt(2)
    assert leg(from_xy=(0.0, 0.0), to_xy=(diagonal, diagonal)) is None
    with pytest.raises(ValueError, match="longer"):
        leg(from_xy=(0.0, 0.0), to_xy=(diagonal + 0.01, diagonal + 0.01))
    with pytest.raises(ValueError, match="longer"):
        leg(from_xy=(bm.FENCE_X[0], bm.FENCE_Y[0]), to_xy=(bm.FENCE_X[1], bm.FENCE_Y[1]))


@pytest.mark.parametrize("speed", [0.0, -1.0, -1e-9, bm.MAX_SPEED_MPS + 0.001, 100.0])
def test_check_leg_refuses_a_bad_speed(speed):
    with pytest.raises(ValueError, match="speed"):
        leg(speed_mps=speed)


@pytest.mark.parametrize("speed", [1e-6, 0.5, bm.MAX_SPEED_MPS])
def test_check_leg_accepts_speeds_up_to_the_limit(speed):
    assert leg(speed_mps=speed) is None


@pytest.mark.parametrize("height", [bm.MIN_ALT_M - 0.001, 0.0, -5.0, bm.MAX_ALT_M + 0.001, 100.0])
def test_check_leg_refuses_a_bad_height(height):
    with pytest.raises(ValueError, match="height"):
        leg(height_m=height)


@pytest.mark.parametrize("height", [bm.MIN_ALT_M, bm.MAX_ALT_M, 10.0])
def test_check_leg_accepts_heights_up_to_the_limits(height):
    assert leg(height_m=height) is None


def test_check_leg_zero_length_leg_is_a_legal_descent():
    assert bm.check_leg((50.0, 50.0), (50.0, 50.0), bm.HANDOVER_ALT_M,
                        bm.APPROACH_SPEED_MPS) is None


# ---- every leg the mission can command is legal -------------------------------------------------

def search_legs():
    """(from, to): SEARCH_ENTRY to the first track, then each track to the next."""
    pts = (bm.SEARCH_ENTRY,) + bm.SEARCH_ROUTE
    return list(zip(pts[:-1], pts[1:]))


def test_launch_to_search_entry_leg_is_legal():
    bm.check_leg(LAUNCH, bm.SEARCH_ENTRY, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)
    bm.check_leg(bm.SEARCH_ENTRY, bm.SEARCH_ENTRY, bm.SEARCH_ALT_M, bm.APPROACH_SPEED_MPS)


@pytest.mark.parametrize("a, b", search_legs())
def test_each_search_leg_is_legal(a, b):
    bm.check_leg(a, b, bm.SEARCH_ALT_M, bm.SEARCH_SPEED_MPS)


@pytest.mark.parametrize("gate", bm.SEARCH_GATES)
@pytest.mark.parametrize("height", [bm.SEARCH_ALT_M, bm.LOW_LOOK_ALT_M])
def test_approach_leg_from_each_gate_is_legal(gate, height):
    bm.check_leg(bm.SEARCH_ROUTE[gate], (bm.APPROACH_MIN_X, bm.APPROACH_Y), height,
                 bm.APPROACH_SPEED_MPS)


def test_last_gate_low_look_leg_is_legal():
    bm.check_leg(bm.SEARCH_ROUTE[-1], bm.SEARCH_ROUTE[-1], bm.LOW_LOOK_ALT_M,
                 bm.APPROACH_SPEED_MPS)


@pytest.mark.parametrize("here", [(bm.APPROACH_MIN_X, bm.APPROACH_Y), (74.0, 29.0),
                                  (58.0, 29.0), (bm.APPROACH_MIN_X + bm.ARRIVE_M, 29.0)])
def test_descent_to_handover_height_is_legal(here):
    bm.check_leg(here, here, bm.HANDOVER_ALT_M, bm.APPROACH_SPEED_MPS)


@pytest.mark.parametrize("point", [bm.PERSON_START, bm.SEARCH_ENTRY, (bm.APPROACH_MIN_X, 29.0)])
def test_return_legs_to_the_hub_are_legal(point):   # the route's own way home: see home_path
    bm.check_leg(point, bm.RETURN_HUB, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)
    bm.check_leg(point, point, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)      # the climb


def test_hub_to_launch_leg_is_legal():
    bm.check_leg(bm.RETURN_HUB, LAUNCH, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)


# ---- the routes ---------------------------------------------------------------------------------

@pytest.mark.parametrize("name, point", (
    [("PERSON_ROUTE", p[:2]) for p in bm.PERSON_ROUTE]
    + [("PERSON_LOOP", p[:2]) for p in bm.PERSON_LOOP]
    + [("SEARCH_ROUTE", p) for p in bm.SEARCH_ROUTE]
    + [("PERSON_START", bm.PERSON_START), ("SEARCH_ENTRY", bm.SEARCH_ENTRY),
       ("RETURN_HUB", bm.RETURN_HUB), ("LAUNCH", LAUNCH)]))
def test_every_point_is_inside_the_fence(name, point):
    assert bm.inside_fence(point), (name, point)


@pytest.mark.parametrize("gate", bm.SEARCH_GATES)
def test_search_gates_lie_on_the_approach_line(gate):
    assert 0 <= gate < len(bm.SEARCH_ROUTE)
    assert bm.SEARCH_ROUTE[gate][1] == bm.APPROACH_Y


def test_search_route_never_goes_west_of_the_approach_limit():
    assert min(x for x, _ in bm.SEARCH_ROUTE) >= bm.APPROACH_MIN_X
    assert bm.SEARCH_ENTRY[0] >= bm.APPROACH_MIN_X
    assert bm.RETURN_HUB[0] >= bm.APPROACH_MIN_X


# ---- PERSON_ROUTE and PERSON_LOOP geometry ------------------------------------------------------

def segment_heading_rad(i):
    a, b = bm.PERSON_ROUTE[i], bm.PERSON_ROUTE[i + 1]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def turn_deg(vertex):
    """Heading change (deg, -180..180) at an interior vertex of PERSON_ROUTE."""
    change = math.degrees(segment_heading_rad(vertex) - segment_heading_rad(vertex - 1))
    return (change + 180.0) % 360.0 - 180.0


def loop_turn_deg(i):
    """Heading change (deg, -180..180) at vertex i of the closed PERSON_LOOP."""
    pts = bm.PERSON_LOOP
    a, b, c = pts[i - 1], pts[i], pts[(i + 1) % len(pts)]
    change = math.degrees(math.atan2(c[1] - b[1], c[0] - b[0])
                          - math.atan2(b[1] - a[1], b[0] - a[0]))
    return (change + 180.0) % 360.0 - 180.0


INTERIOR = range(1, len(bm.PERSON_ROUTE) - 1)
BIG_TURNS = sorted(INTERIOR, key=lambda v: -abs(turn_deg(v)))[:3]      # the sharpest bends
ROUTE_SEGMENTS = list(zip(bm.PERSON_ROUTE[:-1], bm.PERSON_ROUTE[1:]))
LOOP_CLOSED = tuple(bm.PERSON_LOOP) + tuple(bm.PERSON_LOOP[:1])      # () when there is no loop
LOOP_SEGMENTS = list(zip(LOOP_CLOSED[:-1], LOOP_CLOSED[1:]))
MAX_SPACING_M = 10.0


def test_person_route_starts_at_the_person_start():
    assert bm.PERSON_ROUTE[0][:2] == bm.PERSON_START
    assert len(bm.PERSON_ROUTE) >= 3
    assert all(len(p) == 3 for p in bm.PERSON_ROUTE)


def test_path_lengths_are_the_lengths_of_the_tables():
    assert ROUTE_LEN == bm.route_length(bm.PERSON_ROUTE) == PATH.lead_m > 0.0
    assert PATH.loop_m == bm.route_length(LOOP_CLOSED) == LOOP_M
    assert PATH.loop == LOOP_CLOSED
    if bm.PERSON_LOOP:                                     # a loop, when there is one, is a lap
        assert len(bm.PERSON_LOOP) >= 3 and LOOP_M > 0.0
        assert all(len(p) == 3 for p in bm.PERSON_LOOP)
        assert PATH.loop[0] == PATH.loop[-1]               # the lap is closed
    else:
        assert PATH.loop == () and LOOP_M == 0.0 and PATH.loop_tight == []


def test_the_loop_if_there_is_one_starts_where_the_route_ends():
    if bm.PERSON_LOOP:
        assert bm.PERSON_LOOP[0] == bm.PERSON_ROUTE[-1]    # x, y and ground z


def test_the_loop_if_there_is_one_closes_with_a_segment_no_longer_than_the_others():
    if bm.PERSON_LOOP:
        closing = math.dist(bm.PERSON_LOOP[-1][:2], bm.PERSON_LOOP[0][:2])
        assert 0.0 < closing <= MAX_SPACING_M


@pytest.mark.parametrize("vertex", INTERIOR)
def test_no_vertex_of_the_route_turns_back_on_itself(vertex):
    assert abs(turn_deg(vertex)) <= 90.0, (vertex, turn_deg(vertex))


def test_no_vertex_of_the_loop_turns_back_on_itself():
    for i in range(len(bm.PERSON_LOOP)):                   # nothing to check with no loop
        assert abs(loop_turn_deg(i)) <= 90.0, (i, loop_turn_deg(i))


@pytest.mark.parametrize("a, b", ROUTE_SEGMENTS + LOOP_SEGMENTS)
def test_path_spacing_is_short_enough_for_the_bends_to_be_seen(a, b):
    assert 0.0 < math.dist(a[:2], b[:2]) <= MAX_SPACING_M, (a, b)


@pytest.mark.parametrize("point", [p[:2] for p in ALL_POINTS])
def test_the_whole_path_is_inside_the_fence_with_margin(point):
    assert bm.FENCE_X[0] + FENCE_MARGIN_M <= point[0] <= bm.FENCE_X[1] - FENCE_MARGIN_M
    assert bm.FENCE_Y[0] + FENCE_MARGIN_M <= point[1] <= bm.FENCE_Y[1] - FENCE_MARGIN_M


def slope(a, b):
    return abs(b[2] - a[2]) / math.dist(a[:2], b[:2])


@pytest.mark.parametrize("a, b", ROUTE_SEGMENTS + LOOP_SEGMENTS)
def test_no_part_of_the_route_is_steeper_than_the_maximum_slope(a, b):
    assert slope(a, b) <= bm.PERSON_MAX_SLOPE + 1e-9, (a, b)


def in_stretch(stretches, lo, hi):
    return any(s_lo <= lo + 1e-9 and hi - 1e-9 <= s_hi for s_lo, s_hi in stretches)


def test_every_segment_steeper_than_the_steep_slope_lies_inside_a_walked_stretch():
    at, steep = 0.0, []
    for a, b in ROUTE_SEGMENTS:
        length = math.dist(a[:2], b[:2])
        if slope(a, b) > bm.PERSON_STEEP_SLOPE:
            steep.append((at, at + length))
        at += length
    for lo, hi in steep:
        assert in_stretch(PATH.lead_tight, lo, hi), (lo, hi)
    for a, b in LOOP_SEGMENTS:                     # (a lap, if there is one, is walked too)
        if slope(a, b) > bm.PERSON_STEEP_SLOPE:
            assert PATH.loop_tight, (a, b)


def test_the_steepest_part_of_the_route_stays_within_the_vertical_rate_walking_allows():
    # Movement follows the person's height with this vertical speed limit (pursuit.yaml)
    limit = real_pursuit()["/**"]["ros__parameters"]["max_vertical_speed_m_s"]
    steepest = max(slope(a, b) for a, b in ROUTE_SEGMENTS + LOOP_SEGMENTS)
    assert bm.PERSON_WALK_MPS * steepest < limit, (steepest, limit)


def test_the_path_lies_on_the_corridor_line():
    for p in ALL_POINTS:
        assert bm.corridor_offset_m(p[:2]) == pytest.approx(0.0, abs=1e-9)


def test_person_constants_are_ordered():
    assert 0.0 < bm.PERSON_WALK_MPS < bm.PERSON_RUN_ANIM_MPS < bm.PERSON_RUN_MPS
    assert bm.PERSON_RAMP_S > 0.0
    # he reaches the end of the ramp before the lead-in ends, so he does run on it
    assert ROUTE_LEN > bm.PERSON_RAMP_S * (bm.PERSON_WALK_MPS + bm.PERSON_RUN_MPS) / 2
    assert 0.0 < bm.PERSON_ACCEL_MPS2 <= bm.PERSON_STOP_MPS2
    assert bm.PERSON_TIGHT_DEG_PER_M > 0.0 and bm.PERSON_TIGHT_MARGIN_M > 0.0
    assert 0.0 < bm.PERSON_TICK_S <= bm.PERSON_MAX_STEP_S


def test_the_runner_is_slower_than_movement_can_fly():
    assert bm.PERSON_RUN_MPS < real_pursuit()["/**"]["ros__parameters"]["max_forward_m_s"]
    assert bm.PERSON_RUN_MPS < bm.MAX_SPEED_MPS


# ---- point_on_route -----------------------------------------------------------------------------

SEG = [math.dist(a[:2], b[:2]) for a, b in zip(bm.PERSON_ROUTE[:-1], bm.PERSON_ROUTE[1:])]


def test_point_on_route_start_and_facing():
    x, y, z, face = bm.point_on_route(bm.PERSON_ROUTE, 0.0)
    assert (x, y, z) == pytest.approx(bm.PERSON_ROUTE[0])
    assert face == pytest.approx(segment_heading_rad(0))
    assert face == pytest.approx(math.atan2(bm.PERSON_ROUTE[1][1] - bm.PERSON_ROUTE[0][1],
                                           bm.PERSON_ROUTE[1][0] - bm.PERSON_ROUTE[0][0]))


def test_point_on_route_middle_interpolates_z():
    mid = [(a + b) / 2 for a, b in zip(bm.PERSON_ROUTE[0], bm.PERSON_ROUTE[1])]
    x, y, z, face = bm.point_on_route(bm.PERSON_ROUTE, SEG[0] / 2)
    assert (x, y, z) == pytest.approx(mid)
    assert face == pytest.approx(segment_heading_rad(0))
    b, c = bm.PERSON_ROUTE[1], bm.PERSON_ROUTE[2]
    x, y, z, _ = bm.point_on_route(bm.PERSON_ROUTE, SEG[0] + 0.25 * SEG[1])
    assert (x, y, z) == pytest.approx([p + 0.25 * (q - p) for p, q in zip(b, c)])


@pytest.mark.parametrize("index", range(len(bm.PERSON_ROUTE)))
def test_point_on_route_exactly_at_a_vertex(index):
    x, y, z, _ = bm.point_on_route(bm.PERSON_ROUTE, sum(SEG[:index]))
    assert (x, y, z) == pytest.approx(bm.PERSON_ROUTE[index], abs=1e-6)


@pytest.mark.parametrize("s", [ROUTE_LEN + 0.001, 2 * ROUTE_LEN, 1e12])
def test_point_on_route_past_the_end_is_clamped(s):
    x, y, z, face = bm.point_on_route(bm.PERSON_ROUTE, s)
    assert (x, y, z) == pytest.approx(bm.PERSON_ROUTE[-1])
    assert face == pytest.approx(segment_heading_rad(len(bm.PERSON_ROUTE) - 2))


@pytest.mark.parametrize("s", [-0.001, -5.0, -1e9])
def test_point_on_route_negative_s_is_clamped_to_the_start(s):
    assert bm.point_on_route(bm.PERSON_ROUTE, s)[:3] == pytest.approx(bm.PERSON_ROUTE[0])


@pytest.mark.parametrize("vertex", BIG_TURNS)
def test_point_on_route_facing_changes_at_each_big_turn(vertex):
    before = bm.point_on_route(bm.PERSON_ROUTE, sum(SEG[:vertex]) - 0.5)[3]
    after = bm.point_on_route(bm.PERSON_ROUTE, sum(SEG[:vertex]) + 0.5)[3]
    assert before == pytest.approx(segment_heading_rad(vertex - 1))
    assert after == pytest.approx(segment_heading_rad(vertex))
    assert before != pytest.approx(after, abs=math.radians(10.0))


@pytest.mark.parametrize("end, face", [((10.0, 0.0), 0.0), ((0.0, 10.0), math.pi / 2),
                                       ((-10.0, 0.0), math.pi), ((0.0, -10.0), -math.pi / 2),
                                       ((10.0, 10.0), math.pi / 4)])
def test_point_on_route_facing_is_the_direction_of_travel(end, face):
    route = ((0.0, 0.0, 0.0), (end[0], end[1], 1.0))
    assert bm.point_on_route(route, 1.0)[3] == pytest.approx(face)


def test_point_on_route_facing_follows_the_current_segment():
    route = ((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.0, 0.0))
    assert bm.point_on_route(route, 5.0)[3] == pytest.approx(0.0)
    assert bm.point_on_route(route, 15.0)[3] == pytest.approx(math.pi / 2)
    assert bm.point_on_route(route, 15.0)[:2] == pytest.approx((10.0, 5.0))


@pytest.mark.parametrize("route", [(), ((1.0, 2.0, 3.0),)])
def test_point_on_route_needs_two_points(route):
    with pytest.raises(ValueError):
        bm.point_on_route(route, 0.0)


def test_route_length():
    assert ROUTE_LEN == pytest.approx(sum(SEG))
    assert bm.route_length(((0, 0, 9), (3, 4, 0))) == pytest.approx(5.0)    # z is ignored
    assert bm.route_length(((0, 0, 0),)) == 0.0


# ---- person_speed -------------------------------------------------------------------------------

WALK, RUN, RAMP = bm.PERSON_WALK_MPS, bm.PERSON_RUN_MPS, bm.PERSON_RAMP_S


def test_person_speed_defaults_are_the_script_constants():
    assert bm.person_speed(0.0) == WALK
    assert bm.person_speed(RAMP) == RUN
    assert bm.person_speed(RAMP / 2) == bm.person_speed(RAMP / 2, WALK, RUN, RAMP)


@pytest.mark.parametrize("t", [0.0, -1e-9, -1.0, -1e9, float("-inf")])
def test_person_speed_at_or_before_zero_is_walking_pace(t):
    assert bm.person_speed(t, 1.4, 4.0, 30.0) == 1.4


@pytest.mark.parametrize("t, want", [(7.5, 2.05), (15.0, 2.7), (22.5, 3.35),
                                     (1.0, 1.4 + 2.6 / 30)])
def test_person_speed_mid_ramp_is_linear(t, want):
    assert bm.person_speed(t, 1.4, 4.0, 30.0) == pytest.approx(want)


@pytest.mark.parametrize("t", [30.0, 30.001, 31.0, 1e6, float("inf")])
def test_person_speed_at_or_after_the_ramp_is_running_pace(t):
    assert bm.person_speed(t, 1.4, 4.0, 30.0) == 4.0


@pytest.mark.parametrize("t", [-5.0, 0.0, 1.0, 1e6])
@pytest.mark.parametrize("ramp", [0.0, -1.0, -1e9])
def test_person_speed_with_no_ramp_is_running_pace_at_once(t, ramp):
    assert bm.person_speed(t, 1.4, 4.0, ramp) == 4.0


@pytest.mark.parametrize("walk, run, ramp", [(1.4, 4.0, 30.0), (1.0, 1.0, 10.0), (0.5, 6.0, 1.0),
                                             (2.0, 3.0, 0.01)])
def test_person_speed_never_decreases_and_stays_between_walk_and_run(walk, run, ramp):
    last = -1.0
    for i in range(-20, 4 * int(ramp * 10) + 40):
        t = i * 0.1
        speed = bm.person_speed(t, walk, run, ramp)
        assert walk - 1e-12 <= speed <= run + 1e-12
        assert speed >= last - 1e-12
        last = speed


# ---- tight_stretches ----------------------------------------------------------------------------

SQUARE = ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0))


def flat(stretches):
    return [v for stretch in stretches for v in stretch]


def test_a_straight_line_has_no_tight_stretch():
    line = tuple((5.0 * i, 0.0) for i in range(11))
    assert bm.tight_stretches(line) == []
    assert bm.tight_stretches(line, closed=False) == []


def test_a_gently_curving_line_has_no_tight_stretch():
    arc = tuple((50.0 * math.sin(math.radians(2.0 * i)), 50.0 * math.cos(math.radians(2.0 * i)))
                for i in range(30))                    # a 50 m radius, 1.75 deg per metre
    assert bm.tight_stretches(arc) == []


@pytest.mark.parametrize("points", [(), ((0.0, 0.0),), ((0.0, 0.0), (5.0, 0.0)),
                                    ((0.0, 0.0, 9.0), (5.0, 0.0, 9.0))])
def test_an_open_line_of_fewer_than_three_points_has_no_tight_stretch(points):
    assert bm.tight_stretches(points) == []


def test_a_right_angle_in_an_open_line_is_found_and_widened_by_the_margin():
    assert bm.tight_stretches(((0, 0), (10, 0), (10, 10))) == [(8.0, 12.0)]   # 9 deg per metre


def test_the_third_coordinate_is_ignored_for_turns_when_steepness_is_off():
    line = ((0, 0, 5), (10, 0, -3), (10, 10, 40))
    assert bm.tight_stretches(line, steep=math.inf) == [(8.0, 12.0)]
    assert bm.tight_stretches(line, steep=math.inf) == bm.tight_stretches(((0, 0), (10, 0),
                                                                           (10, 10)))


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_left_and_right_turns_are_both_found(sign):
    assert bm.tight_stretches(((0, 0), (10, 0), (10, sign * 10))) == [(8.0, 12.0)]


def test_a_gentle_right_angle_between_long_legs_is_not_tight():
    assert bm.tight_stretches(((0, 0), (30, 0), (30, 30))) == []        # 3 deg per metre


def test_a_u_turn_is_found():
    hairpin = ((0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (0.0, 1.0))
    assert bm.tight_stretches(hairpin) == [(8.0, 13.0)]       # two corners 1 m apart, merged


def test_the_turn_rate_threshold_is_strict():
    corner = ((0, 0), (10, 0), (10, 10))                      # exactly 9 deg per metre
    assert bm.tight_stretches(corner, deg_per_m=9.0) == []
    assert bm.tight_stretches(corner, deg_per_m=9.0 - 1e-6) == [(8.0, 12.0)]
    assert bm.tight_stretches(corner, deg_per_m=9.0 + 1e-6) == []


def test_the_turn_is_measured_per_metre_of_the_two_legs_either_side():
    # a 90 degree turn between a 2 m and an 18 m leg: 90 / 10 = 9 deg per metre
    assert bm.tight_stretches(((0, 0), (2, 0), (2, 18)), deg_per_m=8.99) == [(0.0, 4.0)]
    assert bm.tight_stretches(((0, 0), (2, 0), (2, 18)), deg_per_m=9.01) == []


def test_a_huge_threshold_finds_nothing_and_a_zero_one_finds_every_bend():
    hairpin = ((0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (0.0, 1.0))
    assert bm.tight_stretches(hairpin, deg_per_m=1e9) == []
    wiggle = ((0, 0), (10, 0), (20, 0.1), (30, 0.1))              # two bends of 0.6 degrees
    found = bm.tight_stretches(wiggle, deg_per_m=0.0)
    assert len(found) == 2
    assert flat(found) == pytest.approx(flat([(8.0, 12.0), (18.0, 22.0)]), abs=1e-3)
    assert bm.tight_stretches(wiggle) == []


@pytest.mark.parametrize("margin, want", [(0.0, [(10.0, 10.0)]), (2.0, [(8.0, 12.0)]),
                                          (5.0, [(5.0, 15.0)])])
def test_the_margin_widens_a_stretch_on_both_sides(margin, want):
    assert bm.tight_stretches(((0, 0), (10, 0), (10, 10)), margin_m=margin) == want


def test_an_open_line_clips_its_stretches_to_the_line():
    assert bm.tight_stretches(((0, 0), (1, 0), (1, 10))) == [(0.0, 3.0)]          # starts at 0
    assert bm.tight_stretches(((0, 0), (10, 0), (10, 1))) == [(8.0, 11.0)]        # ends at 11


def test_corners_closer_than_two_margins_merge_and_those_further_apart_do_not():
    def zigzag(gap):
        return ((0, 0), (10, 0), (10, gap), (20, gap))

    # the corners are at 10 m and 10 + gap m along; each stretch is 2 m either side
    assert bm.tight_stretches(zigzag(3.0)) == [(8.0, 15.0)]
    assert bm.tight_stretches(zigzag(4.0)) == [(8.0, 16.0)]              # just touching
    assert flat(bm.tight_stretches(zigzag(4.01))) == pytest.approx(
        flat([(8.0, 12.0), (12.01, 16.01)]))
    assert bm.tight_stretches(zigzag(8.0)) == [(8.0, 12.0), (16.0, 20.0)]


def test_a_closed_line_also_judges_the_corner_that_joins_the_last_point_to_the_first():
    open_found = bm.tight_stretches(SQUARE, closed=False)
    closed_found = bm.tight_stretches(SQUARE, closed=True)
    assert open_found == [(8.0, 12.0), (18.0, 22.0)]           # two interior corners only
    assert closed_found == [(-2.0, 2.0), (8.0, 12.0), (18.0, 22.0), (28.0, 32.0), (38.0, 42.0)]


def test_a_closed_line_lets_a_stretch_run_past_the_end_and_before_the_start():
    found = bm.tight_stretches(SQUARE, closed=True)
    assert found[0][0] < 0.0 and found[-1][1] > 40.0           # the corner at the start, twice
    assert found[-1] == (38.0, 42.0)


def test_a_closed_circle_polygon_is_one_long_tight_stretch_when_it_turns_fast_enough():
    n, radius = 16, 5.0                  # 22.5 deg every 1.95 m: 11.5 deg per metre
    circle = tuple((radius * math.cos(2 * math.pi * i / n), radius * math.sin(2 * math.pi * i / n))
                   for i in range(n))
    found = bm.tight_stretches(circle, closed=True)
    assert len(found) == 1
    assert found[0][0] <= -bm.PERSON_TIGHT_MARGIN_M + 1e-9
    perimeter = sum(math.dist(circle[i - 1], circle[i]) for i in range(n))
    assert found[0][1] >= perimeter + bm.PERSON_TIGHT_MARGIN_M - 1e-9


@pytest.mark.parametrize("closed", [False, True])
@pytest.mark.parametrize("points", [SQUARE, ((0, 0), (10, 0), (10, 1), (0, 1), (0, 5)),
                                    tuple((p[0], p[1]) for p in bm.PERSON_ROUTE),
                                    tuple((p[0], p[1]) for p in SYN_LOOP)])
def test_stretches_are_sorted_separate_and_not_empty(points, closed):
    found = bm.tight_stretches(points, closed=closed)
    assert all(lo < hi for lo, hi in found)
    assert all(a[1] < b[0] for a, b in zip(found[:-1], found[1:]))


def test_the_defaults_are_the_person_constants():
    assert bm.tight_stretches(SQUARE, True) == bm.tight_stretches(
        SQUARE, True, bm.PERSON_TIGHT_DEG_PER_M, bm.PERSON_TIGHT_MARGIN_M)
    assert bm.tight_stretches(SQUARE, True, deg_per_m=bm.PERSON_TIGHT_DEG_PER_M + 4.0) == []


def vertex_positions(points, closed):
    """(metres along, turn rate in deg per metre) at each vertex that has two legs."""
    pts = [p[:2] for p in points]
    n = len(pts)
    out, at = [], 0.0
    for i in range(n):
        leg_in = math.dist(pts[i - 1], pts[i]) if (i or closed) else None
        leg_out = math.dist(pts[i], pts[(i + 1) % n]) if (i < n - 1 or closed) else None
        if leg_in and leg_out:
            a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
            turn = math.degrees(math.atan2(c[1] - b[1], c[0] - b[0])
                                - math.atan2(b[1] - a[1], b[0] - a[0]))
            turn = abs((turn + 180.0) % 360.0 - 180.0)
            out.append((at, turn / (0.5 * (leg_in + leg_out))))
        if i < n - 1:
            at += math.dist(pts[i], pts[i + 1])
    return out


@pytest.mark.parametrize("points, closed", [(bm.PERSON_ROUTE, False), (SYN_LEAD, False),
                                          (SYN_LOOP, True)])
def test_every_fast_turn_in_the_real_paths_lies_in_a_stretch_and_no_stretch_is_empty(points,
                                                                                    closed):
    found = bm.tight_stretches(points, closed=closed, steep=math.inf)     # turns only
    verts = vertex_positions(points, closed)
    tight = [at for at, rate in verts if rate > bm.PERSON_TIGHT_DEG_PER_M]
    assert tight
    for at in tight:
        assert any(lo <= at <= hi for lo, hi in found), at
    if closed:                         # the lap's start is also its end: the corner counts twice
        total = bm.route_length(tuple(points) + (points[0],))
        tight = tight + [at + total for at in tight]
    for lo, hi in found:        # every stretch is there because of a fast vertex inside it
        assert any(lo <= at <= hi for at in tight), (lo, hi)
    for at, rate in verts:      # and a slow vertex far from any fast one is not in a stretch
        if rate <= bm.PERSON_TIGHT_DEG_PER_M and min(abs(at - t) for t in tight) > 3.0:
            assert not any(lo <= at <= hi for lo, hi in found), at


def test_the_real_paths_stretches_lie_on_the_paths():
    margin = bm.PERSON_TIGHT_MARGIN_M
    assert PATH.lead_tight == bm.tight_stretches(bm.PERSON_ROUTE)
    assert all(0.0 <= lo < hi <= LEAD_M for lo, hi in PATH.lead_tight)
    if bm.PERSON_LOOP:
        assert PATH.loop_tight == bm.tight_stretches(bm.PERSON_LOOP, closed=True)
    else:
        assert PATH.loop_tight == []
    assert all(-margin <= lo < hi <= LOOP_M + margin for lo, hi in PATH.loop_tight)


def test_the_synthetic_path_has_the_stretches_worked_out_by_hand():
    assert SLEAD_M == 400.0 and SLOOP_M == 320.0
    assert SPATH.lead_tight == [(198.0, 202.0)]                   # the right angle at 200 m
    assert SPATH.loop_tight == [(-2.0, 2.0), (148.0, 152.0), (158.0, 162.0), (308.0, 312.0),
                                (318.0, 322.0)]                   # the four corners of the lap


# ---- PersonPath ---------------------------------------------------------------------------------

def in_tight(s, path=SPATH):
    """True when s metres along the path is inside a stretch he has to walk; worked out from
    the stretches alone, without PersonPath.to_tight_m."""
    if s < path.lead_m:
        return any(lo <= s <= hi for lo, hi in path.lead_tight)
    if not path.loop:
        return False
    lap = (s - path.lead_m) % path.loop_m
    return any(lo <= lap + k * path.loop_m <= hi for lo, hi in path.loop_tight
               for k in (-1, 0, 1))


def test_path_defaults_are_the_real_route_and_loop():
    assert PATH.lead == tuple(bm.PERSON_ROUTE)
    assert PATH.loop == LOOP_CLOSED
    assert PATH.lead_tight == bm.tight_stretches(bm.PERSON_ROUTE)
    assert PATH.loop_tight == (bm.tight_stretches(bm.PERSON_LOOP, closed=True)
                               if bm.PERSON_LOOP else [])


def test_the_path_does_not_change_the_route_it_is_given():
    lead = ((0.0, 0.0, 0.0), (10.0, 0.0, 0.0))
    loop = ((10.0, 0.0, 0.0), (10.0, 10.0, 0.0), (0.0, 10.0, 0.0))
    path = bm.PersonPath(lead=list(lead), loop=list(loop))
    assert loop == ((10.0, 0.0, 0.0), (10.0, 10.0, 0.0), (0.0, 10.0, 0.0))
    assert path.loop[-1] == loop[0] and len(path.loop) == len(loop) + 1


def test_the_path_starts_at_the_route_start_with_the_route_heading():
    x, y, z, face = PATH.point(0.0)
    assert (x, y, z) == pytest.approx(bm.PERSON_ROUTE[0])
    assert face == pytest.approx(segment_heading_rad(0))


@pytest.mark.parametrize("path", [PATH, SPATH], ids=["real", "synthetic"])
@pytest.mark.parametrize("fraction", [0.0, 0.01, 0.25, 0.5, 0.99999])
def test_on_the_lead_the_path_is_the_route(path, fraction):
    s = fraction * path.lead_m
    assert path.point(s) == bm.point_on_route(path.lead, s)


@pytest.mark.parametrize("s", [-1.0, -1e9])
def test_before_the_start_the_path_is_the_start(s):
    assert PATH.point(s)[:3] == pytest.approx(bm.PERSON_ROUTE[0])


@LAPS
@pytest.mark.parametrize("eps", [1e-9, 1e-3, 0.05, 0.5])
def test_the_path_is_continuous_at_the_join_of_lead_and_loop(path, eps):
    before, after = path.point(path.lead_m - eps), path.point(path.lead_m + eps)
    assert math.dist(before[:2], after[:2]) <= 2 * eps + 1e-9
    assert abs(before[2] - after[2]) <= 0.1 * 2 * eps + 1e-9
    assert path.point(path.lead_m)[:3] == pytest.approx(path.loop[0])


@LAPS
@pytest.mark.parametrize("eps", [1e-9, 1e-3, 0.05, 0.5])
def test_the_path_is_continuous_where_a_lap_wraps_round(path, eps):
    end = path.lead_m + path.loop_m
    before, after = path.point(end - eps), path.point(end + eps)
    assert math.dist(before[:2], after[:2]) <= 2 * eps + 1e-9
    assert abs(before[2] - after[2]) <= 0.1 * 2 * eps + 1e-9
    assert path.point(end)[:3] == pytest.approx(path.point(path.lead_m)[:3], abs=1e-6)


@LAPS
@pytest.mark.parametrize("fraction", [0.001, 0.1, 0.4, 0.999])      # (not at a corner: facing)
@pytest.mark.parametrize("laps", [1, 2, 5, 40])
def test_beyond_the_lead_the_position_repeats_every_loop_length(path, fraction, laps):
    s = path.lead_m + fraction * path.loop_m
    assert path.point(s + laps * path.loop_m) == pytest.approx(path.point(s), abs=1e-6)


@LAPS
@pytest.mark.parametrize("beyond", [0.0, 1.0, 100.0, 1e4, 1e6, 1e9])
def test_beyond_the_lead_he_is_always_on_the_loop(path, beyond):
    x, y, z, _ = path.point(path.lead_m + beyond)
    assert min(dist_to_segment((x, y), a[:2], b[:2])
               for a, b in zip(path.loop[:-1], path.loop[1:])) < 1e-4
    assert all(math.isfinite(v) for v in (x, y, z))


def test_the_synthetic_path_is_where_it_should_be_by_hand():
    assert SPATH.point(100.0)[:3] == pytest.approx((100.0, 0.0, 0.0))
    assert SPATH.point(300.0)[:3] == pytest.approx((200.0, 100.0, 0.0))
    assert SPATH.point(400.0 + 75.0)[:3] == pytest.approx((275.0, 200.0, 0.0))
    assert SPATH.point(400.0 + 155.0)[:3] == pytest.approx((350.0, 205.0, 0.0))
    assert SPATH.point(400.0 + 240.0)[:3] == pytest.approx((270.0, 210.0, 0.0))
    assert SPATH.point(400.0 + 315.0)[:3] == pytest.approx((200.0, 205.0, 0.0))
    assert SPATH.point(400.0 + 320.0 + 75.0)[:3] == pytest.approx((275.0, 200.0, 0.0))


def test_a_custom_path_is_built_from_what_it_is_given():
    lead = ((0.0, 0.0, 1.0), (10.0, 0.0, 2.0))
    loop = ((10.0, 0.0, 2.0), (10.0, 10.0, 2.0), (0.0, 10.0, 2.0), (0.0, 0.0, 2.0))
    path = bm.PersonPath(lead=lead, loop=loop)
    assert (path.lead_m, path.loop_m) == (10.0, 40.0)
    assert path.point(5.0)[:3] == pytest.approx((5.0, 0.0, 1.5))
    assert path.point(15.0)[:3] == pytest.approx((10.0, 5.0, 2.0))
    assert path.point(10.0 + 40.0 + 25.0)[:3] == pytest.approx((0.0, 5.0, 2.0))
    assert path.lead_tight == []
    assert path.loop_tight == [(-2.0, 2.0), (8.0, 12.0), (18.0, 22.0), (28.0, 32.0), (38.0, 42.0)]


def reference_to_tight(path, s):
    """Metres from s to the next stretch he has to walk, by listing every stretch on the
    way in absolute metres (the loop ones for many laps) and picking the nearest."""
    stretches = list(path.lead_tight)
    for k in range(-1, 80 if path.loop else 0):
        base = path.lead_m + k * path.loop_m
        for lo, hi in path.loop_tight:
            lo, hi = max(base + lo, path.lead_m), base + hi       # a stretch exists on the loop
            if hi >= lo:
                stretches.append((lo, hi))
    ahead = [max(0.0, lo - s) for lo, hi in stretches if hi >= s]
    return min(ahead, default=math.inf)


SQUARE_PATH = bm.PersonPath(
    lead=((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    loop=((10.0, 0.0, 0.0), (10.0, 10.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 0.0)))


@pytest.mark.parametrize("path", [PATH, SPATH, SQUARE_PATH, OPEN_SYN, LOOPED_PATH],
                         ids=["real", "synthetic", "square", "synthetic-open", "real-with-laps"])
def test_to_tight_m_agrees_with_a_list_of_every_stretch(path):
    top = path.lead_m + 2.2 * path.loop_m + 20.0
    for i in range(0, int(top * 2)):
        s = i * 0.5
        assert path.to_tight_m(s) == pytest.approx(reference_to_tight(path, s), abs=1e-9), s


@BOTH
def test_to_tight_m_is_zero_inside_a_stretch_and_at_its_edges(path):
    inside = 1e-9                             # the edges themselves, less float rounding
    for lo, hi in path.lead_tight:
        for s in (lo, (lo + hi) / 2, hi - inside):
            assert path.to_tight_m(s) == 0.0
    for lo, hi in path.loop_tight:
        for s in (lo, (lo + hi) / 2, hi - inside):
            for laps in (0, 4):
                if s >= 0.0:                 # a stretch before the lap's start is on the lead
                    assert path.to_tight_m(path.lead_m + s + laps * path.loop_m) == pytest.approx(
                        0.0, abs=1e-9)


def test_to_tight_m_on_the_synthetic_path_counts_down_one_for_one_by_hand():
    assert SPATH.to_tight_m(0.0) == 198.0
    assert SPATH.to_tight_m(10.0) == 188.0
    assert SPATH.to_tight_m(197.0) == 1.0
    assert SPATH.to_tight_m(198.0) == 0.0 and SPATH.to_tight_m(200.0) == 0.0
    assert SPATH.to_tight_m(201.9) == 0.0
    # past the bend the next stretch is the start of the first lap (inside the closing U-turn)
    assert SPATH.to_tight_m(203.0) == 197.0
    assert SPATH.to_tight_m(SLEAD_M) == 0.0
    assert SPATH.to_tight_m(SLEAD_M + 3.0) == 145.0
    assert SPATH.to_tight_m(SLEAD_M + 100.0) == 48.0
    assert SPATH.to_tight_m(SLEAD_M + 150.0) == 0.0
    assert SPATH.to_tight_m(SLEAD_M + 155.0) == 3.0
    assert SPATH.to_tight_m(SLEAD_M + 165.0) == 143.0
    assert SPATH.to_tight_m(SLEAD_M + 315.0) == 3.0
    assert SPATH.to_tight_m(SLEAD_M + 319.0) == 0.0
    assert SPATH.to_tight_m(SLEAD_M + SLOOP_M + 3.0) == 145.0


@LAPS
def test_to_tight_m_after_the_last_bend_of_the_lead_counts_to_the_start_of_the_laps(path):
    # the first lap begins inside the stretch of the U-turn that closes it, so he must be
    # walking by the time he gets there
    after = path.lead_tight[-1][1] + 1.0
    assert path.to_tight_m(after) == pytest.approx(path.lead_m - after)
    assert path.to_tight_m(path.lead_m) == 0.0


@OPEN
def test_to_tight_m_with_no_loop_has_nothing_to_look_forward_to_after_the_last_bend(path):
    last = path.lead_tight[-1]
    assert path.to_tight_m(last[1] + 0.5) == math.inf
    assert path.to_tight_m(path.lead_m) == math.inf
    assert path.to_tight_m(path.lead_m + 1e6) == math.inf
    assert path.to_tight_m(0.0) == path.lead_tight[0][0]
    assert path.to_tight_m(path.lead_tight[0][0] - 1.0) == pytest.approx(1.0)


@LAPS
def test_to_tight_m_on_the_loop_is_periodic_by_the_loop_length(path):
    for fraction in (0.0001, 0.003, 0.2, 0.47, 0.5, 0.9, 0.999):
        lap_s = fraction * path.loop_m
        base = path.to_tight_m(path.lead_m + lap_s)
        for laps in (1, 2, 7):
            assert path.to_tight_m(path.lead_m + lap_s + laps * path.loop_m) == pytest.approx(base)


@BOTH
def test_to_tight_m_is_never_negative_and_drops_at_most_one_per_metre(path):
    last = None
    for i in range(0, int((path.lead_m + 2 * path.loop_m) * 2)):
        s = i / 2.0
        here = path.to_tight_m(s)
        assert here >= 0.0
        assert here < math.inf or not path.loop              # only a path with no laps runs out
        if last is not None:
            assert here >= last - 0.5 - 1e-9              # 0.5 m further on: 0.5 m nearer, at most
        last = here


def test_to_tight_m_with_no_stretch_at_all_is_infinite():
    n, radius = 360, 500.0                                # 1 degree every 8.7 m: 0.11 deg per m
    circle = tuple((radius * math.cos(2 * math.pi * i / n), radius * math.sin(2 * math.pi * i / n),
                    0.0) for i in range(n))
    path = bm.PersonPath(lead=((radius, -100.0, 0.0), circle[0]), loop=circle)
    assert path.loop_tight == [] and path.lead_tight == []
    assert path.to_tight_m(0.0) == math.inf and path.to_tight_m(1e6) == math.inf


# -- a path with no loop

@OPEN
def test_an_open_path_has_no_loop(path):
    assert path.loop == () and path.loop_m == 0.0 and path.loop_tight == []
    assert path.lead_m == bm.route_length(path.lead)


@OPEN
def test_an_open_path_clamps_at_the_end_of_the_route(path):
    end = path.lead[-1]
    for beyond in (0.0, 0.001, 1.0, 1e6, 1e12):
        x, y, z, face = path.point(path.lead_m + beyond)
        assert (x, y, z) == pytest.approx(end)
        assert face == pytest.approx(bm.point_on_route(path.lead, path.lead_m)[3])
    assert path.point(path.lead_m - 1.0)[:2] != pytest.approx(end[:2])


@OPEN
def test_an_open_path_to_end_m_counts_down_to_zero_and_stays_there(path):
    assert path.to_end_m(0.0) == path.lead_m
    assert path.to_end_m(10.0) == pytest.approx(path.lead_m - 10.0)
    assert path.to_end_m(path.lead_m) == 0.0
    assert path.to_end_m(path.lead_m + 5.0) == 0.0
    assert path.to_end_m(1e9) == 0.0
    assert path.to_end_m(-5.0) == pytest.approx(path.lead_m + 5.0)


@LAPS
def test_a_path_with_laps_never_ends(path):
    for s in (0.0, path.lead_m, path.lead_m + path.loop_m, 1e9):
        assert path.to_end_m(s) == math.inf


def test_the_synthetic_open_path_by_hand():
    assert OPEN_SYN.lead_m == 400.0 and OPEN_SYN.loop_m == 0.0
    assert OPEN_SYN.lead_tight == [(198.0, 202.0)] and OPEN_SYN.loop_tight == []
    assert OPEN_SYN.point(100.0)[:3] == pytest.approx((100.0, 0.0, 0.0))
    assert OPEN_SYN.point(400.0)[:3] == pytest.approx((200.0, 200.0, 0.0))
    assert OPEN_SYN.point(900.0)[:3] == pytest.approx((200.0, 200.0, 0.0))
    assert OPEN_SYN.to_end_m(150.0) == 250.0
    assert OPEN_SYN.to_tight_m(203.0) == math.inf



# ---- PersonScript -------------------------------------------------------------------------------
# Most of these run on the small synthetic path (SPATH) so the numbers can be checked by hand;
# the properties that must hold on any path also run on the real tables.

WALK, RUN, RAMP = bm.PERSON_WALK_MPS, bm.PERSON_RUN_MPS, bm.PERSON_RAMP_S
ACCEL, STOP = bm.PERSON_ACCEL_MPS2, bm.PERSON_STOP_MPS2
STEPS = [1.0 / 30.0, 0.05, 0.2, 0.5]
def pace_floor(path):
    """The slowest he walks while moving: walking pace, or on a route that ends, the pace of
    his last step at the end."""
    return WALK if path.loop else min(WALK, bm.PERSON_END_MPS)


def dist_to_path(p, path=SPATH):
    """Distance from (x, y) to the lead or the loop, worked out independently of PersonPath."""
    segments = list(zip(path.lead[:-1], path.lead[1:])) + list(zip(path.loop[:-1], path.loop[1:]))
    return min(dist_to_segment(p, a[:2], b[:2]) for a, b in segments)


def moving_script(seconds=0.0, dt=0.05, path=SPATH, **kwargs):
    script = bm.PersonScript(path=path, **kwargs)
    script.start_moving()
    for _ in range(int(round(seconds / dt))):
        script.step(dt)
    return script


def advance_until(script, done, dt=0.05, limit_s=20000.0):
    n = 0
    while not done(script):
        script.step(dt)
        n += 1
        assert n * dt < limit_s, "never got there"
    return script


def on_the_laps(extra_m=10.0, dt=0.05, path=SPATH):
    return advance_until(moving_script(path=path), lambda p: p.s >= path.lead_m + extra_m, dt)


def running_on_the_laps(dt=0.05, path=SPATH):
    """On a lap, at full speed, on a straight."""
    p = advance_until(moving_script(path=path),
                      lambda p: p.s >= path.lead_m + 20.0 and p.v == RUN and not in_tight(
                          p.s, path), dt)
    return p


def stopped_script(path=SPATH):
    p = running_on_the_laps(path=path)
    p.stop()
    return advance_until(p, lambda p: p.phase == "stopped")


def scenarios():
    """(name, builder) for a script in every phase and place, on the synthetic path."""
    def stand():
        return bm.PersonScript(path=SPATH)

    def just_started():
        return moving_script(0.0)

    def mid_ramp():
        return moving_script(10.0)

    def running():
        return moving_script(31.0)

    def in_a_bend():
        lo = SPATH.lead_tight[0][0]
        return advance_until(moving_script(), lambda p: p.s >= lo + 1.0)

    def laps():
        return on_the_laps(30.0)

    def stopping():
        p = running_on_the_laps()
        p.stop()
        p.step(0.5)
        return p
    return [("stand", stand), ("just_started", just_started), ("mid_ramp", mid_ramp),
            ("running", running), ("in_a_bend", in_a_bend), ("laps", laps),
            ("stopping", stopping), ("stopped", stopped_script)]


SCENARIOS = scenarios()


def test_the_scenarios_are_in_the_phase_their_names_say():
    built = dict((name, make()) for name, make in SCENARIOS)
    assert built["stand"].phase == "stand"
    assert built["just_started"].phase == "move" and built["just_started"].s == 0.0
    assert built["mid_ramp"].phase == "move" and 0.0 < built["mid_ramp"].t < bm.PERSON_RAMP_S
    assert built["running"].phase == "move" and built["running"].t > bm.PERSON_RAMP_S
    assert built["in_a_bend"].phase == "move" and in_tight(built["in_a_bend"].s)
    assert built["laps"].phase == "move" and built["laps"].s >= SLEAD_M + 30.0
    assert built["stopping"].phase == "stopping" and built["stopping"].v > 0.0
    assert built["stopped"].phase == "stopped"


@BOTH
def test_person_stands_still_until_start_moving(path):
    p = bm.PersonScript(path=path)
    assert (p.phase, p.speed(), p.v, p.wanted_speed()) == ("stand", 0.0, 0.0, 0.0)
    assert (p.x, p.y, p.z) == path.lead[0]
    for dt in (0.05, 1.0, 10.0, 1e6):
        assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.phase, p.s, p.t, p.v) == (*path.lead[0], "stand", 0.0, 0.0, 0.0)
    assert p.face == 0.0                                   # looks east, at the lagoon


def test_person_constructor_defaults():
    p = bm.PersonScript()
    assert (p.walk_mps, p.run_mps, p.ramp_s) == (WALK, RUN, RAMP)
    assert isinstance(p.path, bm.PersonPath) and p.path.lead_m == LEAD_M
    assert (p.x, p.y, p.z) == bm.PERSON_ROUTE[0]


def test_person_constructor_takes_the_path_it_is_given():
    p = bm.PersonScript(path=SPATH)
    assert p.path is SPATH and (p.x, p.y, p.z) == SYN_LEAD[0]
    p.start_moving()
    for _ in range(int((SLEAD_M + SLOOP_M) / 0.05 / 2.0)):
        p.step(0.05)
    assert dist_to_path((p.x, p.y)) < 1e-6
    assert p.s > SLEAD_M + SLOOP_M


def test_start_moving_sets_off_at_walking_pace():
    p = bm.PersonScript(path=SPATH)
    p.start_moving()
    assert p.phase == "move" and p.speed() == WALK and p.v == WALK
    assert (p.x, p.y, p.z) == SYN_LEAD[0]                  # asking does not move him
    assert p.s == 0.0 and p.t == 0.0


def test_start_moving_twice_does_not_restart_the_run():
    p = moving_script(5.0)
    state = (p.s, p.t, p.phase, p.speed(), p.v)
    p.start_moving()
    assert (p.s, p.t, p.phase, p.speed(), p.v) == state


def test_start_moving_after_he_stopped_is_ignored():
    p = stopped_script()
    where = (p.x, p.y, p.s)
    p.start_moving()
    assert p.phase == "stopped" and p.speed() == 0.0
    assert p.step(10.0) == 0.0 and p.phase == "stopped" and (p.x, p.y, p.s) == where


def test_start_moving_while_he_is_stopping_is_ignored():
    p = dict(SCENARIOS)["stopping"]()
    v = p.v
    p.start_moving()
    assert p.phase == "stopping" and p.v == v


def test_speed_is_zero_unless_he_is_moving_or_stopping():
    assert bm.PersonScript(path=SPATH).speed() == 0.0
    assert stopped_script().speed() == 0.0
    assert moving_script(3.0).speed() > 0.0
    assert dict(SCENARIOS)["stopping"]().speed() > 0.0


# -- speed

@BOTH
@pytest.mark.parametrize("dt", STEPS)
def test_his_speed_never_exceeds_the_run_and_does_reach_it(path, dt):
    p = moving_script(path=path)
    speeds = []
    while p.s < path.lead_m + 1.2 * path.loop_m and p.phase == "move":
        p.step(dt)
        if p.phase == "move":                  # (he comes to a stand at the end of an open route)
            speeds.append(p.v)
    assert max(speeds) <= RUN + 1e-9
    assert max(speeds) == pytest.approx(RUN)
    assert min(speeds) >= pace_floor(path) - 1e-9  # and never drops below walking pace


@pytest.mark.parametrize("walk, run, ramp", [(1.0, 2.0, 10.0), (1.4, 5.0, 5.0), (2.0, 2.0, 1.0),
                                             (0.5, 1.0, 100.0)])
def test_custom_speeds_set_both_the_floor_and_the_ceiling(walk, run, ramp):
    p = moving_script(walk_mps=walk, run_mps=run, ramp_s=ramp)
    speeds = []
    for _ in range(6000):
        p.step(0.05)
        speeds.append(p.v)
    assert max(speeds) <= run + 1e-9 and min(speeds) >= walk - 1e-9
    assert max(speeds) == pytest.approx(run, abs=0.01)


@BOTH
@pytest.mark.parametrize("dt", STEPS)
def test_he_walks_at_most_walking_pace_inside_every_bend(path, dt):
    # one step of braking is the most he can be late slowing down: see PersonScript.step
    slack = 2.0 * ACCEL * dt
    p = moving_script(path=path)
    inside = 0
    while p.s < path.lead_m + 1.2 * path.loop_m:
        p.step(dt)
        if in_tight(p.s, path):
            inside += 1
            assert p.v <= WALK + slack, (p.s, p.v)
    assert inside > 1.0 / dt                      # he did spend time in them


@pytest.mark.parametrize("dt", [0.05, 0.2])
def test_in_the_middle_of_every_bend_he_is_at_walking_pace_exactly(dt):
    p = moving_script()
    middles = [(lo + hi) / 2 for lo, hi in SPATH.lead_tight]
    middles += [SLEAD_M + k * SLOOP_M + (lo + hi) / 2 for k in range(2)
                for lo, hi in SPATH.loop_tight if lo > 0.0]
    seen = []
    while p.s < SLEAD_M + 2 * SLOOP_M:
        before = p.s
        p.step(dt)
        for mid in middles:
            if before < mid <= p.s:
                seen.append(p.v)
    assert len(seen) == len(middles)
    assert seen == pytest.approx([WALK] * len(seen), abs=1e-6)


def test_he_slows_for_a_bend_no_later_than_the_stopping_distance_allows():
    # at full speed on the lead he must be at walking pace when the bend starts, braking at
    # no more than twice the rate he accelerates
    p = moving_script()
    lo = SPATH.lead_tight[0][0]
    advance_until(p, lambda p: p.v == RUN)
    assert p.s < lo - 5.0                                     # the straight is long enough
    brake_m = (RUN ** 2 - WALK ** 2) / (2 * 2 * ACCEL)        # at the braking rate
    assert lo - p.s > brake_m                                 # so he really had room
    advance_until(p, lambda p: p.s >= lo - brake_m / 2)
    assert p.v < RUN                                          # already slowing, well before
    advance_until(p, lambda p: p.s >= lo)
    assert p.v <= WALK + 0.1


def test_he_speeds_up_again_after_a_bend():
    hi = SPATH.lead_tight[-1][1]
    p = advance_until(moving_script(), lambda p: p.s > hi + 1.0)
    assert p.v < RUN
    advance_until(p, lambda p: p.s > hi + 30.0)
    assert p.v == RUN


def test_the_wanted_speed_is_the_ramp_when_no_bend_is_near():
    p = moving_script(10.0)
    assert p.wanted_speed() == pytest.approx(bm.person_speed(p.t))
    assert WALK < p.wanted_speed() < RUN
    p = moving_script(0.0)
    assert p.wanted_speed() == WALK


def test_the_wanted_speed_is_the_run_once_the_ramp_is_over_and_no_bend_is_near():
    p = moving_script()
    p.t, p.s = RAMP + 50.0, 5.0                       # past the ramp, a long way from a bend
    assert p.wanted_speed() == RUN


@pytest.mark.parametrize("ahead", [0.0, 0.5, 1.0, 5.0, 20.0])
def test_the_wanted_speed_before_a_bend_allows_braking_at_the_acceleration_rate(ahead):
    p = moving_script()
    p.t, p.v = RAMP + 50.0, RUN
    p.s = SPATH.lead_tight[0][0] - ahead
    want = min(RUN, math.sqrt(WALK ** 2 + 2.0 * ACCEL * ahead))
    assert p.wanted_speed() == pytest.approx(want)
    assert p.wanted_speed() >= WALK


@BOTH
def test_the_wanted_speed_is_never_below_walking_pace_or_above_the_run_while_moving(path):
    p = moving_script(path=path)
    while p.s < path.lead_m + 0.5 * path.loop_m and p.phase == "move":
        p.step(0.2)
        if p.phase != "move":
            break
        assert pace_floor(path) - 1e-9 <= p.wanted_speed() <= RUN + 1e-9


def test_the_wanted_speed_is_zero_once_told_to_stop():
    p = running_on_the_laps()
    assert p.wanted_speed() == RUN
    p.stop()
    assert p.wanted_speed() == 0.0
    assert stopped_script().wanted_speed() == 0.0


# -- acceleration

@BOTH
@pytest.mark.parametrize("dt", STEPS)
def test_he_never_speeds_up_faster_than_the_acceleration_limit_or_brakes_harder_than_twice_it(
        path, dt):
    p = moving_script(path=path)
    last = p.v
    while p.s < path.lead_m + 1.2 * path.loop_m:
        p.step(dt)
        if p.phase != "move":                      # the last step of an open route: see below
            break
        change = p.v - last
        assert change <= ACCEL * dt + 1e-9, (p.s, change)
        assert change >= -2.0 * ACCEL * dt - 1e-9, (p.s, change)
        last = p.v


@pytest.mark.parametrize("dt", STEPS)
def test_he_does_accelerate_at_the_full_limit_after_a_bend(dt):
    p = advance_until(moving_script(), lambda p: p.s > SPATH.lead_tight[-1][1] + 0.5, dt)
    v0 = p.v
    p.step(dt)
    assert p.v - v0 == pytest.approx(ACCEL * dt)


def test_distance_moved_per_step_is_the_mean_of_the_speeds_before_and_after():
    p = moving_script()
    for _ in range(3000):
        before_v, before_s = p.v, p.s
        moved = p.step(0.05)
        assert moved == pytest.approx(p.s - before_s)
        assert moved == pytest.approx(0.5 * (before_v + p.v) * 0.05)


@pytest.mark.parametrize("dt", [0.05, 0.25, 1.0])
def test_distance_after_a_time_inside_the_ramp_follows_the_ramp_to_within_one_step_of_lag(dt):
    seconds = 20.0                                     # the ramp's slope is below the acceleration
    p = moving_script(seconds, dt=dt)
    want = WALK * seconds + (RUN - WALK) * seconds ** 2 / (2 * RAMP)
    slope = (RUN - WALK) / RAMP
    assert slope < ACCEL
    assert want - slope * dt * seconds - 1e-6 <= p.s <= want + 1e-6   # lags by one step, no more
    assert p.t == pytest.approx(seconds)


def test_with_no_ramp_he_still_picks_up_speed_at_the_acceleration_rate_only():
    p = moving_script(0.0, ramp_s=0.0)
    assert p.speed() == WALK and p.wanted_speed() == RUN
    for second in (1, 2, 3):
        for _ in range(20):
            p.step(0.05)
        assert p.v == pytest.approx(min(RUN, WALK + ACCEL * second))
    for _ in range(40):
        p.step(0.05)
    assert p.v == RUN


def test_a_slow_ramp_is_followed_closely():
    p = moving_script(walk_mps=1.0, run_mps=2.0, ramp_s=10.0)
    for _ in range(200):
        p.step(0.05)
    assert p.s == pytest.approx(15.0, abs=0.2)           # the mean of 1 and 2, for 10 s
    assert p.v == pytest.approx(2.0, abs=0.01)


# -- the path

@pytest.mark.parametrize("name, make", SCENARIOS)
def test_he_never_leaves_the_path(name, make):
    p = make()
    assert dist_to_path((p.x, p.y)) < 1e-6
    for _ in range(1000):
        p.step(0.2)
        assert dist_to_path((p.x, p.y)) < 1e-6, (name, p.s)


@BOTH
def test_he_never_leaves_the_real_or_synthetic_path_over_several_laps(path):
    p = moving_script(path=path)
    while p.s < path.lead_m + 1.5 * path.loop_m:
        p.step(0.2)
        assert dist_to_path((p.x, p.y), path) < 1e-6


@pytest.mark.parametrize("name, make", [s for s in SCENARIOS if s[0] != "stand"])
def test_his_place_is_the_path_point_at_his_distance(name, make):
    p = make()
    for _ in range(50):
        p.step(0.2)
        assert (p.x, p.y, p.z, p.face) == SPATH.point(p.s)


@pytest.mark.parametrize("name, make", SCENARIOS)
def test_his_distance_never_decreases(name, make):
    p = make()
    last = p.s
    for _ in range(500):
        p.step(0.2)
        assert p.s >= last
        last = p.s


@pytest.mark.parametrize("dt", [0.0, -0.1, -1.0, -1e9])
@pytest.mark.parametrize("name, make", SCENARIOS)
def test_step_with_zero_or_negative_dt_does_nothing(name, make, dt):
    p = make()
    before = (p.x, p.y, p.z, p.face, p.s, p.t, p.v, p.phase)
    assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.face, p.s, p.t, p.v, p.phase) == before


@pytest.mark.parametrize("dt", [1e3, 1e6, 1e9])
def test_a_single_huge_dt_on_a_standing_person_does_nothing(dt):
    p = bm.PersonScript(path=SPATH)
    assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.phase) == (*SYN_LEAD[0], "stand")


@pytest.mark.parametrize("dt", [1e3, 1e6, 1e9])
def test_a_single_huge_dt_leaves_a_moving_person_on_the_path_and_the_numbers_finite(dt):
    p = moving_script()
    p.step(dt)                    # Person never does this (PERSON_MAX_STEP_S), but it must hold
    assert all(math.isfinite(v) for v in (p.x, p.y, p.z, p.face, p.s, p.t, p.v))
    assert dist_to_path((p.x, p.y)) < 1e-4
    assert p.phase == "move"


@pytest.mark.parametrize("dt", [1e3, 1e6])
def test_a_single_huge_dt_still_brings_a_stopping_person_to_a_stand(dt):
    p = running_on_the_laps()
    p.stop()
    p.step(dt)
    assert p.phase == "stopped" and p.v == 0.0
    assert dist_to_path((p.x, p.y)) < 1e-6


@BOTH
def test_he_faces_the_direction_of_travel_all_the_way(path):
    segments = list(zip(path.lead[:-1], path.lead[1:])) + list(zip(path.loop[:-1], path.loop[1:]))
    headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in segments]
    p = moving_script(path=path)
    assert p.face == 0.0                                   # still looking east until he moves
    while p.s < path.lead_m + 1.2 * path.loop_m:
        p.step(0.05)
        assert min(abs((p.face - h + math.pi) % (2 * math.pi) - math.pi) for h in headings) < 1e-9


@LAPS
def test_he_never_stops_on_his_own_account(path):
    p = moving_script(path=path)
    while p.s < path.lead_m + 1.2 * path.loop_m:
        assert p.step(0.2) > 0.0
        assert p.phase == "move"


# -- the laps

def test_the_laps_go_on_for_ever():
    p = moving_script()
    laps_seen = set()
    for _ in range(int(3000.0 / 0.2)):
        assert p.step(0.2) > 0.0
        laps_seen.add(int(max(0.0, p.s - SLEAD_M) // SLOOP_M))
    assert p.phase == "move"
    assert p.s > SLEAD_M + 10 * SLOOP_M
    assert laps_seen >= set(range(10))                            # every lap, none skipped
    assert dist_to_path((p.x, p.y)) < 1e-6


def test_every_lap_is_the_same_lap():
    p = on_the_laps(0.0)
    start = p.s
    first = []
    while p.s < start + SLOOP_M:
        p.step(0.2)
        first.append((round(p.x, 6), round(p.y, 6)))
    assert len(set(first)) == len(first)                   # he keeps moving on, not in circles
    for laps in (1, 2, 3):
        assert SPATH.point(start + laps * SLOOP_M)[:2] == pytest.approx(SPATH.point(start)[:2])


def test_on_the_laps_he_walks_all_four_corners_every_lap_and_runs_between_them():
    p = on_the_laps(0.0)
    corners = [(148.0, 152.0), (158.0, 162.0), (308.0, 312.0)]
    walked, ran = set(), set()
    start = p.s
    while p.s < start + 3 * SLOOP_M:
        p.step(0.05)
        lap = int((p.s - SLEAD_M) // SLOOP_M)
        lap_s = (p.s - SLEAD_M) % SLOOP_M
        for i, (lo, hi) in enumerate(corners):
            if lo <= lap_s <= hi:
                assert p.v <= WALK + 0.06
                walked.add((lap, i))
        if p.v == RUN:
            ran.add(lap)
    assert len(walked) >= 2 * len(corners)
    assert len(ran) >= 3


# -- an open route (no laps): he slows to a stand at the end by himself

@OPEN
@pytest.mark.parametrize("dt", [1.0 / 30.0, 0.05, 0.2, 0.5])
def test_on_an_open_route_he_comes_to_a_stand_exactly_at_the_end_without_being_told(path, dt):
    p = moving_script(path=path)
    advance_until(p, lambda p: p.phase == "stopped", dt)
    assert p.s == path.lead_m and p.v == 0.0 and p.speed() == 0.0
    assert (p.x, p.y, p.z) == pytest.approx(path.lead[-1])
    assert p.wanted_speed() == 0.0
    assert p.step(dt) == 0.0 and p.s == path.lead_m             # and he stays there


@OPEN
@pytest.mark.parametrize("dt", [1.0 / 30.0, 0.2, 0.5])
def test_on_an_open_route_he_never_goes_past_the_end_and_brakes_for_it(path, dt):
    p = moving_script(path=path)
    slack = 2.0 * ACCEL * dt                                  # one step of braking, as for bends
    while p.phase == "move":
        p.step(dt)
        assert p.s <= path.lead_m + 1e-9
        if p.phase == "move":
            left = path.lead_m - p.s
            assert p.v <= max(bm.PERSON_END_MPS, math.sqrt(2.0 * ACCEL * left)) + slack, left
    assert p.phase == "stopped"


@OPEN
def test_on_an_open_route_his_last_steps_are_slow(path):
    p = moving_script(path=path)
    last_v = None
    while p.phase == "move":
        last_v = p.v
        p.step(0.05)
    assert 0.0 < last_v <= bm.PERSON_END_MPS + 2.0 * ACCEL * 0.05 + 1e-9    # the snap to a stand


def test_the_wanted_speed_for_the_end_of_the_route_by_hand():
    p = moving_script(path=OPEN_SYN)
    p.t, p.v = RAMP + 100.0, RUN
    for left, want in ((0.0, bm.PERSON_END_MPS), (0.1, bm.PERSON_END_MPS),
                       (1.0, math.sqrt(2 * ACCEL * 1.0)), (4.0, math.sqrt(2 * ACCEL * 4.0)),
                       (100.0, RUN)):
        p.s = OPEN_SYN.lead_m - left
        assert p.wanted_speed() == pytest.approx(want), left
    p.s = OPEN_SYN.lead_m - 1.0
    assert p.wanted_speed() > bm.PERSON_END_MPS


def test_with_laps_he_does_not_brake_for_the_end_of_the_lead():
    p = moving_script()
    p.t, p.v = RAMP + 100.0, RUN
    p.s = SLEAD_M - 20.0                      # past the bend: only the lap is ahead
    assert SPATH.to_end_m(p.s) == math.inf
    assert p.wanted_speed() == pytest.approx(min(RUN, math.sqrt(WALK ** 2 + 2 * ACCEL * 20.0)))


def test_on_an_open_route_stop_before_the_end_stops_him_there_and_not_at_the_end():
    p = moving_script(40.0, path=OPEN_SYN)
    p.stop()
    advance_until(p, lambda p: p.phase == "stopped")
    assert p.s < OPEN_SYN.lead_m


def test_on_an_open_route_stop_just_before_the_end_ends_at_the_end_exactly():
    p = moving_script(path=OPEN_SYN)
    advance_until(p, lambda p: p.s >= OPEN_SYN.lead_m - 3.0)
    p.stop()
    advance_until(p, lambda p: p.phase == "stopped")
    assert p.v == 0.0 and p.s <= OPEN_SYN.lead_m


@OPEN
@pytest.mark.parametrize("dt", [1e5, 1e6, 1e9])
def test_on_an_open_route_one_huge_step_ends_at_the_end_of_the_route(path, dt):
    p = moving_script(path=path)
    p.step(dt)
    assert p.phase == "stopped" and p.s == path.lead_m and p.v == 0.0
    assert (p.x, p.y, p.z) == pytest.approx(path.lead[-1])


@OPEN
def test_on_an_open_route_he_still_walks_the_bends_before_the_end(path):
    p = moving_script(path=path)
    while p.phase == "move":
        p.step(0.05)
        if in_tight(p.s, path):
            assert p.v <= WALK + 2.0 * ACCEL * 0.05


# -- continuity

@BOTH
@pytest.mark.parametrize("dt", STEPS)
def test_each_position_step_is_continuous_and_no_longer_than_he_walked(path, dt):
    p = moving_script(path=path)
    last = (p.x, p.y)
    while p.s < path.lead_m + 1.2 * path.loop_m:
        moved = p.step(dt)
        here = (p.x, p.y)
        assert math.dist(last, here) <= moved + 1e-9, p.s       # the chord is not longer
        assert moved <= RUN * dt + 1e-9
        last = here


@LAPS
@pytest.mark.parametrize("where_name", ["join", "wrap"])
def test_positions_are_continuous_across_the_join_and_the_lap_wrap(path, where_name):
    where = path.lead_m + (path.loop_m if where_name == "wrap" else 0.0)
    p = moving_script(path=path)
    p.s = where - 1.0                         # a metre before it
    p.t = RAMP + 10.0
    last = None
    for _ in range(200):
        moved = p.step(0.02)
        here = (p.x, p.y, p.z)
        if last is not None:
            assert math.dist(last[:2], here[:2]) <= moved + 1e-9, where_name
            assert abs(here[2] - last[2]) <= 0.1 * moved + 1e-9, where_name
        last = here
    assert p.s > where + 1.0


@pytest.mark.parametrize("dt", [0.05, 0.2])
def test_total_distance_is_the_sum_of_what_each_step_moved(dt):
    p = moving_script()
    total = 0.0
    for _ in range(int(400 / dt)):
        total += p.step(dt)
    assert total == pytest.approx(p.s, rel=1e-9)
    assert p.t == pytest.approx(400.0)


# -- stop()

@LAPS
@pytest.mark.parametrize("dt", [0.05, 0.2])
def test_stop_brings_him_to_a_stand_in_speed_over_stop_rate_plus_a_step(path, dt):
    p = running_on_the_laps(path=path)
    v0, s0 = p.v, p.s
    p.stop()
    assert p.phase == "stopping" and p.v == v0
    steps, moved = 0, 0.0
    while p.phase == "stopping":
        v = p.v
        moved += p.step(dt)
        steps += 1
        assert p.v <= v + 1e-12                               # only ever slows
        assert p.v >= 0.0
        assert steps * dt <= v0 / STOP + dt + 1e-9, "took too long to stop"
    assert p.phase == "stopped" and p.v == 0.0 and p.speed() == 0.0
    assert steps * dt >= v0 / STOP - dt - 1e-9                  # nor stopped dead at once
    assert moved == pytest.approx(v0 * v0 / (2.0 * STOP), abs=v0 * dt)
    assert p.s == pytest.approx(s0 + moved)
    assert dist_to_path((p.x, p.y), path) < 1e-6


@pytest.mark.parametrize("name", ["just_started", "mid_ramp", "running", "in_a_bend", "laps"])
@pytest.mark.parametrize("dt", [0.05, 0.2])
def test_stop_from_every_moving_state_stops_within_the_time_the_rate_allows(name, dt):
    p = dict(SCENARIOS)[name]()
    v0 = p.v
    p.stop()
    steps = 0
    while p.phase == "stopping":
        p.step(dt)
        steps += 1
        assert steps * dt <= v0 / STOP + dt + 1e-9
    assert p.phase == "stopped" and p.v == 0.0


def test_stop_decelerates_at_the_stop_rate_not_the_bend_rate():
    p = running_on_the_laps()
    p.stop()
    v0 = p.v
    p.step(0.5)
    assert v0 - p.v == pytest.approx(STOP * 0.5)
    assert STOP * 0.5 > ACCEL * 0.5                         # harder than the speeding up rate


def test_a_stopped_person_stays_exactly_where_he_stopped():
    p = stopped_script()
    where = (p.x, p.y, p.z, p.face, p.s, p.t)
    for dt in (0.05, 1.0, 1e6):
        assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.face, p.s, p.t) == where
    assert p.v == 0.0 and p.phase == "stopped" and p.wanted_speed() == 0.0


def test_stop_before_he_has_started_changes_nothing_and_he_can_still_set_off():
    p = bm.PersonScript(path=SPATH)
    p.stop()
    assert (p.phase, p.v, p.s) == ("stand", 0.0, 0.0)
    assert p.step(1.0) == 0.0
    p.start_moving()
    assert p.phase == "move" and p.v == WALK
    p.step(1.0)
    assert p.s > 0.0


def test_stop_straight_after_setting_off_stops_him_within_a_walking_pace_over_the_rate():
    p = moving_script(0.0)
    p.stop()
    n = 0
    while p.phase == "stopping":
        p.step(0.05)
        n += 1
    assert n * 0.05 <= WALK / STOP + 0.05 + 1e-9
    assert 0.0 < p.s <= WALK * WALK / (2 * STOP) + 0.1


def test_stop_twice_or_when_stopped_is_harmless():
    p = running_on_the_laps()
    p.stop()
    p.step(0.5)
    state = (p.phase, p.v, p.s)
    p.stop()
    assert (p.phase, p.v, p.s) == state
    advance_until(p, lambda p: p.phase == "stopped")
    where = (p.x, p.y, p.s)
    p.stop()
    assert p.phase == "stopped" and (p.x, p.y, p.s) == where


def test_stop_in_the_middle_of_a_bend_still_stops_him_there():
    p = dict(SCENARIOS)["in_a_bend"]()
    here = p.s
    p.stop()
    advance_until(p, lambda p: p.phase == "stopped")
    assert here <= p.s < here + WALK * WALK / (2 * STOP) + 0.1     # from walking pace
    assert p.v == 0.0


def test_stop_on_the_lead_in_stops_him_on_the_lead_in():
    p = moving_script(40.0)
    assert p.s < SLEAD_M
    p.stop()
    advance_until(p, lambda p: p.phase == "stopped")
    assert p.s < SLEAD_M and dist_to_path((p.x, p.y)) < 1e-6


def test_the_stopping_phase_reports_a_speed_and_the_stopped_phase_does_not():
    p = running_on_the_laps()
    p.stop()
    p.step(0.2)
    assert p.speed() == p.v > 0.0
    advance_until(p, lambda p: p.phase == "stopped")
    assert p.speed() == 0.0


# ---- the old person model is gone ---------------------------------------------------------------

@pytest.mark.parametrize("name", ["RUN_LINE", "PACE_ROUTE", "FLEE_ROUTE", "STROLL_BOUT_M",
                                  "stroll_bouts", "stroll_pause_s", "flee_route_from",
                                  "STROLL_S", "PERSON_ROUTE_CORNERS"])
def test_the_removed_person_model_names_are_gone(name):
    assert not hasattr(bm, name)


@pytest.mark.parametrize("name", ["start_stroll", "start_flee", "pause_s", "rest_s", "moving"])
def test_the_removed_person_script_members_are_gone(name):
    assert not hasattr(bm.PersonScript(), name)


def test_the_signatures_are_the_new_ones():
    import inspect
    assert list(inspect.signature(bm.Person.__init__).parameters) == ["self"]
    assert not inspect.signature(bm.plan_text).parameters
    assert list(inspect.signature(bm.fly_autopilot).parameters) == [
        "pilot", "person", "summary", "end_by"]
    assert inspect.signature(bm.fly_autopilot).parameters["end_by"].default is None
    assert list(inspect.signature(bm.PersonScript.__init__).parameters) == [
        "self", "walk_mps", "run_mps", "ramp_s", "path"]
    assert list(inspect.signature(bm.PersonPath.__init__).parameters) == ["self", "lead", "loop"]
    assert list(inspect.signature(bm.wrap_up_s).parameters) == ["drone_xy"]
    assert list(inspect.signature(bm.home_via_hub).parameters) == ["xy"]


# ---- seen_enough, range_ok, px4_mode_name -------------------------------------------------------

@pytest.mark.parametrize("times, now, expected", [
    ([], 10.0, False),
    ([10.0], 10.0, False),
    ([9.0, 9.5, 10.0], 10.0, True),
    ([8.0, 9.0, 10.0], 10.0, True),                  # the oldest is exactly window_s old: counts
    ([7.999, 9.0, 10.0], 10.0, False),               # just outside the window
    ([8.0, 8.0, 8.0], 10.0, True),
    ([1.0, 2.0, 3.0, 9.9, 10.0], 10.0, False),       # only two recent
    ([9.0, 9.1, 9.2, 9.3], 10.0, True),
    ([5.0, 6.0, 7.0], 10.0, False),
])
def test_seen_enough_defaults(times, now, expected):
    assert bm.SEEN_COUNT == 3 and bm.SEEN_WINDOW_S == 2.0
    assert bm.seen_enough(times, now) is expected


@pytest.mark.parametrize("count, window, times, expected", [
    (1, 2.0, [10.0], True), (1, 2.0, [7.9], False), (1, 2.0, [8.0], True),
    (2, 0.5, [9.5, 10.0], True), (2, 0.5, [9.49, 10.0], False),
    (4, 2.0, [8.0, 9.0, 9.5, 10.0], True), (4, 2.0, [7.9, 9.0, 9.5, 10.0], False),
    (0, 2.0, [], True),
])
def test_seen_enough_exact_count_and_window_boundaries(count, window, times, expected):
    assert bm.seen_enough(times, 10.0, count=count, window_s=window) is expected


@pytest.mark.parametrize("true_m, measured, ok", [
    (10.0, 10.0, True),
    (10.0, 18.0, True), (10.0, 18.001, False),           # minimum branch: tol = 8 m
    (10.0, 2.0, True), (10.0, 1.999, False),
    (15.0, 23.0, True), (15.0, 23.001, False),           # 0.5 * 15 = 7.5 < 8: still the minimum
    (20.0, 30.0, True), (20.0, 30.001, False),           # fractional branch: tol = 10 m
    (20.0, 10.0, True), (20.0, 9.999, False),
    (50.0, 75.0, True), (50.0, 75.001, False),           # tol = 25 m
    (50.0, 25.0, True), (50.0, 24.999, False),
    (0.0, 8.0, True), (0.0, 8.001, False), (0.0, -8.0, True),
])
def test_range_ok_tolerance_boundaries(true_m, measured, ok):
    assert (bm.RANGE_TOL_FRACTION, bm.RANGE_TOL_MIN_M) == (0.5, 8.0)
    assert bm.range_ok(measured, true_m) is ok


def test_range_ok_tolerance_is_the_larger_of_the_two():
    crossover = bm.RANGE_TOL_MIN_M / bm.RANGE_TOL_FRACTION
    below, above = crossover - 1.0, crossover + 10.0
    low_tol = bm.RANGE_TOL_MIN_M
    assert bm.range_ok(below + low_tol - 0.01, below)
    assert not bm.range_ok(below + low_tol + 0.01, below)
    tol = bm.RANGE_TOL_FRACTION * above
    assert bm.range_ok(above + tol - 0.01, above) and not bm.range_ok(above + tol + 0.01, above)


def mode(main, sub=0):
    return (main << 16) | (sub << 24)


@pytest.mark.parametrize("custom, name", [
    (mode(4, 3), "Hold"), (mode(6), "Offboard"), (mode(3), "Position"),
    (mode(4, 2), "Takeoff"), (mode(4, 6), "Land"), (mode(4, 5), "Return"),
    (mode(4, 4), "Mission"), (mode(4, 1), "Ready"),
    (mode(1), "Manual"), (mode(2), "Altitude"), (mode(5), "Acro"), (mode(7), "Stabilized"),
    (mode(4, 99), "Auto(99)"), (mode(99), "Unknown(99)"), (0, "Unknown(0)"),
    (float(mode(4, 3)), "Hold"),
])
def test_px4_mode_name(custom, name):
    assert bm.px4_mode_name(custom) == name


def test_px4_mode_name_ignores_the_low_bits():
    assert bm.px4_mode_name(mode(4, 3) | 0xFFFF) == "Hold"


# ---- model_pose and plan_text -------------------------------------------------------------------

def test_model_pose_is_six_numbers_at_the_launch_point():
    parts = bm.model_pose().split(",")
    assert len(parts) == 6
    x, y, z, roll, pitch, yaw = (float(p) for p in parts)
    assert (x, y) == pytest.approx(LAUNCH)
    assert z == pytest.approx(bm.LAUNCH_XYZ[2] + bm.SPAWN_CLEARANCE_M, abs=1e-3)
    assert z > bm.LAUNCH_XYZ[2]
    assert (roll, pitch) == (0.0, 0.0)
    want = math.atan2(bm.SEARCH_ENTRY[1] - LAUNCH[1], bm.SEARCH_ENTRY[0] - LAUNCH[0])
    assert yaw == pytest.approx(want, abs=1e-5)        # Gazebo yaw: 0 = +x, counter-clockwise
    ahead = (x + math.cos(yaw), y + math.sin(yaw))     # a step along the nose gets closer
    assert math.dist(ahead, bm.SEARCH_ENTRY) < math.dist(LAUNCH, bm.SEARCH_ENTRY)


def test_plan_text_names_every_phase():
    text = bm.plan_text()
    for phrase in ("launch", "take off, transit", "search", "approach, hand over",
                   "autopilot closes in", "person runs", "fly back, land", "total: about"):
        assert phrase in text, phrase
    assert "%.0f m up" % bm.TRANSIT_ALT_M in text
    assert "%.0f m up" % bm.SEARCH_ALT_M in text
    assert len(text.splitlines()) == 8                 # seven steps and the total
    for gone in ("person moves away", "person to the road", "person runs laps", "laps of"):
        assert gone not in text


def plan_row(text, start):
    return next(l for l in text.splitlines() if l.startswith(start))


def row_seconds(row):
    return float(row.rsplit("~", 1)[1].split()[0])


def test_plan_text_closes_in_row_gives_the_stand_and_hold_distance():
    row = plan_row(bm.plan_text(), "autopilot closes in")
    assert "person stands %.0f s, autopilot holds %.0f m" % (
        bm.FOLLOW_SETTLE_S, bm.FOLLOW_DISTANCE_M) in row
    assert row_seconds(row) == pytest.approx(bm.FOLLOW_SETTLE_S, abs=0.5)


def test_plan_text_person_row_gives_the_route_length_and_speeds():
    row = plan_row(bm.plan_text(), "person runs")
    assert "%.0f m:" % LEAD_M in row
    assert "%.1f m/s rising to %.1f m/s" % (bm.PERSON_WALK_MPS, bm.PERSON_RUN_MPS) in row
    # the row's estimate against the script itself, bends and all
    p = moving_script(path=PATH)
    advance_until(p, lambda p: p.phase == "stopped")
    assert row_seconds(row) == pytest.approx(p.t, rel=0.25)
    assert row_seconds(row) >= 0.9 * p.t                  # not an estimate that errs far short


def test_plan_text_fly_back_row_is_the_home_path_from_the_route_end():
    row = plan_row(bm.plan_text(), "fly back")
    end = ROUTE_XY[-1]
    back = bm.route_length([end] + bm.home_path(end))
    assert "%.0f m at %.0f m/s, %.0f m up" % (back, bm.TRANSIT_SPEED_MPS, bm.TRANSIT_ALT_M) in row
    assert row_seconds(row) == pytest.approx(back / bm.TRANSIT_SPEED_MPS + 80.0, abs=1.0)


def test_plan_text_total_is_the_sum_of_the_rows_and_names_the_mission_target():
    text = bm.plan_text()
    total = text.splitlines()[-1]
    rows = [row_seconds(l) for l in text.splitlines()[:-1]]
    assert len(rows) == 7
    minutes = int(re.search(r"total: about (\d+) minutes", total).group(1))
    assert minutes == pytest.approx(sum(rows) / 60.0, abs=0.5 + 1e-9)
    assert "ends by %.0f minutes" % (bm.MISSION_TARGET_S / 60.0) in total


def test_plan_text_is_the_same_on_every_call():
    assert bm.plan_text() == bm.plan_text()


# ---- preflight_errors (environment and paths patched) -------------------------------------------

@pytest.fixture
def good_machine(monkeypatch, tmp_path):
    probe = tmp_path / "Chunk_0_0.obj"
    probe.write_bytes(b"v" * 10000)
    params = tmp_path / "pursuit.yaml"
    params.write_text("x: 1\n")
    monkeypatch.setenv("PX4_SIM_MODEL", "gz_x500_depth")
    monkeypatch.setenv("HALO_TRITON_URL", "triton:8001")
    monkeypatch.setattr(bm, "MESH_PROBE", str(probe))
    monkeypatch.setattr(bm, "PURSUIT_PARAMS", str(params))
    return probe, params


def test_preflight_passes_on_a_good_machine(good_machine):
    assert bm.preflight_errors() == []


@pytest.mark.parametrize("var", ["PX4_SIM_MODEL", "HALO_TRITON_URL"])
@pytest.mark.parametrize("how", ["unset", "empty"])
def test_preflight_needs_the_environment(good_machine, monkeypatch, var, how):
    if how == "unset":
        monkeypatch.delenv(var)
    else:
        monkeypatch.setenv(var, "")
    errors = bm.preflight_errors()
    assert len(errors) == 1 and (var in errors[0] or "Perception" in errors[0])


def test_preflight_missing_mesh(good_machine):
    probe, _ = good_machine
    probe.unlink()
    errors = bm.preflight_errors()
    assert len(errors) == 1 and "git lfs pull" in errors[0]


@pytest.mark.parametrize("size, ok", [(0, False), (130, False), (9999, False), (10000, True),
                                      (10001, True)])
def test_preflight_mesh_size_threshold_catches_lfs_pointers(good_machine, size, ok):
    probe, _ = good_machine
    probe.write_bytes(b"x" * size)
    assert (bm.preflight_errors() == []) is ok


def test_preflight_missing_pursuit_params(good_machine):
    _, params = good_machine
    params.unlink()
    errors = bm.preflight_errors()
    assert len(errors) == 1 and str(params) in errors[0]


def test_preflight_reports_every_problem(monkeypatch, tmp_path):
    monkeypatch.delenv("PX4_SIM_MODEL", raising=False)
    monkeypatch.delenv("HALO_TRITON_URL", raising=False)
    monkeypatch.setattr(bm, "MESH_PROBE", str(tmp_path / "none.obj"))
    monkeypatch.setattr(bm, "PURSUIT_PARAMS", str(tmp_path / "none.yaml"))
    assert len(bm.preflight_errors()) == 4


# ---- main: argument handling only (never past --plan) -------------------------------------------

@pytest.fixture
def no_side_effects(monkeypatch):
    """main() must not look at the machine or start anything when it only prints the plan."""
    def boom(*_a, **_k):
        raise AssertionError("main went past the argument handling")
    for name in ("preflight_errors", "world_up", "leftovers", "bring_up", "mission", "finish",
                 "start", "run", "Pilot", "Person"):
        monkeypatch.setattr(bm, name, boom)
    monkeypatch.setattr(bm.subprocess, "Popen", boom)
    monkeypatch.setattr(bm.signal, "signal", boom)
    monkeypatch.setattr(bm.signal, "alarm", boom)


def test_main_plan_prints_the_plan_and_returns_0(no_side_effects, capsys):
    assert bm.main(["--plan"]) == 0
    assert capsys.readouterr().out.strip() == bm.plan_text()


def test_main_no_longer_has_a_stroll_option(no_side_effects, capsys):
    with pytest.raises(SystemExit) as exc:
        bm.main(["--plan", "--stroll-s", "60"])
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert "unrecognized arguments" in captured.err
    assert captured.out == ""                         # nothing printed, nothing started


def test_main_rejects_unknown_arguments(no_side_effects):
    with pytest.raises(SystemExit) as exc:
        bm.main(["--plan", "--arm-now"])
    assert exc.value.code == 2


def test_main_with_a_failing_preflight_returns_2_and_starts_nothing(monkeypatch, capsys):
    monkeypatch.setattr(bm, "preflight_errors", lambda: ["no simulator"])
    monkeypatch.setattr(bm, "world_up", lambda: False)
    monkeypatch.setattr(bm, "leftovers", lambda: [])

    def boom(*_a, **_k):
        raise AssertionError("started something")
    for name in ("bring_up", "mission", "Pilot", "Person", "start"):
        monkeypatch.setattr(bm, name, boom)
    assert bm.main([]) == 2
    assert "error: no simulator" in capsys.readouterr().err


# ---- safety: one local endpoint, bounded constants, no heavy imports ----------------------------

def source_text():
    with open(SCRIPT) as f:
        return f.read()


def test_the_only_mavlink_endpoint_is_the_local_tcp_bridge():
    assert bm.ENDPOINT == ("127.0.0.1", 5760)
    text = source_text()
    schemes = re.findall(r"\b(udpin|udpout|udp|tcpin|tcp|serial)[:]", text)
    assert set(schemes) == {"tcp"}
    # every tcp: string is the local bridge, spelled out or built from ENDPOINT
    for found in re.findall(r"\btcp:\S*", text):
        assert found.startswith(("tcp:127.0.0.1:5760", "tcp:%s:%d")), found
    assert text.count("mavlink_connection(") == 1
    assert "/dev/tty" not in text


def test_the_script_never_names_another_host():
    for host in re.findall(r"\b\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}\b", source_text()):
        assert host == "127.0.0.1", host


def test_module_level_imports_are_standard_library_only():
    top = set()
    for node in ast.parse(source_text()).body:
        if isinstance(node, ast.Import):
            top.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            top.add(node.module.split(".")[0])
    assert top <= {"argparse", "copy", "functools", "importlib", "math", "os", "signal",
                   "subprocess", "sys", "threading", "time"}, top


def test_height_limits_are_ordered():
    assert (bm.MIN_ALT_M <= bm.HANDOVER_ALT_M < bm.LOW_LOOK_ALT_M < bm.SEARCH_ALT_M
            < bm.TRANSIT_ALT_M <= bm.MAX_ALT_M)


def test_every_speed_constant_is_within_the_limit():
    speeds = {n: v for n, v in vars(bm).items() if n.endswith("_SPEED_MPS")
              and n != "MAX_SPEED_MPS"}
    assert set(speeds) == {"TRANSIT_SPEED_MPS", "SEARCH_SPEED_MPS", "APPROACH_SPEED_MPS",
                           "WRAP_UP_SPEED_MPS"}
    for name, value in speeds.items():
        assert 0.0 < value <= bm.MAX_SPEED_MPS, name


def test_arrival_distances_are_ordered():
    assert 0.0 < bm.ARRIVE_M < bm.PASS_M


# ---- Pilot.heard_rates --------------------------------------------------------------------------

def test_heard_rates_reports_rates_and_resets_the_counts(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.heard = {"detections": 30, "tracking": 20, "geolocation": 10}
    pilot.tracking_at, pilot.tracking_gap_s = 99.0, 0.7
    text = pilot.heard_rates(10.0)
    assert text == ("Perception 3.0/s, Tracking 2.0/s (longest gap 1.0 s), Geolocation 1.0/s")
    assert pilot.heard == {"detections": 0, "tracking": 0, "geolocation": 0}
    assert pilot.tracking_gap_s == 0.0


def test_heard_rates_gap_is_the_larger_of_the_recorded_gap_and_the_silence_since(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.heard["tracking"] = 5
    pilot.tracking_at, pilot.tracking_gap_s = 99.5, 3.2        # recorded gap wins
    assert "longest gap 3.2 s" in pilot.heard_rates(10.0)
    pilot.tracking_at, pilot.tracking_gap_s = 96.0, 3.2        # 4 s of silence since: wins
    assert "longest gap 4.0 s" in pilot.heard_rates(10.0)
    pilot.tracking_at = 50.0                                   # silence is capped at the window
    assert "longest gap 10.0 s" in pilot.heard_rates(10.0)


def test_heard_rates_with_no_messages_at_all(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    text = pilot.heard_rates(15.0)
    assert text == "Perception 0.0/s, Tracking 0.0/s (longest gap 15.0 s), Geolocation 0.0/s"
    assert pilot.heard == {"detections": 0, "tracking": 0, "geolocation": 0}


def test_heard_rates_second_call_starts_from_zero(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.heard = {"detections": 15, "tracking": 15, "geolocation": 15}
    pilot.tracking_at = 100.0
    assert "Perception 1.0/s, Tracking 1.0/s" in pilot.heard_rates(15.0)
    again = pilot.heard_rates(15.0)
    assert "Perception 0.0/s, Tracking 0.0/s" in again and "Geolocation 0.0/s" in again


def test_heard_rates_adds_confidence_range_and_median_box_height(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.heard["detections"] = 3
    pilot.tracking_at = 100.0
    pilot.confidences = [0.9, 0.55, 0.7]
    pilot.box_heights = [120.0, 80.0, 100.0]
    text = pilot.heard_rates(10.0)
    assert text == ("Perception 0.3/s, Tracking 0.0/s (longest gap 0.0 s), Geolocation 0.0/s"
                    "; confidence 0.55 to 0.90, person 100 px tall")
    assert pilot.confidences == [] and pilot.box_heights == []


@pytest.mark.parametrize("heights, median", [
    ([50.0], 50), ([10.0, 90.0, 40.0], 40), ([30.0, 10.0, 20.0, 40.0], 30),
])
def test_heard_rates_box_height_is_the_median(monkeypatch, heights, median):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.confidences = [0.8] * len(heights)
    pilot.box_heights = list(heights)
    assert "person %d px tall" % median in pilot.heard_rates(10.0)


def test_heard_rates_omits_the_detection_part_when_none_arrived(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    text = pilot.heard_rates(10.0)
    assert "confidence" not in text and "px tall" not in text and ";" not in text


def test_heard_rates_detection_part_is_per_interval(monkeypatch):
    pilot = bm.Pilot()
    monkeypatch.setattr(bm.time, "monotonic", lambda: 100.0)
    pilot.confidences, pilot.box_heights = [0.6], [70.0]
    assert "confidence 0.60 to 0.60, person 70 px tall" in pilot.heard_rates(10.0)
    assert "confidence" not in pilot.heard_rates(10.0)


# ---- follow_params ------------------------------------------------------------------------------

def real_pursuit():
    with open(bm.PURSUIT_PARAMS) as f:
        return yaml.safe_load(f)


def test_follow_params_sets_the_two_values():
    out = bm.follow_params({"/**": {"ros__parameters": {"safe_distance_m": 3.0,
                                                        "target_timeout_ms": 99}}})
    params = out["/**"]["ros__parameters"]
    assert params["safe_distance_m"] == bm.FOLLOW_DISTANCE_M
    assert params["target_timeout_ms"] == bm.TARGET_TIMEOUT_MS


def test_follow_params_carries_every_other_key_over_and_leaves_base_alone():
    base = {"/**": {"ros__parameters": {"forward_gain": 0.8, "nested": {"a": [1, 2]}},
                    "other": 1},
            "/other_node": {"ros__parameters": {"x": 1}}}
    before = copy.deepcopy(base)
    out = bm.follow_params(base)
    assert base == before
    assert out["/**"]["ros__parameters"]["forward_gain"] == 0.8
    assert out["/**"]["ros__parameters"]["nested"] == {"a": [1, 2]}
    assert out["/**"]["other"] == 1
    assert out["/other_node"] == base["/other_node"]
    assert set(out["/**"]["ros__parameters"]) == {"forward_gain", "nested", "safe_distance_m",
                                                  "target_timeout_ms"}


def test_follow_params_scalar_edits_of_the_copy_do_not_reach_base():
    base = {"/**": {"ros__parameters": {"forward_gain": 0.8}}}
    out = bm.follow_params(base)
    out["/**"]["ros__parameters"]["forward_gain"] = 9.9
    assert base == {"/**": {"ros__parameters": {"forward_gain": 0.8}}}


def test_follow_params_copy_is_deep():
    base = {"/**": {"ros__parameters": {"nested": {"a": [1, 2]}}}}
    out = bm.follow_params(base)
    out["/**"]["ros__parameters"]["nested"]["a"] = []
    assert base == {"/**": {"ros__parameters": {"nested": {"a": [1, 2]}}}}


def test_follow_params_on_an_empty_dict():
    base = {}
    assert bm.follow_params(base) == {"/**": {"ros__parameters": {
        "safe_distance_m": bm.FOLLOW_DISTANCE_M, "target_timeout_ms": bm.TARGET_TIMEOUT_MS}}}
    assert base == {}


def test_follow_params_without_the_wildcard_section_keeps_the_others():
    base = {"/movement": {"ros__parameters": {"forward_gain": 1.0}}}
    out = bm.follow_params(base)
    assert out["/movement"] == base["/movement"]
    assert out["/**"]["ros__parameters"]["safe_distance_m"] == bm.FOLLOW_DISTANCE_M
    assert "/**" not in base


def test_follow_params_on_the_real_pursuit_yaml():
    base = real_pursuit()
    before = copy.deepcopy(base)
    out = bm.follow_params(base)
    assert base == before
    real, new = base["/**"]["ros__parameters"], out["/**"]["ros__parameters"]
    assert set(real) <= set(new)
    assert {k: v for k, v in new.items() if k not in ("safe_distance_m", "target_timeout_ms")
            } == {k: v for k, v in real.items()
                  if k not in ("safe_distance_m", "target_timeout_ms")}
    assert new["safe_distance_m"] == bm.FOLLOW_DISTANCE_M
    assert new["target_timeout_ms"] == bm.TARGET_TIMEOUT_MS
    assert yaml.safe_load(yaml.safe_dump(out)) == out


def test_follow_distance_is_a_safe_distance_for_movement():
    max_distance = real_pursuit()["/**"]["ros__parameters"]["max_distance_m"]
    assert max_distance == 20.0
    assert MOVEMENT_MIN_DISTANCE_M < bm.FOLLOW_DISTANCE_M <= max_distance
    assert bm.FOLLOW_DISTANCE_M < bm.ENGAGE_DISTANCE_M
    assert bm.FOLLOW_OK_M > bm.FOLLOW_DISTANCE_M
    assert bm.PURSUIT_OK_M > bm.FOLLOW_DISTANCE_M


def test_target_timeout_is_an_int_in_range():
    assert isinstance(bm.TARGET_TIMEOUT_MS, int) and not isinstance(bm.TARGET_TIMEOUT_MS, bool)
    assert 800 <= bm.TARGET_TIMEOUT_MS <= 5000


def test_handover_height_is_a_real_constraint():
    # Movement follows at this height, so the pilot descends to it and it must be a legal
    # height that is not above the lowest search look.
    assert bm.MIN_ALT_M <= bm.HANDOVER_ALT_M <= bm.LOW_LOOK_ALT_M
    assert bm.HANDOVER_ALT_M == 4.0


# ---- corridor_offset_m --------------------------------------------------------------------------
# The corridor is the polyline RETURN_HUB -> PERSON_ROUTE[0] -> ... -> PERSON_ROUTE[-1], then
# (if there is a loop) round PERSON_LOOP and back to its first point.

HUB = bm.RETURN_HUB
CORRIDOR = ((HUB,) + tuple(p[:2] for p in bm.PERSON_ROUTE) + tuple(p[:2] for p in bm.PERSON_LOOP)
            + tuple(p[:2] for p in bm.PERSON_LOOP[:1]))
ROUTE_END = bm.PERSON_ROUTE[-1][:2]
HUB_LEG_LEN = math.dist(HUB, CORRIDOR[1])


def brute_offset(p):
    """Distance to the corridor polyline, worked out independently of corridor_offset_m."""
    best = math.inf
    for a, b in zip(CORRIDOR[:-1], CORRIDOR[1:]):
        if a != b:
            best = min(best, dist_to_segment(p, a, b))
    return best


def on_hub_leg(distance_m, off_m=0.0):
    """A point `distance_m` west of the hub on the hub -> PERSON_START leg, `off_m` north of it."""
    return (HUB[0] - distance_m, HUB[1] + off_m)


def test_the_hub_leg_runs_west_along_the_approach_line_to_the_person():
    assert CORRIDOR[1] == bm.PERSON_START
    assert HUB[1] == bm.PERSON_START[1]
    assert HUB_LEG_LEN == math.dist(HUB, bm.PERSON_START) > 0.0


@pytest.mark.parametrize("xy", [HUB, bm.PERSON_START, on_hub_leg(HUB_LEG_LEN / 2), on_hub_leg(1.0),
                                ROUTE_END, bm.PERSON_ROUTE[7][:2]]
                         + [p[:2] for p in ALL_POINTS])
def test_corridor_offset_is_zero_on_the_line(xy):
    assert bm.corridor_offset_m(xy) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("a, b", ROUTE_SEGMENTS + LOOP_SEGMENTS)
def test_corridor_offset_is_zero_along_every_segment_including_a_loops_closing_one(a, b):
    for f in (0.25, 0.5, 0.75):
        point = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        assert bm.corridor_offset_m(point) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("d", [0.0, 0.5, 3.0, 7.99, bm.AUTOPILOT_CORRIDOR_M, 8.01, 9.7, 25.0])
@pytest.mark.parametrize("side", [1.0, -1.0])
def test_corridor_offset_beside_the_hub_leg_is_the_brute_force_distance_and_at_most_the_offset(
        d, side):
    xy = on_hub_leg(HUB_LEG_LEN / 2, side * d)          # (the route may be nearer than the leg)
    assert bm.corridor_offset_m(xy) == pytest.approx(brute_offset(xy), abs=1e-9)
    assert bm.corridor_offset_m(xy) <= d + 1e-9


@pytest.mark.parametrize("beyond", [0.001, 1.0, 8.0, 40.0])
@pytest.mark.parametrize("off", [0.0, 3.0, -3.0])
def test_corridor_offset_beyond_the_hub_end_is_the_brute_force_distance_and_at_most_the_hub(
        beyond, off):
    xy = on_hub_leg(-beyond, off)                      # east of the hub
    assert bm.corridor_offset_m(xy) == pytest.approx(brute_offset(xy), abs=1e-9)
    assert bm.corridor_offset_m(xy) <= math.dist(xy, HUB) + 1e-9


@pytest.fixture
def long_hub(monkeypatch):
    """A hub leg of 100 m with the route leaving it far from the middle: the hub at the origin,
    the person's start 100 m west, the route then 300 m south."""
    monkeypatch.setattr(bm, "RETURN_HUB", (0.0, 0.0))
    monkeypatch.setattr(bm, "PERSON_ROUTE", ((-100.0, 0.0, 0.0), (-100.0, -300.0, 0.0)))
    monkeypatch.setattr(bm, "PERSON_LOOP", ())


@pytest.mark.parametrize("d", [0.0, 0.5, 3.0, 7.99, bm.AUTOPILOT_CORRIDOR_M, 8.01, 9.7, 25.0])
@pytest.mark.parametrize("side", [1.0, -1.0])
@pytest.mark.parametrize("along", [-20.0, -50.0, -75.0])
def test_corridor_offset_is_the_perpendicular_distance_off_the_hub_leg(
        long_hub, d, side, along):
    assert bm.corridor_offset_m((along, side * d)) == pytest.approx(d, abs=1e-9)


@pytest.mark.parametrize("beyond", [0.001, 1.0, 8.0, 40.0])
@pytest.mark.parametrize("off", [0.0, 3.0, -3.0])
def test_corridor_offset_beyond_the_hub_end_is_the_distance_to_the_hub(long_hub, beyond, off):
    xy = (beyond, off)                                  # east of the hub
    assert bm.corridor_offset_m(xy) == pytest.approx(math.dist(xy, (0.0, 0.0)), abs=1e-9)
    assert bm.corridor_offset_m(xy) == pytest.approx(math.hypot(beyond, off), abs=1e-9)


@pytest.fixture
def syn_corridor(monkeypatch):
    """A corridor of a few points, so the distances can be worked out by hand: the hub at the
    origin, the route east 20 m then north 10 m, and a 10 m square lap from there."""
    monkeypatch.setattr(bm, "RETURN_HUB", (0.0, 0.0))
    monkeypatch.setattr(bm, "PERSON_ROUTE", ((10.0, 0.0, 0.0), (20.0, 0.0, 0.0),
                                             (20.0, 10.0, 0.0)))
    monkeypatch.setattr(bm, "PERSON_LOOP", ((20.0, 10.0, 0.0), (30.0, 10.0, 0.0),
                                            (30.0, 20.0, 0.0), (20.0, 20.0, 0.0)))


@pytest.mark.parametrize("xy", [(0.0, 0.0), (5.0, 0.0), (20.0, 0.0), (20.0, 5.0), (25.0, 10.0),
                                (30.0, 15.0), (25.0, 20.0), (20.0, 15.0)])
def test_synthetic_corridor_is_zero_on_the_hub_leg_the_route_and_every_side_of_the_lap(
        syn_corridor, xy):
    assert bm.corridor_offset_m(xy) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("xy, want", [
    ((5.0, 3.0), 3.0), ((5.0, -4.0), 4.0),                   # beside the hub leg
    ((-3.0, 4.0), 5.0), ((-6.0, 0.0), 6.0),                  # past the hub end
    ((25.0, 15.0), 5.0),                                     # the middle of the lap
    ((22.0, 15.0), 2.0),                                     # nearer the lap's west side
    ((35.0, 15.0), 5.0), ((25.0, 27.0), 7.0),                # outside the lap
    ((15.0, 15.0), 5.0),                                     # beside the north leg
    ((20.0, 25.0), 5.0),                                     # beyond the lap's west corner
    ((26.0, 3.0), 6.0),                                      # east of the route's last leg
])
def test_synthetic_corridor_offset_by_hand(syn_corridor, xy, want):
    assert bm.corridor_offset_m(xy) == pytest.approx(want, abs=1e-9)


def test_synthetic_corridor_closes_the_lap_with_its_last_side(syn_corridor):
    # the lap's last point (20, 20) joins back to its first (20, 10): that side is on the line
    assert bm.corridor_offset_m((20.0, 15.0)) == pytest.approx(0.0, abs=1e-9)
    assert bm.corridor_offset_m((17.0, 15.0)) == pytest.approx(3.0, abs=1e-9)


@pytest.mark.parametrize("vertex", BIG_TURNS)
@pytest.mark.parametrize("off", [0.5, 3.0, 7.0])
def test_corridor_offset_beside_the_sharpest_bends_never_exceeds_the_distance_to_the_bend(
        vertex, off):
    heading = segment_heading_rad(vertex - 1)           # beside the corner, square to the leg in
    corner = bm.PERSON_ROUTE[vertex][:2]
    for side in (1.0, -1.0):
        xy = (corner[0] - side * off * math.sin(heading),
              corner[1] + side * off * math.cos(heading))
        got = bm.corridor_offset_m(xy)
        assert got == pytest.approx(brute_offset(xy), abs=1e-9)
        assert got <= off + 1e-9                        # the corner itself is on the line


@pytest.mark.parametrize("xy", [(0.0, 0.0), (100.0, 100.0), (-30.0, 36.0), (20.0, 20.0),
                                (47.0, 31.0), (-10.0, 60.0), (60.0, -20.0), (-55.0, 45.0),
                                (160.0, 0.0), (170.0, -70.0), (180.0, 20.0), (168.0, 40.0),
                                (150.0, 100.0), (100.0, 110.0), (183.0, -80.0), (142.0, 107.0)])
def test_corridor_offset_matches_a_brute_force_distance_to_the_polyline(xy):
    assert bm.corridor_offset_m(xy) == pytest.approx(brute_offset(xy), abs=1e-9)


@pytest.mark.parametrize("along", [20.0, 0.0, -10.0, -50.0, -70.0])  # not at the bend
@pytest.mark.parametrize("off", [0.5, 5.0, 12.0, 25.0])
def test_corridor_offset_is_symmetric_about_the_hub_leg(long_hub, along, off):
    assert bm.corridor_offset_m((along, off)) == pytest.approx(
        bm.corridor_offset_m((along, -off)), abs=1e-9)


def test_corridor_is_a_safety_limit_that_must_not_grow():
    # trees start 9.7 m from the line: a larger corridor needs a new map check
    assert 0.0 < bm.AUTOPILOT_CORRIDOR_M <= 8.0


@pytest.mark.parametrize("x", [bm.APPROACH_MIN_X + 0.5 * i
                               for i in range(int((bm.RETURN_HUB[0] - bm.APPROACH_MIN_X) / 0.5)
                                              + 1)])
def test_every_handover_point_on_the_approach_line_is_inside_the_corridor(x):
    assert bm.corridor_offset_m((x, bm.APPROACH_Y)) < bm.AUTOPILOT_CORRIDOR_M


def test_the_handover_range_ends_at_the_hub_and_the_approach_limit():
    assert bm.RETURN_HUB[1] == bm.APPROACH_Y
    assert bm.corridor_offset_m((bm.APPROACH_MIN_X, bm.APPROACH_Y)) < bm.AUTOPILOT_CORRIDOR_M
    assert bm.corridor_offset_m((bm.RETURN_HUB[0], bm.APPROACH_Y)) == pytest.approx(0.0)


# ---- fly_autopilot: a fake pilot, person, clock and Movement ------------------------------------

STEP_S = 0.5            # wall seconds per loop
TRAIL_M = 5.0           # the fake autopilot flies this far behind the person, on his heading
WALL0, SIM0 = 1000.0, 500.0


class World:
    """One shared clock. `rate` is simulated seconds per wall second (0 = the clock is frozen).
    `tick` is called once per pump, after time moved, so a test can break something at a time."""

    def __init__(self):
        self.wall = WALL0
        self.sim = SIM0
        self.rate = 1.0
        self.tick = lambda world: None
        self.pumps = 0


class FakePerson:
    def __init__(self, world):
        self.world = world
        self.script = bm.PersonScript()
        self.calls = []
        self.stops = []             # (wall time, metres along) of every stop()

    def now(self):
        return self.world.sim

    def phase(self):
        return self.script.phase

    def xy(self):
        return (self.script.x, self.script.y)

    def start_moving(self):
        self.calls.append("moving")
        self.script.start_moving()

    def stop(self):
        self.calls.append("stop")
        self.stops.append((self.world.wall, self.script.s))
        self.script.stop()

    def distance_m(self):
        return self.script.s


class FakePilot:
    def __init__(self, world, person):
        self.world = world
        self.person = person
        self.land_now = False
        self.fresh = True
        self.pos = None             # None: trail the person at TRAIL_M
        self.height = bm.HANDOVER_ALT_M
        self.tracking_on = True
        self.tracking_at = world.wall
        self.mode = "Offboard"
        self.rates_asked = 0
        self.global_pos = None      # (lat, lon, alt AMSL); None: the dashboard is not checked

    def pump(self):
        world = self.world
        world.pumps += 1
        assert world.pumps < 100000, "the loop never ended"
        world.wall += STEP_S
        dt_sim = STEP_S * world.rate
        world.sim += dt_sim
        self.person.script.step(dt_sim)
        if self.tracking_on:
            self.tracking_at = world.wall
        world.tick(world)

    def position_fresh(self):
        return self.fresh

    def xy(self):
        if self.pos is not None:
            return self.pos
        script = self.person.script        # behind him on his own line, so on the route
        return (script.x - TRAIL_M * math.cos(script.face),
                script.y - TRAIL_M * math.sin(script.face))

    def height_m(self):
        return self.height

    def speed_mps(self):
        return 1.0

    def tracking_range_m(self):
        return TRAIL_M

    def heard_rates(self, seconds):
        self.rates_asked += 1
        return "rates"


class FakeMovement:
    def __init__(self):
        self.returncode = None

    def poll(self):
        return self.returncode


@pytest.fixture
def looped(monkeypatch):
    """The real route with a lap made up at its end, since the real tables have none."""
    monkeypatch.setattr(bm, "PERSON_LOOP", LOOP_TABLE)


@pytest.fixture
def rig(monkeypatch):
    world = World()
    person = FakePerson(world)
    pilot = FakePilot(world, person)
    movement = FakeMovement()
    said = []
    monkeypatch.setitem(bm.procs, "movement", movement)
    monkeypatch.setattr(bm.time, "monotonic", lambda: world.wall)
    monkeypatch.setattr(bm, "say", lambda message, *a, **k: said.append(message))
    rig_ = type("Rig", (), {})()
    rig_.world, rig_.person, rig_.pilot, rig_.movement, rig_.said = (
        world, person, pilot, movement, said)
    rig_.summary = {}
    rig_.run = lambda end_by=None: bm.fly_autopilot(pilot, person, rig_.summary, end_by)
    yield rig_
    bm.procs.pop("movement", None)


def record_ticks(rig):
    """Record the state at the end of every pump, as the loop sees it right after."""
    ticks = []

    def tick(world):
        script = rig.person.script
        ticks.append(types.SimpleNamespace(
            wall=world.wall, sim=world.sim, phase=script.phase, s=script.s,
            drone=rig.pilot.xy(), stops=len(rig.person.stops)))
    rig.world.tick = tick
    return ticks


def test_fly_autopilot_happy_path_runs_stand_move_stopping_stopped(looped, rig):
    ticks = record_ticks(rig)
    rig.run()
    assert rig.person.calls == ["moving", "stop"]
    seen = [t.phase for i, t in enumerate(ticks) if i == 0 or t.phase != ticks[i - 1].phase]
    assert seen == ["stand", "move", "stopping", "stopped"]
    assert rig.summary["followed"] is True
    assert rig.summary["pursued"] is True
    assert rig.summary["pursuit_end_gap_m"] == pytest.approx(TRAIL_M, abs=0.5)
    assert rig.summary["max_pursuit_gap_m"] == pytest.approx(TRAIL_M, abs=0.5)
    assert any("autopilot is following" in m for m in rig.said)
    assert any("time to wrap up" in m for m in rig.said)
    assert any("pursuit over" in m for m in rig.said)
    assert rig.pilot.rates_asked >= 2                  # the status lines were printed
    assert (rig.world.sim - SIM0 >= bm.FOLLOW_SETTLE_S + LEAD_M / RUN + bm.PURSUIT_SETTLE_S
            - 2 * STEP_S)
    assert rig.person.script.phase == "stopped" and rig.person.script.v == 0.0


def test_fly_autopilot_records_how_far_the_person_ran(rig):
    rig.run()
    assert rig.summary["person_distance_m"] == rig.person.script.s
    assert rig.summary["person_distance_m"] >= LEAD_M


def test_fly_autopilot_with_no_end_time_stops_him_as_soon_as_he_is_on_the_laps(looped, rig):
    ticks = record_ticks(rig)
    rig.run()
    assert len(rig.person.stops) == 1
    wall, s = rig.person.stops[0]
    assert LEAD_M <= s <= LEAD_M + 2 * STEP_S * RUN                # within a step of the laps
    first_on_laps = next(t for t in ticks if t.s >= LEAD_M)
    assert wall == first_on_laps.wall
    assert any("time to wrap up" in m and "%.0f m" % s in m for m in rig.said)


def test_fly_autopilot_starts_the_person_only_after_the_settle_time(rig):
    started_at = []

    def tick(world):
        if rig.person.calls and not started_at:
            started_at.append(world.sim - SIM0)
        if not rig.person.calls:
            assert rig.person.script.s == 0.0          # he stood still until then
    rig.world.tick = tick
    rig.run()
    assert rig.person.calls[0] == "moving"
    assert bm.FOLLOW_SETTLE_S <= started_at[0] <= bm.FOLLOW_SETTLE_S + 2 * STEP_S


def test_fly_autopilot_follow_and_pursuit_are_not_set_when_the_drone_is_far_away(rig):
    rig.pilot.pos = bm.RETURN_HUB            # on the line, but 20+ m from the person all along
    rig.run()
    assert rig.summary["followed"] is False
    assert rig.summary["pursued"] is False
    assert rig.summary["pursuit_end_gap_m"] > bm.PURSUIT_OK_M


def test_fly_autopilot_follow_needs_the_gap_for_follow_ok_s(rig):
    first = {}

    def tick(world):
        # the drone is too far during the first part of the stand only
        t = world.sim - SIM0
        rig.pilot.pos = bm.RETURN_HUB if 0.0 <= t < 15.0 else None
        if rig.summary.get("followed") and "t" not in first:
            first["t"] = t
    rig.world.tick = tick
    rig.run()
    assert rig.summary["followed"] is True
    assert first["t"] >= 15.0 + bm.FOLLOW_OK_S - 2 * STEP_S    # counted from when it got close


def test_fly_autopilot_pursuit_gap_is_the_largest_while_he_moves_or_stops(rig):
    def tick(world):
        rig.pilot.pos = PATH.point(max(0.0, rig.person.script.s - 12.0))[:2]   # 12 m behind
    rig.world.tick = tick
    rig.run()
    assert rig.summary["max_pursuit_gap_m"] == pytest.approx(12.0, abs=0.1)
    assert rig.summary["pursuit_end_gap_m"] == pytest.approx(12.0, abs=0.1)
    assert rig.summary["pursued"] is True                      # 12 m is within PURSUIT_OK_M


# -- end_by: when the person is told to stop

def seconds_to_the_laps():
    """Seconds after the autopilot starts until the person reaches the laps, from the script."""
    p = moving_script(path=LOOPED_PATH)
    advance_until(p, lambda p: p.s >= LEAD_M)
    return bm.FOLLOW_SETTLE_S + p.t


T_LAPS = seconds_to_the_laps()
WRAP_MAX = max(bm.wrap_up_s(p[:2]) for p in ALL_POINTS + LOOP_TABLE)
# end times: long past, now, about when he gets to the laps, then well after the wrap-up
# would have started, and a good deal later still
END_BY_OFFSETS = [-1e6, 0.0, T_LAPS, T_LAPS + WRAP_MAX + 60.0, T_LAPS + WRAP_MAX + 300.0]
LATE_OFFSETS = END_BY_OFFSETS[-2:]


@pytest.mark.parametrize("offset", END_BY_OFFSETS)
def test_fly_autopilot_stops_him_at_the_first_moment_he_is_on_the_laps_and_the_time_is_up(
        looped, rig, offset):
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + offset)
    assert len(rig.person.stops) == 1
    due = [t for t in ticks if t.phase == "move" and t.s >= LEAD_M
           and t.wall >= WALL0 + offset - bm.wrap_up_s(t.drone)]
    assert due, "never due"
    assert rig.person.stops[0][0] == due[0].wall                  # not a step earlier or later
    assert rig.person.stops[0][1] == due[0].s
    assert rig.summary["pursued"] is True


@pytest.mark.parametrize("offset", END_BY_OFFSETS)
def test_fly_autopilot_never_stops_him_before_the_laps_however_late_the_time_is(
        looped, rig, offset):
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + offset)
    assert rig.person.stops[0][1] >= LEAD_M
    before = [t for t in ticks if t.s < LEAD_M]
    assert before and all(t.stops == 0 and t.phase in ("stand", "move") for t in before)


@pytest.mark.parametrize("offset", LATE_OFFSETS)
def test_fly_autopilot_never_stops_him_before_the_wrap_up_time(looped, rig, offset):
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + offset)
    stop_wall = rig.person.stops[0][0]
    for t in ticks:
        if t.wall < stop_wall and t.s >= LEAD_M:
            assert t.wall < WALL0 + offset - bm.wrap_up_s(t.drone), t.wall
    # and he was running laps while he waited, not stopped on arrival
    assert rig.person.stops[0][1] >= LEAD_M + 30.0


def test_fly_autopilot_with_the_time_far_off_never_stops_him_and_the_limit_ends_it(looped, rig):
    with pytest.raises(RuntimeError, match="took more than %.0f s" % bm.AUTOPILOT_LIMIT_S):
        rig.run(end_by=WALL0 + 1e9)
    assert rig.person.stops == [] and rig.person.calls == ["moving"]
    assert rig.person.script.phase == "move"
    assert rig.person.script.s > LEAD_M + 100.0                    # on the laps, still going
    assert "person_distance_m" not in rig.summary


@pytest.mark.parametrize("wrap", [0.0, 100.0, 300.0, 1e6])
def test_fly_autopilot_waits_for_end_by_minus_the_wrap_up_time_of_the_drone_position(
        looped, rig, monkeypatch, wrap):
    asked = []
    monkeypatch.setattr(bm, "wrap_up_s", lambda xy: asked.append(xy) or wrap)
    ticks = record_ticks(rig)
    end_by = WALL0 + T_LAPS + 100.0
    rig.run(end_by=end_by)
    due = next(t for t in ticks if t.phase == "move" and t.s >= LEAD_M
               and t.wall >= end_by - wrap)
    assert rig.person.stops[0][0] == due.wall
    assert asked and all(xy in {t.drone for t in ticks} for xy in asked)   # the drone's position
    if wrap == 0.0:
        assert end_by <= rig.person.stops[0][0] <= end_by + STEP_S


def test_fly_autopilot_a_drone_further_from_home_stops_the_person_sooner(looped, monkeypatch):
    on_the_line = [p[:2] for p in ALL_POINTS]          # inside the corridor and the fence
    near = min(on_the_line, key=lambda xy: math.dist(xy, LAUNCH))
    far = max(on_the_line, key=lambda xy: math.dist(xy, LAUNCH))
    assert bm.wrap_up_s(far) - bm.wrap_up_s(near) > 10.0
    stopped_at = {}
    for name, pos in (("near", near), ("far", far)):
        world = World()
        person = FakePerson(world)
        pilot = FakePilot(world, person)
        monkeypatch.setattr(bm.time, "monotonic", lambda w=world: w.wall)
        monkeypatch.setattr(bm, "say", lambda *a, **k: None)
        monkeypatch.setitem(bm.procs, "movement", FakeMovement())
        world.tick = lambda w, p=pilot, at=pos, who=person: setattr(
            p, "pos", at if who.script.s >= LEAD_M - 30.0 else None)
        bm.fly_autopilot(pilot, person, {}, WALL0 + T_LAPS + WRAP_MAX + 200.0)
        stopped_at[name] = person.stops[0][0]
    assert stopped_at["far"] < stopped_at["near"]
    assert stopped_at["near"] - stopped_at["far"] == pytest.approx(
        bm.wrap_up_s(far) - bm.wrap_up_s(near), abs=STEP_S + 1e-6)


def test_fly_autopilot_asks_him_to_stop_only_once(looped, rig):
    rig.run(end_by=WALL0 + T_LAPS + 100.0)
    assert rig.person.calls.count("stop") == 1 and rig.person.calls.count("moving") == 1


def test_fly_autopilot_only_asks_for_the_wrap_up_time_once_he_is_on_the_laps(looped, rig,
                                                                           monkeypatch):
    asked = []
    monkeypatch.setattr(bm, "wrap_up_s", lambda xy: asked.append(xy) or 0.0)
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + T_LAPS + 100.0)
    on_laps = [t for t in ticks if t.phase in ("move", "stopping") and t.s >= LEAD_M]
    assert on_laps and any(t.phase == "stand" for t in ticks)
    assert len(asked) == len(on_laps)


def test_fly_autopilot_on_an_open_route_asks_for_the_wrap_up_time_all_the_way(rig, monkeypatch):
    asked = []
    monkeypatch.setattr(bm, "wrap_up_s", lambda xy: asked.append(xy) or 0.0)
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + 1e9)
    moving = [t for t in ticks if t.phase in ("move", "stopping")]
    assert moving and len(asked) == len(moving)


# -- an open route (the real tables: no laps)

def seconds_to_the_end():
    p = moving_script(path=PATH)
    advance_until(p, lambda p: p.phase == "stopped")
    return bm.FOLLOW_SETTLE_S + p.t


T_END = seconds_to_the_end()
OPEN_END_BY = [-1e6, 0.0, 100.0, 0.5 * T_END, T_END, T_END + WRAP_MAX + 300.0]


def test_fly_autopilot_on_an_open_route_runs_stand_move_stopped_and_never_calls_stop(rig):
    ticks = record_ticks(rig)
    rig.run()
    assert rig.person.calls == ["moving"] and rig.person.stops == []
    seen = [t.phase for i, t in enumerate(ticks) if i == 0 or t.phase != ticks[i - 1].phase]
    assert seen == ["stand", "move", "stopped"]                # no "stopping": he stops himself
    assert rig.summary["followed"] is True and rig.summary["pursued"] is True
    assert rig.summary["person_distance_m"] == LEAD_M          # to the very end of the route
    assert rig.person.script.s == LEAD_M and rig.person.script.v == 0.0
    assert not any("time to wrap up" in m for m in rig.said)
    assert any("the person has stopped" in m for m in rig.said)
    assert (rig.world.sim - SIM0 >= bm.FOLLOW_SETTLE_S + LEAD_M / RUN + bm.PURSUIT_SETTLE_S
            - 2 * STEP_S)


def test_fly_autopilot_on_an_open_route_with_no_end_time_never_stops_him_even_at_the_end(rig):
    rig.run(end_by=None)
    assert "stop" not in rig.person.calls


@pytest.mark.parametrize("offset", OPEN_END_BY)
def test_fly_autopilot_on_an_open_route_stops_him_anywhere_once_the_time_is_up(rig, offset):
    ticks = record_ticks(rig)
    rig.run(end_by=WALL0 + offset)
    due = [t for t in ticks if t.phase == "move"
           and t.wall >= WALL0 + offset - bm.wrap_up_s(t.drone)]
    if due:
        assert len(rig.person.stops) == 1
        assert rig.person.stops[0] == (due[0].wall, due[0].s)       # not a step early or late
        assert due[0].s < LEAD_M                                     # on the way, not on arrival
        assert any(t.phase == "stopping" for t in ticks)
        assert rig.summary["person_distance_m"] < LEAD_M
    else:
        assert rig.person.stops == []                                # he got to the end first
        assert rig.summary["person_distance_m"] == LEAD_M
    assert rig.summary["pursued"] is True


def test_fly_autopilot_on_an_open_route_a_time_long_past_stops_him_as_he_sets_off(rig):
    rig.run(end_by=WALL0 - 1e6)
    wall, s = rig.person.stops[0]
    assert wall - WALL0 <= bm.FOLLOW_SETTLE_S + 2 * STEP_S
    assert s < 5.0 * STEP_S * RUN


def test_fly_autopilot_on_an_open_route_with_the_time_far_off_he_runs_to_the_end(rig):
    rig.run(end_by=WALL0 + 1e9)
    assert rig.person.stops == [] and rig.person.script.s == LEAD_M


def test_fly_autopilot_on_an_open_route_stays_inside_the_corridor_and_fence_to_the_end(rig):
    ticks = record_ticks(rig)
    rig.run()
    assert max(bm.corridor_offset_m(t.drone) for t in ticks) <= TRAIL_M + 1e-6
    assert all(bm.inside_fence(t.drone) for t in ticks)


def test_fly_autopilot_open_route_stop_when_stopping_the_summary_has_the_stopped_distance(rig):
    rig.run(end_by=WALL0 + 100.0)
    assert rig.summary["person_distance_m"] == rig.person.script.s < LEAD_M


# -- the abort conditions

def test_fly_autopilot_land_request_raises_keyboard_interrupt(rig):
    rig.pilot.land_now = True
    with pytest.raises(KeyboardInterrupt):
        rig.run()


@pytest.mark.parametrize("end_by", [None, WALL0 + T_LAPS + 100.0])
def test_fly_autopilot_aborts_when_the_position_goes_stale(rig, end_by):
    def tick(world):
        if world.sim - SIM0 > 40.0:
            rig.pilot.fresh = False
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="no position from the autopilot for 5 s"):
        rig.run(end_by)
    assert rig.person.phase() in ("stand", "move")
    assert rig.summary["pursued"] is False


def test_fly_autopilot_aborts_when_the_position_is_stale_from_the_start(rig):
    rig.pilot.fresh = False
    with pytest.raises(RuntimeError, match="no position from the autopilot"):
        rig.run()
    assert rig.person.calls == []


def test_fly_autopilot_aborts_when_the_position_goes_stale_while_he_is_stopping(looped, rig):
    def tick(world):
        if rig.person.stops:
            rig.pilot.fresh = False
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="no position from the autopilot"):
        rig.run()
    assert rig.person.phase() == "stopping"
    assert rig.summary["pursued"] is False and "person_distance_m" not in rig.summary


def test_fly_autopilot_aborts_when_the_simulator_clock_stands_still(rig):
    frozen = {}

    def tick(world):
        if world.sim - SIM0 >= 10.0 and "at" not in frozen:
            frozen["at"] = world.wall
            world.rate = 0.0
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="the simulator's clock stood still for 20 s"):
        rig.run()
    stood = rig.world.wall - frozen["at"]
    assert bm.CLOCK_STALL_S < stood <= bm.CLOCK_STALL_S + 2 * STEP_S + 1e-9


def test_fly_autopilot_aborts_when_the_clock_stands_still_with_the_person_on_the_laps(looped, rig):
    frozen = {}

    def tick(world):
        if rig.person.stops and "at" not in frozen:
            frozen["at"] = world.wall
            world.rate = 0.0
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="the simulator's clock stood still"):
        rig.run()
    assert rig.world.wall - frozen["at"] <= bm.CLOCK_STALL_S + 2 * STEP_S + 1e-9


def test_fly_autopilot_survives_a_clock_stall_shorter_than_the_limit(rig):
    frozen = {}

    def tick(world):
        if world.sim - SIM0 >= 10.0 and "at" not in frozen:
            frozen["at"] = world.wall
            world.rate = 0.0
        if "at" in frozen and world.wall - frozen["at"] >= bm.CLOCK_STALL_S - 2 * STEP_S:
            world.rate = 1.0
    rig.world.tick = tick
    rig.run()
    assert rig.summary["pursued"] is True


def test_fly_autopilot_aborts_when_movement_has_exited(rig):
    def tick(world):
        if world.sim - SIM0 > 25.0:
            rig.movement.returncode = 1
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="Movement exited, see .*movement.log"):
        rig.run()


def test_fly_autopilot_aborts_when_movement_exited_with_status_zero_too(rig):
    rig.movement.returncode = 0
    with pytest.raises(RuntimeError, match="Movement exited"):
        rig.run()


def test_fly_autopilot_aborts_when_movement_exits_while_he_is_stopping(looped, rig):
    def tick(world):
        if rig.person.stops:
            rig.movement.returncode = -9
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="Movement exited"):
        rig.run()
    assert rig.summary["pursued"] is False


def test_fly_autopilot_aborts_when_tracking_goes_silent_for_lost_abort_s(rig):
    silent = {}

    def tick(world):
        if world.sim - SIM0 >= 25.0 and "at" not in silent:
            silent["at"] = world.sim
            rig.pilot.tracking_on = False
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="Tracking lost the person for 60 s"):
        rig.run()
    silent_s = rig.world.sim - silent["at"]
    assert bm.LOST_ABORT_S - 2 * STEP_S <= silent_s <= bm.LOST_ABORT_S + 2 * STEP_S


def test_fly_autopilot_aborts_when_tracking_goes_silent_while_he_runs_the_laps(looped, rig):
    silent = {}

    def tick(world):
        if rig.person.script.s >= LEAD_M + 10.0 and "at" not in silent:
            silent["at"] = world.sim
            rig.pilot.tracking_on = False
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="Tracking lost the person"):
        rig.run(end_by=WALL0 + 1e9)
    assert rig.world.sim - silent["at"] <= bm.LOST_ABORT_S + 2 * STEP_S


def test_fly_autopilot_a_tracking_gap_shorter_than_lost_abort_s_is_survived(rig):
    def tick(world):
        t = world.sim - SIM0
        rig.pilot.tracking_on = not (25.0 <= t < 25.0 + bm.LOST_ABORT_S - 10.0)
    rig.world.tick = tick
    rig.run()
    assert rig.summary["pursued"] is True


def test_fly_autopilot_aborts_when_tracking_is_silent_from_the_start(rig):
    rig.pilot.tracking_on = False
    with pytest.raises(RuntimeError, match="Tracking lost the person"):
        rig.run()
    assert rig.world.sim - SIM0 <= bm.LOST_ABORT_S + 2 * STEP_S


@pytest.mark.parametrize("pos", [
    (bm.FENCE_X[1] + 1.0, 29.0), (bm.FENCE_X[0] - 1.0, 29.0),
    (60.0, bm.FENCE_Y[1] + 1.0), (60.0, bm.FENCE_Y[0] - 1.0)])
def test_fly_autopilot_aborts_when_it_leaves_the_fence(rig, pos):
    def tick(world):
        if world.sim - SIM0 > 5.0:
            rig.pilot.pos = pos
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="left the fence"):
        rig.run()


@pytest.mark.parametrize("pos", [(bm.FENCE_X[1] + 0.01, -40.0), (bm.FENCE_X[1] + 5.0, 0.0),
                                 (170.0, bm.FENCE_Y[0] - 0.01)])
def test_fly_autopilot_aborts_when_it_leaves_the_widened_fence_beside_the_loop(looped, rig, pos):
    def tick(world):
        if rig.person.script.s >= LEAD_M + 5.0:
            rig.pilot.pos = pos
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="left the fence"):
        rig.run(end_by=WALL0 + 1e9)


@pytest.mark.parametrize("height", [bm.MAX_ALT_M + 0.01, 40.0])
def test_fly_autopilot_aborts_above_the_height_limit(rig, height):
    def tick(world):
        if world.sim - SIM0 > 5.0:
            rig.pilot.height = height
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="left the fence at .*m up"):
        rig.run()


def test_fly_autopilot_allows_exactly_the_height_limit(rig):
    rig.pilot.height = bm.MAX_ALT_M
    rig.run()
    assert rig.summary["pursued"] is True


@pytest.mark.parametrize("off", [bm.AUTOPILOT_CORRIDOR_M + 0.5, 12.0, 30.0])
@pytest.mark.parametrize("side", [1.0, -1.0])
def test_fly_autopilot_aborts_when_it_strays_from_the_corridor(rig, off, side):
    # `off` m beside the hub leg, or the nearest offset below it that the route does not cross
    spots = [on_hub_leg(HUB_LEG_LEN / 2, side * d)
             for d in [off - 2.0 * k for k in range(int(off / 2.0))]]
    pos = next(p for p in spots if brute_offset(p) > bm.AUTOPILOT_CORRIDOR_M + 0.4)

    def tick(world):
        if world.sim - SIM0 > 5.0:
            rig.pilot.pos = pos
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match=r"strayed \d+ m from the person's line"):
        rig.run()


@pytest.mark.parametrize("vertex", BIG_TURNS)
def test_fly_autopilot_aborts_when_it_strays_from_the_corridor_at_a_big_turn(rig, vertex):
    corner = bm.PERSON_ROUTE[vertex][:2]
    far = 3.0 * bm.AUTOPILOT_CORRIDOR_M
    candidates = [(corner[0] + far * math.cos(a), corner[1] + far * math.sin(a))
                  for a in [i * math.pi / 8 for i in range(16)]]
    candidates = [c for c in candidates
                  if bm.corridor_offset_m(c) > bm.AUTOPILOT_CORRIDOR_M and bm.inside_fence(c)]
    assert candidates
    rig.pilot.pos = candidates[0]
    with pytest.raises(RuntimeError, match="strayed"):
        rig.run()


def test_fly_autopilot_corridor_abort_message_gives_the_offset_and_position(rig):
    rig.pilot.pos = on_hub_leg(HUB_LEG_LEN / 2, 12.0)
    with pytest.raises(RuntimeError) as exc:
        rig.run()
    assert "strayed 12 m" in str(exc.value)
    assert "x=%.0f y=%.0f" % rig.pilot.pos in str(exc.value)


def test_fly_autopilot_does_not_abort_exactly_on_the_corridor_limit(rig):
    rig.pilot.pos = on_hub_leg(HUB_LEG_LEN / 2, bm.AUTOPILOT_CORRIDOR_M)   # not exceeded
    rig.run()
    assert rig.person.script.phase == "stopped"


def points_off_the_line(n=3):
    """Points inside the fence that are further from the corridor than it allows, nearest the
    middle of the loop first."""
    xs = [bm.FENCE_X[0] + i * 4.0 for i in range(int((bm.FENCE_X[1] - bm.FENCE_X[0]) / 4.0) + 1)]
    ys = [bm.FENCE_Y[0] + i * 4.0 for i in range(int((bm.FENCE_Y[1] - bm.FENCE_Y[0]) / 4.0) + 1)]
    mid = bm.PERSON_LOOP or bm.PERSON_ROUTE
    cx, cy = sum(p[0] for p in mid) / len(mid), sum(p[1] for p in mid) / len(mid)
    found = [(x, y) for x in xs for y in ys
             if bm.corridor_offset_m((x, y)) > bm.AUTOPILOT_CORRIDOR_M + 1.0]
    return sorted(found, key=lambda xy: math.dist(xy, (cx, cy)))[:n]


@pytest.mark.parametrize("index", [0, 1, 2])
def test_fly_autopilot_aborts_when_it_strays_from_the_loop(looped, rig, index):
    pos = points_off_the_line()[index]
    assert bm.corridor_offset_m(pos) > bm.AUTOPILOT_CORRIDOR_M and bm.inside_fence(pos)

    def tick(world):
        if rig.person.script.s >= LEAD_M + 5.0:
            rig.pilot.pos = pos
    rig.world.tick = tick
    with pytest.raises(RuntimeError, match="strayed"):
        rig.run(end_by=WALL0 + 1e9)


def test_fly_autopilot_does_not_abort_when_it_flies_beside_the_loop_within_the_limit(looped, rig):
    vertex = bm.PERSON_LOOP[len(bm.PERSON_LOOP) // 2][:2]
    beside = (vertex[0] + 0.5 * bm.AUTOPILOT_CORRIDOR_M, vertex[1])
    assert bm.corridor_offset_m(beside) <= 0.5 * bm.AUTOPILOT_CORRIDOR_M + 1e-9
    assert bm.inside_fence(beside)

    def tick(world):
        if rig.person.script.s >= LEAD_M + 5.0:
            rig.pilot.pos = beside
    rig.world.tick = tick
    rig.run()
    assert rig.person.script.phase == "stopped"


def test_fly_autopilot_stays_inside_the_corridor_all_the_way_round_the_laps(looped, rig):
    ticks = record_ticks(rig)
    with pytest.raises(RuntimeError, match="took more than"):
        rig.run(end_by=WALL0 + 1e9)
    assert max(bm.corridor_offset_m(t.drone) for t in ticks) <= TRAIL_M + 1e-6
    assert all(bm.inside_fence(t.drone) for t in ticks)


def test_fly_autopilot_aborts_after_autopilot_limit_s(rig, monkeypatch):
    # the person is never sent: he would otherwise be done long before the limit
    monkeypatch.setattr(bm, "FOLLOW_SETTLE_S", bm.AUTOPILOT_LIMIT_S * 2)
    with pytest.raises(RuntimeError, match="the autopilot phase took more than %.0f s"
                       % bm.AUTOPILOT_LIMIT_S):
        rig.run()
    elapsed = rig.world.sim - SIM0
    assert bm.AUTOPILOT_LIMIT_S < elapsed <= bm.AUTOPILOT_LIMIT_S + 2 * STEP_S
    assert rig.person.calls == []


def test_fly_autopilot_limit_is_longer_than_the_whole_run_he_is_asked_to_make(rig):
    # a mission of the target length (wall clock) must not run into the autopilot's own limit
    assert bm.AUTOPILOT_LIMIT_S >= bm.MISSION_TARGET_S
    rig.run(end_by=WALL0 + bm.MISSION_TARGET_S - 300.0)
    assert rig.summary["pursued"] is True


def test_the_abort_checks_run_before_the_person_is_asked_to_do_anything(rig):
    rig.pilot.fresh = False
    rig.movement.returncode = 3
    with pytest.raises(RuntimeError):
        rig.run()
    assert rig.person.calls == []


# ---- nearest_route_point, home_path, wrap_up_s --------------------------------------------------

ROUTE_XY = [p[:2] for p in bm.PERSON_ROUTE]
FIXED_WRAP_S = bm.PURSUIT_SETTLE_S + bm.PERSON_RUN_MPS / bm.PERSON_STOP_MPS2 + bm.WRAP_UP_S
PILOT_SPOTS = ([tuple(p) for p in bm.SEARCH_ROUTE]
               + [bm.SEARCH_ENTRY, bm.RETURN_HUB, bm.PERSON_START, tuple(LAUNCH),
                  (bm.APPROACH_MIN_X, bm.APPROACH_Y)])  # before the handover


def off_route_grid(step=40.0):
    """Points inside the fence further than HOME_ROUTE_M from the route."""
    xs = [bm.FENCE_X[0] + i * step for i in range(int((bm.FENCE_X[1] - bm.FENCE_X[0]) / step) + 1)]
    ys = [bm.FENCE_Y[0] + i * step for i in range(int((bm.FENCE_Y[1] - bm.FENCE_Y[0]) / step) + 1)]
    return [(x, y) for x in xs for y in ys if bm.nearest_route_point((x, y))[1] > bm.HOME_ROUTE_M]


@pytest.fixture
def straight_route(monkeypatch):
    """A route of 5 m steps running east along the launch point's row, ending 2 m short of the
    launch point, so the distances can be worked out by hand."""
    y = LAUNCH[1]
    route = tuple((LAUNCH[0] - 302.0 + 5.0 * i, y, 0.0) for i in range(61))     # to x = L - 2
    monkeypatch.setattr(bm, "PERSON_ROUTE", route)
    near = [i for i, p in enumerate(route) if math.dist(p[:2], LAUNCH) <= bm.HOME_ROUTE_M]
    assert near == list(range(near[0], len(route)))
    monkeypatch.setattr(bm, "HOME_DIRECT", ((near[0], len(route) - 1),))   # its last few points
    return route


@pytest.fixture
def u_route(monkeypatch):
    """A route that leaves the launch point's neighbourhood and comes back: 60 steps of 5 m
    west from 10 m west of the launch point, 30 m north, then 60 steps east again. The hub is
    5 m south of the start; only the last three points have a clear line to the launch point."""
    x0, y0 = LAUNCH[0] - 10.0, LAUNCH[1]
    out = [(x0 - 5.0 * i, y0, 0.0) for i in range(61)]
    back = [(x0 - 5.0 * i, y0 + 30.0, 0.0) for i in range(60, -1, -1)]
    route = tuple(out + back)
    monkeypatch.setattr(bm, "PERSON_ROUTE", route)
    monkeypatch.setattr(bm, "RETURN_HUB", (x0, y0 - 5.0))
    monkeypatch.setattr(bm, "HOME_DIRECT", ((len(route) - 3, len(route) - 1),))
    return route


def reference_home_lengths(xy, route, hub, direct):
    """Brute force: metres from the route point nearest xy to the launch point along each way
    home: {"hub": ..., gate index: ...}."""
    index = min(range(len(route)), key=lambda i: math.dist(xy, route[i][:2]))
    marks = [0.0]
    for a, b in zip(route[:-1], route[1:]):
        marks.append(marks[-1] + math.dist(a[:2], b[:2]))
    out = {"hub": marks[index] + math.dist(route[0][:2], hub) + math.dist(hub, LAUNCH)}
    for first, last in direct:
        for g in range(first, last + 1):
            out[g] = abs(marks[g] - marks[index]) + math.dist(route[g][:2], LAUNCH)
    return index, out


LAST = len(bm.PERSON_ROUTE) - 1


@pytest.mark.parametrize("index", [0, 1, 17, LAST // 2, LAST - 1, LAST])
def test_nearest_route_point_of_a_route_point_is_itself(index):
    assert bm.nearest_route_point(ROUTE_XY[index]) == (index, 0.0)


@pytest.mark.parametrize("index", [0, 5, LAST // 2, LAST])
@pytest.mark.parametrize("off", [0.1, 1.0, 2.0])
def test_nearest_route_point_beside_a_route_point_is_that_point_and_the_distance(index, off):
    x, y = ROUTE_XY[index]
    near = (x + off * 0.6, y + off * 0.8)               # `off` m away, closer to it than any other
    got_index, got = bm.nearest_route_point(near)
    assert got == pytest.approx(min(math.dist(near, q) for q in ROUTE_XY))
    assert got_index == index and got == pytest.approx(off)


def test_nearest_route_point_on_a_straight_route_by_hand(straight_route):
    x0 = straight_route[0][0]
    assert bm.nearest_route_point((x0 + 12.4, LAUNCH[1] + 3.0))[0] == 2          # 10 m: index 2
    assert bm.nearest_route_point((x0 + 12.6, LAUNCH[1] + 3.0))[0] == 3
    assert bm.nearest_route_point((x0 + 12.4, LAUNCH[1] + 3.0))[1] == pytest.approx(
        math.hypot(2.4, 3.0))
    assert bm.nearest_route_point((x0 - 100.0, LAUNCH[1]))[0] == 0


@pytest.mark.parametrize("xy", off_route_grid(60.0))
def test_home_path_away_from_the_route_is_the_hub_or_a_straight_line(xy):
    way = bm.home_path(xy)
    assert way == ([bm.RETURN_HUB, tuple(LAUNCH)] if bm.home_via_hub(xy) else [tuple(LAUNCH)])


@pytest.mark.parametrize("xy", PILOT_SPOTS)
def test_home_path_from_where_the_pilot_flies_before_the_handover_is_off_the_route_or_legal(xy):
    way = bm.home_path(xy)
    assert way[-1] == tuple(LAUNCH)
    legs = [xy] + way
    assert all(math.dist(a, b) <= bm.MAX_LEG_M for a, b in zip(legs[:-1], legs[1:]))
    assert all(bm.inside_fence(p) for p in way)


def test_home_path_exact_threshold_for_being_on_the_route(straight_route):
    for i in (0, 10, 40):
        x, y = straight_route[i][:2]
        on = (x, y + bm.HOME_ROUTE_M)                       # exactly HOME_ROUTE_M from the route
        off = (x, y + bm.HOME_ROUTE_M + 0.001)
        assert bm.nearest_route_point(on) == (i, pytest.approx(bm.HOME_ROUTE_M))
        assert bm.home_path(on)[0] == (x, y)               # joins the route at its nearest point
        expected_off = ([bm.RETURN_HUB, tuple(LAUNCH)] if bm.home_via_hub(off)
                        else [tuple(LAUNCH)])
        assert bm.home_path(off) == expected_off


@pytest.mark.parametrize("index", [0, 1, 2, 3, 4, 5, 20, 40, 52, 53, 59, 60])
def test_home_path_on_a_straight_route_starts_at_the_nearest_point_and_ends_at_the_launch_point(
        straight_route, index):
    xy = (straight_route[index][0], straight_route[index][1] + 4.0)
    way = bm.home_path(xy)
    assert way[0] == straight_route[index][:2] and way[-1] == tuple(LAUNCH)


@pytest.mark.parametrize("index", [0, 1, 5, 20, 40, 60, 61, 62, 100, 110, 119, 120])
def test_home_path_on_a_u_shaped_route_goes_the_shorter_way_by_brute_force(u_route, index):
    xy = (u_route[index][0], u_route[index][1] + 0.5)
    near, ways = reference_home_lengths(xy, u_route, bm.RETURN_HUB, bm.HOME_DIRECT)
    assert near == index
    best = min(ways.values())
    assert sorted(ways.values())[1] - best > 1.0                   # (no ties in these cases)
    way = bm.home_path(xy)
    assert (bm.RETURN_HUB in way) is (ways["hub"] == best)
    assert way[0] == u_route[index][:2] and way[-1] == tuple(LAUNCH)
    if ways["hub"] != best:
        assert way[-2] == u_route[min((g for g in ways if g != "hub" and ways[g] == best))][:2]


def test_home_path_on_a_u_shaped_route_uses_the_hub_at_the_start_and_a_gate_at_the_end(u_route):
    assert bm.RETURN_HUB in bm.home_path(u_route[0][:2])
    assert bm.RETURN_HUB not in bm.home_path(u_route[-1][:2])


@pytest.mark.parametrize("index", [0, 1, 4, 5, 50, 107, 108, 150, 179, 180, 249, 250, LAST])
def test_home_path_without_direct_points_goes_back_along_the_route_to_the_hub(
        monkeypatch, index):
    monkeypatch.setattr(bm, "HOME_DIRECT", ())
    xy = ROUTE_XY[index]
    way = bm.home_path(xy)
    assert way[0] == xy and way[-2] == bm.RETURN_HUB and way[-1] == tuple(LAUNCH)
    on_route = [ROUTE_XY.index(p) for p in way[:-2]]
    assert on_route == sorted(on_route, reverse=True) and on_route[0] == index


def test_route_marks_start_at_zero_rise_and_end_at_the_route_length():
    marks = bm._route_marks(bm.PERSON_ROUTE)
    assert len(marks) == len(bm.PERSON_ROUTE) and marks[0] == 0.0
    assert all(b > a for a, b in zip(marks[:-1], marks[1:]))
    assert marks[-1] == pytest.approx(bm.route_length(bm.PERSON_ROUTE))
    assert all(m == pytest.approx(bm.route_length(bm.PERSON_ROUTE[:i + 1]))
               for i, m in enumerate(marks) if i % 20 == 0)


def test_route_marks_by_hand_and_cached():
    route = ((0.0, 0.0, 9.0), (3.0, 4.0, 0.0), (3.0, 10.0, 0.0), (3.0, 10.0, 5.0))
    marks = bm._route_marks(route)
    assert marks == (0.0, 5.0, 11.0, 11.0)             # (height never counts, repeats stand still)
    assert bm._route_marks(route) is marks
    assert bm._route_marks(bm.PERSON_ROUTE) is bm._route_marks(bm.PERSON_ROUTE)
    assert bm._route_marks(route[:1]) == (0.0,)


def test_home_direct_ranges_are_valid_ordered_and_apart():
    assert len(bm.HOME_DIRECT) >= 1
    for first, last in bm.HOME_DIRECT:
        assert isinstance(first, int) and isinstance(last, int)
        assert 0 <= first <= last < len(bm.PERSON_ROUTE)
    for (_, last), (first, _) in zip(bm.HOME_DIRECT[:-1], bm.HOME_DIRECT[1:]):
        assert last < first                             # ordered, no overlap


def test_home_direct_points_are_inside_the_fence_and_within_one_leg_of_the_launch_point():
    for first, last in bm.HOME_DIRECT:
        for i in range(first, last + 1):
            assert math.dist(ROUTE_XY[i], LAUNCH) <= bm.MAX_LEG_M, i
            assert bm.inside_fence(ROUTE_XY[i]), i


def direct_indexes():
    return [i for first, last in bm.HOME_DIRECT for i in range(first, last + 1)]


@pytest.mark.parametrize("which", ["first", "last", "middle"])
def test_home_path_from_a_direct_point_is_that_point_then_the_launch_point(which):
    for first, last in bm.HOME_DIRECT:
        index = {"first": first, "last": last, "middle": (first + last) // 2}[which]
        assert bm.home_path(ROUTE_XY[index]) == [ROUTE_XY[index], tuple(LAUNCH)]


def test_home_path_from_every_direct_point_is_that_point_then_the_launch_point():
    for i in direct_indexes():
        assert bm.home_path(ROUTE_XY[i]) == [ROUTE_XY[i], tuple(LAUNCH)], i


@pytest.mark.parametrize("index", range(0, LAST + 1))
def test_home_path_from_any_route_point_ends_at_a_direct_point_or_the_hub(index):
    xy = ROUTE_XY[index]
    way = bm.home_path(xy)
    assert way[0] == xy and way[-1] == tuple(LAUNCH)
    last_waypoint = way[-2] if len(way) > 1 else None
    if index in direct_indexes():
        assert way == [xy, tuple(LAUNCH)]
    else:
        assert last_waypoint == bm.RETURN_HUB or (
            last_waypoint in ROUTE_XY and ROUTE_XY.index(last_waypoint) in direct_indexes())


def test_home_path_from_the_route_end_goes_back_along_the_route_to_a_direct_point():
    way = bm.home_path(ROUTE_XY[-1])
    assert bm.RETURN_HUB not in way and way[0] == ROUTE_XY[-1]
    assert ROUTE_XY.index(way[-2]) in direct_indexes() or way[-2] == bm.RETURN_HUB


@pytest.mark.parametrize("index", range(0, LAST + 1, 3))
def test_home_path_is_no_longer_than_any_other_gate_by_brute_force(index):
    xy = ROUTE_XY[index]
    near, ways = reference_home_lengths(xy, bm.PERSON_ROUTE, bm.RETURN_HUB, bm.HOME_DIRECT)
    assert near == index
    flown = bm.route_length(bm.home_path(xy))
    # (flying every 4th point cuts corners, so the way is never longer than the route's metres)
    assert flown <= min(ways.values()) + 1e-6
    assert flown >= math.dist(xy, LAUNCH) - 1e-6


@pytest.mark.parametrize("index", range(0, LAST + 1, 5))
def test_home_path_with_no_direct_points_is_the_way_back_through_the_hub(monkeypatch, index):
    monkeypatch.setattr(bm, "HOME_DIRECT", ())
    way = bm.home_path(ROUTE_XY[index])
    assert way[0] == ROUTE_XY[index] and way[-2:] == [bm.RETURN_HUB, tuple(LAUNCH)]
    steps = [ROUTE_XY.index(p) for p in way[:-2]]
    assert steps == sorted(steps, reverse=True)
    assert all(a - b == bm.HOME_STEP_POINTS for a, b in zip(steps[:-1], steps[1:-1]))


@pytest.mark.parametrize("index", range(0, LAST + 1, 4))
def test_home_path_every_leg_from_a_route_point_is_legal_and_inside_the_fence(index):
    xy = ROUTE_XY[index]
    way = bm.home_path(xy)
    legs = [xy] + way
    assert way[-1] == tuple(LAUNCH)
    for a, b in zip(legs[:-1], legs[1:]):
        assert math.dist(a, b) <= bm.MAX_LEG_M
    assert all(bm.inside_fence(p) for p in way)


@pytest.mark.parametrize("index", [10, 60, 150, 250])
def test_home_path_on_the_route_flies_every_step_points_th_route_point(index):
    way = bm.home_path(ROUTE_XY[index])
    on_route = [p for p in way if p in ROUTE_XY]
    indexes = [ROUTE_XY.index(p) for p in on_route]
    steps = {b - a for a, b in zip(indexes[:-2], indexes[1:-1])}      # (the last is the gate)
    assert indexes[0] == index
    assert steps <= {bm.HOME_STEP_POINTS, -bm.HOME_STEP_POINTS}


@pytest.mark.parametrize("xy", [ROUTE_XY[0], ROUTE_XY[50], ROUTE_XY[150], ROUTE_XY[-1],
                                (0.0, 0.0), tuple(LAUNCH), bm.RETURN_HUB, (100.0, 50.0)]
                         + PILOT_SPOTS)
def test_wrap_up_s_is_the_fixed_part_plus_the_home_path_at_the_flight_home_speed(xy):
    home_m = bm.route_length([tuple(xy)] + bm.home_path(xy))
    assert bm.wrap_up_s(xy) == pytest.approx(FIXED_WRAP_S + home_m / bm.WRAP_UP_SPEED_MPS)


def test_wrap_up_s_at_the_launch_point_is_the_fixed_part_plus_the_way_to_a_direct_point():
    home_m = bm.route_length([tuple(LAUNCH)] + bm.home_path(LAUNCH))
    assert bm.wrap_up_s(LAUNCH) == pytest.approx(FIXED_WRAP_S + home_m / bm.WRAP_UP_SPEED_MPS)
    assert FIXED_WRAP_S == pytest.approx(20.0 + 2.5 / 1.0 + 75.0)       # = 97.5


def test_wrap_up_s_off_the_route_grows_with_the_distance_from_the_launch_point_when_direct():
    direct = [xy for xy in off_route_grid(30.0) if not bm.home_via_hub(xy)]
    assert len(direct) >= 3
    for a in direct:
        assert bm.wrap_up_s(a) == pytest.approx(
            FIXED_WRAP_S + math.dist(a, LAUNCH) / bm.WRAP_UP_SPEED_MPS)
    ordered = sorted(direct, key=lambda xy: math.dist(xy, LAUNCH))
    assert [bm.wrap_up_s(p) for p in ordered] == sorted(bm.wrap_up_s(p) for p in ordered)


def test_wrap_up_s_off_the_route_via_the_hub_is_the_two_legs():
    hubbed = [xy for xy in off_route_grid(30.0) if bm.home_via_hub(xy)]
    assert len(hubbed) >= 3
    for a in hubbed:
        legs = math.dist(a, bm.RETURN_HUB) + math.dist(bm.RETURN_HUB, LAUNCH)
        assert bm.wrap_up_s(a) == pytest.approx(FIXED_WRAP_S + legs / bm.WRAP_UP_SPEED_MPS)


def test_wrap_up_s_is_never_below_the_fixed_part_and_is_finite_along_the_route_and_loop(looped):
    for p in ALL_POINTS + LOOP_TABLE:
        value = bm.wrap_up_s(p[:2])
        assert math.isfinite(value) and value >= FIXED_WRAP_S
        assert value < bm.MISSION_TARGET_S / 2        # a wrap-up is a part of the mission


def test_wrap_up_s_is_longest_for_the_route_end_that_is_farthest_by_the_home_path():
    values = [bm.wrap_up_s(p) for p in ROUTE_XY]
    assert max(values) == pytest.approx(bm.wrap_up_s(ROUTE_XY[values.index(max(values))]))
    assert max(values) > bm.wrap_up_s(LAUNCH)


def test_wrap_up_s_assumes_a_flight_home_no_faster_than_the_real_one():
    assert 0.0 < bm.WRAP_UP_SPEED_MPS <= bm.TRANSIT_SPEED_MPS
    assert bm.WRAP_UP_S > 0.0 and bm.PURSUIT_SETTLE_S > 0.0


def test_wrap_up_s_includes_the_time_he_takes_to_come_to_a_stand_at_full_speed():
    assert FIXED_WRAP_S - bm.PURSUIT_SETTLE_S - bm.WRAP_UP_S == pytest.approx(
        bm.PERSON_RUN_MPS / bm.PERSON_STOP_MPS2)


# ---- home_via_hub (away from the route) ---------------------------------------------------------

HUB_X, LAWN_Y = bm.RETURN_HUB[0], bm.LAWN_NORTH_Y
FAR_M = bm.MAX_LEG_M - bm.HOME_LEG_MARGIN_M


@pytest.mark.parametrize("xy", [(36.0, 29.0), (20.0, 20.0), (10.0, 40.0), (57.0, 59.0),
                                (HUB_X - 0.001, 29.0), (HUB_X - 30.0, LAWN_Y - 0.001)])
def test_home_via_hub_from_the_lawn_west_of_the_hub(xy):
    assert math.dist(xy, LAUNCH) <= FAR_M
    assert bm.home_via_hub(xy) is True


@pytest.mark.parametrize("xy", [(HUB_X, 29.0), (HUB_X + 0.001, 29.0), (HUB_X - 0.001, LAWN_Y),
                                (HUB_X - 30.0, LAWN_Y + 0.001), (0.0, 100.0), (4.8, 95.4),
                                (110.0, 29.0), (142.0, 107.0), (164.0, 38.0), (172.0, 0.0)])
def test_home_via_hub_is_false_off_the_lawn_and_near_enough(xy):
    assert math.dist(xy, LAUNCH) <= FAR_M
    assert bm.home_via_hub(xy) is False


def test_home_via_hub_lawn_boundaries_are_exact():
    assert bm.home_via_hub((HUB_X - 1e-9, LAWN_Y - 1e-9)) is True
    assert bm.home_via_hub((HUB_X, LAWN_Y - 1e-9)) is False            # not west of the hub
    assert bm.home_via_hub((HUB_X - 1e-9, LAWN_Y)) is False            # not south of the line


def test_home_via_hub_when_too_far_for_one_leg_even_off_the_lawn():
    south = (LAUNCH[0], LAUNCH[1] - FAR_M)                    # exactly at the limit, due south
    assert math.dist(south, LAUNCH) == FAR_M
    assert bm.home_via_hub(south) is False                    # the limit itself is still direct
    assert bm.home_via_hub((south[0], south[1] - 0.001)) is True
    assert bm.home_via_hub((south[0] + 20.0, south[1] - 20.0)) is True


def test_home_via_hub_leg_limit_constants():
    assert 0.0 < bm.HOME_LEG_MARGIN_M < bm.MAX_LEG_M
    assert bm.LAWN_NORTH_Y < bm.FENCE_Y[1]
    assert 0.0 < bm.HOME_ROUTE_M and bm.HOME_STEP_POINTS >= 1


# ---- fly_home -----------------------------------------------------------------------------------

def flown_after_climb(pilot):
    """Where the pilot flew after the first leg, which is the climb on the spot."""
    return [c[1] for c in pilot.calls[1:] if c[0] == "fly_to"]


class HomePilot:
    """Records fly_to calls and refuses any leg check_leg would: a stand-in for the pilot."""

    def __init__(self, xy):
        self.pos = tuple(xy)
        self.calls = []

    def xy(self):
        return self.pos

    def fly_to(self, to_xy, height_m, speed_mps, yaw_rad=None, arrive_m=bm.ARRIVE_M, watch=None):
        bm.check_leg(self.pos, to_xy, height_m, speed_mps)
        self.calls.append(("fly_to", tuple(to_xy), height_m, speed_mps, yaw_rad, arrive_m))
        self.pos = tuple(to_xy)

    def hold(self):
        self.calls.append(("hold",))


@pytest.fixture
def quiet(monkeypatch):
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)


def test_fly_home_climbs_first_then_flies_home_path_then_holds(quiet):
    xy = ROUTE_XY[150]
    way = bm.home_path(xy)
    pilot = HomePilot(xy)
    bm.fly_home(pilot)
    climb = pilot.calls[0]
    assert climb[:4] == ("fly_to", xy, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)
    assert math.isnan(climb[4])                                  # straight up, heading kept
    legs = [c for c in pilot.calls if c[0] == "fly_to"][1:]
    assert [c[1] for c in legs] == [p for p in way if p == way[-1] or math.dist(xy, p) > bm.PASS_M]
    assert all(c[2:4] == (bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS) for c in legs)
    assert all(c[5] == bm.PASS_M for c in legs[:-1])
    assert legs[-1][1] == tuple(LAUNCH) and legs[-1][5] == 1.5   # the last leg is a close arrival
    assert pilot.calls[-1] == ("hold",) and pilot.pos == tuple(LAUNCH)


@pytest.mark.parametrize("xy", off_route_grid(120.0)[:6])
def test_fly_home_away_from_the_route_goes_to_the_hub_or_straight_as_home_via_hub_says(quiet, xy):
    pilot = HomePilot((-1e9, 0.0))
    pilot.pos = tuple(xy)
    way = bm.home_path(xy)
    try:
        bm.fly_home(pilot)
    except ValueError:                           # (a corner of the fence too far for one leg)
        assert math.dist(xy, bm.RETURN_HUB) > bm.MAX_LEG_M or math.dist(xy, LAUNCH) > bm.MAX_LEG_M
        return
    flown = flown_after_climb(pilot)
    near_hub = math.dist(xy, bm.RETURN_HUB) <= bm.PASS_M
    assert (bm.RETURN_HUB in flown) is bm.home_via_hub(xy) or near_hub
    assert flown[-1] == tuple(LAUNCH) and way[-1] == tuple(LAUNCH)


@pytest.mark.parametrize("xy", PILOT_SPOTS)
def test_fly_home_from_every_spot_the_pilot_flies_before_the_handover_is_legal(quiet, xy):
    pilot = HomePilot(xy)
    bm.fly_home(pilot)                       # HomePilot raises on any leg check_leg refuses
    assert pilot.pos == tuple(LAUNCH) and pilot.calls[-1] == ("hold",)
    assert (bm.RETURN_HUB in flown_after_climb(pilot)) is (
        bm.RETURN_HUB in bm.home_path(xy) and math.dist(xy, bm.RETURN_HUB) > bm.PASS_M)


@pytest.mark.parametrize("point", ROUTE_XY[::3])
def test_fly_home_every_leg_from_the_route_is_legal_and_ends_at_the_launch_point(quiet, point):
    pilot = HomePilot(point)
    bm.fly_home(pilot)
    assert pilot.pos == tuple(LAUNCH) and pilot.calls[-1] == ("hold",)
    legs = [c for c in pilot.calls if c[0] == "fly_to"]
    assert {c[2] for c in legs} == {bm.TRANSIT_ALT_M}
    assert all(c[3] == bm.TRANSIT_SPEED_MPS for c in legs)
    assert legs[-1][5] == 1.5


def test_fly_home_skips_points_within_pass_m_but_not_the_last(quiet, straight_route):
    # standing on the route 2 m before its last point: the points nearest are skipped
    index = 58
    xy = straight_route[index][:2]
    pilot = HomePilot(xy)
    bm.fly_home(pilot)
    flown = flown_after_climb(pilot)
    assert flown[-1] == tuple(LAUNCH)
    assert all(math.dist(a, b) > bm.PASS_M for a, b in zip([xy] + flown[:-2], flown[:-1]))


def test_fly_home_the_pass_distance_itself_is_still_skipped(quiet, monkeypatch):
    monkeypatch.setattr(bm, "home_path", lambda xy: [(xy[0] + bm.PASS_M, xy[1]),
                                                     (xy[0] + bm.PASS_M + 0.001, xy[1]),
                                                     tuple(LAUNCH)])
    pilot = HomePilot((LAUNCH[0] - 20.0, LAUNCH[1]))
    bm.fly_home(pilot)
    assert flown_after_climb(pilot) == [(LAUNCH[0] - 20.0 + bm.PASS_M + 0.001, LAUNCH[1]),
                                        tuple(LAUNCH)]


def test_fly_home_flies_the_last_leg_even_when_already_at_the_launch_point(quiet):
    pilot = HomePilot(LAUNCH)
    bm.fly_home(pilot)
    assert flown_after_climb(pilot)[-1] == tuple(LAUNCH) and pilot.calls[-1] == ("hold",)


# ---- Person (the parts that need neither Gazebo nor a thread) -----------------------------------

@pytest.fixture
def person(monkeypatch):
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    p = object.__new__(bm.Person)
    p.lock = threading.Lock()
    p.script = bm.PersonScript()
    return p


def test_person_stop_tells_the_script_to_slow_to_a_stand(person):
    person.start_moving()
    for _ in range(100):
        person.script.step(0.05)
    person.stop()
    assert person.phase() == "stopping"
    for _ in range(200):
        person.script.step(0.05)
    assert person.phase() == "stopped" and person.script.v == 0.0


def test_person_stop_before_he_set_off_does_nothing(person):
    person.stop()
    assert person.phase() == "stand"
    person.start_moving()
    assert person.phase() == "move"


def test_person_distance_m_is_the_metres_along_the_path(person):
    assert person.distance_m() == 0.0
    person.start_moving()
    for _ in range(100):
        person.script.step(0.05)
    assert person.distance_m() == person.script.s > 0.0


def test_person_xy_and_phase_read_the_script(person):
    assert person.xy() == bm.PERSON_ROUTE[0][:2] and person.phase() == "stand"
    person.start_moving()
    person.script.step(1.0)
    assert person.xy() == (person.script.x, person.script.y)


def test_person_start_moving_says_where_he_is_going(monkeypatch):
    said = []
    monkeypatch.setattr(bm, "say", lambda message, who="pilot": said.append((who, message)))
    p = object.__new__(bm.Person)
    p.lock = threading.Lock()
    p.script = bm.PersonScript()
    p.start_moving()
    assert said and said[0][0] == "person" and "setting off" in said[0][1]


def test_person_methods_take_the_lock(person):
    class Spy:
        held = []

        def __init__(self, inner):
            self.inner = inner

        def __enter__(self):
            self.inner.acquire()
            Spy.held.append(True)

        def __exit__(self, *exc):
            self.inner.release()
            Spy.held.append(False)
    person.lock = Spy(person.lock)
    person.stop()
    person.distance_m()
    person.start_moving()
    person.xy()
    person.phase()
    assert Spy.held == [True, False] * 5


# ---- mission timing constants -------------------------------------------------------------------

def test_the_mission_is_15_minutes_and_the_backstops_are_later():
    assert bm.MISSION_TARGET_S == 900.0
    assert bm.MISSION_TARGET_S < bm.MISSION_LIMIT_S
    assert bm.AUTOPILOT_LIMIT_S < bm.MISSION_LIMIT_S
    assert bm.AUTOPILOT_LIMIT_S >= bm.MISSION_TARGET_S


def test_the_pursuit_alone_fits_in_the_mission_target():
    lead_s = advance_until(moving_script(path=PATH), lambda p: p.s >= LEAD_M).t
    assert bm.FOLLOW_SETTLE_S + lead_s + bm.wrap_up_s(LAUNCH) < bm.MISSION_TARGET_S


def test_the_lawn_north_line_is_north_of_the_person_start_and_south_of_the_rest_of_the_route():
    assert bm.PERSON_START[1] < bm.LAWN_NORTH_Y
    assert max(p[1] for p in bm.PERSON_ROUTE) > bm.LAWN_NORTH_Y


def test_main_gives_the_mission_an_end_time_one_target_length_after_it_starts(monkeypatch,
                                                                                capsys):
    seen = {}

    class MainPilot:
        positions, off_target, truth_xy, land_now = 0, 0, None, False

    class MainPerson:
        def xy(self):
            return (1.0, 2.0)

    def mission(args, pilot, person, summary):
        seen["end_by"] = args.end_by
        raise RuntimeError("stop here")

    def finish(_args, _pilot, _person, summary):
        summary["clean_shutdown"] = True
    monkeypatch.setattr(bm, "preflight_errors", lambda: [])
    monkeypatch.setattr(bm, "world_up", lambda: False)
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm, "Pilot", MainPilot)
    monkeypatch.setattr(bm, "Person", MainPerson)
    monkeypatch.setattr(bm, "mission", mission)
    monkeypatch.setattr(bm, "finish", finish)
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm.signal, "signal", lambda *a: None)
    monkeypatch.setattr(bm.signal, "alarm", lambda *a: None)
    monkeypatch.setattr(bm.time, "monotonic", lambda: 4321.0)
    assert bm.main(["--headless"]) == 1
    assert seen["end_by"] == 4321.0 + bm.MISSION_TARGET_S
    capsys.readouterr()


# ---- stop ---------------------------------------------------------------------------------------

class FakeProc:
    pid = 4242

    def poll(self):
        return None


@pytest.fixture
def clean_procs():
    saved = dict(bm.procs)
    bm.procs.clear()
    yield bm.procs
    bm.procs.clear()
    bm.procs.update(saved)


def test_stop_keeps_the_entry_when_stopping_is_interrupted(monkeypatch, clean_procs):
    proc = FakeProc()
    clean_procs["sim"] = proc

    def interrupted(*_a, **_k):
        raise KeyboardInterrupt()
    monkeypatch.setattr(bm, "_stop_group", interrupted)
    with pytest.raises(KeyboardInterrupt):
        bm.stop("sim")
    assert clean_procs["sim"] is proc


def test_stop_keeps_the_entry_when_stopping_raises(monkeypatch, clean_procs):
    clean_procs["sim"] = FakeProc()

    def broken(*_a, **_k):
        raise OSError("no such group")
    monkeypatch.setattr(bm, "_stop_group", broken)
    with pytest.raises(OSError):
        bm.stop("sim")
    assert "sim" in clean_procs


def test_stop_removes_the_entry_after_a_normal_return(monkeypatch, clean_procs):
    proc, other = FakeProc(), FakeProc()
    clean_procs.update(sim=proc, other=other)
    calls = []
    monkeypatch.setattr(bm, "_stop_group", lambda p, grace_s, first: calls.append(
        (p, grace_s, first)))
    bm.stop("sim", grace_s=3.0, first=bm.signal.SIGINT)
    assert calls == [(proc, 3.0, bm.signal.SIGINT)]
    assert "sim" not in clean_procs
    assert clean_procs["other"] is other


def test_stop_passes_the_default_grace_and_signal(monkeypatch, clean_procs):
    clean_procs["sim"] = FakeProc()
    calls = []
    monkeypatch.setattr(bm, "_stop_group", lambda p, grace_s, first: calls.append(
        (grace_s, first)))
    bm.stop("sim")
    assert calls == [(10.0, bm.signal.SIGTERM)]


def test_stop_of_an_unknown_name_is_a_no_op(monkeypatch, clean_procs):
    proc = FakeProc()
    clean_procs["sim"] = proc

    def boom(*_a, **_k):
        raise AssertionError("_stop_group called for an unknown name")
    monkeypatch.setattr(bm, "_stop_group", boom)
    assert bm.stop("nothing") is None
    assert clean_procs == {"sim": proc}


def test_stop_twice_is_harmless(monkeypatch, clean_procs):
    clean_procs["sim"] = FakeProc()
    calls = []
    monkeypatch.setattr(bm, "_stop_group", lambda *a: calls.append(a))
    bm.stop("sim")
    bm.stop("sim")
    assert len(calls) == 1 and clean_procs == {}


# ---- Pilot.restore_takeoff_height ---------------------------------------------------------------

class FakeLink:
    def __init__(self):
        self.sent = []

    def param_set_send(self, *args):
        self.sent.append(args)


def test_px4_default_height_constant():
    assert bm.PX4_TAKEOFF_ALT_M == 2.5


def test_restore_takeoff_height_sends_the_px4_default_on_the_link():
    pilot = object.__new__(bm.Pilot)
    pilot.link = FakeLink()
    pilot.restore_takeoff_height()
    assert pilot.link.sent == [("MIS_TAKEOFF_ALT", 2.5)]


def test_restore_takeoff_height_without_a_link_does_nothing():
    pilot = object.__new__(bm.Pilot)
    pilot.link = None
    assert pilot.restore_takeoff_height() is None


# ---- latlon_offset_ne, off_target_m, is_off_target ----------------------------------------------

GEO = (34.73, -86.58, 200.0)            # the drone's own position, as Geolocation reports it
DRONE_XY = (60.0, 29.0)


def tracking_at(north_m, east_m, geo=GEO):
    """What Tracking publishes for a point north_m / east_m from the drone's Geolocation fix."""
    lat, lon = bm.offset_latlon(geo[0], geo[1], north_m, east_m)
    return (lat, lon, 1.0)


@pytest.mark.parametrize("north, east", [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (-7.0, 3.0),
                                         (100.0, -250.0), (1e-3, -1e-3)])
@pytest.mark.parametrize("lat", [0.0, 34.73, -45.0, 60.0])
def test_latlon_offset_ne_recovers_the_north_east_offset(lat, north, east):
    a = (lat, -86.0, 10.0)
    b = tracking_at(north, east, a)
    assert bm.latlon_offset_ne(a, b) == pytest.approx((north, east), abs=1e-6)


def test_latlon_offset_ne_is_north_then_east_and_ignores_altitude():
    assert bm.latlon_offset_ne((10.0, 20.0, 5.0), (10.0, 20.0, 999.0)) == (0.0, 0.0)
    north, east = bm.latlon_offset_ne((0.0, 0.0), (1.0, 0.0))
    assert (north, east) == pytest.approx((111319.49, 0.0), rel=1e-6)
    north, east = bm.latlon_offset_ne((0.0, 0.0), (0.0, 1.0))
    assert (north, east) == pytest.approx((0.0, 111319.49), rel=1e-6)
    north, east = bm.latlon_offset_ne((60.0, 0.0), (60.0, 1.0))
    assert east == pytest.approx(111319.49 / 2, rel=1e-6)          # cos(60 deg)


def test_latlon_offset_ne_is_the_negative_when_swapped_over_short_distances():
    a, b = (34.7, -86.6), (34.7005, -86.5995)
    forward, back = bm.latlon_offset_ne(a, b), bm.latlon_offset_ne(b, a)
    assert back == pytest.approx((-forward[0], -forward[1]), rel=1e-3)


@pytest.mark.parametrize("person_dx, person_dy", [(-20.0, 0.0), (0.0, 15.0), (-12.0, -9.0),
                                                  (0.0, 0.0), (35.0, 3.0)])
def test_off_target_is_zero_when_tracking_agrees_with_the_map(person_dx, person_dy):
    person_xy = (DRONE_XY[0] + person_dx, DRONE_XY[1] + person_dy)
    tracking = tracking_at(person_dy, person_dx)          # y is north, x is east
    assert bm.off_target_m(DRONE_XY, person_xy, GEO, tracking) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("north, east", [(5.0, 0.0), (0.0, 5.0), (-5.0, 0.0), (0.0, -5.0),
                                         (3.0, 4.0), (-30.0, 40.0), (12.5, -12.5)])
def test_off_target_equals_the_displacement_for_known_north_east_errors(north, east):
    person_xy = (DRONE_XY[0] - 20.0, DRONE_XY[1] + 4.0)
    tracking = tracking_at(4.0 + north, -20.0 + east)     # the true place, moved by the error
    assert bm.off_target_m(DRONE_XY, person_xy, GEO, tracking) == pytest.approx(
        math.hypot(north, east), abs=1e-5)


def test_off_target_world_x_is_east_and_y_is_north():
    person_xy = (DRONE_XY[0] + 10.0, DRONE_XY[1])          # 10 m east of the drone
    assert bm.off_target_m(DRONE_XY, person_xy, GEO, tracking_at(0.0, 10.0)) == pytest.approx(
        0.0, abs=1e-6)
    # 10 m north instead of east is 10 * sqrt(2) away
    assert bm.off_target_m(DRONE_XY, person_xy, GEO, tracking_at(10.0, 0.0)) == pytest.approx(
        math.hypot(10.0, 10.0), abs=1e-5)


def test_off_target_is_relative_to_the_drone_not_to_the_launch_point():
    for drone_xy in ((60.0, 29.0), (-40.0, 90.0), (150.0, -30.0)):
        person_xy = (drone_xy[0] - 15.0, drone_xy[1] + 6.0)
        assert bm.off_target_m(drone_xy, person_xy, GEO, tracking_at(6.0, -15.0)) == (
            pytest.approx(0.0, abs=1e-6))


def test_off_target_ignores_altitudes():
    person_xy = (DRONE_XY[0] - 5.0, DRONE_XY[1])
    low, high = (GEO[0], GEO[1], 1.0), (GEO[0], GEO[1], 900.0)
    a = bm.off_target_m(DRONE_XY, person_xy, low, (*tracking_at(0.0, -5.0)[:2], 0.0))
    b = bm.off_target_m(DRONE_XY, person_xy, high, (*tracking_at(0.0, -5.0)[:2], 99.0))
    assert a == pytest.approx(0.0, abs=1e-6) and b == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("true_range, limit", [
    (0.0, bm.OFF_TARGET_MIN_M), (10.0, bm.OFF_TARGET_MIN_M), (19.0, bm.OFF_TARGET_MIN_M),
    (20.0, 10.0), (30.0, 15.0), (50.0, 25.0), (100.0, 50.0)])
def test_is_off_target_at_the_exact_thresholds(true_range, limit):
    assert (bm.OFF_TARGET_FRACTION, bm.OFF_TARGET_MIN_M) == (0.5, 10.0)
    assert bm.is_off_target(limit, true_range) is False   # exactly at it: still him
    assert bm.is_off_target(limit + 1e-6, true_range) is True
    assert bm.is_off_target(limit - 1e-6, true_range) is False
    assert bm.is_off_target(0.0, true_range) is False


def test_is_off_target_limit_is_the_larger_of_the_minimum_and_the_fraction():
    crossover = bm.OFF_TARGET_MIN_M / bm.OFF_TARGET_FRACTION       # 20 m
    assert bm.is_off_target(bm.OFF_TARGET_MIN_M + 0.01, crossover - 5.0) is True
    assert bm.is_off_target(bm.OFF_TARGET_MIN_M + 0.01, crossover + 5.0) is False
    assert bm.is_off_target(bm.OFF_TARGET_FRACTION * (crossover + 5.0) + 0.01,
                            crossover + 5.0) is True


@pytest.mark.parametrize("error", [0.0, 1.0, 9.99, 10.0])
def test_is_off_target_never_counts_an_error_within_the_minimum(error):
    for true_range in (0.0, 5.0, 20.0):
        assert bm.is_off_target(error, true_range) is False


def test_is_off_target_counts_as_an_int_in_the_callback_sum():
    assert sum([bm.is_off_target(50.0, 20.0), bm.is_off_target(1.0, 20.0)]) == 1


# ---- Pilot's Tracking callback counts the false detections --------------------------------------

class FakeSignalHandlerOptions:
    """rclpy.signals.SignalHandlerOptions: only the members that matter are told apart."""
    NO = object()
    ALL = object()


@pytest.fixture
def ros_pilot(monkeypatch):
    """A Pilot whose open_ros() runs against a fake rclpy; returns (pilot, callbacks by topic)."""
    callbacks = {}

    class FakeNode:
        def create_subscription(self, _type, topic, callback, _qos):
            callbacks[topic] = callback

    rclpy = types.ModuleType("rclpy")
    rclpy.init_calls = []                       # the keyword arguments of every init()
    rclpy.init = lambda **kwargs: rclpy.init_calls.append(kwargs)
    rclpy.create_node = lambda _name: FakeNode()
    qos = types.ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = object()
    rclpy.qos = qos
    signals = types.ModuleType("rclpy.signals")
    signals.SignalHandlerOptions = FakeSignalHandlerOptions
    rclpy.signals = signals
    modules = {"rclpy": rclpy, "rclpy.qos": qos, "rclpy.signals": signals}
    for package, name in (("geolocation_msgs", "GeolocationState"), ("perception_msgs",
                          "Detection"), ("tracking_msgs", "TrackingState")):
        root, sub = types.ModuleType(package), types.ModuleType(package + ".msg")
        setattr(sub, name, type(name, (), {}))
        root.msg = sub
        modules[package], modules[package + ".msg"] = root, sub
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    pilot = bm.Pilot()
    pilot.open_ros()
    return pilot, callbacks


def fix(lat, lon, alt=1.0):
    return types.SimpleNamespace(latitude_deg=lat, longitude_deg=lon, altitude_m=alt)


def place(pilot, drone_xy, person_xy):
    north, east = bm.world_to_ne(drone_xy)
    pilot.local = (north, east, -12.0, 0.0, 0.0, 0.0)
    pilot.truth_xy = lambda: person_xy


def test_a_tracking_position_on_the_person_is_counted_but_not_off_target(ros_pilot):
    pilot, callbacks = ros_pilot
    person_xy = (DRONE_XY[0] - 18.0, DRONE_XY[1] + 2.0)
    place(pilot, DRONE_XY, person_xy)
    callbacks["/geolocation/position"](fix(*GEO[:2]))
    callbacks["/tracking/position"](fix(*tracking_at(2.0, -18.0)[:2]))
    assert (pilot.positions, pilot.off_target) == (1, 0)
    assert pilot.heard["tracking"] == 1 and pilot.tracking is not None


def test_a_tracking_position_far_from_the_person_is_counted_as_off_target(ros_pilot):
    pilot, callbacks = ros_pilot
    person_xy = (DRONE_XY[0] - 18.0, DRONE_XY[1] + 2.0)    # 18.1 m away: limit is 10 m
    place(pilot, DRONE_XY, person_xy)
    callbacks["/geolocation/position"](fix(*GEO[:2]))
    callbacks["/tracking/position"](fix(*tracking_at(2.0, -18.0)[:2]))        # the person
    callbacks["/tracking/position"](fix(*tracking_at(2.0 + 25.0, -18.0)[:2]))  # a tree
    callbacks["/tracking/position"](fix(*tracking_at(2.0, -18.0 + 10.5)[:2]))  # 10.5 m: too far
    callbacks["/tracking/position"](fix(*tracking_at(2.0, -18.0 + 9.5)[:2]))   # 9.5 m: still him
    assert (pilot.positions, pilot.off_target) == (4, 2)


def test_nothing_is_checked_without_the_truth_the_drone_fix_or_the_drone_position(ros_pilot):
    pilot, callbacks = ros_pilot
    far = fix(*tracking_at(500.0, 500.0)[:2])
    callbacks["/tracking/position"](far)                   # no truth, no geo, no local yet
    pilot.truth_xy = lambda: (0.0, 0.0)
    callbacks["/tracking/position"](far)                   # still no Geolocation fix
    callbacks["/geolocation/position"](fix(*GEO[:2]))
    callbacks["/tracking/position"](far)                   # still no local position
    assert (pilot.positions, pilot.off_target) == (0, 0)
    assert pilot.heard["tracking"] == 3                    # but every message was heard
    pilot.local = (0.0, 0.0, -10.0, 0.0, 0.0, 0.0)
    pilot.truth_xy = None
    callbacks["/tracking/position"](far)                   # no truth function
    assert (pilot.positions, pilot.off_target) == (0, 0)


def test_the_check_uses_the_latest_geolocation_fix(ros_pilot):
    pilot, callbacks = ros_pilot
    place(pilot, DRONE_XY, (DRONE_XY[0] - 18.0, DRONE_XY[1]))
    moved = (GEO[0] + 0.001, GEO[1])                       # the drone's fix moved ~111 m north
    callbacks["/geolocation/position"](fix(*GEO[:2]))
    callbacks["/geolocation/position"](fix(*moved))
    callbacks["/tracking/position"](fix(*tracking_at(0.0, -18.0, GEO)[:2]))
    assert (pilot.positions, pilot.off_target) == (1, 1)


# ---- the web dashboard --------------------------------------------------------------------

def test_dashboard_constants_point_at_the_local_port_and_the_launcher():
    assert bm.DASHBOARD_ADDRESS == ("127.0.0.1", 8000)
    assert bm.DASHBOARD_URL == "http://127.0.0.1:8000"
    assert bm.GROUNDSTATION == os.path.join(bm.REPO, "scripts", "groundstation")
    assert os.path.isfile(bm.GROUNDSTATION)
    assert bm.DASHBOARD_PYTHON == os.path.join(bm.REPO, "GroundstationAPI", ".venv", "bin",
                                               "python")


def test_dashboard_up_is_true_when_something_listens(monkeypatch):
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        monkeypatch.setattr(bm, "DASHBOARD_ADDRESS", server.getsockname()[:2])
        assert bm.dashboard_up() is True


def test_dashboard_up_is_false_when_nothing_listens(monkeypatch):
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        address = probe.getsockname()[:2]                  # a free port, closed again below
    monkeypatch.setattr(bm, "DASHBOARD_ADDRESS", address)
    assert bm.dashboard_up() is False


def test_dashboard_up_is_false_for_an_unreachable_address(monkeypatch):
    monkeypatch.setattr(bm, "DASHBOARD_ADDRESS", ("127.0.0.1", 1))
    assert bm.dashboard_up() is False


class FakeGimbal:
    """Stands in for Gimbal: records what the program does with it."""
    made = []

    def __init__(self):
        self.started, self.stopped, self.error = False, 0, None
        FakeGimbal.made.append(self)

    def start(self):
        self.started = True

    def stop(self):
        self.stopped += 1

    def report(self, summary):
        summary["gimbal_commands"] = 5


@pytest.fixture
def bring(monkeypatch, tmp_path):
    """bring_up() with every process start recorded and nothing launched."""
    venv_python = tmp_path / "python"
    venv_python.write_text("#!/bin/sh\n")
    venv_python.chmod(0o755)
    rig_ = types.SimpleNamespace(started=[], said=[], python=venv_python, port_answers=False,
                                 asked=[], slept=[], clock=1000.0, answers_after=None)
    monkeypatch.setattr(bm, "say", lambda message, *a, **k: rig_.said.append(message))
    monkeypatch.setattr(bm, "world_up", lambda: True)
    monkeypatch.setattr(bm, "DASHBOARD_PYTHON", str(venv_python))

    def fake_sleep(seconds):
        rig_.slept.append(seconds)
        rig_.clock += seconds

    # a fake clock in the module, so the dashboard wait costs no real time
    monkeypatch.setattr(bm, "time", types.SimpleNamespace(
        sleep=fake_sleep, monotonic=lambda: rig_.clock))

    def answers():
        """Already running if port_answers; else up answers_after s after groundstation starts."""
        rig_.asked.append(1)
        if rig_.port_answers:
            return True
        if rig_.answers_after is None or "groundstation" not in rig_.names():
            return False
        return rig_.clock >= rig_.started_at + rig_.answers_after

    def start(name, cmd, env=None):
        rig_.started.append((name, cmd))
        if name == "groundstation":
            rig_.started_at = rig_.clock
    monkeypatch.setattr(bm, "start", start)
    monkeypatch.setattr(bm, "dashboard_up", answers)
    monkeypatch.setattr(bm, "Gimbal", FakeGimbal)             # (a real one would import ROS)
    monkeypatch.setattr(bm, "gimbal", None)
    rig_.names = lambda: [name for name, _ in rig_.started]
    return rig_


@pytest.mark.parametrize("gui", [False, True])
def test_bring_up_starts_the_dashboard_when_the_port_is_free_and_the_venv_exists(bring, gui):
    bring.answers_after = 0.0
    bm.bring_up(gui)
    assert ("groundstation", [bm.GROUNDSTATION]) in bring.started
    assert bring.names().count("groundstation") == 1
    assert bring.names().index("perception") < bring.names().index("groundstation") < (
        bring.names().index("ui"))                          # the bridge finds it already up
    assert any(("web dashboard on " + bm.DASHBOARD_URL) in m for m in bring.said)
    assert not any("DID NOT START" in m for m in bring.said)
    assert bring.slept == []                                # answered at once: no waiting


def test_bring_up_dashboard_answering_at_once_gives_the_success_message_without_a_wait(bring):
    bring.answers_after = 0.0
    bm.bring_up(False)
    assert "web dashboard on %s" % bm.DASHBOARD_URL in bring.said
    assert not any("DID NOT START" in m for m in bring.said)
    assert sum(bring.slept) == 0.0
    assert "ui" in bring.names()


def test_bring_up_dashboard_answering_after_a_few_polls_is_a_success(bring):
    bring.answers_after = 1.5
    bm.bring_up(False)
    assert "web dashboard on %s" % bm.DASHBOARD_URL in bring.said
    assert not any("DID NOT START" in m for m in bring.said)
    assert bring.slept == [0.5, 0.5, 0.5]                   # polled every 0.5 s until it came up
    assert "ui" in bring.names()


def test_bring_up_dashboard_that_never_answers_is_reported_and_bring_up_carries_on(bring):
    bring.answers_after = None
    bm.bring_up(False)                                      # must not raise or abort
    failures = [m for m in bring.said if "THE WEB DASHBOARD DID NOT START" in m]
    assert len(failures) == 1
    assert "groundstation.log" in failures[0] and "flying without it" in failures[0]
    assert not any(m.startswith("web dashboard on") for m in bring.said)
    assert set(bring.slept) == {0.5}                        # polled, never a long single sleep
    assert bm.DASHBOARD_WAIT_S <= sum(bring.slept) <= bm.DASHBOARD_WAIT_S + 0.5
    assert bring.names().count("groundstation") == 1
    assert "ui" in bring.names()                            # the rest of the stack still starts


def test_dashboard_wait_constant_is_positive():
    assert bm.DASHBOARD_WAIT_S > 0


@pytest.mark.parametrize("gui", [False, True])
def test_bring_up_skips_the_dashboard_when_the_port_already_answers(bring, gui):
    bring.port_answers = True
    bm.bring_up(gui)
    assert "groundstation" not in bring.names()
    assert any("already running" in m and bm.DASHBOARD_URL in m for m in bring.said)
    for name in ("fly", "sim_links", "geolocation", "tracking", "perception", "ui"):
        assert name in bring.names()                       # everything else still starts


def test_bring_up_skips_the_dashboard_when_the_venv_is_missing(bring):
    bring.python.unlink()
    bm.bring_up(False)
    assert "groundstation" not in bring.names()
    assert any("no web dashboard" in m and str(bring.python) in m for m in bring.said)
    assert "ui" in bring.names()


def test_bring_up_skips_the_dashboard_when_the_venv_python_is_not_executable(bring):
    bring.python.chmod(0o644)
    bm.bring_up(False)
    assert "groundstation" not in bring.names()


def test_bring_up_with_a_real_listening_port_skips_the_dashboard(monkeypatch):
    started = []
    monkeypatch.setattr(bm, "start", lambda name, cmd, env=None: started.append(name))
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm, "world_up", lambda: True)
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        monkeypatch.setattr(bm, "DASHBOARD_ADDRESS", server.getsockname()[:2])
        bm.bring_up(False)
    assert "groundstation" not in started and "ui" in started


@pytest.fixture
def down(monkeypatch, clean_procs):
    rig_ = types.SimpleNamespace(stopped=[], said=[], left=[], ran=[])
    monkeypatch.setattr(bm, "stop", lambda name, *a, **k: rig_.stopped.append(name))
    monkeypatch.setattr(bm, "say", lambda message, *a, **k: rig_.said.append(message))
    monkeypatch.setattr(bm, "run", lambda cmd, timeout=30.0: rig_.ran.append(cmd) or (0, ""))
    monkeypatch.setattr(bm, "leftovers", lambda: rig_.left)
    monkeypatch.setattr(bm.time, "sleep", lambda _s: None)
    return rig_


def test_tear_down_stops_the_dashboard_with_the_rest_and_the_simulator_last(down):
    assert bm.tear_down() is True
    assert down.stopped[0] == "movement" and down.stopped[-1] == "fly"
    assert "groundstation" in down.stopped
    assert down.stopped.index("ui") < down.stopped.index("groundstation") < (
        down.stopped.index("tracking"))
    assert set(down.stopped) == {"movement", "perception_view", "ui", "groundstation",
                                 "tracking", "geolocation", "perception", "sim_links", "fly"}
    assert ["ros2", "daemon", "stop"] in down.ran


def test_tear_down_reports_what_is_left_running(down):
    down.left = ["123 gz sim -s"]
    assert bm.tear_down() is False
    assert any("LEFT RUNNING" in m and "gz sim" in m for m in down.said)


def test_tear_down_leaves_a_dashboard_it_did_not_start_alone(monkeypatch, clean_procs):
    # the port answered at start, so no "groundstation" process was ever recorded
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm, "run", lambda cmd, timeout=30.0: (0, ""))
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm.time, "sleep", lambda _s: None)

    def boom(*_a, **_k):
        raise AssertionError("tried to stop something that was never started")
    monkeypatch.setattr(bm, "_stop_group", boom)
    assert bm.tear_down() is True
    assert clean_procs == {}


def test_tear_down_stops_a_dashboard_it_started(monkeypatch, clean_procs):
    proc = FakeProc()
    clean_procs["groundstation"] = proc
    stopped = []
    monkeypatch.setattr(bm, "_stop_group", lambda p, grace_s, first: stopped.append(p))
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm, "run", lambda cmd, timeout=30.0: (0, ""))
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm.time, "sleep", lambda _s: None)
    assert bm.tear_down() is True
    assert stopped == [proc] and "groundstation" not in clean_procs


# ---- main: the false-detection count reaches the summary ----------------------------------------

def test_main_reports_the_tracking_and_off_target_counts_and_wires_the_truth(monkeypatch, capsys):
    made = {}

    class MainPilot:
        positions, off_target, truth_xy, land_now = 7, 2, None, False

        def __init__(self):
            made["pilot"] = self

    class MainPerson:
        def xy(self):
            return (1.0, 2.0)

    def finish(_args, _pilot, _person, summary):
        summary["clean_shutdown"] = True
    monkeypatch.setattr(bm, "preflight_errors", lambda: [])
    monkeypatch.setattr(bm, "world_up", lambda: False)
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm, "Pilot", MainPilot)
    monkeypatch.setattr(bm, "Person", MainPerson)
    monkeypatch.setattr(bm, "mission", lambda *a: (_ for _ in ()).throw(RuntimeError("stop here")))
    monkeypatch.setattr(bm, "finish", finish)
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm.signal, "signal", lambda *a: None)
    monkeypatch.setattr(bm.signal, "alarm", lambda *a: None)
    assert bm.main(["--headless"]) == 1
    out = capsys.readouterr().out
    assert "MISSION FAILED" in out
    assert "tracking_positions=7" in out and "off_target_positions=2" in out
    assert made["pilot"].truth_xy() == (1.0, 2.0)


def test_main_never_prints_climbed_at_in_the_summary(monkeypatch, capsys):
    class MainPilot:
        positions, off_target, truth_xy, land_now = 0, 0, None, False

    seen = {}

    def mission(args, pilot, person, summary):
        summary["climbed"] = True
        summary["climbed_at"] = 123.456
        seen["summary"] = summary
        raise RuntimeError("stop here")

    def finish(_args, _pilot, _person, summary):
        seen["at_finish"] = dict(summary)           # (still there while the mission is over)
    monkeypatch.setattr(bm, "preflight_errors", lambda: [])
    monkeypatch.setattr(bm, "world_up", lambda: False)
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm, "Pilot", MainPilot)
    monkeypatch.setattr(bm, "Person", lambda: types.SimpleNamespace(xy=lambda: (0.0, 0.0)))
    monkeypatch.setattr(bm, "mission", mission)
    monkeypatch.setattr(bm, "finish", finish)
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm.signal, "signal", lambda *a: None)
    monkeypatch.setattr(bm.signal, "alarm", lambda *a: None)
    bm.main(["--headless"])
    out = capsys.readouterr().out
    assert "climbed_at" not in out and "123.4" not in out
    assert "climbed=True" in out
    assert "climbed_at" not in seen["summary"]


# ---- bring_down: when to take over and fly home, and when to just land ----------------------

class DownPilot:
    """Just what bring_down touches."""

    def __init__(self, armed=True, height=10.0, land_ok=True):
        self.link, self.local = object(), (0.0, 0.0, -height, 0.0, 0.0, 0.0)
        self.armed, self.height, self.land_ok = armed, height, land_ok
        self.land_now = False
        self.calls = []

    def pump(self):
        self.calls.append("pump")

    def height_m(self):
        return self.height

    def hold(self):
        self.calls.append("hold")

    def land(self):
        self.calls.append("land")
        self.armed = False
        return self.land_ok


@pytest.fixture
def down_rig(monkeypatch):
    rig_ = types.SimpleNamespace(events=[], said=[], fly_home_error=None)
    monkeypatch.setattr(bm, "say", lambda message, *a, **k: rig_.said.append(message))
    monkeypatch.setattr(bm, "take_back", lambda pilot: rig_.events.append("take_back") or True)

    def fly_home(pilot):
        rig_.events.append("fly_home")
        if rig_.fly_home_error:
            raise rig_.fly_home_error
    monkeypatch.setattr(bm, "fly_home", fly_home)
    monkeypatch.setattr(bm, "stop", lambda name, **k: rig_.events.append("stop " + name))
    return rig_


@pytest.mark.parametrize("height", [0.5, 0.0, -0.3, -4.9, 1.0, 12.0])
def test_bring_down_climbed_takes_back_and_flies_home_at_any_height(down_rig, height):
    pilot, summary = DownPilot(height=height), {"climbed": True}
    bm.bring_down(pilot, summary)
    assert down_rig.events == ["take_back", "fly_home"]
    assert summary["returned"] is True and summary["handed_back_to_hold"] is True
    assert summary["landed"] is True and pilot.calls[-1] == "land"


@pytest.mark.parametrize("height", [0.0, 0.5, -3.0, 1.0])
def test_bring_down_not_climbed_and_low_only_stops_movement(down_rig, height):
    pilot, summary = DownPilot(height=height), {}
    bm.bring_down(pilot, summary)
    assert down_rig.events == ["stop movement"]
    assert "returned" not in summary and "handed_back_to_hold" not in summary
    assert pilot.calls[-1] == "land" and summary["landed"] is True


def test_bring_down_climbed_false_is_the_same_as_not_climbed(down_rig):
    bm.bring_down(DownPilot(height=0.5), {"climbed": False})
    assert down_rig.events == ["stop movement"]


@pytest.mark.parametrize("height", [1.001, 2.0, 20.0])
def test_bring_down_not_climbed_but_above_one_metre_still_flies_home(down_rig, height):
    pilot, summary = DownPilot(height=height), {}
    bm.bring_down(pilot, summary)
    assert down_rig.events == ["take_back", "fly_home"] and summary["returned"] is True


def test_bring_down_the_height_threshold_is_exactly_one_metre(down_rig):
    bm.bring_down(DownPilot(height=1.0), {})
    assert down_rig.events == ["stop movement"]                   # not above 1.0
    down_rig.events.clear()
    bm.bring_down(DownPilot(height=1.0 + 1e-9), {})
    assert down_rig.events == ["take_back", "fly_home"]


@pytest.mark.parametrize("summary", [{}, {"climbed": True}])
@pytest.mark.parametrize("height", [0.0, 15.0])
def test_bring_down_not_flying_flies_nothing_and_counts_as_landed(down_rig, summary, height):
    pilot = DownPilot(armed=False, height=height)
    bm.bring_down(pilot, summary)
    assert "take_back" not in down_rig.events and "fly_home" not in down_rig.events
    assert "land" not in pilot.calls and summary["landed"] is True


def test_bring_down_without_a_link_or_position_only_stops_movement(down_rig):
    pilot = DownPilot()
    pilot.link = None
    summary = {"climbed": True}
    bm.bring_down(pilot, summary)
    assert down_rig.events == ["stop movement"] and "landed" not in summary
    pilot = DownPilot()
    pilot.local = None
    bm.bring_down(pilot, {"climbed": True})
    assert down_rig.events == ["stop movement", "stop movement"]


def test_bring_down_a_failed_flight_home_holds_and_lands_where_it_is(down_rig):
    down_rig.fly_home_error = RuntimeError("no progress")
    pilot, summary = DownPilot(height=0.5), {"climbed": True}
    bm.bring_down(pilot, summary)
    assert "returned" not in summary and pilot.calls[-2:] == ["hold", "land"]
    assert any("could not fly home" in m for m in down_rig.said)


def test_bring_down_a_land_request_holds_and_lands_without_flying_home(down_rig):
    pilot, summary = DownPilot(height=0.5), {"climbed": True}
    pilot.land_now = True
    bm.bring_down(pilot, summary)
    assert "fly_home" not in down_rig.events and "returned" not in summary
    assert pilot.land_now is False and pilot.calls[-2:] == ["hold", "land"]


# ---- mission(): "climbed" is set only once the climb is confirmed ---------------------------

class StopHere(Exception):
    pass


class MissionPilot:
    def __init__(self, climb_confirmed):
        self.climb_confirmed = climb_confirmed
        self.height, self.mode = 0.0, "Takeoff"
        self.global_pos, self.home_amsl = (0, 0, 5.0), 5.0
        self.waits, self.events = [], []

    def open_ros(self): pass
    def connect(self): return True
    def settle(self): return True
    def arm(self): return True
    def takeoff(self, height): return True
    def height_m(self): return self.height
    def position_fresh(self): return True

    def wait_until(self, predicate, timeout_s):
        self.waits.append(timeout_s)
        if timeout_s == bm.CLIMB_RETRY_S:
            return True                           # it left the ground
        if self.climb_confirmed:
            self.height = bm.TRANSIT_ALT_M
        return self.climb_confirmed and predicate()

    def fly_to(self, *args, **kwargs):
        self.events.append("fly_to")
        raise StopHere()


def run_mission(monkeypatch, climb_confirmed):
    monkeypatch.setattr(bm.time, "monotonic", lambda: 777.0)
    monkeypatch.setattr(bm, "bring_up", lambda gui: None)
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    person = types.SimpleNamespace(spawn=lambda: None)
    pilot, summary = MissionPilot(climb_confirmed), {}
    args = types.SimpleNamespace(headless=True, end_by=None)
    try:
        bm.mission(args, pilot, person, summary)
    except (StopHere, RuntimeError) as err:
        return pilot, summary, err
    raise AssertionError("mission() returned")


def test_mission_sets_climbed_once_the_climb_is_confirmed(monkeypatch):
    pilot, summary, err = run_mission(monkeypatch, True)
    assert isinstance(err, StopHere) and pilot.events == ["fly_to"]
    assert summary["armed"] is True and summary["climbed"] is True
    assert pilot.waits == [bm.CLIMB_RETRY_S, bm.CLIMB_WAIT_S]
    assert summary["climbed_at"] == 777.0                       # when it was confirmed


def test_mission_does_not_set_climbed_when_the_climb_times_out(monkeypatch):
    pilot, summary, err = run_mission(monkeypatch, False)
    assert isinstance(err, RuntimeError) and "did not reach" in str(err)
    assert summary["armed"] is True and "climbed" not in summary
    assert "climbed_at" not in summary
    assert pilot.events == []                      # and it never flew a leg


# ---- tight_stretches: the steep part ------------------------------------------------------------

def test_two_dimensional_points_are_never_steep():
    line = tuple((5.0 * i, 0.0) for i in range(9))
    assert bm.tight_stretches(line, steep=0.0) == []
    assert bm.tight_stretches(line, steep=-1.0) == []


@pytest.mark.parametrize("closed", [False, True])
def test_a_flat_line_with_heights_is_not_steep(closed):
    line = ((0.0, 0.0, 3.0), (20.0, 0.0, 3.0), (40.0, 0.0, 3.0))
    assert bm.tight_stretches(line, closed=closed) == [] or closed       # (a lap needs corners)
    assert bm.tight_stretches(line) == []


def test_a_slope_exactly_at_the_steep_threshold_is_not_steep():
    run = 10.0
    exact = ((0.0, 0.0, 0.0), (run, 0.0, bm.PERSON_STEEP_SLOPE * run), (2 * run, 0.0, 1.0))
    assert abs(exact[1][2] - exact[0][2]) == bm.PERSON_STEEP_SLOPE * run
    assert bm.tight_stretches(exact[:2]) == []
    assert bm.tight_stretches(exact[:2], steep=0.1) == []


@pytest.mark.parametrize("rise", [-1.0, 1.0])
def test_a_slope_just_over_the_threshold_is_steep_up_or_down(rise):
    line = ((0.0, 0.0, 0.0), (10.0, 0.0, rise * 1.001))
    assert bm.tight_stretches(line) == [(0.0, 10.0)]            # clipped to the route
    assert bm.tight_stretches(line, steep=0.1) == [(0.0, 10.0)]
    assert bm.tight_stretches(line, steep=0.1002) == []


def test_a_steep_segment_gives_its_start_minus_the_margin_to_its_end_plus_the_margin():
    line = ((0.0, 0.0, 0.0), (30.0, 0.0, 0.0), (40.0, 0.0, 2.0), (70.0, 0.0, 2.0))
    assert bm.tight_stretches(line) == [(30.0 - bm.PERSON_TIGHT_MARGIN_M,
                                         40.0 + bm.PERSON_TIGHT_MARGIN_M)]
    assert bm.tight_stretches(line, margin_m=5.0) == [(25.0, 45.0)]
    assert bm.tight_stretches(line, margin_m=0.0) == [(30.0, 40.0)]


def test_a_steep_segment_at_either_end_of_an_open_route_is_clipped_to_the_route():
    first = ((0.0, 0.0, 0.0), (10.0, 0.0, 2.0), (40.0, 0.0, 2.0))
    last = ((0.0, 0.0, 2.0), (30.0, 0.0, 2.0), (40.0, 0.0, 0.0))
    assert bm.tight_stretches(first) == [(0.0, 10.0 + bm.PERSON_TIGHT_MARGIN_M)]
    assert bm.tight_stretches(last) == [(30.0 - bm.PERSON_TIGHT_MARGIN_M, 40.0)]


def test_a_steep_segment_next_to_a_turn_is_merged_with_it():
    # steep from 30 to 40 m (stretch 28 to 42), a right angle at 44 m (stretch 42 to 46)
    line = ((0.0, 0.0, 0.0), (30.0, 0.0, 0.0), (40.0, 0.0, 2.0), (44.0, 0.0, 2.0),
            (44.0, 10.0, 2.0))
    assert bm.tight_stretches(line, steep=math.inf) == [(42.0, 46.0)]
    assert bm.tight_stretches(line) == [(28.0, 46.0)]


def test_a_steep_segment_apart_from_a_turn_is_a_separate_stretch():
    line = ((0.0, 0.0, 0.0), (30.0, 0.0, 0.0), (40.0, 0.0, 2.0), (76.0, 0.0, 2.0),
            (80.0, 0.0, 2.0), (80.0, 10.0, 2.0))
    assert bm.tight_stretches(line) == [(28.0, 42.0), (78.0, 82.0)]


def test_a_steep_segment_inside_a_turns_stretch_does_not_grow_it():
    line = ((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 3.0, 1.0), (10.0, 20.0, 1.0))
    assert bm.tight_stretches(line, steep=math.inf) == [(8.0, 12.0)]
    assert bm.tight_stretches(line) == [(8.0, 15.0)]       # the steep 3 m is 10 to 13, +2 margin


def test_steep_segments_of_a_closed_route_include_the_one_that_closes_it():
    square = ((0.0, 0.0, 0.0), (20.0, 0.0, 0.0), (20.0, 20.0, 3.0), (0.0, 20.0, 3.0))
    # sides: flat 0-20, steep 20-40, flat 40-60, steep (back down to the start) 60-80
    assert bm.tight_stretches(square, closed=True, steep=math.inf) == []
    got = bm.tight_stretches(square, closed=True)
    assert got == [(18.0, 42.0), (58.0, 82.0)]            # a closed route is not clipped


def test_steep_infinite_restores_the_turn_only_result_for_the_real_route():
    turns = bm.tight_stretches(tuple(p[:2] for p in bm.PERSON_ROUTE))
    assert bm.tight_stretches(bm.PERSON_ROUTE, steep=math.inf) == turns
    with_steep = bm.tight_stretches(bm.PERSON_ROUTE)
    for lo, hi in turns:                                   # the steep ones only add
        assert in_stretch(with_steep, lo, hi)
    assert PATH.lead_tight == with_steep


def test_the_steep_default_is_the_named_constant():
    line = ((0.0, 0.0, 0.0), (10.0, 0.0, 10.0 * bm.PERSON_STEEP_SLOPE + 0.01))
    assert bm.tight_stretches(line) == bm.tight_stretches(line, steep=bm.PERSON_STEEP_SLOPE)
    assert 0.0 < bm.PERSON_STEEP_SLOPE < bm.PERSON_MAX_SLOPE


# ---- PersonScript on a steep segment ------------------------------------------------------------

def steep_route(rise=2.0):
    """200 m east on the flat, a 10 m climb of `rise`, then 200 m more on the flat."""
    z = lambda x: 0.0 if x <= 200.0 else (rise if x >= 210.0 else rise * (x - 200.0) / 10.0)
    return tuple((5.0 * i, 0.0, z(5.0 * i)) for i in range(85))


def test_he_never_runs_while_on_a_steep_segment():
    route = steep_route()
    path = bm.PersonPath(lead=route, loop=())
    assert in_stretch(path.lead_tight, 200.0, 210.0)
    script = bm.PersonScript(path=path)
    script.start_moving()
    seen_fast_before, on_segment = 0.0, 0
    while script.phase != "stopped":
        script.step(0.05)
        if script.s < 200.0:
            seen_fast_before = max(seen_fast_before, script.v)
        if 200.0 <= script.s <= 210.0:
            on_segment += 1
            assert script.v <= bm.PERSON_WALK_MPS + 0.05, (script.s, script.v)
    assert on_segment > 10
    assert seen_fast_before > bm.PERSON_WALK_MPS + 0.5      # he did run on the flat before it


def test_the_same_route_without_the_rise_lets_him_run_there():
    path = bm.PersonPath(lead=steep_route(rise=0.0), loop=())
    script = bm.PersonScript(path=path)
    script.start_moving()
    fastest = 0.0
    while script.s < 210.0:
        script.step(0.05)
        if script.s >= 200.0:
            fastest = max(fastest, script.v)
    assert fastest > bm.PERSON_WALK_MPS + 0.5


# ---- dashboard_errors, note_dashboard, dashboard_latest -----------------------------------------

import datetime                                                        # noqa: E402
import urllib.request                                                  # noqa: E402

NOW = datetime.datetime(2026, 5, 1, 12, 0, 10, tzinfo=datetime.timezone.utc)
GEOID_M = -30.0                           # what the dashboard's altitude differs from AMSL by


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
    """Nothing in this suite may touch the network; a test that reads the dashboard fakes it."""
    def refuse(*args, **kwargs):
        raise AssertionError("a test reached for the network")
    monkeypatch.setattr(urllib.request, "urlopen", refuse)


def telemetry(drone_ne=(0.0, 0.0), target=None, distance=None, stamp="2026-05-01T12:00:07Z",
              geo=GEO, **extra):
    """What the dashboard shows: the drone `drone_ne` metres (north, east) from `geo`, the
    target at `target` (north, east) from that, `distance` m away."""
    lat, lon = bm.offset_latlon(geo[0], geo[1], *drone_ne)
    out = {"latitude": lat, "longitude": lon, "altitude_m": geo[2] + GEOID_M}
    if stamp is not None:
        out["received_at"] = stamp
    if target is not None:
        out["target_latitude"], out["target_longitude"] = bm.offset_latlon(
            geo[0], geo[1], drone_ne[0] + target[0], drone_ne[1] + target[1])
    if distance is not None:
        out["target_distance_m"] = distance
    out.update(extra)
    return out


PERSON_XY = (DRONE_XY[0] + 12.0, DRONE_XY[1] - 5.0)               # 12 m east, 5 m south
TRUE_RANGE = math.dist(DRONE_XY, PERSON_XY)                       # 13 m


def errors_for(shown, drone_xy=DRONE_XY, person_xy=PERSON_XY, geo=GEO, now=NOW):
    return bm.dashboard_errors(shown, geo, drone_xy, person_xy, now)


@pytest.mark.parametrize("shown", [None, {}])
def test_dashboard_errors_is_none_without_telemetry(shown):
    assert errors_for(shown) is None


def test_dashboard_errors_are_zero_when_everything_is_exact():
    got = errors_for(telemetry(target=(-5.0, 12.0), distance=TRUE_RANGE))
    assert got["drone_m"] == pytest.approx(0.0, abs=1e-3)
    assert got["person_m"] == pytest.approx(0.0, abs=1e-3)
    assert got["distance_m"] == pytest.approx(0.0, abs=1e-9)
    assert got["age_s"] == pytest.approx(3.0)
    assert got["alt_gap_m"] == pytest.approx(GEOID_M)


@pytest.mark.parametrize("north, east", [(3.0, 4.0), (-6.0, 8.0), (0.0, -10.0), (7.0, 0.0)])
def test_dashboard_errors_drone_offset_is_the_horizontal_distance(north, east):
    got = errors_for(telemetry(drone_ne=(north, east)))
    assert got["drone_m"] == pytest.approx(math.hypot(north, east), abs=1e-3)


@pytest.mark.parametrize("north, east", [(6.0, 8.0), (-3.0, 4.0), (0.0, 15.0), (-9.0, 0.0)])
def test_dashboard_errors_target_offset_is_the_distance_from_the_real_person(north, east):
    got = errors_for(telemetry(target=(-5.0 + north, 12.0 + east)))
    assert got["person_m"] == pytest.approx(math.hypot(north, east), abs=1e-3)
    assert got["drone_m"] == pytest.approx(0.0, abs=1e-3)


def test_dashboard_errors_person_is_relative_to_the_drone_so_a_drone_offset_cancels():
    # both its drone and its target are shifted by the same amount: the person is still right
    got = errors_for(telemetry(drone_ne=(20.0, -15.0), target=(-5.0, 12.0)))
    assert got["person_m"] == pytest.approx(0.0, abs=1e-3)
    assert got["drone_m"] == pytest.approx(25.0, abs=1e-2)


def test_dashboard_errors_without_target_fields_has_no_person_or_distance():
    got = errors_for(telemetry(distance=TRUE_RANGE))              # a distance but no position
    assert got["person_m"] is None and got["distance_m"] is None


@pytest.mark.parametrize("missing", ["target_latitude", "target_longitude"])
def test_dashboard_errors_needs_both_target_coordinates(missing):
    shown = telemetry(target=(-5.0, 12.0), distance=TRUE_RANGE)
    del shown[missing]
    got = errors_for(shown)
    assert got["person_m"] is None and got["distance_m"] is None
    shown[missing] = None
    assert errors_for(shown)["person_m"] is None


@pytest.mark.parametrize("distance_field", ["absent", "none"])
def test_dashboard_errors_target_without_a_distance_has_a_person_error_only(distance_field):
    shown = telemetry(target=(-5.0, 12.0))
    if distance_field == "none":
        shown["target_distance_m"] = None
    got = errors_for(shown)
    assert got["person_m"] == pytest.approx(0.0, abs=1e-3) and got["distance_m"] is None


@pytest.mark.parametrize("shown_distance", [0.0, 5.0, TRUE_RANGE, 20.5])
def test_dashboard_errors_distance_error_is_signed_shown_minus_true(shown_distance):
    got = errors_for(telemetry(target=(-5.0, 12.0), distance=shown_distance))
    assert got["distance_m"] == pytest.approx(shown_distance - TRUE_RANGE)


@pytest.mark.parametrize("stamp", ["2026-05-01T12:00:07Z", "2026-05-01T12:00:07+00:00",
                                   "2026-05-01T12:00:07.000000+00:00"])
def test_dashboard_errors_age_reads_both_z_and_an_offset(stamp):
    assert errors_for(telemetry(stamp=stamp))["age_s"] == pytest.approx(3.0)


def test_dashboard_errors_age_is_fractional_and_may_be_negative_for_a_future_stamp():
    assert errors_for(telemetry(stamp="2026-05-01T12:00:09.5Z"))["age_s"] == pytest.approx(0.5)
    assert errors_for(telemetry(stamp="2026-05-01T12:00:12Z"))["age_s"] == pytest.approx(-2.0)


@pytest.mark.parametrize("stamp", [None, ""])
def test_dashboard_errors_age_is_none_without_a_received_at(stamp):
    shown = telemetry(stamp=stamp)
    if stamp is not None:
        shown["received_at"] = stamp
    assert errors_for(shown)["age_s"] is None


@pytest.mark.parametrize("gap", [-30.0, 0.0, 12.5])
def test_dashboard_errors_alt_gap_is_shown_minus_px4_amsl(gap):
    shown = telemetry()
    shown["altitude_m"] = GEO[2] + gap
    assert errors_for(shown)["alt_gap_m"] == pytest.approx(gap)


def errs(age=1.0, drone=0.5, gap=-30.0, person=1.0, distance=0.5, flight=None):
    return {"age_s": age, "drone_m": drone, "alt_gap_m": gap, "person_m": person,
            "distance_m": distance, "flight_s": flight}


def test_note_dashboard_counts_the_checks_and_the_empty_ones():
    summary = {}
    bm.note_dashboard(summary, None)
    assert summary == {"dashboard_checks": 1, "dashboard_empty": 1}
    bm.note_dashboard(summary, errs())
    bm.note_dashboard(summary, None)
    assert summary["dashboard_checks"] == 3 and summary["dashboard_empty"] == 2


def test_note_dashboard_counts_checks_with_no_person_and_skips_their_person_fields():
    summary = {}
    bm.note_dashboard(summary, errs(person=None, distance=None))
    assert summary["dashboard_no_person"] == 1
    assert "dashboard_max_person_error_m" not in summary
    assert "dashboard_max_distance_error_m" not in summary
    assert summary["dashboard_max_drone_error_m"] == 0.5
    bm.note_dashboard(summary, errs())
    assert summary["dashboard_no_person"] == 1                  # a person was shown this time


def test_note_dashboard_keeps_the_maximum_of_each():
    summary = {}
    for age, drone, person in ((1.0, 0.5, 2.0), (4.0, 0.2, 1.0), (2.0, 3.0, 0.5)):
        bm.note_dashboard(summary, errs(age=age, drone=drone, person=person))
    assert summary["dashboard_max_age_s"] == 4.0
    assert summary["dashboard_max_drone_error_m"] == 3.0
    assert summary["dashboard_max_person_error_m"] == 2.0


def test_note_dashboard_fixes_the_first_alt_gap_and_measures_drift_against_it():
    summary = {}
    bm.note_dashboard(summary, errs(gap=-30.04))
    assert summary["dashboard_alt_gap_first_m"] == -30.0
    assert summary["dashboard_max_alt_drift_m"] == 0.0
    bm.note_dashboard(summary, errs(gap=-28.8))                 # 1.2 above the first (rounded)
    assert summary["dashboard_alt_gap_first_m"] == -30.0
    assert summary["dashboard_max_alt_drift_m"] == pytest.approx(1.2)
    bm.note_dashboard(summary, errs(gap=-30.5))                 # 0.5 below: the max stays
    assert summary["dashboard_max_alt_drift_m"] == pytest.approx(1.2)
    bm.note_dashboard(summary, errs(gap=-33.0))                 # 3.0 below: absolute value
    assert summary["dashboard_max_alt_drift_m"] == pytest.approx(3.0)


def test_note_dashboard_first_alt_gap_is_not_taken_from_an_empty_reply():
    summary = {}
    bm.note_dashboard(summary, None)
    assert "dashboard_alt_gap_first_m" not in summary
    bm.note_dashboard(summary, errs(gap=-12.0))
    assert summary["dashboard_alt_gap_first_m"] == -12.0


def test_note_dashboard_distance_error_is_the_largest_absolute_value():
    summary = {}
    bm.note_dashboard(summary, errs(distance=-3.0))
    assert summary["dashboard_max_distance_error_m"] == 3.0
    bm.note_dashboard(summary, errs(distance=2.0))
    assert summary["dashboard_max_distance_error_m"] == 3.0
    bm.note_dashboard(summary, errs(distance=-4.04))
    assert summary["dashboard_max_distance_error_m"] == 4.0


@pytest.mark.parametrize("value, shown", [(2.34, 2.3), (2.36, 2.4), (0.04, 0.0), (7.0, 7.0)])
def test_note_dashboard_rounds_to_a_tenth(value, shown):
    summary = {}
    bm.note_dashboard(summary, errs(age=value, drone=value, person=value))
    assert summary["dashboard_max_age_s"] == shown
    assert summary["dashboard_max_drone_error_m"] == shown
    assert summary["dashboard_max_person_error_m"] == shown


def test_note_dashboard_a_none_age_is_skipped_not_zeroed():
    summary = {}
    bm.note_dashboard(summary, errs(age=None))
    assert "dashboard_max_age_s" not in summary


class Reply:
    def __init__(self, body):
        self.body = body

    def read(self):
        return self.body

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


def fake_urlopen(monkeypatch, result):
    calls = []

    def urlopen(url, timeout=None):
        calls.append((url, timeout))
        if isinstance(result, BaseException):
            raise result
        return Reply(result)
    monkeypatch.setattr(urllib.request, "urlopen", urlopen)
    return calls


def test_dashboard_latest_returns_the_parsed_json_from_the_latest_telemetry_url(monkeypatch):
    calls = fake_urlopen(monkeypatch, b'{"latitude": 34.7, "target_latitude": null}')
    assert bm.dashboard_latest() == {"latitude": 34.7, "target_latitude": None}
    assert calls == [(bm.DASHBOARD_URL + "/api/telemetry/latest", bm.DASHBOARD_TIMEOUT_S)]


@pytest.mark.parametrize("body", [b"null", b"", b"{not json", b"\xff\xfe", b"<html>"])
def test_dashboard_latest_is_none_for_null_or_bad_replies(monkeypatch, body):
    fake_urlopen(monkeypatch, body)
    assert bm.dashboard_latest() is None


@pytest.mark.parametrize("error", [OSError("refused"), ConnectionRefusedError(),
                                   TimeoutError(), socket.timeout(),
                                   urllib.error.URLError("no route")])
def test_dashboard_latest_is_none_when_the_dashboard_does_not_answer(monkeypatch, error):
    fake_urlopen(monkeypatch, error)
    assert bm.dashboard_latest() is None


def test_dashboard_latest_does_not_hide_other_errors(monkeypatch):
    fake_urlopen(monkeypatch, RuntimeError("a bug"))
    with pytest.raises(RuntimeError):
        bm.dashboard_latest()


def test_the_dashboard_timeout_is_short_and_positive():
    assert 0.0 < bm.DASHBOARD_TIMEOUT_S <= 5.0


def test_the_suite_refuses_the_network_unless_a_test_fakes_it():
    with pytest.raises(AssertionError, match="network"):
        bm.dashboard_latest()


# ---- fly_autopilot reads the dashboard ----------------------------------------------------------

def run_with_dashboard(rig, monkeypatch, replies, global_pos=GEO):
    rig.pilot.global_pos = global_pos
    asked = []

    def latest():
        asked.append(rig.world.wall)
        reply = replies(len(asked)) if callable(replies) else replies
        return reply
    monkeypatch.setattr(bm, "dashboard_latest", latest)
    rig.run(end_by=WALL0 + 1e9)
    return asked


def now_stamp():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def test_fly_autopilot_adds_dashboard_keys_at_each_status_period(rig, monkeypatch):
    asked = run_with_dashboard(rig, monkeypatch,
                               lambda n: telemetry(stamp=now_stamp(), drone_ne=(1.0, 0.0)))
    assert len(asked) >= 2
    assert rig.summary["dashboard_checks"] == len(asked)
    assert "dashboard_empty" not in rig.summary
    assert rig.summary["dashboard_no_person"] == len(asked)        # no target fields
    assert rig.summary["dashboard_max_drone_error_m"] == pytest.approx(1.0, abs=0.1)
    assert "dashboard_alt_gap_first_m" in rig.summary
    gaps = [b - a for a, b in zip(asked[:-1], asked[1:])]
    assert all(g >= bm.STATUS_PERIOD_S - 1e-9 for g in gaps)


def test_fly_autopilot_survives_a_dashboard_with_nothing_to_show(rig, monkeypatch):
    asked = run_with_dashboard(rig, monkeypatch, None)
    assert len(asked) >= 2
    assert rig.summary["dashboard_checks"] == rig.summary["dashboard_empty"] == len(asked)
    assert rig.summary["pursued"] is True
    assert any("dashboard: no telemetry" in m for m in rig.said)


def test_fly_autopilot_survives_a_dashboard_that_comes_and_goes(rig, monkeypatch):
    asked = run_with_dashboard(
        rig, monkeypatch, lambda n: None if n % 2 else telemetry(stamp=now_stamp()))
    assert rig.summary["dashboard_checks"] == len(asked)
    assert rig.summary["dashboard_empty"] == (len(asked) + 1) // 2
    assert rig.summary["pursued"] is True


def test_fly_autopilot_does_not_ask_the_dashboard_without_a_global_position(rig, monkeypatch):
    asked = run_with_dashboard(rig, monkeypatch, telemetry(stamp=now_stamp()), global_pos=None)
    assert asked == []
    assert not any(k.startswith("dashboard") for k in rig.summary)
    assert rig.summary["pursued"] is True


# ---- flight time: the dashboard's against the time since the climb ------------------------------

@pytest.mark.parametrize("shown_s, airborne_s, want", [(100.0, 100.0, 0.0), (104.5, 100.0, 4.5),
                                                       (95.0, 100.0, -5.0), (0.0, 12.5, -12.5)])
def test_dashboard_errors_flight_error_is_shown_minus_airborne(shown_s, airborne_s, want):
    shown = telemetry(flight_time_s=shown_s)
    got = bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW, airborne_s)
    assert got["flight_s"] == pytest.approx(want)


@pytest.mark.parametrize("flight_time", ["absent", "none"])
def test_dashboard_errors_flight_error_is_none_without_its_flight_time(flight_time):
    shown = telemetry()
    if flight_time == "none":
        shown["flight_time_s"] = None
    assert bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW, 50.0)["flight_s"] is None


def test_dashboard_errors_flight_error_is_none_without_the_airborne_time():
    shown = telemetry(flight_time_s=40.0)
    assert bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW)["flight_s"] is None
    assert bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW, None)["flight_s"] is None
    assert bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW, 0.0)["flight_s"] == 40.0


def test_dashboard_errors_flight_error_does_not_change_the_other_fields():
    shown = telemetry(target=(-5.0, 12.0), distance=TRUE_RANGE, flight_time_s=40.0)
    with_time = bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW, 38.0)
    without = bm.dashboard_errors(shown, GEO, DRONE_XY, PERSON_XY, NOW)
    assert {k: v for k, v in with_time.items() if k != "flight_s"} == {
        k: v for k, v in without.items() if k != "flight_s"}


def test_note_dashboard_keeps_the_largest_absolute_flight_time_error():
    summary = {}
    bm.note_dashboard(summary, errs(flight=-3.0))
    assert summary["dashboard_max_flight_time_error_s"] == 3.0
    bm.note_dashboard(summary, errs(flight=2.0))
    assert summary["dashboard_max_flight_time_error_s"] == 3.0
    bm.note_dashboard(summary, errs(flight=4.04))
    assert summary["dashboard_max_flight_time_error_s"] == 4.0


def test_note_dashboard_has_no_flight_time_key_when_the_error_is_none_or_missing():
    summary = {}
    bm.note_dashboard(summary, errs(flight=None))
    errors = errs()
    del errors["flight_s"]                                   # (it reads errors.get)
    bm.note_dashboard(summary, errors)
    assert "dashboard_max_flight_time_error_s" not in summary
    assert summary["dashboard_checks"] == 2


def test_note_dashboard_a_zero_flight_time_error_is_recorded_as_zero():
    summary = {}
    bm.note_dashboard(summary, errs(flight=0.0))
    assert summary["dashboard_max_flight_time_error_s"] == 0.0


def test_fly_autopilot_compares_the_flight_time_with_the_time_since_the_climb(rig, monkeypatch):
    rig.summary["climbed_at"] = WALL0 - 100.0
    skew_s = 5.0
    run_with_dashboard(rig, monkeypatch, lambda n: telemetry(
        stamp=now_stamp(), flight_time_s=rig.world.wall - rig.summary["climbed_at"] + skew_s))
    assert rig.summary["dashboard_max_flight_time_error_s"] == pytest.approx(
        skew_s, abs=2 * STEP_S)
    assert rig.summary["climbed_at"] == WALL0 - 100.0        # it only reads it


def test_fly_autopilot_has_no_flight_time_check_without_climbed_at(rig, monkeypatch):
    run_with_dashboard(rig, monkeypatch, lambda n: telemetry(
        stamp=now_stamp(), flight_time_s=123.0))
    assert rig.summary["dashboard_checks"] >= 2
    assert "dashboard_max_flight_time_error_s" not in rig.summary


# ---- the camera gimbal: pure functions ----------------------------------------------------------

def reference_quaternion(roll, pitch, yaw):
    """(w, x, y, z) of yaw about z, then pitch about y, then roll about x (ZYX), by the book."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def test_euler_from_quaternion_identity():
    assert bm.euler_from_quaternion((1.0, 0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("angle", [0.1, 0.5, 1.0, 1.5, -0.1, -0.5, -1.0, -1.5])
def test_euler_from_quaternion_pure_roll_pitch_and_yaw_with_both_signs(angle):
    assert bm.euler_from_quaternion((math.cos(angle / 2), math.sin(angle / 2), 0.0, 0.0)) \
        == pytest.approx((angle, 0.0, 0.0))
    assert bm.euler_from_quaternion((math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0)) \
        == pytest.approx((0.0, angle, 0.0))
    assert bm.euler_from_quaternion((math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2))) \
        == pytest.approx((0.0, 0.0, angle))


def test_euler_from_quaternion_known_right_angles_by_hand():
    h = math.sqrt(0.5)
    assert bm.euler_from_quaternion((h, h, 0.0, 0.0)) == pytest.approx((math.pi / 2, 0.0, 0.0))
    assert bm.euler_from_quaternion((h, 0.0, 0.0, h)) == pytest.approx((0.0, 0.0, math.pi / 2))
    assert bm.euler_from_quaternion((h, 0.0, 0.0, -h)) == pytest.approx((0.0, 0.0, -math.pi / 2))


@pytest.mark.parametrize("roll", [-1.2, -0.3, 0.0, 0.4, 1.3])
@pytest.mark.parametrize("pitch", [-1.2, -0.4, 0.0, 0.3, 1.2])
@pytest.mark.parametrize("yaw", [-3.0, -1.0, 0.0, 0.7, 3.0])
def test_euler_from_quaternion_round_trips_a_combined_attitude(roll, pitch, yaw):
    got = bm.euler_from_quaternion(reference_quaternion(roll, pitch, yaw))
    assert got == pytest.approx((roll, pitch, yaw), abs=1e-9)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_euler_from_quaternion_at_plus_and_minus_90_degrees_of_pitch_does_not_raise(sign):
    q = reference_quaternion(0.0, sign * math.pi / 2, 0.0)
    roll, pitch, yaw = bm.euler_from_quaternion(q)
    assert pitch == pytest.approx(sign * math.pi / 2, abs=1e-6)
    assert all(math.isfinite(v) for v in (roll, pitch, yaw))


@pytest.mark.parametrize("q", [(1.01, 0.0, 0.7, 0.0), (0.7, 0.0, -0.72, 0.0),
                               (1.0, 1e-9, 1e-9, 0.0), (0.9, 0.1, 0.1, 0.1),
                               (2.0, 0.0, 2.0, 0.0), (0.0, 0.0, 0.0, 0.0)])
def test_euler_from_quaternion_stays_finite_for_a_quaternion_that_is_not_quite_unit(q):
    assert all(math.isfinite(v) and abs(v) <= math.pi + 1e-12
               for v in bm.euler_from_quaternion(q))


def test_gimbal_joint_angles_level_vehicle_gives_zero_roll_and_the_camera_pitch():
    roll, pitch = bm.gimbal_joint_angles(0.0, 0.0)
    assert roll == 0.0 and pitch == pytest.approx(math.radians(bm.CAMERA_PITCH_DEG))
    assert bm.gimbal_joint_angles(0.0, 0.0, 0.3) == (0.0, 0.3)


@pytest.mark.parametrize("roll", [-0.5, -0.1, 0.05, 0.4])
@pytest.mark.parametrize("pitch", [-0.5, -0.1, 0.05, 0.4])
@pytest.mark.parametrize("camera", [-0.26, 0.0, -1.0])
def test_gimbal_joint_angles_take_the_vehicles_roll_and_pitch_out(roll, pitch, camera):
    joint_roll, joint_pitch = bm.gimbal_joint_angles(roll, pitch, camera)
    assert joint_roll == pytest.approx(-roll)
    assert joint_pitch == pytest.approx(camera - pitch)


def test_gimbal_joint_angles_default_camera_pitch_is_the_constant():
    assert bm.gimbal_joint_angles(0.0, 0.0)[1] == pytest.approx(math.radians(bm.CAMERA_PITCH_DEG))
    assert bm.gimbal_joint_angles(0.0, 0.2)[1] == pytest.approx(
        math.radians(bm.CAMERA_PITCH_DEG) - 0.2)


@pytest.mark.parametrize("beyond", [0.0, 1e-9, 0.01, 1.0, 10.0])
def test_gimbal_roll_joint_is_held_at_its_limit_at_and_beyond_it_on_both_sides(beyond):
    limit = bm.GIMBAL_ROLL_LIMIT_RAD
    assert bm.gimbal_joint_angles(-(limit + beyond), 0.0)[0] == limit
    assert bm.gimbal_joint_angles(limit + beyond, 0.0)[0] == -limit
    inside = limit - 0.01
    assert bm.gimbal_joint_angles(-inside, 0.0)[0] == pytest.approx(inside)


@pytest.mark.parametrize("beyond", [0.0, 1e-9, 0.01, 1.0, 10.0])
def test_gimbal_pitch_joint_is_held_at_its_limits_at_and_beyond_them_on_both_sides(beyond):
    low, high = bm.GIMBAL_PITCH_LIMITS_RAD
    camera = math.radians(bm.CAMERA_PITCH_DEG)
    assert bm.gimbal_joint_angles(0.0, camera - high - beyond)[1] == high
    assert bm.gimbal_joint_angles(0.0, camera - low + beyond)[1] == low
    assert bm.gimbal_joint_angles(0.0, camera - (high - 0.01))[1] == pytest.approx(high - 0.01)


def test_gimbal_limits_are_ordered_and_hold_the_camera_pitch():
    low, high = bm.GIMBAL_PITCH_LIMITS_RAD
    assert low < math.radians(bm.CAMERA_PITCH_DEG) < high
    assert 0.0 < bm.GIMBAL_ROLL_LIMIT_RAD


# ---- quaternion_multiply and gimbal_attitude ----------------------------------------------------

def to_matrix(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def flat(m):
    return [v for row in m for v in row]


def normalised(q):
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


QUATS = [normalised(q) for q in ((1, 0, 0, 0), (0.9, 0.1, -0.2, 0.3), (0.2, 0.7, 0.1, -0.6),
                                 (-0.5, 0.5, 0.5, 0.5), (0.0, 1.0, 0.0, 0.0),
                                 reference_quaternion(0.3, -0.5, 2.0))]


def test_quaternion_multiply_by_hand():
    one, i, j, k = (1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (
        0.0, 0.0, 0.0, 1.0)
    assert bm.quaternion_multiply(i, j) == k
    assert bm.quaternion_multiply(j, i) == (0.0, 0.0, 0.0, -1.0)
    assert bm.quaternion_multiply(j, k) == i and bm.quaternion_multiply(k, i) == j
    assert bm.quaternion_multiply(i, i) == (-1.0, 0.0, 0.0, 0.0)
    assert bm.quaternion_multiply(one, i) == i


@pytest.mark.parametrize("q", QUATS)
def test_quaternion_multiply_identity_on_either_side(q):
    one = (1.0, 0.0, 0.0, 0.0)
    assert bm.quaternion_multiply(one, q) == pytest.approx(q)
    assert bm.quaternion_multiply(q, one) == pytest.approx(q)


@pytest.mark.parametrize("a", QUATS)
@pytest.mark.parametrize("b", QUATS)
def test_quaternion_multiply_matches_the_product_of_rotation_matrices(a, b):
    product = bm.quaternion_multiply(a, b)
    assert flat(to_matrix(product)) == pytest.approx(flat(matmul(to_matrix(a), to_matrix(b))),
                                                     abs=1e-12)
    assert math.sqrt(sum(v * v for v in product)) == pytest.approx(1.0)


@pytest.mark.parametrize("a, b, c", [(QUATS[1], QUATS[2], QUATS[3]),
                                     (QUATS[5], QUATS[1], QUATS[4])])
def test_quaternion_multiply_is_associative_and_not_commutative(a, b, c):
    left = bm.quaternion_multiply(bm.quaternion_multiply(a, b), c)
    right = bm.quaternion_multiply(a, bm.quaternion_multiply(b, c))
    assert left == pytest.approx(right, abs=1e-12)
    assert bm.quaternion_multiply(a, b) != pytest.approx(bm.quaternion_multiply(b, a), abs=1e-3)


def test_gimbal_attitude_with_everything_zero_is_the_identity():
    assert bm.gimbal_attitude(0.0, 0.0, 0.0, 0.0) == (1.0, 0.0, 0.0, 0.0)


VEHICLE_ATTITUDES = [(r, p) for r in (-0.5, -0.2, 0.0, 0.3, 0.5) for p in (-0.5, 0.0, 0.2, 0.6)]


@pytest.mark.parametrize("roll, pitch", VEHICLE_ATTITUDES)
def test_gimbal_attitude_with_the_commanded_joints_is_level_at_the_camera_pitch(roll, pitch):
    joints = bm.gimbal_joint_angles(roll, pitch)
    q = bm.gimbal_attitude(roll, pitch, *joints)
    assert bm.euler_from_quaternion(q) == pytest.approx(
        (0.0, math.radians(bm.CAMERA_PITCH_DEG), 0.0), abs=1e-9)
    assert math.sqrt(sum(v * v for v in q)) == pytest.approx(1.0)


@pytest.mark.parametrize("roll, pitch", VEHICLE_ATTITUDES)
def test_gimbal_attitude_with_the_joints_at_zero_is_the_vehicles_roll_and_pitch(roll, pitch):
    q = bm.gimbal_attitude(roll, pitch, 0.0, 0.0)
    assert bm.euler_from_quaternion(q) == pytest.approx((roll, pitch, 0.0), abs=1e-9)
    assert q == pytest.approx(reference_quaternion(roll, pitch, 0.0), abs=1e-12)


@pytest.mark.parametrize("roll", [0.8, 1.0, 1.4, -0.9, -1.2])
def test_gimbal_attitude_with_a_saturated_roll_joint_leaves_the_rest_of_the_roll(roll):
    limit = bm.GIMBAL_ROLL_LIMIT_RAD
    held = bm.gimbal_joint_angles(roll, 0.0)[0]
    assert abs(held) == limit
    q = bm.gimbal_attitude(roll, 0.0, held, 0.0)
    got_roll, got_pitch, got_yaw = bm.euler_from_quaternion(q)
    # what the joint could not take is left
    assert got_roll == pytest.approx(roll + held, abs=1e-9)
    assert abs(got_roll) > 0.04 and got_pitch == pytest.approx(0.0, abs=1e-9)  # (not yawed)


def test_gimbal_attitude_with_a_saturated_pitch_joint_leaves_the_rest_of_the_pitch():
    low = bm.GIMBAL_PITCH_LIMITS_RAD[0]
    pitch = 2.2                                   # the joint would need camera - 2.2: below low
    held = bm.gimbal_joint_angles(0.0, pitch)[1]
    assert held == low
    q = bm.gimbal_attitude(0.0, pitch, 0.0, held)
    assert bm.euler_from_quaternion(q)[1] == pytest.approx(pitch + low, abs=1e-9)


@pytest.mark.parametrize("args", [(0.3, -0.2, 0.1, 0.4), (1.5, 1.2, -0.75, -2.3),
                                  (-3.0, 0.5, 2.0, -1.0), (0.0, 0.0, 0.0, 0.0)])
def test_gimbal_attitude_is_always_a_unit_quaternion(args):
    assert math.sqrt(sum(v * v for v in bm.gimbal_attitude(*args))) == pytest.approx(1.0)


def test_gimbal_attitude_applies_the_roll_joint_before_the_pitch_joint():
    # Ry(pitch) Rx(roll) Rx(roll joint) Ry(pitch joint), by the matrices
    r, p, rj, pj = 0.3, -0.2, 0.1, -0.6
    def rx(a):
        return ((1, 0, 0), (0, math.cos(a), -math.sin(a)), (0, math.sin(a), math.cos(a)))

    def ry(a):
        return ((math.cos(a), 0, math.sin(a)), (0, 1, 0), (-math.sin(a), 0, math.cos(a)))
    want = matmul(matmul(ry(p), rx(r)), matmul(rx(rj), ry(pj)))
    assert flat(to_matrix(bm.gimbal_attitude(r, p, rj, pj))) == pytest.approx(flat(want),
                                                                              abs=1e-12)


# ---- the gimbal's constants ---------------------------------------------------------------------

def test_the_joint_state_topic_is_the_worlds_model_joint_state():
    assert bm.GIMBAL_JOINT_STATE_TOPIC == "/world/%s/model/%s/joint_state" % (
        bm.WORLD, bm.GIMBAL_MODEL_NAME)


def test_the_gimbal_joint_names_exist_in_the_gimbal_model_and_are_roll_then_pitch():
    names = {j.get("name") for j in model("gimbal_oakd").iter("joint")}
    assert bm.GIMBAL_ROLL_JOINT in names and bm.GIMBAL_PITCH_JOINT in names
    assert bm.GIMBAL_ROLL_JOINT != bm.GIMBAL_PITCH_JOINT
    plugins = {p.find("joint_name").text: p.find("sub_topic").text
               for p in model("gimbal_oakd").iter("plugin") if p.find("sub_topic") is not None}
    assert plugins[bm.GIMBAL_ROLL_JOINT] == "command/gimbal_roll"
    assert plugins[bm.GIMBAL_PITCH_JOINT] == "command/gimbal_pitch"


def test_the_gimbal_model_publishes_the_joint_state_of_exactly_those_two_joints():
    plugins = [p for p in model("x500_depth_gimbal").iter("plugin")
               if "joint-state-publisher" in p.get("filename", "")]
    assert len(plugins) == 1
    assert [j.text for j in plugins[0].findall("joint_name")] == [bm.GIMBAL_ROLL_JOINT,
                                                                  bm.GIMBAL_PITCH_JOINT]


def test_the_joint_fresh_limit_is_short_and_positive():
    assert 0.0 < bm.GIMBAL_JOINT_FRESH_S <= 2.0


PX4_MSGS_STATUS = ("/opt/px4_ros2/install/px4_msgs/share/px4_msgs/msg/"
                   "GimbalDeviceAttitudeStatus.msg")


def test_the_yaw_in_vehicle_frame_flag_is_the_px4_message_constant():
    assert bm.GIMBAL_FLAG_YAW_IN_VEHICLE_FRAME == 32
    if not os.path.exists(PX4_MSGS_STATUS):
        pytest.skip("px4_msgs is not installed here")
    with open(PX4_MSGS_STATUS) as f:
        text = f.read()
    found = re.search(r"DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME\s*=\s*(\d+)", text)
    assert found and int(found.group(1)) == bm.GIMBAL_FLAG_YAW_IN_VEHICLE_FRAME


def test_spread_mean_is_zero_when_empty_and_the_average_otherwise():
    spread = bm.Spread()
    assert spread.mean() == 0.0
    for v in (2.0, 4.0, 9.0):
        spread.add(v)
    assert spread.mean() == pytest.approx(5.0)
    other = bm.Spread()
    other.add(-3.5)
    assert other.mean() == -3.5


# ---- the gimbal models --------------------------------------------------------------------------

import xml.etree.ElementTree as ET                                    # noqa: E402

MODELS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "Simulation", "models")


def model(name):
    return ET.parse(os.path.join(MODELS, name, "model.sdf")).getroot()


def joint_stops(root, joint):
    node = next(j for j in root.iter("joint") if j.get("name") == joint)
    return float(node.find("axis/limit/lower").text), float(node.find("axis/limit/upper").text)


@pytest.mark.parametrize("name", ["gimbal_oakd", "x500_depth_gimbal"])
def test_the_gimbal_models_parse_as_xml(name):
    assert model(name).tag == "sdf"


def test_the_x500_depth_gimbal_model_is_the_x500_with_the_gimbal_merged_in():
    uris = [u.text for u in model("x500_depth_gimbal").iter("uri")]
    assert "model://x500" in uris and "model://gimbal_oakd" in uris


def test_the_gimbal_model_carries_both_cameras_and_the_imu_on_the_camera_link():
    root = model("gimbal_oakd")
    link = next(l for l in root.iter("link") if l.get("name") == "camera_link")
    sensors = {s.get("name"): s for s in link.iter("sensor")}
    assert sensors["camera_imu"].get("type") == "imu"
    assert sensors["IMX214"].get("type") == "camera"
    assert sensors["IMX214"].find("camera/image/width").text.strip() == "1920"
    assert sensors["IMX214"].find("camera/image/height").text.strip() == "1080"
    assert sensors["StereoOV7251"].get("type") == "depth_camera"
    assert "camera" not in {s.get("name") for s in root.iter("sensor")}


def test_the_gimbal_model_has_three_joint_position_controllers_on_the_command_topics():
    plugins = [p for p in model("gimbal_oakd").iter("plugin")
               if "JointPositionController" in (p.get("name", "") + p.get("filename", ""))]
    assert len(plugins) == 3
    topics = {p.find("joint_name").text: p.find("sub_topic").text for p in plugins}
    assert topics == {"cgo3_horizontal_arm_joint": "command/gimbal_roll",
                      "cgo3_camera_joint": "command/gimbal_pitch",
                      "cgo3_vertical_arm_joint": "command/gimbal_yaw"}


@pytest.mark.parametrize("axis", ["roll", "pitch"])
def test_the_gimbal_command_topic_ends_with_the_models_sub_topic_and_names_the_model(axis):
    topic = bm.GIMBAL_COMMAND_TOPIC % axis
    assert topic.endswith("/command/gimbal_" + axis)
    assert bm.GIMBAL_MODEL_NAME in topic and topic.startswith("/model/")
    sub = {p.find("joint_name").text: p.find("sub_topic").text
           for p in model("gimbal_oakd").iter("plugin") if p.find("sub_topic") is not None}
    assert topic.endswith(sub["cgo3_horizontal_arm_joint" if axis == "roll"
                              else "cgo3_camera_joint"])


def test_the_gimbal_model_name_is_the_sim_model_without_gz_and_with_the_instance_suffix():
    assert bm.GIMBAL_SIM_MODEL.startswith("gz_")
    assert bm.GIMBAL_MODEL_NAME == bm.GIMBAL_SIM_MODEL[len("gz_"):] + "_0"
    assert os.path.isdir(os.path.join(MODELS, bm.GIMBAL_SIM_MODEL[len("gz_"):]))


def test_the_command_limits_lie_inside_the_joint_stops_of_the_model():
    root = model("gimbal_oakd")
    lo, hi = joint_stops(root, "cgo3_horizontal_arm_joint")
    assert lo < -bm.GIMBAL_ROLL_LIMIT_RAD and bm.GIMBAL_ROLL_LIMIT_RAD < hi
    lo, hi = joint_stops(root, "cgo3_camera_joint")
    assert lo < bm.GIMBAL_PITCH_LIMITS_RAD[0] and bm.GIMBAL_PITCH_LIMITS_RAD[1] < hi


AIRFRAMES = "/opt/px4-gazebo/etc/init.d-posix/airframes"


def test_the_airframe_for_the_autostart_number_is_the_x500_depth_one():
    if not os.path.isdir(AIRFRAMES):
        pytest.skip("no PX4 here (CI): the airframe directory does not exist")
    assert os.path.exists(os.path.join(AIRFRAMES, bm.GIMBAL_AUTOSTART + "_gz_x500_depth"))


# ---- Spread -------------------------------------------------------------------------------------

def test_spread_of_nothing_and_of_one_value_is_zero():
    spread = bm.Spread()
    assert spread.std() == 0.0
    spread.add(5.0)
    assert spread.std() == 0.0 and spread.n == 1


def test_spread_is_the_population_standard_deviation():
    spread = bm.Spread()
    for v in (2, 4, 4, 4, 5, 5, 7, 9):
        spread.add(v)
    assert spread.std() == pytest.approx(2.0)
    two = bm.Spread()
    two.add(1.0)
    two.add(3.0)
    assert two.std() == pytest.approx(1.0)


@pytest.mark.parametrize("value", [0.0, 0.1, -7.5, 123456.789, 1e8])
def test_spread_of_a_constant_stream_is_zero_and_never_a_negative_square_root(value):
    spread = bm.Spread()
    for _ in range(1000):
        spread.add(value)
    assert 0.0 <= spread.std() < 0.05


def test_spread_matches_the_statistics_module_on_a_longer_stream():
    import random
    import statistics
    rng = random.Random(3)
    values = [rng.gauss(0.0, 2.5) for _ in range(500)]
    spread = bm.Spread()
    for v in values:
        spread.add(v)
    assert spread.std() == pytest.approx(statistics.pstdev(values), rel=1e-9)


# ---- Gimbal.report ------------------------------------------------------------------------------

def test_gimbal_report_with_no_data_has_zero_commands_and_tilt_and_no_camera_key():
    summary = {}
    bm.Gimbal().report(summary)
    assert summary == {"gimbal_commands": 0, "gimbal_measured": 0, "drone_tilt_std_deg": 0.0}


def test_gimbal_report_with_data_gives_the_hypot_of_the_two_spreads_rounded():
    g = bm.Gimbal()
    g.commands = 12
    for r, p in ((1.0, 2.0), (3.0, 6.0), (2.0, 4.0)):
        g.vehicle[0].add(r)
        g.vehicle[1].add(p)
    for r, p in ((0.1, 0.0), (0.3, 0.2)):
        g.camera[0].add(r)
        g.camera[1].add(p)
    summary = {}
    g.report(summary)
    assert summary["gimbal_commands"] == 12 and "gimbal_error" not in summary
    assert summary["drone_tilt_std_deg"] == round(math.hypot(g.vehicle[0].std(),
                                                             g.vehicle[1].std()), 2)
    assert summary["camera_tilt_std_deg"] == round(math.hypot(g.camera[0].std(),
                                                              g.camera[1].std()), 2)
    assert summary["camera_tilt_std_deg"] == pytest.approx(math.hypot(0.1, 0.1), abs=0.01)


def test_gimbal_report_with_reported_camera_angles_gives_their_means_and_spread():
    g = bm.Gimbal()
    g.commands, g.measured = 4, 3
    for r, p in ((0.5, -14.0), (-0.5, -16.0), (0.5, -14.0), (-0.5, -16.0)):
        g.camera_angles[0].add(r)
        g.camera_angles[1].add(p)
    summary = {}
    g.report(summary)
    assert summary["gimbal_measured"] == 3 and summary["gimbal_commands"] == 4
    assert summary["camera_roll_deg"] == 0.0
    assert summary["camera_pitch_deg"] == -15.0
    assert summary["camera_angle_std_deg"] == round(math.hypot(0.5, 1.0), 2)
    assert "camera_tilt_std_deg" not in summary                  # (no motion-sensor samples)


def test_gimbal_report_rounds_the_camera_angles_to_two_decimals():
    g = bm.Gimbal()
    g.camera_angles[0].add(0.12345)
    g.camera_angles[1].add(-14.98765)
    summary = {}
    g.report(summary)
    assert summary["camera_roll_deg"] == 0.12 and summary["camera_pitch_deg"] == -14.99
    assert summary["camera_angle_std_deg"] == 0.0


def test_gimbal_report_with_an_error_includes_it():
    g = bm.Gimbal()
    g.error = "ImportError: no gz"
    summary = {}
    g.report(summary)
    assert summary["gimbal_error"] == "ImportError: no gz"
    assert summary["gimbal_commands"] == 0


# ---- Gimbal._run with ROS and Gazebo faked ------------------------------------------------------

class Recorder:
    def __init__(self):
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


class FakeDouble:
    def __init__(self, data=0.0):
        self.data = data


class FakeAttitude:
    def __init__(self, q, timestamp=0):
        self.q = list(q)
        self.timestamp = timestamp


class FakeStatus:
    """A GimbalDeviceAttitudeStatus: just the fields the program sets."""

    def __init__(self):
        self.timestamp, self.device_flags, self.q = 0, 0, [1.0, 0.0, 0.0, 0.0]


class FakeRosNode:
    def __init__(self):
        self.pubs, self.subs = {}, {}

    def create_publisher(self, kind, topic, qos):
        self.pubs[topic] = Recorder()
        return self.pubs[topic]

    def create_subscription(self, kind, topic, callback, qos):
        self.subs[topic] = callback


class FakeGzNode:
    def __init__(self):
        self.pubs, self.subs = {}, {}

    def advertise(self, topic, kind):
        self.pubs[topic] = Recorder()
        return self.pubs[topic]

    def subscribe(self, kind, topic, callback):
        self.subs[topic] = callback
        return True


@pytest.fixture
def fake_ros(monkeypatch):
    world = types.SimpleNamespace(ros=FakeRosNode(), gz=FakeGzNode(), spun=0, shutdowns=[],
                                  initialised=[])

    class Executor:
        def __init__(self, context=None):
            self.nodes = []

        def add_node(self, node):
            self.nodes.append(node)

        def spin(self):
            world.spun += 1                      # returns at once, as a stopped executor does

        def shutdown(self, timeout_sec=None):
            world.shutdowns.append(timeout_sec)

    def module(name, **attrs):
        mod = types.ModuleType(name)
        mod.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, mod)
        return mod

    world.init_options = []
    module("rclpy", Context=lambda: object(),
           init=lambda context=None, **kw: (world.initialised.append(context),
                                            world.init_options.append(kw)),
           create_node=lambda name, context=None: world.ros)
    module("rclpy.signals", SignalHandlerOptions=FakeSignalHandlerOptions)
    module("rclpy.executors", SingleThreadedExecutor=Executor)
    module("rclpy.qos", qos_profile_sensor_data="sensor-qos")
    module("gz")
    module("gz.msgs10")
    module("gz.msgs10.double_pb2", Double=FakeDouble)
    module("gz.msgs10.imu_pb2", IMU=object)
    module("gz.transport13", Node=lambda: world.gz)
    module("px4_msgs")
    module("gz.msgs10.model_pb2", Model=object)
    module("px4_msgs.msg", VehicleAttitude=FakeAttitude, GimbalDeviceAttitudeStatus=FakeStatus)
    return world


def attitude(fake_ros, roll, pitch, yaw=0.0, timestamp=0):
    msg = FakeAttitude(reference_quaternion(roll, pitch, yaw), timestamp)
    fake_ros.ros.subs[bm.VEHICLE_ATTITUDE_TOPIC](msg)
    return msg


def reports(fake_ros):
    return fake_ros.ros.pubs[bm.GIMBAL_ATTITUDE_TOPIC].published


def joint_msg(**angles):
    return types.SimpleNamespace(joint=[
        types.SimpleNamespace(name=n, axis1=types.SimpleNamespace(position=v))
        for n, v in angles.items()])


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(bm, "time", types.SimpleNamespace(monotonic=lambda: now[0]))
    return now


def test_gimbal_run_publishes_one_roll_and_one_pitch_command_per_attitude(fake_ros):
    g = bm.Gimbal()
    g._run()
    assert g.error is None and fake_ros.spun == 1 and g._executor is not None
    roll, pitch, yaw = 0.2, -0.1, 1.0
    attitude(fake_ros, roll, pitch, yaw)
    want_roll, want_pitch = bm.gimbal_joint_angles(roll, pitch)
    roll_pub = fake_ros.gz.pubs[bm.GIMBAL_COMMAND_TOPIC % "roll"]
    pitch_pub = fake_ros.gz.pubs[bm.GIMBAL_COMMAND_TOPIC % "pitch"]
    assert [m.data for m in roll_pub.published] == [pytest.approx(want_roll)]
    assert [m.data for m in pitch_pub.published] == [pytest.approx(want_pitch)]
    assert g.commands == 1
    assert g.vehicle[0].n == 1 and g.vehicle[1].n == 1
    assert g.vehicle[0].total == pytest.approx(math.degrees(roll))
    assert g.vehicle[1].total == pytest.approx(math.degrees(pitch))


def test_gimbal_run_subscribes_to_the_attitude_the_camera_imu_and_the_joint_state(fake_ros):
    bm.Gimbal()._run()
    assert bm.VEHICLE_ATTITUDE_TOPIC in fake_ros.ros.subs
    assert bm.GIMBAL_IMU_TOPIC in fake_ros.gz.subs
    assert bm.GIMBAL_JOINT_STATE_TOPIC in fake_ros.gz.subs


def test_gimbal_run_publishes_a_gimbal_device_attitude_status_not_a_vehicle_attitude(fake_ros):
    bm.Gimbal()._run()
    assert list(fake_ros.ros.pubs) == [bm.GIMBAL_ATTITUDE_TOPIC]
    assert not hasattr(bm, "CAMERA_ATTITUDE_TOPIC") and not hasattr(bm, "yaw_quaternion")


def test_gimbal_run_reports_the_camera_attitude_with_the_commanded_joints_before_any_arrive(
        fake_ros):
    g = bm.Gimbal()
    g._run()
    roll, pitch = 0.2, -0.1
    msg = attitude(fake_ros, roll, pitch, yaw=1.0, timestamp=123456789)
    sent = reports(fake_ros)
    assert len(sent) == 1 and sent[0] is not msg
    assert sent[0].timestamp == 123456789
    assert sent[0].device_flags == bm.GIMBAL_FLAG_YAW_IN_VEHICLE_FRAME == 32
    assert all(isinstance(v, float) for v in sent[0].q) and len(sent[0].q) == 4
    joints = bm.gimbal_joint_angles(roll, pitch)
    assert sent[0].q == pytest.approx(bm.gimbal_attitude(roll, pitch, *joints))
    assert g.measured == 0 and g.commands == 1


def test_gimbal_run_reports_a_level_camera_at_the_camera_pitch_whatever_the_vehicle_does(
        fake_ros):
    g = bm.Gimbal()
    g._run()
    for roll, pitch in ((0.0, 0.0), (0.3, -0.2), (-0.4, 0.4), (0.1, 0.5)):
        attitude(fake_ros, roll, pitch, yaw=2.0)
    for report in reports(fake_ros):
        got = bm.euler_from_quaternion(tuple(report.q))
        assert got == pytest.approx((0.0, math.radians(bm.CAMERA_PITCH_DEG), 0.0), abs=1e-9)
    assert g.camera_angles[0].n == g.camera_angles[1].n == 4
    assert g.camera_angles[0].mean() == pytest.approx(0.0, abs=1e-6)
    assert g.camera_angles[1].mean() == pytest.approx(bm.CAMERA_PITCH_DEG, abs=1e-6)
    assert g.camera_angles[0].std() == pytest.approx(0.0, abs=1e-6)


def test_gimbal_run_counts_every_attitude_and_clamps_the_commands_to_the_stops(fake_ros):
    g = bm.Gimbal()
    g._run()
    for roll in (0.0, 0.1, 1.5):
        attitude(fake_ros, roll, 0.0)
    assert g.commands == 3 and len(reports(fake_ros)) == 3
    rolls = [m.data for m in fake_ros.gz.pubs[bm.GIMBAL_COMMAND_TOPIC % "roll"].published]
    assert rolls == [pytest.approx(0.0), pytest.approx(-0.1), -bm.GIMBAL_ROLL_LIMIT_RAD]
    leftover = bm.euler_from_quaternion(tuple(reports(fake_ros)[2].q))[0]
    assert leftover != pytest.approx(0.0, abs=0.1)            # the saturated roll shows


def test_gimbal_run_stores_the_joint_angles_when_both_joints_are_present(fake_ros, clock):
    g = bm.Gimbal()
    g._run()
    on_joints = fake_ros.gz.subs[bm.GIMBAL_JOINT_STATE_TOPIC]
    assert g.joints is None
    on_joints(joint_msg(**{bm.GIMBAL_ROLL_JOINT: 0.1}))               # only one of them
    on_joints(joint_msg(**{bm.GIMBAL_PITCH_JOINT: -0.2}))
    on_joints(joint_msg(other=1.0))
    on_joints(joint_msg())
    assert g.joints is None
    clock[0] = 105.0
    on_joints(joint_msg(**{"other": 9.0, bm.GIMBAL_PITCH_JOINT: -0.2, bm.GIMBAL_ROLL_JOINT: 0.1}))
    assert g.joints == (0.1, -0.2, 105.0)


def test_gimbal_run_uses_fresh_measured_joints_and_counts_them(fake_ros, clock):
    g = bm.Gimbal()
    g._run()
    fake_ros.gz.subs[bm.GIMBAL_JOINT_STATE_TOPIC](
        joint_msg(**{bm.GIMBAL_ROLL_JOINT: 0.05, bm.GIMBAL_PITCH_JOINT: -0.5}))
    clock[0] = 100.2
    attitude(fake_ros, 0.1, 0.05)
    assert g.measured == 1
    assert reports(fake_ros)[0].q == pytest.approx(bm.gimbal_attitude(0.1, 0.05, 0.05, -0.5))
    commanded = bm.gimbal_joint_angles(0.1, 0.05)                  # (the command still goes out)
    assert fake_ros.gz.pubs[bm.GIMBAL_COMMAND_TOPIC % "roll"].published[0].data == (
        pytest.approx(commanded[0]))
    assert g.camera_angles[0].mean() == pytest.approx(
        math.degrees(bm.euler_from_quaternion(tuple(reports(fake_ros)[0].q))[0]))


@pytest.mark.parametrize("age, fresh", [(0.0, True), (bm.GIMBAL_JOINT_FRESH_S - 0.001, True),
                                        (bm.GIMBAL_JOINT_FRESH_S, True),
                                        (bm.GIMBAL_JOINT_FRESH_S + 0.001, False), (30.0, False)])
def test_gimbal_run_joint_age_boundary_is_inclusive_of_the_fresh_limit(
        fake_ros, clock, age, fresh):
    g = bm.Gimbal()
    g._run()
    fake_ros.gz.subs[bm.GIMBAL_JOINT_STATE_TOPIC](
        joint_msg(**{bm.GIMBAL_ROLL_JOINT: 0.3, bm.GIMBAL_PITCH_JOINT: -0.9}))
    clock[0] = 100.0 + age
    attitude(fake_ros, 0.1, 0.05)
    assert g.measured == (1 if fresh else 0)
    joints = (0.3, -0.9) if fresh else bm.gimbal_joint_angles(0.1, 0.05)
    assert reports(fake_ros)[0].q == pytest.approx(bm.gimbal_attitude(0.1, 0.05, *joints))


def test_gimbal_run_goes_back_to_the_commanded_joints_once_the_measured_ones_go_stale(
        fake_ros, clock):
    g = bm.Gimbal()
    g._run()
    fake_ros.gz.subs[bm.GIMBAL_JOINT_STATE_TOPIC](
        joint_msg(**{bm.GIMBAL_ROLL_JOINT: 0.3, bm.GIMBAL_PITCH_JOINT: -0.9}))
    clock[0] = 100.1
    attitude(fake_ros, 0.1, 0.05)
    clock[0] = 100.1 + bm.GIMBAL_JOINT_FRESH_S + 1.0
    attitude(fake_ros, 0.1, 0.05)
    assert g.measured == 1 and g.commands == 2
    first, second = reports(fake_ros)
    assert first.q == pytest.approx(bm.gimbal_attitude(0.1, 0.05, 0.3, -0.9))
    assert second.q == pytest.approx(bm.gimbal_attitude(0.1, 0.05, *bm.gimbal_joint_angles(
        0.1, 0.05)))
    fake_ros.gz.subs[bm.GIMBAL_JOINT_STATE_TOPIC](                     # and back again
        joint_msg(**{bm.GIMBAL_ROLL_JOINT: 0.2, bm.GIMBAL_PITCH_JOINT: -0.4}))
    attitude(fake_ros, 0.1, 0.05)
    assert g.measured == 2


def test_gimbal_run_listens_to_the_camera_imu_and_adds_its_roll_and_pitch(fake_ros):
    g = bm.Gimbal()
    g._run()
    q = reference_quaternion(0.05, -0.02, 0.0)
    orientation = types.SimpleNamespace(w=q[0], x=q[1], y=q[2], z=q[3])
    fake_ros.gz.subs[bm.GIMBAL_IMU_TOPIC](types.SimpleNamespace(orientation=orientation))
    assert g.camera[0].n == 1 and g.camera[1].n == 1
    assert g.camera[0].total == pytest.approx(math.degrees(0.05))
    assert g.camera[1].total == pytest.approx(math.degrees(-0.02))
    assert g.commands == 0 and g.camera_angles[0].n == 0


def test_gimbal_stop_shuts_the_executor_down_and_tolerates_never_having_run(fake_ros):
    bm.Gimbal().stop()                                  # nothing to stop: no error
    g = bm.Gimbal()
    g._run()
    g.stop()
    assert fake_ros.shutdowns == [2.0]


@pytest.mark.parametrize("missing", ["gz.transport13", "px4_msgs.msg", "rclpy.executors"])
def test_gimbal_run_with_an_import_failure_sets_error_instead_of_raising(
        fake_ros, monkeypatch, missing):
    monkeypatch.setitem(sys.modules, missing, None)         # None makes the import fail
    g = bm.Gimbal()
    g._run()
    assert g.error and g.error.startswith(("ImportError", "ModuleNotFoundError"))
    assert g.commands == 0 and g._executor is None
    summary = {}
    g.report(summary)
    assert summary["gimbal_error"] == g.error


def test_gimbal_run_with_a_failure_later_on_also_sets_error(fake_ros, monkeypatch):
    def broken(self, topic, kind):
        raise RuntimeError("no transport")
    monkeypatch.setattr(FakeGzNode, "advertise", broken)
    g = bm.Gimbal()
    g._run()
    assert g.error == "RuntimeError: no transport"


def test_gimbal_start_runs_run_on_a_daemon_thread(monkeypatch):
    ran = threading.Event()
    monkeypatch.setattr(bm.Gimbal, "_run", lambda self: ran.set())
    g = bm.Gimbal()
    g.start()
    assert ran.wait(5.0) and g._thread.daemon
    g._thread.join(5.0)


# ---- bring_up and tear_down with the gimbal -----------------------------------------------------

@pytest.fixture
def bring_env(bring, monkeypatch):
    """bring() that also records each start's environment."""
    envs = {}

    def start(name, cmd, env=None):
        bring.started.append((name, cmd))
        envs[name] = env
    monkeypatch.setattr(bm, "start", start)
    FakeGimbal.made.clear()
    bring.envs = envs
    return bring


def tracking_cmd(rig_):
    return next(cmd for name, cmd in rig_.started if name == "tracking")


@pytest.mark.parametrize("gui", [False, True])
def test_bring_up_with_the_gimbal_flies_the_gimbal_model_and_starts_the_gimbal(
        bring_env, monkeypatch, gui):
    monkeypatch.setattr(bm, "GIMBAL", True)
    bm.bring_up(gui)
    env = bring_env.envs["fly"]
    assert env["PX4_SIM_MODEL"] == bm.GIMBAL_SIM_MODEL
    assert env["PX4_SYS_AUTOSTART"] == bm.GIMBAL_AUTOSTART
    assert len(FakeGimbal.made) == 1 and FakeGimbal.made[0].started
    assert bm.gimbal is FakeGimbal.made[0]
    assert tracking_cmd(bring_env) == [
        "ros2", "launch", "tracking", "tracking.launch.py", "use_sim_time:=true",
        "camera_pitch_deg:=0.0",
        "gimbal_attitude_topic:=/sim/gimbal_device_attitude_status"]
    assert bm.GIMBAL_ATTITUDE_TOPIC == "/sim/gimbal_device_attitude_status"
    assert any("gimbal" in m for m in bring_env.said)


def test_bring_up_with_the_gimbal_keeps_the_other_simulator_settings(bring_env, monkeypatch):
    monkeypatch.setattr(bm, "GIMBAL", True)
    bm.bring_up(False)
    env = bring_env.envs["fly"]
    assert env["PX4_GZ_WORLD"] == bm.WORLD and env["HEADLESS"] == "1"
    assert env["PX4_GZ_MODEL_POSE"] == bm.model_pose()


def test_bring_up_with_the_gimbal_starts_it_after_the_world_is_up_and_before_tracking(
        bring_env, monkeypatch):
    monkeypatch.setattr(bm, "GIMBAL", True)
    order = []
    monkeypatch.setattr(FakeGimbal, "start", lambda self: order.append("gimbal"))
    real_start = bm.start
    monkeypatch.setattr(bm, "start", lambda name, cmd, env=None: (
        order.append(name), real_start(name, cmd, env)))
    bm.bring_up(False)
    assert order.index("fly") < order.index("gimbal") < order.index("tracking")


@pytest.mark.parametrize("gui", [False, True])
def test_bring_up_without_the_gimbal_is_the_old_fixed_camera_setup(bring_env, monkeypatch, gui):
    monkeypatch.setattr(bm, "GIMBAL", False)
    bm.bring_up(gui)
    env = bring_env.envs["fly"]
    assert "PX4_SIM_MODEL" not in env and "PX4_SYS_AUTOSTART" not in env
    assert FakeGimbal.made == [] and bm.gimbal is None
    assert tracking_cmd(bring_env) == ["ros2", "launch", "tracking", "tracking.launch.py",
                                       "use_sim_time:=true", "camera_pitch_deg:=-15.0"]


@pytest.fixture
def torn(monkeypatch):
    stopped = []
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm, "stop", lambda name, *a, **k: stopped.append(name))
    monkeypatch.setattr(bm, "run", lambda *a, **k: (0, ""))
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm, "time", types.SimpleNamespace(sleep=lambda s: None))
    return stopped


def test_tear_down_stops_a_running_gimbal_before_the_processes(monkeypatch, torn):
    fake = FakeGimbal()
    monkeypatch.setattr(bm, "gimbal", fake)
    events = []
    monkeypatch.setattr(fake, "stop", lambda: events.append("gimbal"))
    monkeypatch.setattr(bm, "stop", lambda name, *a, **k: events.append(name))
    assert bm.tear_down() is True
    assert events[0] == "gimbal" and "fly" in events and events.count("gimbal") == 1


def test_tear_down_without_a_gimbal_still_stops_everything(monkeypatch, torn):
    monkeypatch.setattr(bm, "gimbal", None)
    assert bm.tear_down() is True
    assert "fly" in torn and "tracking" in torn


def test_main_asks_the_gimbal_to_report_into_the_summary(monkeypatch, capsys):
    class MainPilot:
        positions, off_target, truth_xy, land_now = 0, 0, None, False
    monkeypatch.setattr(bm, "preflight_errors", lambda: [])
    monkeypatch.setattr(bm, "world_up", lambda: False)
    monkeypatch.setattr(bm, "leftovers", lambda: [])
    monkeypatch.setattr(bm, "Pilot", MainPilot)
    monkeypatch.setattr(bm, "Person", lambda: types.SimpleNamespace(xy=lambda: (0.0, 0.0)))
    monkeypatch.setattr(bm, "mission", lambda *a: (_ for _ in ()).throw(RuntimeError("x")))
    monkeypatch.setattr(bm, "finish", lambda *a: None)
    monkeypatch.setattr(bm, "say", lambda *a, **k: None)
    monkeypatch.setattr(bm.signal, "signal", lambda *a: None)
    monkeypatch.setattr(bm.signal, "alarm", lambda *a: None)
    monkeypatch.setattr(bm, "gimbal", FakeGimbal())
    bm.main(["--headless"])
    assert "gimbal_commands=5" in capsys.readouterr().out


# ---- rclpy is started without its own signal handlers -------------------------------------------

def test_the_pilots_ros_start_up_turns_rclpys_signal_handlers_off(ros_pilot):
    pilot, _ = ros_pilot
    assert pilot.rclpy.init_calls == [
        {"signal_handler_options": FakeSignalHandlerOptions.NO}]


def test_the_pilots_ros_start_up_inits_rclpy_once(ros_pilot):
    pilot, _ = ros_pilot
    assert len(pilot.rclpy.init_calls) == 1
    assert pilot.rclpy.init_calls[0]["signal_handler_options"] is not FakeSignalHandlerOptions.ALL


def test_the_gimbal_inits_its_own_context_with_the_signal_handlers_off(fake_ros):
    g = bm.Gimbal()
    g._run()
    assert g.error is None
    assert len(fake_ros.initialised) == 1 and fake_ros.initialised[0] is not None
    assert fake_ros.init_options == [{"signal_handler_options": FakeSignalHandlerOptions.NO}]


def test_the_gimbal_uses_the_same_context_for_init_and_for_its_executor(fake_ros, monkeypatch):
    contexts = []
    rclpy = sys.modules["rclpy"]
    rclpy.Context = lambda: contexts.append(object()) or contexts[-1]
    g = bm.Gimbal()
    g._run()
    assert len(contexts) == 1 and fake_ros.initialised == contexts
    assert g._executor is not None


def test_the_gimbal_reports_a_missing_signals_module_as_its_error(fake_ros, monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy.signals", None)
    g = bm.Gimbal()
    g._run()
    assert g.error and "rclpy.signals" in g.error and fake_ros.initialised == []


# ---- the Perception window is shown only with the Gazebo window and PERCEPTION_WINDOW -----------

@pytest.mark.parametrize("gui", [False, True])
@pytest.mark.parametrize("window", [False, True])
def test_bring_up_starts_perception_view_only_when_gui_and_perception_window(
        bring_env, monkeypatch, gui, window):
    monkeypatch.setattr(bm, "PERCEPTION_WINDOW", window)
    monkeypatch.setenv("DISPLAY", ":7")
    bm.bring_up(gui)
    names = bring_env.names()
    assert ("perception_view" in names) is (gui and window)
    if gui and window:
        assert ("perception_view", ["ros2", "run", "perception", "debug_view"]) in (
            bring_env.started)
        assert bring_env.envs["perception_view"] == {"DISPLAY": ":7"}
        assert names.index("ui") < names.index("perception_view")     # last, as before
    # everything else is started in every case, in the same order
    others = [n for n in names if n != "perception_view"]
    assert others[-1] == "ui" and "perception" in others and "tracking" in others


@pytest.mark.parametrize("gui", [False, True])
@pytest.mark.parametrize("window", [False, True])
def test_bring_up_starts_the_same_other_processes_whatever_the_window_settings(
        bring_env, monkeypatch, gui, window):
    monkeypatch.setattr(bm, "PERCEPTION_WINDOW", window)
    bm.bring_up(gui)
    names = [n for n in bring_env.names() if n != "perception_view"]
    assert names[:4] == ["fly", "sim_links", "geolocation", "tracking"]
    assert ("ui", ["ros2", "launch", "ui", "ui.launch.py"]) in bring_env.started
    perception = dict(bring_env.started)["perception"]
    assert ("overlay:=true" in perception) is gui


def test_the_perception_window_is_off_by_default():
    assert bm.PERCEPTION_WINDOW is False


def test_the_headless_help_says_no_gazebo_window(capsys):
    with pytest.raises(SystemExit):
        bm.main(["--help"])
    assert "no Gazebo window" in capsys.readouterr().out
