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
RUN_START, RUN_END = bm.RUN_LINE[0], bm.RUN_LINE[-1]
RUN_HEADING = math.atan2(RUN_END[1] - RUN_START[1], RUN_END[0] - RUN_START[0])
FENCE_MARGIN_M = 10.0
MOVEMENT_MIN_DISTANCE_M = 4.0      # kMinDistanceM in Movement/include/movement/follow_logic.hpp


def dist_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def dist_to_line(point):
    """Distance from (x, y) to the straight line through the two ends of RUN_LINE."""
    dx, dy = RUN_END[0] - RUN_START[0], RUN_END[1] - RUN_START[1]
    cross = (point[0] - RUN_START[0]) * dy - (point[1] - RUN_START[1]) * dx
    return abs(cross) / math.hypot(dx, dy)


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


@pytest.mark.parametrize("point", [p[:2] for p in bm.PACE_ROUTE + bm.RUN_LINE + bm.FLEE_ROUTE]
                         + [bm.PERSON_START, bm.SEARCH_ENTRY, (bm.APPROACH_MIN_X, 29.0)])
def test_return_legs_to_the_hub_are_legal(point):
    bm.check_leg(point, bm.RETURN_HUB, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)
    bm.check_leg(point, point, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)      # the climb


def test_hub_to_launch_leg_is_legal():
    bm.check_leg(bm.RETURN_HUB, LAUNCH, bm.TRANSIT_ALT_M, bm.TRANSIT_SPEED_MPS)


# ---- the routes ---------------------------------------------------------------------------------

@pytest.mark.parametrize("name, point", (
    [("PACE_ROUTE", p[:2]) for p in bm.PACE_ROUTE]
    + [("RUN_LINE", p[:2]) for p in bm.RUN_LINE]
    + [("FLEE_ROUTE", p[:2]) for p in bm.FLEE_ROUTE]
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


def test_run_line_starts_at_the_person_and_has_21_points():
    assert bm.RUN_LINE[0][:2] == bm.PERSON_START
    assert len(bm.RUN_LINE) == 21


@pytest.mark.parametrize("point", [p[:2] for p in bm.RUN_LINE])
def test_run_line_points_are_collinear(point):
    assert dist_to_line(point) <= 0.2, point


def test_run_line_heading_is_172_degrees_just_north_of_west():
    assert math.degrees(RUN_HEADING) == pytest.approx(172.0, abs=1.0)
    for a, b in zip(bm.RUN_LINE[:-1], bm.RUN_LINE[1:]):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        assert math.degrees(heading) == pytest.approx(172.0, abs=1.0), (a, b)


def test_run_line_x_strictly_decreases():
    xs = [p[0] for p in bm.RUN_LINE]
    assert all(b < a for a, b in zip(xs[:-1], xs[1:]))


def test_run_line_spacing_is_about_4_m():
    for a, b in zip(bm.RUN_LINE[:-1], bm.RUN_LINE[1:]):
        assert 3.5 <= math.dist(a[:2], b[:2]) <= 4.5, (a, b)


@pytest.mark.parametrize("point", [p[:2] for p in bm.RUN_LINE])
def test_run_line_is_inside_the_fence_with_margin(point):
    assert bm.FENCE_X[0] + FENCE_MARGIN_M <= point[0] <= bm.FENCE_X[1] - FENCE_MARGIN_M
    assert bm.FENCE_Y[0] + FENCE_MARGIN_M <= point[1] <= bm.FENCE_Y[1] - FENCE_MARGIN_M


def test_run_line_ground_heights_are_the_upper_skin_and_change_gently():
    # no pattern for person-route heights existed; the map's ground here is -1.3 to -0.5 m
    for a, b in zip(bm.RUN_LINE[:-1], bm.RUN_LINE[1:]):
        assert -1.3 <= a[2] <= -0.5, a
        assert abs(b[2] - a[2]) <= 0.2, (a, b)
    assert -1.3 <= bm.RUN_LINE[-1][2] <= -0.5


def test_pace_and_flee_routes_are_parts_of_the_run_line():
    assert bm.PACE_ROUTE == bm.RUN_LINE[:7]
    assert bm.FLEE_ROUTE == bm.RUN_LINE
    assert bm.PACE_ROUTE[0][:2] == bm.PERSON_START
    assert bm.PACE_ROUTE[-1] == bm.RUN_LINE[6]
    assert len(bm.PACE_ROUTE) < len(bm.FLEE_ROUTE)


def test_pace_route_is_24_m():
    length = bm.route_length(bm.PACE_ROUTE)
    assert length == pytest.approx(24.0, abs=0.2)
    assert 0.0 < bm.STROLL_BOUT_M <= length


def test_stroll_bouts_split_the_pace_route_into_three_equal_bouts():
    count, bout_m = bm.stroll_bouts()
    assert count == 3
    assert count * bout_m == pytest.approx(bm.route_length(bm.PACE_ROUTE))
    assert abs(bout_m - bm.STROLL_BOUT_M) <= 0.5
    assert bout_m >= 1.0                                   # no tiny bout


def test_stroll_bouts_is_stable_between_calls():
    assert bm.stroll_bouts() == bm.stroll_bouts()


@pytest.mark.parametrize("bout_m, count", [(8.0, 3), (12.0, 2), (24.0, 1), (100.0, 1),
                                           (5.0, 5), (8.5, 3), (7.0, 3)])
def test_stroll_bouts_count_is_the_rounded_number_of_nominal_bouts(monkeypatch, bout_m, count):
    monkeypatch.setattr(bm, "STROLL_BOUT_M", bout_m)
    got, each = bm.stroll_bouts()
    assert got == max(1, round(bm.route_length(bm.PACE_ROUTE) / bout_m))
    assert got == count
    assert got * each == pytest.approx(bm.route_length(bm.PACE_ROUTE))


def test_only_the_first_pace_point_is_on_the_approach_line():
    assert bm.PACE_ROUTE[0][1] == bm.APPROACH_Y
    assert all(p[1] > bm.APPROACH_Y for p in bm.PACE_ROUTE[1:])      # heading is north of west


@pytest.mark.parametrize("name", ["PACE_ROUTE", "FLEE_ROUTE", "RUN_LINE"])
def test_consecutive_route_points_are_at_most_5_m_apart(name):
    route = getattr(bm, name)
    for a, b in zip(route[:-1], route[1:]):
        assert 0.0 < math.dist(a[:2], b[:2]) <= 5.0, (a, b)


def test_pace_route_runs_west_from_the_person():
    xs = [p[0] for p in bm.PACE_ROUTE]
    assert xs == sorted(xs, reverse=True)
    assert (min(xs), max(xs)) == (bm.RUN_LINE[6][0], bm.PERSON_START[0])


# ---- point_on_route -----------------------------------------------------------------------------

SEG = [math.dist(a[:2], b[:2]) for a, b in zip(bm.PACE_ROUTE[:-1], bm.PACE_ROUTE[1:])]

def test_point_on_route_start_and_facing():
    x, y, z, face = bm.point_on_route(bm.PACE_ROUTE, 0.0)
    assert (x, y, z) == pytest.approx(bm.PACE_ROUTE[0])
    assert math.degrees(face) == pytest.approx(172.0, abs=1.0)      # just north of west


def test_point_on_route_middle_interpolates_z():
    x, y, z, face = bm.point_on_route(bm.PACE_ROUTE, 2.0)
    seg0 = SEG[0]
    mid = [(a + b) / 2 for a, b in zip(bm.PACE_ROUTE[0], bm.PACE_ROUTE[1])]
    x, y, z, face = bm.point_on_route(bm.PACE_ROUTE, seg0 / 2)       # half way up the first
    assert (x, y, z) == pytest.approx(mid)
    assert math.degrees(face) == pytest.approx(172.0, abs=1.0)
    a, b, c = bm.PACE_ROUTE[:3]
    x, y, z, _ = bm.point_on_route(bm.PACE_ROUTE, seg0 + 0.25 * SEG[1])  # a quarter into the 2nd
    assert (x, y, z) == pytest.approx([p + 0.25 * (q - p) for p, q in zip(b, c)])


@pytest.mark.parametrize("index", range(len(bm.PACE_ROUTE)))
def test_point_on_route_exactly_at_a_vertex(index):
    x, y, z, _ = bm.point_on_route(bm.PACE_ROUTE, sum(SEG[:index]))
    assert (x, y, z) == pytest.approx(bm.PACE_ROUTE[index])


@pytest.mark.parametrize("s", [bm.route_length(bm.PACE_ROUTE) + 0.001, 1000.0, 1e12])
def test_point_on_route_past_the_end_is_clamped(s):
    x, y, z, face = bm.point_on_route(bm.PACE_ROUTE, s)
    assert (x, y, z) == pytest.approx(bm.PACE_ROUTE[-1])
    assert math.degrees(face) == pytest.approx(172.0, abs=1.0)


@pytest.mark.parametrize("s", [-0.001, -5.0, -1e9])
def test_point_on_route_negative_s_is_clamped_to_the_start(s):
    assert bm.point_on_route(bm.PACE_ROUTE, s)[:3] == pytest.approx(bm.PACE_ROUTE[0])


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
    assert bm.route_length(bm.PACE_ROUTE) == pytest.approx(sum(SEG))
    assert bm.route_length(bm.PACE_ROUTE) == pytest.approx(24.0, abs=0.2)
    assert bm.route_length(bm.RUN_LINE) == pytest.approx(80.0, abs=0.5)
    assert bm.route_length(((0, 0, 9), (3, 4, 0))) == pytest.approx(5.0)    # z is ignored
    assert bm.route_length(((0, 0, 0),)) == 0.0


# ---- flee_route_from ----------------------------------------------------------------------------

PACING_XS = [bm.PACE_ROUTE[-1][0] + 0.25 * i for i in range(
    int((bm.PERSON_START[0] - bm.PACE_ROUTE[-1][0]) / 0.25) + 1)]


@pytest.mark.parametrize("x", PACING_XS)
def test_flee_route_from_starts_west_of_the_person(x):
    route = bm.flee_route_from(x)
    assert len(route) == 1 or route[0][0] < x - 0.5, (x, route[0])
    assert all(p[0] <= x for p in route), x                     # never east of where he stands
    assert route == bm.FLEE_ROUTE[len(bm.FLEE_ROUTE) - len(route):]       # a suffix
    assert route[-1] == bm.FLEE_ROUTE[-1]


@pytest.mark.parametrize("x, first", [(36.0, 1), (35.51, 1), (35.5, 1), (35.49, 1), (32.5, 2),
                                      (32.51, 1), (30.0, 2), (12.2, 7), (14.0, 6), (12.69, 7),
                                      (12.71, 6), (0.0, 10)])
def test_flee_route_from_picks_the_first_point_by_the_half_metre_rule(x, first):
    assert bm.flee_route_from(x)[0] == bm.FLEE_ROUTE[first]


def test_flee_route_from_exact_threshold_point_is_dropped():
    # RUN_LINE[1] is at x = 32.0: standing at 32.5 it is exactly 0.5 m away, so it is skipped
    assert bm.FLEE_ROUTE[1][0] == 32.0
    assert bm.flee_route_from(32.5)[0] == bm.FLEE_ROUTE[2]
    assert bm.flee_route_from(32.51)[0] == bm.FLEE_ROUTE[1]


def test_flee_route_from_far_east_keeps_the_whole_route_and_far_west_keeps_the_last_point():
    assert bm.flee_route_from(1000.0) == bm.FLEE_ROUTE
    assert bm.flee_route_from(-1000.0) == (bm.FLEE_ROUTE[-1],)
    assert bm.flee_route_from(bm.FLEE_ROUTE[-1][0]) == (bm.FLEE_ROUTE[-1],)
    assert bm.flee_route_from(float("-inf")) == (bm.FLEE_ROUTE[-1],)


# ---- stroll_pause_s -----------------------------------------------------------------------------

PACE_LEN = bm.route_length(bm.PACE_ROUTE)
COUNT, BOUT_M = bm.stroll_bouts()


@pytest.mark.parametrize("stroll_s, walk, want", [
    (150.0, 1.4, (150.0 - PACE_LEN / 1.4) / 3),
    (150.0, 1.4, 44.2787573),
    (60.0, 2.0, (60.0 - PACE_LEN / 2.0) / 3),
    (600.0, 1.0, (600.0 - PACE_LEN) / 3),
    (PACE_LEN / 1.4 + 3.0, 1.4, 1.0),
])
def test_stroll_pause_s_exact_values(stroll_s, walk, want):
    assert bm.stroll_pause_s(stroll_s, walk) == pytest.approx(want, abs=1e-6)


def test_stroll_pause_s_default_walk_pace_is_the_script_pace():
    assert bm.stroll_pause_s(150.0) == bm.stroll_pause_s(150.0, bm.PERSON_WALK_MPS)


@pytest.mark.parametrize("stroll_s", [0.0, 1.0, 10.0, PACE_LEN / 1.4 - 0.001, PACE_LEN / 1.4,
                                      -5.0])
def test_stroll_pause_s_is_zero_when_the_stroll_is_shorter_than_the_walk(stroll_s):
    assert bm.stroll_pause_s(stroll_s, 1.4) == 0.0


@pytest.mark.parametrize("stroll_s", [0.0, 5.0, 17.0, 17.2, 20.0, 150.0, 600.0])
@pytest.mark.parametrize("walk", [0.5, 1.4, 3.0])
def test_stroll_pause_s_is_never_negative(stroll_s, walk):
    assert bm.stroll_pause_s(stroll_s, walk) >= 0.0


@pytest.mark.parametrize("stroll_s", [30.0, 60.0, 150.0, 600.0])
def test_a_script_built_with_stroll_pause_s_reaches_the_end_at_stroll_s_minus_one_pause(stroll_s):
    pause = bm.stroll_pause_s(stroll_s)
    assert pause > 0.0
    p = bm.PersonScript(pause_s=pause)
    p.start_stroll()
    dt = 0.05
    t = time_to_reach_end(p, dt)
    assert t == pytest.approx(stroll_s - pause, abs=1.0)


# ---- PersonScript -------------------------------------------------------------------------------

def run_script(script, seconds, dt=0.05):
    """Step the script; return (x, y, z, face, phase) after every step."""
    trace = []
    for _ in range(int(round(seconds / dt))):
        script.step(dt)
        trace.append((script.x, script.y, script.z, script.face, script.phase))
    return trace


def time_to_reach_end(script, dt, limit_s=5000.0):
    """Seconds of stepping until a stroller is at the end of PACE_ROUTE."""
    n = 0
    while script.s < PACE_LEN - 1e-9:
        script.step(dt)
        n += 1
        assert n * dt < limit_s
    return n * dt


def on_run_line(p, tol=0.2):
    return dist_to_line((p.x, p.y)) <= tol


def person_at(distance_m, pause_s=0.0):
    """A stroller `distance_m` along PACE_ROUTE (walking 1 m/s, so a step of d seconds is d m;
    a step never crosses the end of a bout, so long distances take several steps)."""
    p = bm.PersonScript(walk_mps=1.0, pause_s=pause_s)
    p.start_stroll()
    for _ in range(1000):
        if p.s >= distance_m - 1e-9:
            break
        p.step(min(0.5, distance_m - p.s))
        if p.rest_s > 0.0:
            p.step(pause_s + 0.5)
    assert p.s == pytest.approx(distance_m)
    return p


def test_person_stands_still_until_start_stroll():
    p = bm.PersonScript()
    assert (p.phase, p.moving(), p.speed()) == ("stand", False, 0.0)
    assert (p.x, p.y, p.z) == bm.PACE_ROUTE[0]
    assert p.step(10.0) == 0.0
    assert (p.x, p.y, p.z, p.phase) == (*bm.PACE_ROUTE[0], "stand")
    assert p.face == 0.0                                   # looks east, at the lagoon


def test_person_constructor_defaults():
    p = bm.PersonScript()
    assert (p.walk_mps, p.run_mps, p.pause_s) == (bm.PERSON_WALK_MPS, bm.PERSON_RUN_MPS, 0.0)


@pytest.mark.parametrize("pause", [0.0, 0.5, 3.0, 10.0, 33.2])
def test_person_walks_bouts_and_stands_pause_s_after_each(pause):
    dt = 0.05
    p = bm.PersonScript(pause_s=pause)
    p.start_stroll()
    assert (p.phase, p.moving(), p.speed()) == ("stroll", True, bm.PERSON_WALK_MPS)
    assert p.route == bm.PACE_ROUTE
    rests, standing, ends = [], 0, []
    n = 0
    while p.s < PACE_LEN - 1e-9:
        before = p.s
        moved = p.step(dt)
        n += 1
        assert n < 100000
        if moved == 0.0:
            assert p.s == before
            standing += 1
            continue
        if standing:
            rests.append(standing * dt)
            standing = 0
        assert p.s - before == moved
        if moved < bm.PERSON_WALK_MPS * dt - 1e-9:         # a step cut short is a bout's end
            ends.append(p.s)
        assert p.s <= PACE_LEN
        assert p.phase == "stroll"
    # exactly COUNT bouts: the last ends exactly at the end of PACE_ROUTE
    assert len(ends) == COUNT
    assert ends == pytest.approx([BOUT_M, 2 * BOUT_M, PACE_LEN])
    assert ends[-1] == PACE_LEN
    lengths = [b - a for a, b in zip([0.0] + ends[:-1], ends)]
    assert min(lengths) >= 1.0 and max(lengths) - min(lengths) < 1e-6
    # he stood after every bout but the last, each pause_s long within two steps
    assert len(rests) == ((COUNT - 1) if pause > 0.0 else 0)
    for rest in rests:
        assert rest == pytest.approx(pause, abs=2 * dt)
    assert n * dt == pytest.approx(PACE_LEN / bm.PERSON_WALK_MPS + (COUNT - 1) * pause,
                                   abs=8 * dt)
    assert (p.x, p.y, p.z) == pytest.approx(bm.PACE_ROUTE[-1])
    # the last pause happens once he stands at the end
    assert p.rest_s == pause
    assert p.step(pause + 1.0) == 0.0 and p.rest_s == 0.0 and p.s == PACE_LEN


@pytest.mark.parametrize("pause", [0.0, 2.0, 7.5])
def test_step_returns_zero_while_pausing_and_the_distance_while_walking(pause):
    dt = 0.1
    p = bm.PersonScript(walk_mps=1.0, pause_s=pause)
    p.start_stroll()
    saw_pause = False
    for _ in range(int(80.0 / dt)):
        before = (p.x, p.y)
        was_resting = p.rest_s > 0.0 or p.s >= PACE_LEN
        moved = p.step(dt)
        travelled = math.dist(before, (p.x, p.y))
        if was_resting:
            saw_pause = True
            assert moved == 0.0 and travelled == 0.0
            assert p.phase == "stroll" and p.moving()
        else:
            assert moved == pytest.approx(travelled, abs=0.01)
            assert 0.0 < moved <= 1.0 * dt + 1e-9
    assert saw_pause                                       # at least he stood at the end
    assert p.phase == "stroll" and p.s == pytest.approx(PACE_LEN)


def test_person_walks_whole_steps_when_no_bout_ends_inside_them():
    p = bm.PersonScript(walk_mps=1.0, pause_s=5.0)
    p.start_stroll()
    assert p.step(2.0) == pytest.approx(2.0)
    assert p.step(2.0) == pytest.approx(2.0)
    assert p.step(2.0) == pytest.approx(2.0)
    assert p.step(2.0) == pytest.approx(2.0)
    assert p.s == pytest.approx(8.0) and p.s < BOUT_M      # the first bout is a bit longer
    assert p.step(2.0) == pytest.approx(BOUT_M - 8.0)      # cut short at the end of the bout
    assert p.s == pytest.approx(BOUT_M)
    assert p.step(2.0) == 0.0 and p.step(2.0) == 0.0       # 4 s of the 5 s pause
    assert p.step(2.0) == 0.0                              # the pause ends inside this step
    assert p.step(2.0) == pytest.approx(2.0)               # walking again
    assert p.s == pytest.approx(BOUT_M + 2.0)


def test_person_stands_at_the_end_of_the_pace_route_still_in_the_stroll_phase():
    p = bm.PersonScript(walk_mps=1.0)
    p.start_stroll()
    for _ in range(10):
        p.step(100.0)
    assert (p.x, p.y, p.z) == pytest.approx(bm.PACE_ROUTE[-1])
    assert p.phase == "stroll" and p.moving()
    state = (p.x, p.y, p.z, p.face, p.s)
    assert p.step(1000.0) == 0.0
    assert (p.x, p.y, p.z, p.face, p.s) == state


def test_person_stroll_speed_equals_walk_mps():
    for walk in (bm.PERSON_WALK_MPS, 0.5, 2.5):
        p = bm.PersonScript(walk_mps=walk)
        p.start_stroll()
        before = (p.x, p.y)
        assert p.step(1.0) == pytest.approx(walk)
        assert math.dist(before, (p.x, p.y)) == pytest.approx(walk, abs=0.01)


def test_person_faces_the_direction_of_travel_all_the_way():
    p = bm.PersonScript(pause_s=1.0)
    p.start_stroll()
    for _x, _y, _z, face, _phase in run_script(p, 60.0):
        if p.s > 0.0:
            assert math.degrees(face) == pytest.approx(172.0, abs=1.0)
    p.start_flee()
    for _x, _y, _z, face, _phase in run_script(p, 40.0):
        assert math.degrees(face) == pytest.approx(172.0, abs=1.0)


def scenarios():
    """(name, builder) for a script in every state a flee can be asked in."""
    def stand():
        return bm.PersonScript(walk_mps=1.0, pause_s=6.0)

    def mid_bout():
        p = stand()
        p.start_stroll()
        p.step(3.0)
        return p

    def second_bout():
        p = stand()
        p.start_stroll()
        p.step(BOUT_M)
        p.step(6.5)                                        # the pause is over after this
        p.step(2.5)
        return p

    def pausing():
        p = stand()
        p.start_stroll()
        p.step(BOUT_M)
        p.step(1.0)
        return p

    def end_of_pace_route():
        p = stand()
        p.start_stroll()
        for _ in range(12):
            p.step(10.0)
        return p
    return [("stand", stand), ("mid_bout", mid_bout), ("second_bout", second_bout),
            ("pausing", pausing), ("end_of_pace_route", end_of_pace_route)]


SCENARIOS = scenarios()


def test_the_scenarios_are_in_the_state_their_names_say():
    built = dict((name, make()) for name, make in SCENARIOS)
    assert built["stand"].phase == "stand"
    assert 0.0 < built["mid_bout"].s < BOUT_M and built["mid_bout"].rest_s == 0.0
    assert built["second_bout"].s > BOUT_M and built["second_bout"].rest_s == 0.0
    assert built["pausing"].s == pytest.approx(BOUT_M) and built["pausing"].rest_s > 0.0
    assert built["end_of_pace_route"].s == pytest.approx(PACE_LEN)
    assert built["end_of_pace_route"].phase == "stroll"


@pytest.mark.parametrize("name, make", SCENARIOS)
def test_start_flee_is_immediate_and_runs_west_from_where_he_stands(name, make):
    p = make()
    x0, y0, z0 = p.x, p.y, p.z
    p.start_flee()
    assert p.phase == "flee" and p.moving() and p.speed() == bm.PERSON_RUN_MPS and p.s == 0.0
    assert p.route[0] == (x0, y0, z0)
    assert p.route[1:] == bm.flee_route_from(x0)
    assert all(q[0] <= x0 for q in p.route)
    assert (p.x, p.y, p.z) == (x0, y0, z0)                 # asking does not move him
    # the very next step runs at once, even if he was in a pause
    assert p.step(0.5) == pytest.approx(0.5 * bm.PERSON_RUN_MPS)
    assert p.x < x0


@pytest.mark.parametrize("name, make", SCENARIOS)
def test_a_flee_ends_stopped_at_the_end_of_the_run_line(name, make):
    p = make()
    p.start_flee()
    length = bm.route_length(p.route)
    dt, n, total, last_x = 0.05, 0, 0.0, p.x
    while p.phase == "flee":
        total += p.step(dt)
        n += 1
        assert n < 100000
        assert p.x <= last_x + 1e-9                        # never east
        last_x = p.x
        assert on_run_line(p)
    assert n * dt == pytest.approx(length / bm.PERSON_RUN_MPS, abs=2 * dt)
    assert total == pytest.approx(length)
    assert p.phase == "stopped" and not p.moving() and p.speed() == 0.0
    assert (p.x, p.y, p.z) == pytest.approx(bm.RUN_LINE[-1])
    assert p.s == pytest.approx(length)
    stopped_at = (p.x, p.y, p.z, p.face)
    assert p.step(100.0) == 0.0
    assert (p.x, p.y, p.z, p.face) == stopped_at and p.phase == "stopped"


def test_person_flee_from_stand_covers_the_run_line_at_run_pace():
    p = bm.PersonScript()
    p.start_flee()
    assert p.route[0] == bm.PACE_ROUTE[0]
    assert p.route[1:] == bm.flee_route_from(bm.PACE_ROUTE[0][0])
    assert bm.route_length(p.route) == pytest.approx(bm.route_length(bm.RUN_LINE), abs=0.2)


def test_person_flee_speed_equals_run_mps():
    p = bm.PersonScript(run_mps=3.0)
    p.start_flee()
    assert p.step(1.0) == pytest.approx(3.0)
    assert p.s == pytest.approx(3.0)
    assert p.step(2.0) == pytest.approx(6.0)
    assert p.s == pytest.approx(9.0)


@pytest.mark.parametrize("pause", [0.0, 4.0])
def test_x_never_increases_and_he_stays_on_the_line_in_every_phase(pause):
    p = bm.PersonScript(pause_s=pause)
    last_x = p.x
    for t in range(int(160.0 / 0.1)):
        if t == 100:
            p.start_stroll()
        if t == 1200:
            p.start_flee()
        p.step(0.1)
        assert p.x <= last_x + 1e-9, (t, p.phase)
        assert on_run_line(p), (t, p.phase, p.x, p.y)
        assert p.x >= bm.RUN_LINE[-1][0] - 1e-9
        last_x = p.x
    assert p.phase == "stopped"


@pytest.mark.parametrize("name, make", SCENARIOS)
def test_he_never_leaves_the_run_line_through_a_stroll_then_a_flee(name, make):
    p = make()
    for _x, _y, _z, _f, _ph in run_script(p, 20.0, dt=0.1):
        assert on_run_line(p)
    p.start_flee()
    xs = []
    for x, y, _z, _f, _ph in run_script(p, 40.0, dt=0.1):
        xs.append(x)
        assert min(dist_to_segment((x, y), a[:2], b[:2])
                   for a, b in zip(bm.RUN_LINE[:-1], bm.RUN_LINE[1:])) < 1e-6
    assert xs == sorted(xs, reverse=True)


@pytest.mark.parametrize("dt", [0.0, -0.1, -1.0, -1e9])
@pytest.mark.parametrize("phase", ["stand", "stroll", "pause", "flee"])
def test_step_with_zero_or_negative_dt_does_nothing(phase, dt):
    p = bm.PersonScript(walk_mps=1.0, pause_s=5.0)
    if phase in ("stroll", "pause"):
        p.start_stroll()
    elif phase == "flee":
        p.start_flee()
    p.step(8.0 if phase == "pause" else 1.0)
    before = (p.x, p.y, p.z, p.face, p.s, p.phase, p.rest_s)
    assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.face, p.s, p.phase, p.rest_s) == before


@pytest.mark.parametrize("dt", [1e3, 1e6, 1e9])
def test_a_single_huge_dt_on_a_standing_person_does_nothing(dt):
    p = bm.PersonScript()
    assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z, p.phase) == (*bm.PACE_ROUTE[0], "stand")


@pytest.mark.parametrize("pause", [0.0, 5.0, 1e9])
@pytest.mark.parametrize("dt", [1e3, 1e6, 1e9])
def test_huge_dt_values_keep_the_stroller_on_the_pace_route(dt, pause):
    p = bm.PersonScript(pause_s=pause)
    p.start_stroll()
    for _ in range(8):
        moved = p.step(dt)
        assert 0.0 <= moved <= BOUT_M + 1e-9      # one bout at most per step
        assert p.phase == "stroll"
        assert 0.0 <= p.s <= PACE_LEN
        assert on_run_line(p)
        assert bm.PACE_ROUTE[-1][0] - 1e-9 <= p.x <= bm.PERSON_START[0] + 1e-9
        assert math.degrees(p.face) == pytest.approx(172.0, abs=1.0)


@pytest.mark.parametrize("name, make", SCENARIOS)
@pytest.mark.parametrize("dt", [1e3, 1e6, 1e9])
def test_a_single_huge_dt_cannot_overshoot_the_flee_route(name, make, dt):
    p = make()
    p.start_flee()
    p.step(dt)
    assert p.phase == "stopped"
    assert (p.x, p.y, p.z) == pytest.approx(bm.RUN_LINE[-1])
    assert p.s == pytest.approx(bm.route_length(p.route))
    assert p.step(dt) == 0.0
    assert (p.x, p.y, p.z) == pytest.approx(bm.RUN_LINE[-1])


def test_start_stroll_twice_does_not_restart_and_he_ends_standing_in_the_stroll():
    p = bm.PersonScript(pause_s=2.0)
    p.start_stroll()
    p.step(3.0)
    state = (p.s, p.rest_s, p.phase, p.route)
    p.start_stroll()
    assert (p.s, p.rest_s, p.phase, p.route) == state
    p.step(100.0)
    p.step(1.0)                                            # in a pause now
    state = (p.s, p.rest_s, p.phase)
    p.start_stroll()
    assert (p.s, p.rest_s, p.phase) == state
    run_script(p, 300.0, dt=0.5)
    assert p.phase == "stroll"                             # never stops by himself
    assert p.s == pytest.approx(PACE_LEN)


@pytest.mark.parametrize("name, make", SCENARIOS)
def test_start_flee_twice_does_not_restart_the_run(name, make):
    p = make()
    p.start_flee()
    p.step(2.0)
    s, route, pos = p.s, p.route, (p.x, p.y)
    p.start_flee()
    assert (p.s, p.route, (p.x, p.y)) == (s, route, pos)


def test_start_stroll_after_flee_is_ignored():
    p = bm.PersonScript()
    p.start_flee()
    p.step(1.0)
    state = (p.x, p.y, p.s, p.phase, p.route)
    p.start_stroll()
    assert (p.x, p.y, p.s, p.phase, p.route) == state
    run_script(p, 200.0, dt=0.5)                           # run to the end: stopped
    p.start_stroll()
    assert p.phase == "stopped"
    p.start_flee()
    assert p.phase == "stopped"
    assert (p.x, p.y, p.z) == pytest.approx(bm.RUN_LINE[-1])


def test_start_stroll_after_a_flee_from_a_stroll_is_ignored_too():
    p = bm.PersonScript(walk_mps=1.0)
    p.start_stroll()
    p.step(3.0)
    p.start_flee()
    state = (p.x, p.y, p.s, p.phase, p.route)
    p.start_stroll()
    assert (p.x, p.y, p.s, p.phase, p.route) == state


def test_a_stroll_resumes_where_the_pause_left_it_not_from_the_start():
    p = person_at(10.0, pause_s=1.0)
    assert p.s == pytest.approx(10.0)
    x0 = p.x
    p.step(0.5)
    assert p.x < x0 and p.s > 10.0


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
    for phrase in ("launch", "take off", "search", "approach", "autopilot follows",
                   "person runs away", "fly back", "total: about"):
        assert phrase in text, phrase
    assert "%.0f m up" % bm.TRANSIT_ALT_M in text
    assert "%.0f m up" % bm.SEARCH_ALT_M in text
    assert len(text.splitlines()) == 8


def follow_row(text):
    return next(l for l in text.splitlines() if l.startswith("autopilot follows"))


def row_seconds(row):
    return float(row.rsplit("~", 1)[1].split()[0])


def test_plan_text_follows_row_gives_the_stand_stroll_and_time():
    row = follow_row(bm.plan_text(bm.STROLL_S))
    assert "person stands %.0f s, then strolls %.0f m in %.0f s" % (
        bm.FOLLOW_SETTLE_S, PACE_LEN, bm.STROLL_S) in row
    assert "laps" not in row
    assert row_seconds(row) == pytest.approx(bm.FOLLOW_SETTLE_S + bm.STROLL_S, abs=0.5)
    row0 = follow_row(bm.plan_text(0.0))
    assert row_seconds(row0) == pytest.approx(bm.FOLLOW_SETTLE_S, abs=0.5)
    assert row_seconds(row) - row_seconds(row0) == pytest.approx(bm.STROLL_S, abs=1.0)


def test_plan_text_run_row_uses_the_run_line_minus_the_pace_route():
    run = bm.route_length(bm.RUN_LINE) - bm.route_length(bm.PACE_ROUTE)
    row = next(l for l in bm.plan_text().splitlines() if l.startswith("person runs away"))
    assert "%.0f m straight on at %.1f m/s" % (run, bm.PERSON_RUN_MPS) in row
    assert row_seconds(row) == pytest.approx(run / bm.PERSON_RUN_MPS + bm.PURSUIT_SETTLE_S,
                                             abs=0.5)


def test_plan_text_changes_with_the_stroll_time():
    short, default, long = bm.plan_text(0.0), bm.plan_text(), bm.plan_text(600.0)
    assert bm.plan_text(bm.STROLL_S) == default
    assert len({short, default, long}) == 3
    assert "in 150 s" in follow_row(default)
    assert "in 600 s" in follow_row(long) and "in 0 s" in follow_row(short)

    def minutes(text):
        return int(re.search(r"about (\d+) minutes", text).group(1))
    assert minutes(short) < minutes(default) < minutes(long)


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
    assert capsys.readouterr().out.strip() == bm.plan_text(bm.STROLL_S)


@pytest.mark.parametrize("value", ["0", "600", "0.5", "42"])
def test_main_plan_passes_the_stroll_time_through(no_side_effects, capsys, value):
    assert bm.main(["--plan", "--stroll-s", value]) == 0
    assert capsys.readouterr().out.strip() == bm.plan_text(float(value))


@pytest.mark.parametrize("value", ["-1", "-0.001", "600.001", "1e9", "inf"])
def test_main_rejects_a_bad_stroll_time(no_side_effects, capsys, value):
    with pytest.raises(SystemExit) as exc:
        bm.main(["--plan", "--stroll-s", value])
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert "--stroll-s must be between 0 and 600" in captured.err
    assert captured.out == ""                         # nothing printed, nothing started


def test_main_rejects_nan_stroll_time(no_side_effects, capsys):
    with pytest.raises(SystemExit) as exc:
        bm.main(["--plan", "--stroll-s", "nan"])
    assert exc.value.code == 2
    assert capsys.readouterr().out == ""


def test_main_rejects_a_non_numeric_stroll_time(no_side_effects, capsys):
    with pytest.raises(SystemExit) as exc:
        bm.main(["--plan", "--stroll-s", "soon"])
    assert exc.value.code == 2
    assert "invalid float value" in capsys.readouterr().err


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
    assert top <= {"argparse", "copy", "importlib", "math", "os", "signal", "subprocess", "sys",
                   "threading", "time"}, top


def test_height_limits_are_ordered():
    assert (bm.MIN_ALT_M <= bm.HANDOVER_ALT_M < bm.LOW_LOOK_ALT_M < bm.SEARCH_ALT_M
            < bm.TRANSIT_ALT_M <= bm.MAX_ALT_M)


def test_every_speed_constant_is_within_the_limit():
    speeds = {n: v for n, v in vars(bm).items() if n.endswith("_SPEED_MPS")
              and n != "MAX_SPEED_MPS"}
    assert set(speeds) == {"TRANSIT_SPEED_MPS", "SEARCH_SPEED_MPS", "APPROACH_SPEED_MPS"}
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
