#!/usr/bin/python3
# System python on purpose (not `env python3`): rclpy, pymavlink and the gz-transport bindings
# live in system dist-packages, which an activated virtualenv cannot see.
"""Big Spring Park demo mission, SITL only. Everything is in this file.

    scripts/bigspring_mission.py [--headless] [--plan] [--stroll-s S] [--linger S]

Documented purpose (AGENTS.md, "Safety and hardware readiness"): this program starts the
simulator in the Big Spring Park world, then arms the drone, takes off, flies it, switches on
Movement's automatic follow, flies back, lands and shuts the simulator down. It also moves the
simulated person. It only runs against the simulator, on a command from a human or from the
sim-operator agent. Never run it against a real vehicle.

"Pilot" below is a scripted pilot: it flies the way a person would with QGroundControl (take
off, fly to a point, hold, land), only smoother. The mission, about 12 to 15 minutes of
simulated time:

   1. The drone starts on the street north of the lagoon (LAUNCH_XYZ); the person (POI)
      stands on the main lawn 132 m away (PERSON_START).
   2. Pilot arms, takes off to TRANSIT_ALT_M and flies over the trees to the lagoon.
   3. Pilot descends to SEARCH_ALT_M and flies a parallel-track search over the lagoon and the
      lawn's east edge (SEARCH_ROUTE), camera looking west across the lawn.
   4. When Perception sees the person and Tracking has a position (real detections, nothing is
      staged), pilot finishes the current track to the next gate and flies towards them.
   5. ENGAGE_DISTANCE_M from the person (by Tracking's own range) pilot holds, descends to
      HANDOVER_ALT_M so the person stays in frame, and switches on the Movement autopilot
      (altitude follow and the pursuit settings `handoff` uses, holding FOLLOW_DISTANCE_M).
   6. Autopilot closes in and follows while the person strolls west across the lawn, a few
      metres at a time (PACE_ROUTE, the first part of RUN_LINE).
   7. After --stroll-s the person runs away: straight on along RUN_LINE, off the lawn's west end.
   8. Autopilot pursues. The person stops at the end of the route; autopilot settles.
   9. Pilot takes the drone back (Movement off, PX4 in Hold), climbs to TRANSIT_ALT_M and flies
      back to the launch point.
  10. Pilot lands and disarms.
  11. End of mission: a MISSION COMPLETE / FAILED line, and the simulator is shut down.

Routes and obstacles. Every route below was checked against the park's meshes (1 m grid of the
highest surface, Worlds/my_map/meshes/Chunk_*.obj as placed by Worlds/my_world_levels.sdf):
  - transit and return at TRANSIT_ALT_M: at least 7 m above everything within 8 m of the line,
    from any point Movement may fly (within AUTOPILOT_CORRIDOR_M of the line from RETURN_HUB
    to the end of RUN_LINE) to RETURN_HUB, and from there to the launch point;
  - the search at SEARCH_ALT_M: at least 4.9 m above everything within 5 m of the tracks (the
    lagoon and the lawn's edge); the approach line along y = 29 and the last gate are clear
    down to LOW_LOOK_ALT_M with 4.8 m to spare;
  - the person's route (RUN_LINE): nothing taller than 1.2 m within 5 m, because Movement
    flies 2 m above the person's head, behind them on the same line.
The person only ever moves along one straight line, away from the drone. Movement flies forward
only while the person is in the centre of the image (it turns first), and Perception drops a
person who crosses the image quickly, so a person who walks or runs sideways is left behind.
The park's trees reach 13 m and the museum south-west of the lawn 22 m, so do not move a point
without checking it again. Nothing in this file senses an obstacle.

Safety, all enforced in code: every command is bounded (heights, leg length, speed, a fence
around the park, time limits). On any failure, Ctrl+C or timeout the autopilot is switched
off, the pilot climbs, flies home, lands and disarms, and the simulator is torn down. A second
Ctrl+C lands where it is. The MAVLink link is the local TCP bridge only (tcp:127.0.0.1:5760).

World frame: Gazebo's, x east, y north, metres. Local frame (what PX4 reports): north, east,
down from the launch point. Heights are above the launch point. Durations are simulated
seconds (the Gazebo clock) wherever the person or the autopilot is involved, so a simulator
running slower than real time stretches the mission without changing it.
"""

import argparse
import copy
import importlib.util
import math
import os
import signal
import subprocess
import sys
import threading
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = "/tmp/halo-bigspring"
FLY = os.path.join(REPO, "scripts", "fly")
SIM_LINKS = os.path.join(REPO, "scripts", "sim_links")
WALK_PERSON = os.path.join(REPO, "Perception", "scripts", "walk_person.py")
PURSUIT_PARAMS = os.path.join(REPO, "Movement", "config", "pursuit.yaml")
MISSION_PARAMS = os.path.join(LOG_DIR, "movement_params.yaml")   # written at the handover
MESH_PROBE = os.path.join(REPO, "Worlds", "my_map", "meshes", "Chunk_0_0.obj")

# ---- where things are (world metres; see "Routes and obstacles" before changing any) -----------
WORLD = "my_world_levels"
WORLDS_DIR = os.path.join(REPO, "Worlds")
LAUNCH_XYZ = (142.0, 107.0, -0.88)       # flat street north of the lagoon; z is the ground
SPAWN_CLEARANCE_M = 0.10                 # the drone is spawned this far above the ground
PERSON_START = (36.0, 29.0)              # main lawn
SEARCH_ENTRY = (124.0, 10.0)             # over the lagoon: descend here, start the search
# Parallel tracks, stepping west. Gates are where the pilot may leave the pattern to approach.
SEARCH_ROUTE = ((125.0, -40.0), (95.0, -40.0), (95.0, 50.0), (74.0, 50.0), (74.0, 29.0),
                (74.0, -25.0), (58.0, -12.0), (58.0, 29.0))
SEARCH_GATES = (4, 7)                    # indices into SEARCH_ROUTE, both on the approach line
APPROACH_Y = 29.0                        # the approach runs west along this line...
APPROACH_MIN_X = 54.0                    # ...and never further than this (18 m from the person)
RETURN_HUB = (58.0, 29.0)                # every return goes through here
FENCE_X = (-60.0, 180.0)                 # the vehicle must stay inside this box
FENCE_Y = (-55.0, 115.0)

# The person's route: (x, y, ground z), a point every 4 m along one straight line from
# PERSON_START, heading 172 deg (just north of west), away from the drone's approach.
# The map's ground is a double skin, 0.4 to 0.7 m apart; every z in this file is the upper one.
# A drone or person placed between the two is trapped under the upper skin.
RUN_LINE = (
    (36.0, 29.0, -1.02), (32.0, 29.6, -0.99), (28.1, 30.1, -0.97), (24.1, 30.7, -0.89),
    (20.2, 31.2, -0.96), (16.2, 31.8, -0.98), (12.2, 32.3, -0.95), (8.3, 32.9, -0.99),
    (4.3, 33.5, -1.02), (0.4, 34.0, -1.02), (-3.6, 34.6, -1.02), (-7.6, 35.1, -1.02),
    (-11.5, 35.7, -1.08), (-15.5, 36.2, -1.21), (-19.5, 36.8, -1.17), (-23.4, 37.4, -1.19),
    (-27.4, 37.9, -1.17), (-31.3, 38.5, -1.16), (-35.3, 39.0, -1.16), (-39.3, 39.6, -1.11),
    (-43.2, 40.1, -1.05))
PACE_ROUTE = RUN_LINE[:7]                # the stroll: its first 24 m
FLEE_ROUTE = RUN_LINE                    # the run: on to its end, from wherever he is
STROLL_BOUT_M = 8.0                      # he walks this far, then stands for a while

# ---- limits, every one enforced ---------------------------------------------------------------
TRANSIT_ALT_M = 20.0                     # above every tree in the park (13 m), for transit/return
SEARCH_ALT_M = 12.0
LOW_LOOK_ALT_M = 7.0                     # at the last gate, when the pattern found nothing
HANDOVER_ALT_M = 4.0                     # the height Movement follows at, so it need not descend
MAX_ALT_M = 22.0
MIN_ALT_M = 3.0
MAX_LEG_M = 160.0                        # one fly-to-point leg
MAX_SPEED_MPS = 6.0
TRANSIT_SPEED_MPS = 5.0
SEARCH_SPEED_MPS = 3.0
APPROACH_SPEED_MPS = 2.0
ARRIVE_M = 3.0                           # a leg is done this close to its end
PASS_M = 6.0                             # ...or this close when the next leg follows at once
# By Tracking's range. Not further out: Movement steers on Tracking's position, which was good
# to about a metre at 20 m in test flights and gets worse with range, and the pursuit settings
# cap the distance Movement acts on at 20 m.
ENGAGE_DISTANCE_M = 20.0
# Movement's hold distance for this mission, in place of its 6 m default. From 2 m above the
# person's head the camera (15 deg down, 45 deg tall) loses their feet inside about 5 m, sooner
# when the drone pitches up to brake, and Tracking drops a box cut by the image edge. At 10 m
# the person stays whole in the frame through the braking.
FOLLOW_DISTANCE_M = 10.0
# Movement calls the person lost after this long without a position, on the wall clock (800 ms
# by default). This simulator runs near half speed and Perception then delivers about 5 frames a
# wall-clock second, so two late frames looked like a lost person and the drone turned away to
# search. Movement still stops at the hold distance from the last position it was given.
TARGET_TIMEOUT_MS = 2000
# While Movement flies, the drone must stay this close to the line from RETURN_HUB to the end of
# RUN_LINE, or the pilot takes over. Trees start 9.7 m from that line; inside the corridor the
# climb to TRANSIT_ALT_M and the leg back to the hub clear everything within 8 m by 7 m.
AUTOPILOT_CORRIDOR_M = 8.0
PX4_TAKEOFF_ALT_M = 2.5                  # PX4's own MIS_TAKEOFF_ALT, put back after the takeoff
PERCEPTION_TIMING_S = 15.0               # Perception logs its frame rate this often
PERSON_WALK_MPS = 1.4
PERSON_RUN_MPS = 4.0                     # the autopilot trails a runner by about 10 m at this
PERSON_TICK_S = 1.0 / 30.0
PERSON_MAX_STEP_S = 0.2                  # a longer gap in the clock moves him this much at most

# ---- timing ------------------------------------------------------------------------------------
# Simulated seconds:
FOLLOW_SETTLE_S = 20.0                   # autopilot on, person still standing
STROLL_S = 150.0                         # person strolls, autopilot follows (--stroll-s)
PURSUIT_SETTLE_S = 30.0                  # person stopped at the end of the run
LOST_ABORT_S = 60.0                      # no Tracking message this long while the autopilot flies
AUTOPILOT_LIMIT_S = 900.0
CLOCK_STALL_S = 20.0                     # wall clock: the simulator's clock stood still this long
# Wall-clock seconds (the simulator can run well below real time):
WORLD_WAIT_S = 300.0
ARM_WAIT_S = 120.0
SETTLE_S = 8.0                           # position estimate steady this long before arming
SETTLE_DRIFT_M = 0.3
CLIMB_RETRY_S = 40.0                     # still on the ground this long after takeoff: ask again
POSITION_STALE_S = 5.0                   # no position from the autopilot this long: abort
CLIMB_WAIT_S = 240.0
LEG_WAIT_S = 600.0
STALL_S = 90.0                           # without 0.5 m of progress on a leg: abort
STOP_WAIT_S = 40.0
LAND_WAIT_S = 300.0
SCAN_WAIT_S = 60.0                       # at the last gate, wait this long for a detection
REDETECT_WAIT_S = 60.0                   # after the descent, wait for Perception and Tracking
MISSION_LIMIT_S = 3600.0
HEARTBEAT_PERIOD_S = 1.0
ACK_TIMEOUT_S = 5.0
STATUS_PERIOD_S = 15.0

SEEN_CONFIDENCE = 0.5
SEEN_COUNT = 3                           # detections in SEEN_WINDOW_S that count as "seen"
SEEN_WINDOW_S = 2.0
TRACKING_FRESH_S = 2.0
RANGE_TOL_FRACTION = 0.5                 # Tracking's range may be this fraction off the map's...
RANGE_TOL_MIN_M = 8.0                    # ...but is never held tighter than this
FOLLOW_OK_M = 15.0                       # "followed": this close to the strolling person...
FOLLOW_OK_S = 10.0                       # ...for this long
PURSUIT_OK_M = 18.0                      # "pursued": this close when the pursuit ends

ENDPOINT = ("127.0.0.1", 5760)           # the local MAVLink TCP bridge; nothing else is ever used
GCS_SYSTEM_ID, GCS_COMPONENT_ID = 255, 190
EARTH_RADIUS_M = 6378137.0
LEFTOVER = (r"px4|gz sim|MicroXRCE|parameter_bridge|ros2 launch|yolo_person|detection_overlay|"
            r"tracking_node|geolocation_node|movement_node|ui_bridge|debug_view")
PX4_MAIN_MODES = {1: "Manual", 2: "Altitude", 3: "Position", 5: "Acro", 6: "Offboard",
                  7: "Stabilized"}
PX4_AUTO_MODES = {1: "Ready", 2: "Takeoff", 3: "Hold", 4: "Mission", 5: "Return", 6: "Land"}


# ================================================================================================
# Pure functions and classes (unit-tested: no simulator, ROS or MAVLink needed)
# ================================================================================================

def world_to_ne(xy, launch_xy=LAUNCH_XYZ):
    """World (x east, y north) -> the drone's local (north, east) from the launch point."""
    return (xy[1] - launch_xy[1], xy[0] - launch_xy[0])


def ne_to_world(ne, launch_xy=LAUNCH_XYZ):
    return (launch_xy[0] + ne[1], launch_xy[1] + ne[0])


def heading_rad(from_xy, to_xy):
    """Compass heading (rad, 0 = north, clockwise positive, as PX4 yaw) from one world point to
    another."""
    return math.atan2(to_xy[0] - from_xy[0], to_xy[1] - from_xy[1])


HEADING_WEST_RAD = -math.pi / 2


def offset_latlon(lat_deg, lon_deg, north_m, east_m):
    """Latitude and longitude (deg) of the point north_m / east_m away (flat earth)."""
    return (lat_deg + math.degrees(north_m / EARTH_RADIUS_M),
            lon_deg + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))))


def inside_fence(xy):
    return FENCE_X[0] <= xy[0] <= FENCE_X[1] and FENCE_Y[0] <= xy[1] <= FENCE_Y[1]


def check_leg(from_xy, to_xy, height_m, speed_mps):
    """Raise ValueError unless a fly-to-point leg is inside the limits."""
    values = (*from_xy, *to_xy, height_m, speed_mps)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("leg values must be finite")
    if not inside_fence(to_xy):
        raise ValueError("leg ends outside the fence: x=%.1f y=%.1f" % tuple(to_xy))
    if math.dist(from_xy, to_xy) > MAX_LEG_M:
        raise ValueError("leg longer than %.0f m" % MAX_LEG_M)
    if not 0.0 < speed_mps <= MAX_SPEED_MPS:
        raise ValueError("speed must be in (0, %.0f] m/s" % MAX_SPEED_MPS)
    if not MIN_ALT_M <= height_m <= MAX_ALT_M:
        raise ValueError("height must be in [%.0f, %.0f] m" % (MIN_ALT_M, MAX_ALT_M))


def corridor_offset_m(xy):
    """Distance (m) from xy to the line Movement flies along: RETURN_HUB to the end of RUN_LINE."""
    ax, ay = RETURN_HUB
    bx, by = RUN_LINE[-1][:2]
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((xy[0] - ax) * dx + (xy[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.dist(xy, (ax + t * dx, ay + t * dy))


def route_length(points):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(points[:-1], points[1:]))


def point_on_route(points, s):
    """(x, y, z, facing) at distance s along a route of (x, y, z) points; clamped to its ends.
    facing is the direction of travel (rad, 0 = +x, counter-clockwise), as the actor wants it."""
    if len(points) < 2:
        raise ValueError("a route needs two points")
    s = max(0.0, s)
    for a, b in zip(points[:-1], points[1:]):
        seg = math.dist(a[:2], b[:2])
        if s <= seg or b is points[-1]:
            f = min(1.0, s / seg) if seg > 0 else 1.0
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                    a[2] + f * (b[2] - a[2]), math.atan2(b[1] - a[1], b[0] - a[0]))
        s -= seg
    raise AssertionError("unreachable")


def flee_route_from(x):
    """FLEE_ROUTE for a person standing on RUN_LINE at world x: its points west of him, so he
    never runs east (towards the drone) first. Always at least its last point."""
    first = 0
    while first < len(FLEE_ROUTE) - 1 and FLEE_ROUTE[first][0] >= x - 0.5:
        first += 1
    return FLEE_ROUTE[first:]


def stroll_bouts():
    """(number of bouts, length of each in m): PACE_ROUTE in equal parts near STROLL_BOUT_M."""
    length = route_length(PACE_ROUTE)
    count = max(1, round(length / STROLL_BOUT_M))
    return count, length / count


def stroll_pause_s(stroll_s, walk_mps=PERSON_WALK_MPS):
    """How long he stands after each bout so the stroll along PACE_ROUTE fills stroll_s."""
    return max(0.0, (stroll_s - route_length(PACE_ROUTE) / walk_mps) / stroll_bouts()[0])


class PersonScript:
    """Where the person is and what he is doing, advanced by step(dt). Pure.

    stand -> stroll (PACE_ROUTE at walking pace, standing pause_s after every STROLL_BOUT_M)
    -> flee (the rest of RUN_LINE at running pace) -> stopped. He never leaves RUN_LINE and
    never turns round.
    """

    def __init__(self, walk_mps=PERSON_WALK_MPS, run_mps=PERSON_RUN_MPS, pause_s=0.0):
        self.walk_mps, self.run_mps, self.pause_s = walk_mps, run_mps, pause_s
        self.phase = "stand"
        self.x, self.y, self.z = PACE_ROUTE[0]
        self.face = 0.0                    # looking east, at the lagoon the drone searches over
        self.route, self.s = None, 0.0
        self.rest_s = 0.0                  # standing this much longer before the next bout

    def start_stroll(self):
        if self.phase == "stand":
            self.phase, self.route, self.s, self.rest_s = "stroll", PACE_ROUTE, 0.0, 0.0

    def start_flee(self):
        if self.phase in ("stand", "stroll"):
            route = flee_route_from(self.x)
            self.route = ((self.x, self.y, self.z),) + tuple(route)
            self.phase, self.s = "flee", 0.0

    def moving(self):
        return self.phase in ("stroll", "flee")

    def speed(self):
        return {"stroll": self.walk_mps, "flee": self.run_mps}.get(self.phase, 0.0)

    def step(self, dt):
        """Advance dt seconds; returns the distance moved (for the walk/run animation)."""
        if not self.moving() or dt <= 0.0:
            return 0.0
        length = route_length(self.route)
        before = self.s
        if self.phase == "stroll":
            if self.rest_s > 0.0 or self.s >= length:
                self.rest_s = max(0.0, self.rest_s - dt)
                return 0.0
            count, bout_m = stroll_bouts()
            done = min(count - 1, math.floor(self.s / bout_m + 1e-9))
            bout_end = length if done == count - 1 else (done + 1) * bout_m
            self.s = min(bout_end, self.s + self.speed() * dt)
            if self.s >= bout_end:
                self.rest_s = self.pause_s
            self.x, self.y, self.z, self.face = point_on_route(self.route, self.s)
        else:
            self.s = min(length, self.s + self.speed() * dt)
            self.x, self.y, self.z, self.face = point_on_route(self.route, self.s)
            if self.s >= length:
                self.phase = "stopped"
        return self.s - before


def follow_params(base):
    """Movement's parameters for this mission: the pursuit settings (the parsed pursuit.yaml)
    with the hold distance and the lost-target timeout of this mission. Does not change
    `base`."""
    out = copy.deepcopy(base)
    out.setdefault("/**", {}).setdefault("ros__parameters", {}).update(
        safe_distance_m=FOLLOW_DISTANCE_M, target_timeout_ms=TARGET_TIMEOUT_MS)
    return out


def seen_enough(times, now, count=SEEN_COUNT, window_s=SEEN_WINDOW_S):
    """True when at least `count` detections arrived within the last `window_s` seconds."""
    return sum(1 for t in times if now - t <= window_s) >= count


def range_ok(measured_m, true_m):
    """Tracking's range to the person against the map's."""
    return abs(measured_m - true_m) <= max(RANGE_TOL_MIN_M, RANGE_TOL_FRACTION * true_m)


def latlon_range_m(a, b):
    """Horizontal distance (m) between two (lat deg, lon deg, ...) positions."""
    dn = math.radians(b[0] - a[0]) * EARTH_RADIUS_M
    de = math.radians(b[1] - a[1]) * EARTH_RADIUS_M * math.cos(math.radians(a[0]))
    return math.hypot(dn, de)


def px4_mode_name(custom_mode):
    """Human name of a PX4 HEARTBEAT custom_mode (Hold, Offboard, Return, ...)."""
    main = (int(custom_mode) >> 16) & 0xFF
    sub = (int(custom_mode) >> 24) & 0xFF
    if main == 4:
        return PX4_AUTO_MODES.get(sub, "Auto(%d)" % sub)
    return PX4_MAIN_MODES.get(main, "Unknown(%d)" % main)


def model_pose():
    """PX4_GZ_MODEL_POSE: the drone on the ground at the launch point, nose to the lagoon."""
    yaw = math.atan2(SEARCH_ENTRY[1] - LAUNCH_XYZ[1], SEARCH_ENTRY[0] - LAUNCH_XYZ[0])
    return "%.3f,%.3f,%.3f,0,0,%.5f" % (LAUNCH_XYZ[0], LAUNCH_XYZ[1],
                                         LAUNCH_XYZ[2] + SPAWN_CLEARANCE_M, yaw)


def plan_text(stroll_s=STROLL_S):
    """The mission plan as text, with distances and rough times (--plan)."""
    search = (SEARCH_ENTRY,) + SEARCH_ROUTE
    transit = math.dist(LAUNCH_XYZ[:2], SEARCH_ENTRY)
    back = math.dist(FLEE_ROUTE[-1][:2], RETURN_HUB) + math.dist(RETURN_HUB, LAUNCH_XYZ[:2])
    flee = route_length(FLEE_ROUTE)
    flee -= route_length(PACE_ROUTE)
    rows = [
        ("launch", "x=%.0f y=%.0f, person at x=%.0f y=%.0f, %.0f m apart"
         % (*LAUNCH_XYZ[:2], *PERSON_START, math.dist(LAUNCH_XYZ[:2], PERSON_START)), 60),
        ("take off, transit", "%.0f m up, %.0f m to the lagoon at %.0f m/s"
         % (TRANSIT_ALT_M, transit, TRANSIT_SPEED_MPS), 30 + transit / TRANSIT_SPEED_MPS),
        ("search", "%d tracks, up to %.0f m at %.0f m/s, %.0f m up"
         % (len(SEARCH_ROUTE), route_length(search), SEARCH_SPEED_MPS, SEARCH_ALT_M),
         route_length(search) / SEARCH_SPEED_MPS + 20),
        ("approach, hand over", "to %.0f m from the person, down to %.0f m"
         % (ENGAGE_DISTANCE_M, HANDOVER_ALT_M), 60),
        ("autopilot follows", "person stands %.0f s, then strolls %.0f m in %.0f s"
         % (FOLLOW_SETTLE_S, route_length(PACE_ROUTE), stroll_s), FOLLOW_SETTLE_S + stroll_s),
        ("person runs away", "%.0f m straight on at %.1f m/s, autopilot pursues, settles %.0f s"
         % (flee, PERSON_RUN_MPS, PURSUIT_SETTLE_S), flee / PERSON_RUN_MPS + PURSUIT_SETTLE_S),
        ("fly back, land", "%.0f m at %.0f m/s, %.0f m up" % (back, TRANSIT_SPEED_MPS,
                                                               TRANSIT_ALT_M),
         back / TRANSIT_SPEED_MPS + 80),
    ]
    lines = ["%-22s %-62s ~%3.0f s" % (name, what, secs) for name, what, secs in rows]
    total = sum(r[2] for r in rows)
    lines.append("total: about %.0f minutes of simulated time (a slow search adds to it)"
                 % (total / 60.0))
    return "\n".join(lines)


# ================================================================================================
# The simulator and its services (processes, each in its own session)
# ================================================================================================

procs = {}


def say(message, who="pilot"):
    print("[%s] %s: %s" % (time.strftime("%H:%M:%S"), who, message), flush=True)


def start(name, cmd, env=None):
    os.makedirs(LOG_DIR, exist_ok=True)
    full_env = dict(os.environ)
    full_env.update(env or {})
    log = open(os.path.join(LOG_DIR, name + ".log"), "w")
    procs[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=full_env,
                                   stdin=subprocess.DEVNULL, start_new_session=True)
    return procs[name]


def stop(name, grace_s=10.0, first=signal.SIGTERM):
    """Stop a started program and its children. It stays in `procs` until it is gone, so an
    interrupt in here leaves it for tear_down."""
    proc = procs.get(name)
    if proc is None:
        return
    _stop_group(proc, grace_s, first)
    procs.pop(name, None)


def _stop_group(proc, grace_s, first):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, first)
            proc.wait(timeout=grace_s)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            pass
    for sig in (signal.SIGTERM, signal.SIGKILL):
        deadline = time.monotonic() + grace_s / 2      # a launcher can exit before its nodes do
        while time.monotonic() < deadline:
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.2)
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return


def run(cmd, timeout=30.0):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return out.returncode, (out.stdout + out.stderr).strip()
    except subprocess.TimeoutExpired:
        return 124, "timed out"


def leftovers():
    me = {os.getpid(), os.getppid()}
    _, out = run(["pgrep", "-af", LEFTOVER], timeout=10.0)
    return [line for line in out.splitlines()
            if line and int(line.split()[0]) not in me and "bigspring_mission" not in line
            and "pgrep" not in line]


def world_up():
    rc, out = run(["gz", "service", "-l"], timeout=10.0)
    return rc == 0 and ("/world/%s/create" % WORLD) in out.split()


def bring_up(gui):
    say("starting the simulator (%s) in Big Spring Park, drone at x=%.0f y=%.0f"
        % ("with the Gazebo window" if gui else "headless", *LAUNCH_XYZ[:2]))
    env = {"PX4_GZ_WORLDS": WORLDS_DIR, "PX4_GZ_WORLD": WORLD,
           "PX4_GZ_MODEL_POSE": model_pose(), "HALO_SIM_WAIT_S": str(int(WORLD_WAIT_S))}
    # -d: PX4 daemon mode (no interactive console, which otherwise spins on a closed stdin)
    if gui:
        start("fly", ["vglrun", "-d", "egl", FLY, "-d"],
              dict(env, DISPLAY=os.environ.get("DISPLAY", ":0"), VGL_DISPLAY="egl"))
    else:
        start("fly", [FLY, "-d"], dict(env, HEADLESS="1"))
    deadline = time.monotonic() + WORLD_WAIT_S
    while time.monotonic() < deadline and not world_up():
        if procs["fly"].poll() is not None:
            raise RuntimeError("the simulator exited early, see %s/fly.log" % LOG_DIR)
        time.sleep(3.0)
    if not world_up():
        raise RuntimeError("no %s world after %.0f s, see %s/fly.log"
                           % (WORLD, WORLD_WAIT_S, LOG_DIR))
    say("world is up")
    start("sim_links", [SIM_LINKS])
    start("geolocation", ["ros2", "launch", "geolocation", "geolocation.launch.py"])
    # the same arguments as the `tracking` alias: sim clock, camera mounted 15 deg down
    start("tracking", ["ros2", "launch", "tracking", "tracking.launch.py", "use_sim_time:=true",
                       "camera_pitch_deg:=-15.0"])
    start("perception", ["ros2", "launch", "perception", "perception.launch.py",
                         "timing_report_s:=%.0f" % PERCEPTION_TIMING_S]
          + (["overlay:=true"] if gui else []))
    start("ui", ["ros2", "launch", "ui", "ui.launch.py"])
    if gui:   # the camera as Perception sees it, with the detected box drawn on it
        start("perception_view", ["ros2", "run", "perception", "debug_view"],
              {"DISPLAY": os.environ.get("DISPLAY", ":0")})


def tear_down():
    say("shutting the simulator down")
    for name in ("movement", "perception_view", "ui", "tracking", "geolocation", "perception",
                 "sim_links", "fly"):
        stop(name)
    run(["ros2", "daemon", "stop"], timeout=15.0)
    time.sleep(2.0)
    left = leftovers()
    say("nothing left running" if not left else "LEFT RUNNING: " + "; ".join(l[:70] for l in left))
    return not left


# ================================================================================================
# The person: the animated actor from Perception/scripts/walk_person.py, driven by PersonScript
# ================================================================================================

class Person:
    """Spawns the animated person and moves him from a thread, on the simulator's clock."""

    def __init__(self, stroll_s=STROLL_S):
        spec = importlib.util.spec_from_file_location("walk_person", WALK_PERSON)
        self.wp = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.wp)
        self.script = PersonScript(pause_s=stroll_pause_s(stroll_s))
        self.lock = threading.Lock()
        self.sim_s = None                  # the simulator's clock, seconds
        self.running = False
        self.anim, self.anim_t = "idle", 0.0
        self._stop = threading.Event()
        self._thread = None

    def spawn(self):
        wp = self.wp
        try:
            self.meta = wp.load_meta()
            wp.ensure_plugin()
            self.link = wp.Link()
            if self.link.node is None:
                raise RuntimeError("the gz-transport Python bindings are missing")
            if self.link.existing() is None:
                wp.spawn(WORLD, self.meta, *PERSON_START)
        except SystemExit as err:          # walk_person reports its failures with sys.exit
            raise RuntimeError("could not spawn the person: %s" % err)
        from gz.msgs10.clock_pb2 import Clock
        self.link.node.subscribe(Clock, "/world/%s/clock" % WORLD, self._on_clock)
        self.anims = self.meta["animations"]
        if "idle" not in self.anims:
            self.anim = "walk"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        say("spawned on the lawn at x=%.0f y=%.0f" % PERSON_START, "person")

    def _on_clock(self, msg):
        self.sim_s = msg.sim.sec + msg.sim.nsec * 1e-9

    def now(self):
        """Simulated seconds; wall-clock seconds until the simulator's clock arrives."""
        return self.sim_s if self.sim_s is not None else time.monotonic()

    def _set_anim(self, name):
        if name not in self.anims or name == self.anim:
            return
        old_len = self.anims[self.anim]["length_s"] or 1.0
        new_len = self.anims[name]["length_s"] or 1.0
        moving = {"walk", "run"}           # walk <-> run keep their place in the stride
        self.anim_t = (self.anim_t / old_len) * new_len if {name, self.anim} <= moving else 0.0
        self.anim = name

    def _run(self):
        last = self.now()
        while not self._stop.is_set():
            now = self.now()
            dt = min(PERSON_MAX_STEP_S, max(0.0, now - last))
            last = now
            with self.lock:
                moved = self.script.step(dt)
                phase = self.script.phase
                started_running = phase == "flee" and not self.running
                self.running = phase == "flee"
                x, y, z, face = self.script.x, self.script.y, self.script.z, self.script.face
            if started_running:
                say("RUNNING AWAY", "person")
            if phase == "flee":
                self._set_anim("run")
            elif phase == "stroll" and moved > 0.0:
                self._set_anim("walk")
            else:
                self._set_anim("idle")
            natural = self.anims[self.anim].get("ground_speed_mps") or 0.0
            # walk/run advance by distance at the clip's own speed, so his feet don't slide
            self.anim_t += moved / natural if natural > 0 and moved > 0 else dt
            length = self.anims[self.anim]["length_s"]
            if length > 0:
                self.anim_t %= length
            hx, hy, up, q = self.wp.actor_pose(self.anims, self.meta.get("root_height_m", 1.0),
                                               self.anim, self.anim_t, x, y, face)
            self.link.send(hx, hy, up + z, face, q, self.anim, self.anim_t)
            time.sleep(PERSON_TICK_S)

    def xy(self):
        with self.lock:
            return (self.script.x, self.script.y)

    def phase(self):
        with self.lock:
            return self.script.phase

    def start_stroll(self):
        with self.lock:
            self.script.start_stroll()
        say("strolling west across the lawn", "person")

    def start_flee(self):
        with self.lock:
            self.script.start_flee()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


# ================================================================================================
# The pilot: a MAVLink ground station (the local TCP bridge) plus the ROS topics it watches
# ================================================================================================

class Pilot:
    """Flies the vehicle like QGroundControl would: arm, takeoff, fly-to-point, hold, land.

    Single threaded: pump() sends the ground-station heartbeat PX4 needs, drains incoming
    MAVLink, and spins the ROS subscriptions, so every wait loop must call it.
    """

    def __init__(self):
        from pymavlink import mavutil
        self.mav = mavutil
        self.cmd = mavutil.mavlink
        self.link = None           # opened by connect(), once the simulator is up
        self.last_beat = 0.0
        self.armed, self.mode = False, "?"
        self.local = None          # (north, east, down, vn, ve, vd)
        self.local_at = 0.0        # monotonic arrival time of the last local position
        self.global_pos = None     # (lat deg, lon deg, alt AMSL m)
        self.home_amsl = None      # AMSL altitude of the launch point
        self.acks = {}
        self.detections = []       # monotonic arrival times of confident detections
        self.last_confidence = 0.0
        self.geo = None            # (lat, lon, alt) of the drone from Geolocation
        self.tracking = None       # (lat, lon, alt) of the person from Tracking
        self.tracking_at = 0.0     # monotonic arrival time of the last Tracking message
        self.heard = {"detections": 0, "tracking": 0, "geolocation": 0}
        self.confidences = []      # of the detections since the last heard_rates()
        self.box_heights = []      # px, same
        self.tracking_gap_s = 0.0  # longest wall-clock gap between Tracking messages
        self.node = None
        self.land_now = False      # set by a second Ctrl+C

    # -- ROS side -----------------------------------------------------------------------------
    def open_ros(self):
        import rclpy
        from geolocation_msgs.msg import GeolocationState
        from perception_msgs.msg import Detection
        from rclpy.qos import qos_profile_sensor_data
        from tracking_msgs.msg import TrackingState
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("bigspring_mission")
        qos = qos_profile_sensor_data   # best effort: matches any publisher

        def on_detection(msg):
            self.heard["detections"] += 1
            self.confidences.append(msg.confidence)
            self.box_heights.append(msg.y_max - msg.y_min)
            if msg.confidence >= SEEN_CONFIDENCE:
                self.detections = (self.detections + [time.monotonic()])[-30:]
                self.last_confidence = msg.confidence

        def on_tracking(msg):
            now = time.monotonic()
            if self.heard["tracking"]:
                self.tracking_gap_s = max(self.tracking_gap_s, now - self.tracking_at)
            self.heard["tracking"] += 1
            self.tracking = (msg.latitude_deg, msg.longitude_deg, msg.altitude_m)
            self.tracking_at = now

        def on_geolocation(msg):
            self.heard["geolocation"] += 1
            self.geo = (msg.latitude_deg, msg.longitude_deg, msg.altitude_m)

        self.node.create_subscription(Detection, "/perception/detection", on_detection, qos)
        self.node.create_subscription(
            GeolocationState, "/geolocation/position", on_geolocation, qos)
        self.node.create_subscription(TrackingState, "/tracking/position", on_tracking, qos)

    def close(self):
        try:
            if self.node is not None:
                self.node.destroy_node()
                self.rclpy.shutdown()
        except Exception:   # noqa: BLE001 - shutting down anyway
            pass

    # -- the main loop body -------------------------------------------------------------------
    def pump(self):
        now = time.monotonic()
        if now - self.last_beat >= HEARTBEAT_PERIOD_S:
            self.link.mav.heartbeat_send(self.cmd.MAV_TYPE_GCS, self.cmd.MAV_AUTOPILOT_INVALID,
                                         0, 0, 0)
            self.last_beat = now
        while True:
            msg = self.link.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "LOCAL_POSITION_NED":
                self.local = (msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
                self.local_at = time.monotonic()
            elif kind == "GLOBAL_POSITION_INT":
                self.global_pos = (msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0)
            elif kind == "COMMAND_ACK":
                self.acks[msg.command] = msg.result
            elif kind == "HEARTBEAT" and msg.autopilot == self.cmd.MAV_AUTOPILOT_PX4:
                # only the autopilot's own heartbeat: relayed GCS heartbeats read "disarmed"
                self.armed = bool(msg.base_mode & self.cmd.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = px4_mode_name(msg.custom_mode)
        if self.node is not None:
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
        time.sleep(0.05)

    def wait_until(self, predicate, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pump()
            if predicate():
                return True
        return False

    def connect(self):
        say("connecting to the autopilot on tcp:%s:%d" % ENDPOINT)
        self.link = self.mav.mavlink_connection("tcp:%s:%d" % ENDPOINT,
                                                source_system=GCS_SYSTEM_ID,
                                                source_component=GCS_COMPONENT_ID)
        if self.link.wait_heartbeat(timeout=60) is None:
            raise RuntimeError("no heartbeat from PX4 (is the simulator up?)")
        return self.wait_until(lambda: self.local and self.global_pos and self.mode != "?", 60.0)

    # -- state --------------------------------------------------------------------------------
    def xy(self):
        """World position, from PX4's local position."""
        return ne_to_world((self.local[0], self.local[1]))

    def height_m(self):
        return -self.local[2]

    def speed_mps(self):
        return math.hypot(self.local[3], self.local[4])

    def sees_person(self):
        return seen_enough(self.detections, time.monotonic())

    def tracking_fresh(self):
        return time.monotonic() - self.tracking_at <= TRACKING_FRESH_S

    def heard_rates(self, wall_s):
        """Messages per wall-clock second since the last call, as text, and the longest gap
        between Tracking messages in that time. Resets the counts."""
        now = time.monotonic()
        gap = max(self.tracking_gap_s, min(wall_s, now - self.tracking_at))
        text = ("Perception %.1f/s, Tracking %.1f/s (longest gap %.1f s), Geolocation %.1f/s"
                % (self.heard["detections"] / wall_s, self.heard["tracking"] / wall_s, gap,
                   self.heard["geolocation"] / wall_s))
        if self.confidences:
            text += ("; confidence %.2f to %.2f, person %.0f px tall"
                     % (min(self.confidences), max(self.confidences),
                        sorted(self.box_heights)[len(self.box_heights) // 2]))
        self.heard = dict.fromkeys(self.heard, 0)
        self.confidences, self.box_heights = [], []
        self.tracking_gap_s = 0.0
        return text

    def tracking_range_m(self):
        """Tracking's distance from the drone to the person, or None."""
        if not self.geo or not self.tracking or not self.tracking_fresh():
            return None
        return latlon_range_m(self.geo, self.tracking)

    # -- commands -----------------------------------------------------------------------------
    def command(self, command, *params, timeout_s=ACK_TIMEOUT_S):
        self.acks.pop(command, None)
        self.link.mav.command_long_send(self.link.target_system, self.link.target_component,
                                        command, 0, *(list(params) + [0] * (7 - len(params))))
        self.wait_until(lambda: command in self.acks, timeout_s)
        return self.acks.get(command) == self.cmd.MAV_RESULT_ACCEPTED

    def position_fresh(self):
        return time.monotonic() - self.local_at <= POSITION_STALE_S

    def settle(self):
        """Wait until the position estimate has stopped moving (the vehicle is on the ground),
        so the launch point and its altitude are right. False when it never settles."""
        deadline = time.monotonic() + ARM_WAIT_S
        while time.monotonic() < deadline:
            ref = (*self.local[:3], self.global_pos[2])
            steady = self.wait_until(
                lambda: math.dist(ref[:3], self.local[:3]) > SETTLE_DRIFT_M
                or abs(ref[3] - self.global_pos[2]) > SETTLE_DRIFT_M, SETTLE_S)
            if not steady and self.position_fresh():
                return True
        return False

    def arm(self):
        """PX4 refuses until its sensors and position estimate are ready, so retry."""
        self.home_amsl = self.global_pos[2]
        return self.wait_until(lambda: self.command(self.cmd.MAV_CMD_COMPONENT_ARM_DISARM, 1) and
                               self.wait_until(lambda: self.armed, 5.0), ARM_WAIT_S)

    def takeoff(self, height_m):
        if not MIN_ALT_M <= height_m <= MAX_ALT_M:
            raise ValueError("takeoff height outside [%.0f, %.0f] m" % (MIN_ALT_M, MAX_ALT_M))
        # PX4 takes the height from MIS_TAKEOFF_ALT (above the takeoff point); the command's own
        # altitude is AMSL, so leave it NaN.
        self.link.param_set_send("MIS_TAKEOFF_ALT", height_m)
        nan = float("nan")
        return self.command(self.cmd.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, nan, nan, nan, nan)

    def restore_takeoff_height(self):
        """Put PX4's takeoff height back, so a later takeoff from QGroundControl is not 20 m."""
        if self.link is not None:
            self.link.param_set_send("MIS_TAKEOFF_ALT", PX4_TAKEOFF_ALT_M)

    def reposition(self, lat, lon, alt_amsl, speed_mps, yaw_rad):
        """PX4's "go to location": fly there at speed_mps, then hold (MAV_CMD_DO_REPOSITION)."""
        command = self.cmd.MAV_CMD_DO_REPOSITION
        self.acks.pop(command, None)
        # COMMAND_INT keeps latitude and longitude as 1e7-scaled integers, so no float32 rounding.
        self.link.mav.command_int_send(
            self.link.target_system, self.link.target_component, self.cmd.MAV_FRAME_GLOBAL,
            command, 0, 0, speed_mps, self.cmd.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0,
            yaw_rad, int(round(lat * 1e7)), int(round(lon * 1e7)), alt_amsl)
        self.wait_until(lambda: command in self.acks, ACK_TIMEOUT_S)
        return self.acks.get(command) == self.cmd.MAV_RESULT_ACCEPTED

    def goto(self, to_xy, height_m, speed_mps, yaw_rad=None):
        """One bounded fly-to-point: world point to_xy at height_m above the launch point.
        yaw_rad None faces the direction of travel."""
        here = self.xy()
        check_leg(here, to_xy, height_m, speed_mps)
        if yaw_rad is None:
            yaw_rad = heading_rad(here, to_xy) if math.dist(here, to_xy) > 1.0 else float("nan")
        lat, lon, _ = self.global_pos
        lat, lon = offset_latlon(lat, lon, to_xy[1] - here[1], to_xy[0] - here[0])
        if not self.reposition(lat, lon, self.home_amsl + height_m, speed_mps, yaw_rad):
            raise RuntimeError("the autopilot refused a fly-to-point command")

    def fly_to(self, to_xy, height_m, speed_mps, yaw_rad=None, arrive_m=ARRIVE_M, watch=None):
        """goto() and wait until arrive_m from the point (and at the height). watch(), called in
        the loop, may return True to stop waiting early. Returns True when it arrived."""
        self.goto(to_xy, height_m, speed_mps, yaw_rad)
        started = progress_at = time.monotonic()
        best = float("inf")
        while True:
            self.pump()
            if self.land_now:
                raise KeyboardInterrupt()
            if watch is not None and watch():
                return False
            left = math.dist(self.xy(), to_xy) + abs(self.height_m() - height_m)
            if math.dist(self.xy(), to_xy) <= arrive_m and abs(self.height_m() - height_m) <= 1.5:
                return True
            now = time.monotonic()
            if left < best - 0.5:
                best, progress_at = left, now
            elif now - progress_at > STALL_S:
                raise RuntimeError("no progress for %.0f s on a leg" % STALL_S)
            if now - started > LEG_WAIT_S:
                raise RuntimeError("a leg took more than %.0f s" % LEG_WAIT_S)
            if not self.position_fresh():
                raise RuntimeError("no position from the autopilot for %.0f s"
                                   % POSITION_STALE_S)
            if not inside_fence(self.xy()) or self.height_m() > MAX_ALT_M + 2.0:
                raise RuntimeError("outside the fence at x=%.0f y=%.0f, %.0f m up"
                                   % (*self.xy(), self.height_m()))

    def hold(self):
        """Stop where it is: go to the current position."""
        if self.global_pos is None:
            return False
        lat, lon, alt = self.global_pos
        ok = self.reposition(lat, lon, alt, -1.0, float("nan"))
        self.wait_until(lambda: self.speed_mps() < 0.5, STOP_WAIT_S)
        return ok

    def land(self):
        ok = self.command(self.cmd.MAV_CMD_NAV_LAND)
        # PX4 disarms itself once it detects the landing; the local height can sit a little off 0
        self.wait_until(lambda: not self.armed, LAND_WAIT_S)
        if self.armed:
            self.command(self.cmd.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            self.wait_until(lambda: not self.armed, 15.0)
        return ok and not self.armed


# ================================================================================================
# The mission
# ================================================================================================

def fly_search(pilot):
    """Fly the search pattern until the person is found and a gate is reached. Returns the
    number of waypoints flown. The vehicle is at a gate, on the approach line, when it returns."""
    found_at = None

    def found():
        return pilot.sees_person() and pilot.tracking_fresh()

    for index, point in enumerate(SEARCH_ROUTE):
        gate = index in SEARCH_GATES
        # stop exactly on a gate; pass through the other corners without stopping
        pilot.fly_to(point, SEARCH_ALT_M, SEARCH_SPEED_MPS, HEADING_WEST_RAD,
                     arrive_m=ARRIVE_M if gate else PASS_M)
        if found_at is None and found():
            found_at = index
            say("PERSON SPOTTED (confidence %.2f), Tracking puts them %.0f m away; finishing "
                "this track" % (pilot.last_confidence, pilot.tracking_range_m() or -1))
        if gate and found_at is not None:
            return index + 1
    say("end of the pattern without a sighting; dropping to %.0f m at the last gate for a "
        "closer look" % LOW_LOOK_ALT_M)
    pilot.fly_to(SEARCH_ROUTE[-1], LOW_LOOK_ALT_M, APPROACH_SPEED_MPS, HEADING_WEST_RAD,
                 watch=found)
    if not pilot.wait_until(found, SCAN_WAIT_S):
        raise RuntimeError("the search never found the person")
    say("PERSON SPOTTED (confidence %.2f) from the last gate" % pilot.last_confidence)
    return len(SEARCH_ROUTE)


def fly_approach(pilot):
    """From a gate, fly west along the approach line until Tracking's range is
    ENGAGE_DISTANCE_M (never beyond APPROACH_MIN_X), then hold. Returns Tracking's range."""
    def close_enough():
        measured = pilot.tracking_range_m()
        return measured is not None and measured <= ENGAGE_DISTANCE_M

    if not close_enough() and pilot.xy()[0] > APPROACH_MIN_X + ARRIVE_M:
        height = min(SEARCH_ALT_M, max(LOW_LOOK_ALT_M, pilot.height_m()))
        pilot.fly_to((APPROACH_MIN_X, APPROACH_Y), height, APPROACH_SPEED_MPS,
                     HEADING_WEST_RAD, watch=close_enough)
    pilot.hold()
    return pilot.tracking_range_m()


def hand_over(pilot, person, summary):
    """At the engage point: descend, confirm Perception and Tracking, switch Movement on."""
    here = pilot.xy()
    say("holding %.0f m from the person; descending to %.0f m so they stay in frame"
        % (math.dist(here, person.xy()), HANDOVER_ALT_M))
    pilot.fly_to(here, HANDOVER_ALT_M, APPROACH_SPEED_MPS, HEADING_WEST_RAD)
    pilot.hold()
    if not pilot.wait_until(lambda: pilot.sees_person() and pilot.tracking_fresh(),
                            REDETECT_WAIT_S):
        raise RuntimeError("Perception or Tracking lost the person after the descent")
    measured, true_m = pilot.tracking_range_m(), math.dist(pilot.xy(), person.xy())
    summary.update(engage_tracking_m=measured, engage_true_m=true_m)
    agreed = measured is not None and range_ok(measured, true_m)
    say("Tracking says %.1f m, the map says %.1f m: %s"
        % (measured or -1.0, true_m, "agreed" if agreed else "DISAGREE"))
    if not agreed:
        raise RuntimeError("Tracking's range to the person is off by more than the tolerance")
    import yaml
    with open(PURSUIT_PARAMS) as src, open(MISSION_PARAMS, "w") as dst:
        yaml.safe_dump(follow_params(yaml.safe_load(src)), dst)
    say("AUTOPILOT ENGAGED: Movement takes over (pursuit settings, holding %.0f m, altitude "
        "follow)" % FOLLOW_DISTANCE_M)
    start("movement", ["ros2", "launch", "movement", "movement.launch.py",
                       "altitude_follow_enabled:=true", "params_file:=" + MISSION_PARAMS])


def fly_autopilot(pilot, person, summary, stroll_s):
    """Movement flies; the pilot only watches, ready to take over. Runs the person's script:
    stand, stroll, run away, stop. Raises RuntimeError when the pilot has to take over."""
    engaged = person.now()
    tracked_at, tracked_wall = engaged, pilot.tracking_at
    close_since = None
    last_status, status_sim = time.monotonic(), engaged
    pilot.heard_rates(1.0)
    stopped_at = None
    clock, clock_wall = engaged, time.monotonic()
    summary.update(followed=False, pursued=False)
    while True:
        pilot.pump()
        if pilot.land_now:
            raise KeyboardInterrupt()
        now, wall = person.now(), time.monotonic()
        elapsed = now - engaged
        if not pilot.position_fresh():
            raise RuntimeError("no position from the autopilot for %.0f s" % POSITION_STALE_S)
        if now != clock:
            clock, clock_wall = now, wall
        if wall - clock_wall > CLOCK_STALL_S:
            raise RuntimeError("the simulator's clock stood still for %.0f s" % CLOCK_STALL_S)
        phase = person.phase()
        gap = math.dist(pilot.xy(), person.xy())
        if procs["movement"].poll() is not None:
            raise RuntimeError("Movement exited, see %s/movement.log" % LOG_DIR)
        if pilot.tracking_at != tracked_wall:
            tracked_at, tracked_wall = now, pilot.tracking_at
        if now - tracked_at > LOST_ABORT_S:
            raise RuntimeError("Tracking lost the person for %.0f s" % LOST_ABORT_S)
        if not inside_fence(pilot.xy()) or pilot.height_m() > MAX_ALT_M:
            raise RuntimeError("the autopilot left the fence at x=%.0f y=%.0f, %.0f m up"
                               % (*pilot.xy(), pilot.height_m()))
        if corridor_offset_m(pilot.xy()) > AUTOPILOT_CORRIDOR_M:
            raise RuntimeError("the autopilot strayed %.0f m from the person's line, at x=%.0f "
                               "y=%.0f" % (corridor_offset_m(pilot.xy()), *pilot.xy()))
        if elapsed > AUTOPILOT_LIMIT_S:
            raise RuntimeError("the autopilot phase took more than %.0f s" % AUTOPILOT_LIMIT_S)

        if phase == "stand" and elapsed >= FOLLOW_SETTLE_S:
            person.start_stroll()
        elif phase == "stroll":
            if gap <= FOLLOW_OK_M:
                close_since = close_since if close_since is not None else now
                if now - close_since >= FOLLOW_OK_S and not summary["followed"]:
                    summary["followed"] = True
                    say("autopilot is following: %.1f m from the person" % gap)
            else:
                close_since = None
            if elapsed >= FOLLOW_SETTLE_S + stroll_s:
                person.start_flee()
        elif phase == "flee":
            summary["max_pursuit_gap_m"] = max(summary.get("max_pursuit_gap_m", 0.0), gap)
        elif phase == "stopped":
            if stopped_at is None:
                stopped_at = now
                say("the person has stopped; autopilot is %.1f m behind" % gap)
            elif now - stopped_at >= PURSUIT_SETTLE_S:
                summary.update(pursued=gap <= PURSUIT_OK_M, pursuit_end_gap_m=gap)
                say("pursuit over: autopilot is %.1f m from the person" % gap)
                return
        if wall - last_status >= STATUS_PERIOD_S:
            measured = pilot.tracking_range_m()
            say("autopilot [%s] %.0f s: %.1f m from the person (Tracking: %s), %.1f m up, "
                "%.1f m/s, mode %s"
                % (phase, elapsed, gap, "%.1f m" % measured if measured is not None else "none",
                   pilot.height_m(), pilot.speed_mps(), pilot.mode))
            say("    %s; simulator at %.2f x real time"
                % (pilot.heard_rates(wall - last_status),
                   (now - status_sim) / (wall - last_status)))
            last_status, status_sim = wall, now


def take_back(pilot):
    """Movement off; PX4 must be holding before the pilot flies again."""
    if "movement" in procs:
        say("PILOT TAKES OVER: switching the autopilot off")
        # SIGINT, like Ctrl+C in `handoff`: Movement leaves offboard and asks PX4 for Hold
        stop("movement", first=signal.SIGINT)
    if not pilot.wait_until(lambda: pilot.mode == "Hold", STOP_WAIT_S):
        pilot.hold()
    return pilot.wait_until(lambda: pilot.mode == "Hold", STOP_WAIT_S)


def fly_home(pilot):
    """Climb above the trees, fly to the hub and on to the launch point. Bounded like any leg."""
    say("climbing to %.0f m and flying back to the launch point" % TRANSIT_ALT_M)
    pilot.fly_to(pilot.xy(), TRANSIT_ALT_M, TRANSIT_SPEED_MPS, float("nan"))
    if math.dist(pilot.xy(), RETURN_HUB) > ARRIVE_M:
        pilot.fly_to(RETURN_HUB, TRANSIT_ALT_M, TRANSIT_SPEED_MPS, arrive_m=PASS_M)
    pilot.fly_to(LAUNCH_XYZ[:2], TRANSIT_ALT_M, TRANSIT_SPEED_MPS, arrive_m=1.5)
    pilot.hold()


def mission(args, pilot, person, summary):
    """Steps 1 to 8. Raises on anything the pilot has to take over for."""
    bring_up(not args.headless)
    person.spawn()
    pilot.open_ros()
    if not pilot.connect():
        raise RuntimeError("no position from the autopilot")
    say("pre-flight: waiting for the position estimate to settle, then arming")
    if not pilot.settle():
        raise RuntimeError("the position estimate never settled")
    if not pilot.arm():
        raise RuntimeError("could not arm within %.0f s (see %s/fly.log)" % (ARM_WAIT_S, LOG_DIR))
    summary["armed"] = True
    say("armed; taking off to %.0f m" % TRANSIT_ALT_M)
    if not pilot.takeoff(TRANSIT_ALT_M):
        raise RuntimeError("takeoff was refused")
    climb_started = time.monotonic()

    def climbed():
        return pilot.height_m() >= TRANSIT_ALT_M - 1.5

    if not pilot.wait_until(lambda: climbed() or pilot.height_m() > 2.0, CLIMB_RETRY_S):
        say("still at %.1f m (mode %s, GPS altitude %+.1f m from the ground): asking again"
            % (pilot.height_m(), pilot.mode, pilot.global_pos[2] - pilot.home_amsl))
        if not pilot.takeoff(TRANSIT_ALT_M):
            raise RuntimeError("takeoff was refused")
    if not pilot.wait_until(climbed, CLIMB_WAIT_S):
        raise RuntimeError(
            "did not reach %.0f m in %.0f s: local height %.1f m, GPS altitude %+.1f m from "
            "the ground, mode %s, position %s"
            % (TRANSIT_ALT_M, time.monotonic() - climb_started, pilot.height_m(),
               pilot.global_pos[2] - pilot.home_amsl, pilot.mode,
               "fresh" if pilot.position_fresh() else "STALE"))
    say("at %.0f m; flying over the trees to the lagoon" % pilot.height_m())
    pilot.fly_to(SEARCH_ENTRY, TRANSIT_ALT_M, TRANSIT_SPEED_MPS)
    say("over the lagoon; descending to %.0f m and starting the search pattern, camera west"
        % SEARCH_ALT_M)
    pilot.fly_to(SEARCH_ENTRY, SEARCH_ALT_M, APPROACH_SPEED_MPS, HEADING_WEST_RAD)
    summary["search_waypoints"] = fly_search(pilot)
    summary["found"] = True
    say("flying to the person")
    summary["engage_range_m"] = fly_approach(pilot)
    hand_over(pilot, person, summary)
    summary["engaged"] = True
    fly_autopilot(pilot, person, summary, args.stroll_s)


def bring_down(pilot, summary):
    """Autopilot off, fly home (or, on a second Ctrl+C, stay), land, disarm."""
    if pilot.link is None or pilot.local is None:
        stop("movement", first=signal.SIGINT)
        return
    pilot.pump()
    if pilot.armed and pilot.height_m() > 1.0:
        summary["handed_back_to_hold"] = take_back(pilot)
        try:
            if pilot.land_now:
                raise KeyboardInterrupt()
            fly_home(pilot)
            summary["returned"] = True
        except KeyboardInterrupt:
            say("landing where it is")
            pilot.land_now = False             # fly_to checks it; land() must run to the end
            pilot.hold()
        except Exception as err:   # noqa: BLE001 - anything: land where it is
            say("could not fly home (%s); landing where it is" % err)
            pilot.hold()
    else:
        stop("movement", first=signal.SIGINT)
    if pilot.armed:
        say("landing")
        summary["landed"] = pilot.land()
        say("landed and disarmed" if summary["landed"] else "LANDING NOT CONFIRMED")
    else:
        summary["landed"] = True


def finish(args, pilot, person, summary):
    """Whatever happened: autopilot off, fly home, land, shut the simulator down."""
    try:
        for _ in range(3):                     # a Ctrl+C in here means "land now": go again
            try:
                bring_down(pilot, summary)
                break
            except KeyboardInterrupt:
                pilot.land_now = True
        if args.linger > 0 and not args.headless and pilot.link is not None:
            say("lingering %.0f s with the window up" % args.linger)
            pilot.wait_until(lambda: False, args.linger)   # keeps the heartbeat going
    except KeyboardInterrupt:
        pass
    finally:
        person.close()
        try:
            pilot.restore_takeoff_height()
        except Exception:   # noqa: BLE001 - the link may already be gone
            pass
        pilot.close()
        summary["clean_shutdown"] = tear_down()


def preflight_errors():
    """Reasons this machine cannot fly the mission, as a list of strings."""
    errors = []
    if not os.environ.get("PX4_SIM_MODEL"):
        errors.append("PX4_SIM_MODEL is unset, so there is no simulator to fly")
    if not os.environ.get("HALO_TRITON_URL"):
        errors.append("the mission needs Perception (HALO_TRITON_URL, Spark only)")
    if not os.path.isfile(MESH_PROBE) or os.path.getsize(MESH_PROBE) < 10000:
        errors.append("the park meshes are missing (Git LFS pointers?): run `git lfs pull`")
    if not os.path.isfile(PURSUIT_PARAMS):
        errors.append("missing %s" % PURSUIT_PARAMS)
    return errors


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--headless", action="store_true", help="no Gazebo window or Perception view")
    ap.add_argument("--plan", action="store_true", help="print the plan and exit")
    ap.add_argument("--stroll-s", type=float, default=STROLL_S, metavar="S",
                    help="simulated seconds the person strolls before running (default "
                         "%(default)s, 0 to 600)")
    ap.add_argument("--linger", type=float, default=20.0, metavar="S",
                    help="seconds to keep the window up after landing (default %(default)s)")
    args = ap.parse_args(argv)
    if not 0.0 <= args.stroll_s <= 600.0:
        ap.error("--stroll-s must be between 0 and 600")
    print(plan_text(args.stroll_s))
    if args.plan:
        return 0
    errors = preflight_errors()
    if world_up() or leftovers():
        errors.append("a simulator is already running; stop it first (simstack down)")
    if errors:
        for err in errors:
            print("error: %s" % err, file=sys.stderr)
        return 2
    started = time.monotonic()
    pilot, person = Pilot(), Person(args.stroll_s)
    summary = {"found": False, "engaged": False, "followed": False, "pursued": False,
               "landed": False}

    def interrupted(signum, _frame):
        if summary.get("interrupted"):
            pilot.land_now = True          # second Ctrl+C: land where it is
        summary["interrupted"] = True
        raise KeyboardInterrupt()          # same path as a failure: take over, fly home, land

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    signal.signal(signal.SIGALRM, interrupted)
    signal.alarm(int(MISSION_LIMIT_S))
    try:
        mission(args, pilot, person, summary)
    except KeyboardInterrupt:
        say("interrupted")
        summary["error"] = "interrupted or out of time"
    except Exception as err:   # noqa: BLE001 - anything: take over, fly home, land
        say("ABORT: %s" % err)
        summary["error"] = str(err)
    signal.alarm(0)
    finish(args, pilot, person, summary)
    ok = (summary["followed"] and summary["pursued"] and summary["landed"]
          and summary.get("returned") and summary.get("clean_shutdown")
          and not summary.get("error"))
    fields = ", ".join("%s=%s" % (k, ("%.1f" % v) if isinstance(v, float) else v)
                       for k, v in summary.items())
    print("\nMISSION %s in %.0f s: %s" % ("COMPLETE" if ok else "FAILED",
                                         time.monotonic() - started, fields))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
