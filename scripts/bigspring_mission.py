#!/usr/bin/python3
# System python on purpose (not `env python3`): rclpy, pymavlink and the gz-transport bindings
# live in system dist-packages, which an activated virtualenv cannot see.
"""Big Spring Park demo mission, SITL only. Everything is in this file.

    scripts/bigspring_mission.py [--headless] [--plan] [--linger S]

Documented purpose (AGENTS.md, "Safety and hardware readiness"): this program starts the
simulator in the Big Spring Park world, then arms the drone, takes off, flies it, switches on
Movement's automatic follow, flies back, lands and shuts the simulator down. It also moves the
simulated person. It only runs against the simulator, on a command from a human or from the
sim-operator agent. Never run it against a real vehicle.

"Pilot" below is a scripted pilot: it flies the way a person would with QGroundControl (take
off, fly to a point, hold, land), only smoother. The mission, 15 minutes by the wall
clock:

   1. The drone starts on the street north of the lagoon (LAUNCH_XYZ); the person (POI)
      stands on the main lawn 132 m away (PERSON_START).
   2. Pilot arms, takes off to TRANSIT_ALT_M and flies over the trees to the lagoon. The
      camera rides on a stabilised gimbal (GIMBAL), level and CAMERA_PITCH_DEG below the
      horizon however the drone tilts.
   3. Pilot descends to SEARCH_ALT_M and flies a parallel-track search over the lagoon and the
      lawn's east edge (SEARCH_ROUTE), camera looking west across the lawn.
   4. When Perception sees the person and Tracking has a position (real detections, nothing is
      staged), pilot finishes the current track to the next gate and flies towards them.
   5. ENGAGE_DISTANCE_M from the person (by Tracking's own range) pilot holds, descends to
      HANDOVER_ALT_M so the person stays in frame, and switches on the Movement autopilot
      (altitude follow and the pursuit settings `handoff` uses, holding FOLLOW_DISTANCE_M).
   6. Autopilot closes in while the person stands for FOLLOW_SETTLE_S.
   7. The person sets off along PERSON_ROUTE and never stops on the way: across the lawn, up
      the dirt path to the road north of the park, west down that road and back, east along
      the park and down the wide road east of the lagoon, west over the footbridge between
      the lagoons, north through the park and over the lawn, out along its north side and
      on down the east road again: 1.5 km, staying in the middle of the map. Walking pace at
      first, speeding up steadily to a run, slowing to a walk for tight turns and for the
      step off the bridge.
   8. Autopilot pursues. The person stops at the end of the route (or sooner, if the mission
      would otherwise run past MISSION_TARGET_S, 15 minutes of wall-clock time); autopilot
      settles.
   9. Pilot takes the drone back (Movement off, PX4 in Hold), climbs to TRANSIT_ALT_M and flies
      back to the launch point above the way the person ran (home_path).
  10. Pilot lands and disarms.
  11. End of mission: a MISSION COMPLETE / FAILED line, and the simulator is shut down.

Routes and obstacles. Every route below was checked against the park's meshes (1 m grid of the
highest surface, Worlds/my_map/meshes/Chunk_*.obj as placed by Worlds/my_world_levels.sdf):
  - transit and return at TRANSIT_ALT_M: before the handover, at least 7 m above everything
    within 8 m of the line to RETURN_HUB and from there to the launch point; after it, home
    along PERSON_ROUTE itself (home_path), at least 6 m above everything within 12 m of it
    (5 m when joining it from the edge of the autopilot's corridor);
  - the search at SEARCH_ALT_M: at least 4.9 m above everything within 5 m of the tracks (the
    lagoon and the lawn's edge); the approach line along y = 29 and the last gate are clear
    down to LOW_LOOK_ALT_M with 4.8 m to spare;
  - the person's route (PERSON_ROUTE): streets, a footbridge, then open park between trees.
    Movement flies 2 m above the person's head and cuts the corners behind them; what
    stands near the route is listed above PERSON_ROUTE. The buildings beside the streets are
    taller than the drone flies, which is why the pilot takes over AUTOPILOT_CORRIDOR_M from
    the route.
The person slows to a walk for every tight bend (tight_stretches) so Movement, which turns
towards them before it closes in, is not left behind at a U-turn, and for anything steeper
than PERSON_STEEP_SLOPE, so the height Movement follows changes slowly.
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
import functools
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
GROUNDSTATION = os.path.join(REPO, "scripts", "groundstation")       # the web dashboard
DASHBOARD_PYTHON = os.path.join(REPO, "GroundstationAPI", ".venv", "bin", "python")
DASHBOARD_ADDRESS = ("127.0.0.1", 8000)  # where scripts/groundstation serves it
DASHBOARD_URL = "http://%s:%d" % DASHBOARD_ADDRESS
DASHBOARD_WAIT_S = 20.0                  # how long it may take to answer after starting
DASHBOARD_TIMEOUT_S = 1.0                # one read of its latest telemetry
MISSION_PARAMS = os.path.join(LOG_DIR, "movement_params.yaml")   # written at the handover
MESH_PROBE = os.path.join(REPO, "Worlds", "my_map", "meshes", "Chunk_0_0.obj")

# ---- where things are (world metres; see "Routes and obstacles" before changing any) -----------
WORLD = "my_world_levels"
# The camera rides on a stabilised gimbal: the repo's x500_depth_gimbal model, flown as PX4's
# x500_depth airframe. GIMBAL = False goes back to the camera fixed to the frame (x500_depth).
GIMBAL = True
PERCEPTION_WINDOW = False                # also show Perception's view in a desktop window
GIMBAL_SIM_MODEL = "gz_x500_depth_gimbal"
GIMBAL_AUTOSTART = "4002"                # PX4's airframe number for gz_x500_depth
GIMBAL_MODEL_NAME = "x500_depth_gimbal_0"        # as PX4 names the first one it spawns
GIMBAL_COMMAND_TOPIC = "/model/" + GIMBAL_MODEL_NAME + "/command/gimbal_%s"      # roll, pitch
GIMBAL_IMU_TOPIC = ("/world/" + WORLD + "/model/" + GIMBAL_MODEL_NAME
                    + "/link/camera_link/sensor/camera_imu/imu")
VEHICLE_ATTITUDE_TOPIC = "/fmu/out/vehicle_attitude"
GIMBAL_JOINT_STATE_TOPIC = ("/world/" + WORLD + "/model/" + GIMBAL_MODEL_NAME + "/joint_state")
GIMBAL_ROLL_JOINT, GIMBAL_PITCH_JOINT = "cgo3_horizontal_arm_joint", "cgo3_camera_joint"
GIMBAL_JOINT_FRESH_S = 0.5               # older measured joint angles: use the commanded ones
GIMBAL_ATTITUDE_TOPIC = "/sim/gimbal_device_attitude_status"   # what Tracking reads
GIMBAL_FLAG_YAW_IN_VEHICLE_FRAME = 32    # px4_msgs/GimbalDeviceAttitudeStatus
CAMERA_PITCH_DEG = -15.0                 # where the camera looks: this far below the horizon
GIMBAL_ROLL_LIMIT_RAD = 0.75             # the model's joints stop at 0.785...
GIMBAL_PITCH_LIMITS_RAD = (-2.3, 0.75)   # ...and at -2.356 and 0.785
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
RETURN_HUB = (58.0, 29.0)                # returns from the lawn go through here
LAWN_NORTH_Y = 60.0                      # the lawn (and its trees) lies south of this line
HOME_LEG_MARGIN_M = 10.0                 # go through the hub when this near the leg limit
HOME_ROUTE_M = 12.0                      # this near the person's route, fly home along it
# PERSON_ROUTE points (first index, last index) with a clear straight line to the launch
# point at TRANSIT_ALT_M: 6 m above everything within 12 m of that line, and under 150 m long
HOME_DIRECT = ((0, 4), (108, 166), (231, 300))
HOME_STEP_POINTS = 4                     # fly home over every 4th route point (20 m legs)
FENCE_X = (-212.0, 184.0)                # the vehicle must stay inside this box
FENCE_Y = (-141.0, 122.0)

# The person's way, as (x, y, ground z) about every 5 m, taken from the map (the 25 cm photo
# and height survey of Worlds/my_map/meshes). PERSON_ROUTE is one 1.5 km run round the park that
# stays in the middle of the map (never more than 200 m from its centre, where the scan is good):
#   - west across the lawn and north-west up the dirt path to the gap in the parked cars;
#   - left onto the road along the north of the park, west through the junction and on down
#     the road beyond it, a U-turn short of the next signals, and back east in the other lanes;
#   - east along the north of the park, round the bend and south down the wide road east of
#     the lagoon to the plaza beside the building site;
#   - west over the red footbridge between the two lagoons (deck at z = 1.5, rails to 2.4;
#     a 1 m step down from the plaza at its east end, which he walks: PERSON_STEEP_SLOPE);
#   - north along the lagoon's west shore, across the park between the trees, past the museum
#     and over the main lawn where he started;
#   - out of the park to the north-east, along its north side past the launch point, round
#     the bend and down the east road a second time (in the far lanes), for as long as the
#     15 minutes allow: he is told to stop when the time is up.
# Nothing taller than 1.8 m stands within 1 m of it except the bridge's own rails, and nothing
# between 2.5 and 6 m within 4 m except a 3.3 m post in the median at x=78 and a 3.1 m one
# beside the east road; the traffic signal arms it passes under are 6.7 m or more above the
# road (the drone flies at 3.75 m). In the park every tree is at least 4 m from the route; on
# the bridge nothing within 8 m reaches the height the drone flies at there.
# PERSON_LOOP, when not empty, is a closed lap run after PERSON_ROUTE until told to stop.
PERSON_ROUTE = (
    (36.0, 29.0, -0.97), (31.0, 29.4, -0.97), (26.0, 29.8, -0.96), (21.0, 30.2, -0.97),
    (16.1, 30.7, -0.97), (11.2, 31.7, -0.97), (7.1, 34.7, -1.03), (3.2, 37.7, -1.12),
    (-0.8, 40.7, -1.17), (-3.8, 44.7, -1.20), (-5.9, 49.3, -1.27), (-8.0, 53.8, -1.32),
    (-10.2, 58.3, -1.40), (-12.3, 62.8, -1.46), (-14.4, 67.4, -1.48), (-17.4, 71.4, -1.57),
    (-20.5, 75.3, -1.61), (-23.4, 79.4, -1.65), (-26.4, 83.4, -1.65), (-29.9, 86.9, -1.65),
    (-34.7, 85.7, -1.61), (-38.7, 82.7, -1.61), (-42.7, 79.7, -1.54), (-46.7, 76.7, -1.47),
    (-50.7, 73.7, -1.38), (-54.7, 70.7, -1.31), (-58.7, 67.7, -1.23), (-62.7, 64.7, -1.18),
    (-66.7, 61.7, -1.06), (-70.7, 58.7, -0.98), (-74.7, 55.7, -0.91), (-78.7, 52.7, -0.87),
    (-82.7, 49.7, -0.80), (-86.7, 46.7, -0.72), (-90.7, 43.7, -0.70), (-94.7, 40.7, -0.63),
    (-98.7, 37.7, -0.54), (-102.7, 34.7, -0.44), (-106.7, 31.7, -0.34), (-110.7, 28.7, -0.23),
    (-114.7, 25.7, -0.14), (-118.7, 22.7, -0.01), (-122.7, 19.7, 0.17), (-126.7, 16.7, 0.29),
    (-130.7, 13.7, 0.41), (-134.7, 10.7, 0.58), (-138.7, 7.7, 0.82), (-142.7, 4.7, 0.96),
    (-146.7, 1.7, 1.16), (-150.7, -1.3, 1.28), (-154.8, -4.2, 1.56), (-158.9, -7.1, 1.90),
    (-163.0, -10.0, 2.26), (-167.1, -12.9, 2.70), (-171.2, -15.7, 3.04), (-175.2, -18.6, 3.24),
    (-179.4, -21.4, 3.47), (-183.5, -24.3, 3.97), (-187.5, -27.2, 4.46), (-191.6, -30.2, 4.69),
    (-195.3, -33.4, 4.69), (-195.2, -38.0, 4.69), (-190.7, -39.1, 4.69), (-186.3, -36.7, 4.40),
    (-182.3, -33.6, 4.09), (-178.4, -30.6, 3.79), (-174.4, -27.5, 3.48), (-170.4, -24.5, 3.06),
    (-166.4, -21.5, 2.86), (-162.5, -18.5, 2.55), (-158.5, -15.4, 2.26), (-154.5, -12.4, 2.02),
    (-150.6, -9.3, 1.82), (-146.6, -6.3, 1.41), (-142.6, -3.2, 1.25), (-138.7, -0.2, 1.05),
    (-134.7, 2.9, 0.93), (-130.8, 5.9, 0.65), (-126.8, 8.9, 0.51), (-122.8, 12.0, 0.38),
    (-118.9, 15.0, 0.25), (-114.9, 18.1, 0.10), (-110.9, 21.1, -0.02), (-107.0, 24.2, -0.11),
    (-103.0, 27.3, -0.18), (-99.1, 30.3, -0.26), (-95.1, 33.3, -0.38), (-91.2, 36.4, -0.46),
    (-87.2, 39.5, -0.51), (-83.2, 42.6, -0.55), (-79.3, 45.6, -0.57), (-75.3, 48.7, -0.60),
    (-71.4, 51.7, -0.73), (-67.4, 54.7, -0.84), (-63.4, 57.8, -0.92), (-59.5, 60.8, -1.00),
    (-55.5, 63.9, -1.12), (-51.6, 67.0, -1.21), (-47.6, 70.0, -1.30), (-43.6, 73.1, -1.36),
    (-39.7, 76.1, -1.42), (-35.7, 79.2, -1.43), (-31.7, 82.2, -1.47), (-27.5, 84.8, -1.54),
    (-23.0, 86.9, -1.61), (-18.2, 88.5, -1.75), (-13.5, 90.1, -1.82), (-8.7, 91.7, -1.88),
    (-4.0, 93.3, -1.95), (0.8, 94.6, -2.00), (5.7, 95.5, -2.04), (10.7, 96.3, -2.09),
    (15.6, 97.1, -2.11), (20.6, 97.8, -2.17), (25.5, 98.6, -2.21), (30.4, 99.6, -2.27),
    (35.3, 100.6, -2.32), (40.2, 101.6, -2.39), (45.1, 102.6, -2.43), (50.0, 103.6, -2.43),
    (54.9, 104.5, -2.48), (59.9, 105.0, -2.48), (64.9, 104.8, -2.48), (69.8, 104.1, -2.37),
    (74.7, 103.1, -2.29), (79.7, 102.7, -2.23), (84.7, 103.0, -2.23), (89.6, 103.7, -2.20),
    (94.6, 104.3, -2.19), (99.5, 104.8, -2.18), (104.5, 104.9, -2.05), (109.5, 104.8, -1.88),
    (114.5, 104.7, -1.68), (119.5, 104.5, -1.47), (124.5, 104.2, -1.27), (129.4, 103.2, -1.10),
    (134.2, 101.7, -0.91), (138.7, 99.7, -0.72), (142.9, 97.0, -0.51), (146.7, 93.7, -0.27),
    (149.9, 89.9, 0.01), (152.4, 85.6, 0.30), (154.5, 81.0, 0.54), (156.3, 76.4, 0.81),
    (157.8, 71.6, 1.05), (159.2, 66.8, 1.23), (160.4, 62.0, 1.39), (161.6, 57.1, 1.51),
    (162.6, 52.2, 1.60), (163.3, 47.3, 1.64), (163.7, 42.3, 1.64), (163.9, 37.3, 1.64),
    (163.8, 32.3, 1.64), (163.7, 27.3, 1.57), (163.6, 22.3, 1.49), (163.4, 17.3, 1.40),
    (163.3, 12.3, 1.33), (163.2, 7.3, 1.24), (163.1, 2.3, 1.14), (163.2, -2.7, 1.05),
    (163.4, -7.7, 0.96), (163.7, -12.7, 0.87), (163.9, -17.7, 0.79), (164.1, -22.7, 0.73),
    (164.3, -27.7, 0.65), (164.4, -32.7, 0.65), (164.4, -37.7, 0.65), (164.5, -42.7, 0.65),
    (164.5, -47.7, 0.73), (165.6, -52.7, 1.03), (166.4, -57.6, 1.14), (167.3, -62.5, 1.25),
    (167.0, -67.4, 1.29), (165.0, -72.0, 1.29), (161.8, -75.7, 1.29), (161.8, -80.6, 1.46),
    (163.0, -85.5, 1.59), (162.8, -90.4, 1.75), (162.2, -95.4, 1.93), (160.8, -100.1, 2.17),
    (157.3, -103.7, 2.37), (152.9, -105.5, 2.53), (151.1, -108.8, 2.67), (147.4, -112.2, 2.70),
    (143.7, -115.6, 2.71), (140.1, -119.0, 2.73), (137.4, -123.2, 2.71), (134.6, -127.3, 2.70),
    (130.0, -129.0, 2.70), (125.5, -127.0, 2.66), (121.2, -124.4, 1.66), (117.0, -121.8, 1.59),
    (112.8, -119.1, 1.47), (108.5, -116.5, 1.45), (104.3, -113.9, 1.33), (100.0, -111.2, 1.09),
    (96.9, -107.6, 0.82), (98.8, -103.1, 0.75), (99.2, -98.3, 0.73), (98.5, -93.3, 0.73),
    (100.3, -88.7, 0.60), (102.5, -84.2, 0.44), (103.2, -79.4, 0.30), (101.2, -74.9, 0.25),
    (97.5, -71.6, 0.25), (92.8, -70.4, 0.25), (88.4, -70.4, 0.23), (83.5, -69.8, 0.25),
    (78.8, -68.4, 0.27), (74.9, -65.4, 0.30), (69.9, -65.5, 0.34), (65.9, -68.3, 0.36),
    (61.0, -68.7, 0.39), (56.8, -66.4, 0.39), (54.1, -62.2, 0.40), (51.5, -57.9, 0.39),
    (50.8, -56.8, 0.38), (47.4, -52.7, 0.38), (44.1, -48.9, 0.38), (41.1, -45.0, 0.38),
    (38.4, -40.7, 0.37), (36.1, -36.3, 0.36), (33.9, -31.8, 0.27), (32.2, -27.1, 0.17),
    (31.1, -22.3, 0.08), (30.2, -17.3, -0.04), (29.5, -12.4, -0.16), (29.2, -7.4, -0.31),
    (29.2, -2.4, -0.45), (29.4, 2.6, -0.47), (29.5, 7.6, -0.56), (29.5, 12.6, -0.63),
    (29.3, 17.6, -0.71), (28.8, 22.6, -0.78), (27.4, 27.3, -0.91), (25.0, 31.7, -1.01),
    (22.2, 35.9, -1.11), (19.9, 40.3, -1.22), (19.3, 45.2, -1.30), (21.7, 49.5, -1.36),
    (25.5, 52.7, -1.40), (29.6, 55.6, -1.49), (33.8, 58.3, -1.53), (38.5, 60.0, -1.57),
    (43.5, 60.3, -1.63), (48.4, 59.9, -1.64), (53.4, 59.5, -1.72), (58.4, 59.7, -1.82),
    (63.3, 60.6, -1.88), (68.1, 62.0, -2.00), (72.9, 63.7, -2.07), (77.4, 65.7, -2.14),
    (81.6, 68.4, -2.23), (84.9, 72.1, -2.23), (86.9, 76.7, -2.23), (87.9, 81.6, -2.23),
    (88.4, 86.5, -2.17), (88.7, 91.5, -2.17), (88.5, 96.5, -2.17), (88.0, 101.4, -2.16),
    (92.0, 103.7, -2.16), (97.0, 104.4, -2.16), (101.9, 104.8, -2.12), (106.9, 105.3, -1.98),
    (111.9, 106.1, -1.81), (116.8, 107.0, -1.60), (121.7, 108.0, -1.41), (126.6, 109.0, -1.37),
    (131.5, 109.3, -1.13), (136.2, 108.0, -0.96), (140.3, 105.0, -0.91), (144.4, 102.2, -0.69),
    (148.4, 99.3, -0.53), (151.8, 95.7, -0.33), (154.3, 91.4, 0.02), (156.4, 86.8, 0.44),
    (158.3, 82.2, 0.57), (160.1, 77.5, 0.76), (161.7, 72.8, 0.95), (163.7, 68.2, 1.12),
    (165.8, 63.7, 1.28), (167.3, 58.9, 1.44), (168.7, 54.1, 1.55), (170.1, 49.3, 1.62),
    (171.4, 44.5, 1.62), (172.2, 39.6, 1.62), (172.4, 34.6, 1.62), (172.3, 29.6, 1.62),
    (172.2, 24.6, 1.57), (172.0, 19.6, 1.50), (171.9, 14.6, 1.43), (171.8, 9.6, 1.33),
    (171.7, 4.6, 1.23), (171.6, -0.4, 1.13), (171.8, -5.4, 1.02), (172.0, -10.4, 0.93),
    (172.2, -15.4, 0.83), (172.4, -20.4, 0.75), (172.6, -25.4, 0.64), (172.8, -30.4, 0.60),
    (172.9, -35.4, 0.60), (173.0, -40.4, 0.60), (173.1, -45.4, 0.60), (173.1, -50.4, 0.71),
    (173.2, -55.4, 0.89))
PERSON_LOOP = ()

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
# While Movement flies, the drone must stay this close to the line from RETURN_HUB through
# PERSON_ROUTE, or the pilot takes over. The climb to TRANSIT_ALT_M anywhere in that corridor
# and the flight home above the route clear everything within 12 m of the route by 6 m.
AUTOPILOT_CORRIDOR_M = 8.0
PX4_TAKEOFF_ALT_M = 2.5                  # PX4's own MIS_TAKEOFF_ALT, put back after the takeoff
PERCEPTION_TIMING_S = 15.0               # Perception logs its frame rate this often
PERSON_WALK_MPS = 1.4                    # he sets off at this...
PERSON_RUN_MPS = 2.5                     # ...and ends up running at this
PERSON_RAMP_S = 30.0                     # simulated seconds from the one to the other
PERSON_ACCEL_MPS2 = 0.6                  # slowing for a tight turn and picking up after it
PERSON_STOP_MPS2 = 1.0                   # coming to a stand when told to stop
PERSON_END_MPS = 0.5                     # the pace of his last step at the end of the route
PERSON_TIGHT_DEG_PER_M = 6.0             # he walks any stretch that turns faster than this
PERSON_TIGHT_MARGIN_M = 2.0              # ...and this far either side of it
PERSON_STEEP_SLOPE = 0.10                # ...and any stretch that climbs or drops faster than this
PERSON_MAX_SLOPE = 0.25                  # no part of the route may be steeper (rise over run)
PERSON_RUN_ANIM_MPS = 2.4                # from this speed he is shown running, not walking
MISSION_TARGET_S = 900.0                 # the whole mission, start to "nothing left running"
WRAP_UP_S = 75.0                         # take over, climb, land, linger, shut down...
WRAP_UP_SPEED_MPS = 4.0                  # ...plus the flight home at about this average speed
PERSON_TICK_S = 1.0 / 30.0
PERSON_MAX_STEP_S = 0.2                  # a longer gap in the clock moves him this much at most

# ---- timing ------------------------------------------------------------------------------------
# Simulated seconds:
FOLLOW_SETTLE_S = 30.0                   # autopilot on, person still standing
PURSUIT_SETTLE_S = 20.0                  # person stopped at the end of his run
LOST_ABORT_S = 60.0                      # no Tracking message this long while the autopilot flies
AUTOPILOT_LIMIT_S = 1200.0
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
OFF_TARGET_FRACTION = 0.5                # a Tracking position this fraction of the range away...
OFF_TARGET_MIN_M = 10.0                  # ...and at least this far from the real person is false
FOLLOW_OK_M = 15.0                       # "followed": this close to the person...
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
    """Distance (m) from xy to the line Movement flies along: RETURN_HUB, PERSON_ROUTE, then
    round PERSON_LOOP."""
    line = ((RETURN_HUB,) + tuple(p[:2] for p in PERSON_ROUTE)
            + tuple(p[:2] for p in PERSON_LOOP) + tuple(p[:2] for p in PERSON_LOOP[:1]))
    best = math.inf
    for (ax, ay), (bx, by) in zip(line[:-1], line[1:]):
        dx, dy = bx - ax, by - ay
        if dx == 0.0 and dy == 0.0:
            continue
        t = max(0.0, min(1.0, ((xy[0] - ax) * dx + (xy[1] - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.dist(xy, (ax + t * dx, ay + t * dy)))
    return best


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


def person_speed(t_s, walk_mps=PERSON_WALK_MPS, run_mps=PERSON_RUN_MPS, ramp_s=PERSON_RAMP_S):
    """The pace he is working up to t_s seconds after setting off: walking pace, rising
    steadily to running pace over ramp_s, then steady."""
    if ramp_s <= 0.0 or t_s >= ramp_s:
        return run_mps
    return walk_mps + (run_mps - walk_mps) * max(0.0, t_s) / ramp_s


def tight_stretches(points, closed=False, deg_per_m=PERSON_TIGHT_DEG_PER_M,
                    margin_m=PERSON_TIGHT_MARGIN_M, steep=PERSON_STEEP_SLOPE):
    """[(from_m, to_m)] along a route of (x, y, ...) points where it turns faster than
    deg_per_m (a U-turn, a street corner) or, for points that carry a height, climbs or drops
    faster than steep (rise over run), widened by margin_m and merged. For a closed route the
    last point joins the first and a stretch may run past the end (to_m > the length)."""
    full = list(points) + ([points[0]] if closed else [])
    pts = [p[:2] for p in full]
    seg = [math.dist(a, b) for a, b in zip(pts[:-1], pts[1:])]
    at = [0.0]
    for length in seg:
        at.append(at[-1] + length)
    total, n = at[-1], len(seg)
    marks = []
    for i, (a, b) in enumerate(zip(full[:-1], full[1:])):
        if len(a) > 2 and len(b) > 2 and abs(b[2] - a[2]) > steep * seg[i]:
            marks.append((at[i] - margin_m, at[i + 1] + margin_m))
    for i in (range(n) if closed else range(1, n)):
        before, after = seg[i - 1], seg[i]          # i == 0 only when closed: wraps to the end
        a, b, c = pts[i - 1 if i else n - 1], pts[i], pts[i + 1]
        turn = math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])
        turn = abs((turn + math.pi) % (2.0 * math.pi) - math.pi)
        if math.degrees(turn) / (0.5 * (before + after)) > deg_per_m:
            marks.append((at[i] - margin_m, at[i] + margin_m))
            if closed and i == 0:
                marks.append((total - margin_m, total + margin_m))
    merged = []
    for lo, hi in sorted(marks):
        lo = lo if closed else max(0.0, lo)
        hi = hi if closed else min(total, hi)
        if merged and lo <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], hi))
        else:
            merged.append((lo, hi))
    return merged


class PersonPath:
    """PERSON_ROUTE once, then PERSON_LOOP for ever (or, with no loop, the end of the route),
    as one line measured in metres. Pure."""

    def __init__(self, lead=None, loop=None):
        self.lead = tuple(lead if lead is not None else PERSON_ROUTE)
        loop = tuple(loop if loop is not None else PERSON_LOOP)
        self.loop = loop + (loop[0],) if loop else ()
        self.lead_m = route_length(self.lead)
        self.loop_m = route_length(self.loop)
        self.lead_tight = tight_stretches(self.lead)
        self.loop_tight = tight_stretches(loop, closed=True) if loop else []

    def point(self, s):
        """(x, y, z, facing) s metres along."""
        if s < self.lead_m or not self.loop:
            return point_on_route(self.lead, min(s, self.lead_m))
        return point_on_route(self.loop, (s - self.lead_m) % self.loop_m)

    def to_end_m(self, s):
        """Metres from s to where the way ends; infinite when it ends in laps."""
        return math.inf if self.loop else max(0.0, self.lead_m - s)

    def to_tight_m(self, s):
        """Metres from s to the next stretch he has to walk; 0 inside one."""
        best = math.inf
        if s < self.lead_m:
            for lo, hi in self.lead_tight:
                if hi >= s:
                    best = min(best, max(0.0, lo - s))
            lap_s, ahead = 0.0, self.lead_m - s     # then on into the first lap
        elif not self.loop:
            return best
        else:
            lap_s, ahead = (s - self.lead_m) % self.loop_m, 0.0
        for lo, hi in self.loop_tight:
            for shift in (-self.loop_m, 0.0, self.loop_m):
                if hi + shift >= lap_s:
                    best = min(best, ahead + max(0.0, lo + shift - lap_s))
        return best


class PersonScript:
    """Where the person is and what he is doing, advanced by step(dt). Pure.

    stand -> move (PERSON_ROUTE, then laps of PERSON_LOOP if there are any, working up to a run
    and slowing to a walk for every tight turn) -> stopping (after stop()) -> stopped. With no
    laps he slows to a stand at the end of the route by himself. He never leaves that line.
    """

    def __init__(self, walk_mps=PERSON_WALK_MPS, run_mps=PERSON_RUN_MPS, ramp_s=PERSON_RAMP_S,
                 path=None):
        self.walk_mps, self.run_mps, self.ramp_s = walk_mps, run_mps, ramp_s
        self.path = path if path is not None else PersonPath()
        self.phase = "stand"
        self.x, self.y, self.z = self.path.lead[0]
        self.face = 0.0                    # looking east, at the lagoon the drone searches over
        self.s = 0.0                       # metres along the path
        self.t = 0.0                       # seconds since he set off
        self.v = 0.0                       # m/s

    def start_moving(self):
        if self.phase == "stand":
            self.phase, self.v = "move", self.walk_mps

    def stop(self):
        """Slow to a stand, wherever he is."""
        if self.phase == "move":
            self.phase = "stopping"

    def speed(self):
        return self.v if self.phase in ("move", "stopping") else 0.0

    def wanted_speed(self):
        """The pace for where he is: the run he is working up to, held down so that he is
        walking by the time he reaches the next tight turn; nothing once told to stop."""
        if self.phase != "move":
            return 0.0
        pace = max(self.walk_mps, person_speed(self.t, self.walk_mps, self.run_mps, self.ramp_s))
        ahead = self.path.to_tight_m(self.s)
        pace = min(pace, math.sqrt(self.walk_mps ** 2 + 2.0 * PERSON_ACCEL_MPS2 * ahead))
        left = self.path.to_end_m(self.s)
        if math.isfinite(left):
            pace = min(pace, max(PERSON_END_MPS, math.sqrt(2.0 * PERSON_ACCEL_MPS2 * left)))
        return pace

    def step(self, dt):
        """Advance dt seconds; returns the distance moved (for the walk/run animation)."""
        if self.phase not in ("move", "stopping") or dt <= 0.0:
            return 0.0
        wanted = self.wanted_speed()
        slow = PERSON_STOP_MPS2 if self.phase == "stopping" else 2.0 * PERSON_ACCEL_MPS2
        new_v = self.v + max(-slow * dt, min(PERSON_ACCEL_MPS2 * dt, wanted - self.v))
        moved = 0.5 * (self.v + new_v) * dt
        self.v, self.t, self.s = new_v, self.t + dt, self.s + moved
        self.x, self.y, self.z, self.face = self.path.point(self.s)
        if self.phase == "stopping" and self.v <= 1e-6:
            self.phase, self.v = "stopped", 0.0
        elif self.path.to_end_m(self.s) <= 0.0:
            self.phase, self.v, self.s = "stopped", 0.0, self.path.lead_m
        return moved


def nearest_route_point(xy):
    """(index, distance in m) of the PERSON_ROUTE point nearest to xy."""
    index = min(range(len(PERSON_ROUTE)), key=lambda i: math.dist(xy, PERSON_ROUTE[i][:2]))
    return index, math.dist(xy, PERSON_ROUTE[index][:2])


def home_via_hub(xy):
    """Away from the person's route: True when the way home from xy goes through RETURN_HUB:
    from the lawn west of it, and from anywhere too far for one leg. Every other point the
    pilot flies before the handover has a clear straight line to the launch point at
    TRANSIT_ALT_M (checked against the map)."""
    on_lawn = xy[0] < RETURN_HUB[0] and xy[1] < LAWN_NORTH_Y
    return on_lawn or math.dist(xy, LAUNCH_XYZ[:2]) > MAX_LEG_M - HOME_LEG_MARGIN_M


@functools.lru_cache(maxsize=4)
def _route_marks(route):
    """Metres along the route at each of its points."""
    marks = [0.0]
    for a, b in zip(route[:-1], route[1:]):
        marks.append(marks[-1] + math.dist(a[:2], b[:2]))
    return tuple(marks)


def home_path(xy):
    """The points to fly through from xy to the launch point, the launch point last. Pure.

    Within HOME_ROUTE_M of the person's route the way home is above the route itself (checked
    against the map at TRANSIT_ALT_M), joined at its nearest point and followed, in whichever
    direction is shorter, to a point with a clear straight line to the launch point
    (HOME_DIRECT), or back to the route's start and through RETURN_HUB. Anywhere else (before
    the handover) it is the hub or a straight line, as home_via_hub says."""
    launch = LAUNCH_XYZ[:2]
    index, off = nearest_route_point(xy)
    if off > HOME_ROUTE_M:
        return [RETURN_HUB, launch] if home_via_hub(xy) else [launch]
    points = [p[:2] for p in PERSON_ROUTE]
    marks = _route_marks(PERSON_ROUTE)
    best, best_m = None, marks[index] + math.dist(points[0], RETURN_HUB) + math.dist(RETURN_HUB,
                                                                                     launch)
    for first, last in HOME_DIRECT:
        for gate in range(first, min(last, len(points) - 1) + 1):
            length = abs(marks[gate] - marks[index]) + math.dist(points[gate], launch)
            if length < best_m:
                best, best_m = gate, length
    if best is None:
        way = points[:index + 1][::-1] + [RETURN_HUB]
    elif best >= index:
        way = points[index:best + 1]
    else:
        way = points[best:index + 1][::-1]
    return way[:1] + way[HOME_STEP_POINTS:-1:HOME_STEP_POINTS] + way[-1:] * (len(way) > 1) \
        + [launch]


def wrap_up_s(drone_xy):
    """Seconds the mission still needs once the person is told to stop: he comes to a stand,
    the autopilot settles, the pilot takes over, flies home, lands, and everything shuts down."""
    home_m = route_length([tuple(drone_xy)] + home_path(drone_xy))
    return (PURSUIT_SETTLE_S + PERSON_RUN_MPS / PERSON_STOP_MPS2 + WRAP_UP_S
            + home_m / WRAP_UP_SPEED_MPS)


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


def latlon_offset_ne(a, b):
    """(north, east) metres from position a to position b, each (lat deg, lon deg, ...)."""
    return (math.radians(b[0] - a[0]) * EARTH_RADIUS_M,
            math.radians(b[1] - a[1]) * EARTH_RADIUS_M * math.cos(math.radians(a[0])))


def off_target_m(drone_xy, person_xy, drone_geo, tracking):
    """How far (m) Tracking's position is from the real person, both taken relative to the
    drone: the map's vector from drone to person against Tracking's from the drone's own
    Geolocation position. World x is east, y is north."""
    north, east = latlon_offset_ne(drone_geo, tracking)
    return math.dist((east, north), (person_xy[0] - drone_xy[0], person_xy[1] - drone_xy[1]))


def is_off_target(error_m, true_range_m):
    """True when a Tracking position cannot be the person: further off than Tracking's range
    error allows, so it is something else (a tree)."""
    return error_m > max(OFF_TARGET_MIN_M, OFF_TARGET_FRACTION * true_range_m)


def euler_from_quaternion(q):
    """(roll, pitch, yaw) in radians of a unit quaternion (w, x, y, z), ZYX order: for PX4's
    attitude (body front-right-down in north-east-down) roll is right side down, pitch nose
    up, yaw clockwise from north."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quaternion_multiply(a, b):
    """a * b for (w, x, y, z) quaternions: the rotation that applies b, then a."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def gimbal_attitude(roll_rad, pitch_rad, roll_joint_rad, pitch_joint_rad):
    """The (w, x, y, z) attitude of the camera on its gimbal, as a gimbal reports it: roll and
    pitch against the horizon, yaw from the vehicle's heading. roll_rad and pitch_rad are the
    vehicle's (PX4's angles); the joints turn the camera from there, roll joint first, then
    the pitch joint it carries."""
    vehicle = quaternion_multiply(
        (math.cos(0.5 * pitch_rad), 0.0, math.sin(0.5 * pitch_rad), 0.0),
        (math.cos(0.5 * roll_rad), math.sin(0.5 * roll_rad), 0.0, 0.0))
    joints = quaternion_multiply(
        (math.cos(0.5 * roll_joint_rad), math.sin(0.5 * roll_joint_rad), 0.0, 0.0),
        (math.cos(0.5 * pitch_joint_rad), 0.0, math.sin(0.5 * pitch_joint_rad), 0.0))
    return quaternion_multiply(vehicle, joints)


def gimbal_joint_angles(roll_rad, pitch_rad, camera_pitch_rad=math.radians(CAMERA_PITCH_DEG)):
    """(roll joint, pitch joint) in radians that keep the camera level and looking
    camera_pitch_rad above the horizon while the vehicle is rolled and pitched (PX4's angles).
    The roll joint turns the camera right side down and the pitch joint nose up, each relative
    to the vehicle, so each takes the vehicle's own angle out; both stay inside the joints'
    stops."""
    roll = max(-GIMBAL_ROLL_LIMIT_RAD, min(GIMBAL_ROLL_LIMIT_RAD, -roll_rad))
    pitch = max(GIMBAL_PITCH_LIMITS_RAD[0],
                min(GIMBAL_PITCH_LIMITS_RAD[1], camera_pitch_rad - pitch_rad))
    return roll, pitch


class Spread:
    """Running standard deviation of a stream of numbers. Pure."""

    def __init__(self):
        self.n, self.total, self.squares = 0, 0.0, 0.0

    def add(self, value):
        self.n, self.total, self.squares = self.n + 1, self.total + value, \
            self.squares + value * value

    def mean(self):
        return self.total / self.n if self.n else 0.0

    def std(self):
        if self.n < 2:
            return 0.0
        mean = self.total / self.n
        return math.sqrt(max(0.0, self.squares / self.n - mean * mean))


def dashboard_errors(telemetry, drone_global, drone_xy, person_xy, now_utc, airborne_s=None):
    """What the web dashboard shows against the truth. Pure.

    telemetry is the parsed GET /api/telemetry/latest (None when it has nothing); drone_global
    is PX4's own (lat deg, lon deg, alt AMSL m); drone_xy and person_xy are the real world
    positions. Returns None without telemetry, else a dict:
      age_s        how old the dashboard's telemetry is;
      drone_m      how far its drone position is from PX4's (horizontal);
      alt_gap_m    its drone altitude minus PX4's AMSL altitude (the geoid height, constant
                   while the altitude is right);
      person_m     how far its person position is from the real person, both relative to
                   the drone (None when it shows no person);
      distance_m   its distance to the person minus the real horizontal distance (or None);
      flight_s     its flight time minus airborne_s, the seconds since this program saw the
                   drone climb away (None when either is missing). PX4 counts from lift-off,
                   so a few seconds more is right; anything else is a wrong clock."""
    if not telemetry:
        return None
    shown = (telemetry["latitude"], telemetry["longitude"], telemetry["altitude_m"])
    out = {"age_s": None, "drone_m": latlon_range_m(drone_global, shown),
           "alt_gap_m": shown[2] - drone_global[2], "person_m": None, "distance_m": None,
           "flight_s": None}
    if airborne_s is not None and telemetry.get("flight_time_s") is not None:
        out["flight_s"] = telemetry["flight_time_s"] - airborne_s
    stamp = telemetry.get("received_at")
    if stamp:
        import datetime
        at = datetime.datetime.fromisoformat(stamp.replace("Z", "+00:00"))
        out["age_s"] = (now_utc - at).total_seconds()
    if telemetry.get("target_latitude") is not None \
            and telemetry.get("target_longitude") is not None:
        target = (telemetry["target_latitude"], telemetry["target_longitude"])
        out["person_m"] = off_target_m(drone_xy, person_xy, shown, target)
        if telemetry.get("target_distance_m") is not None:
            out["distance_m"] = telemetry["target_distance_m"] - math.dist(drone_xy, person_xy)
    return out


def note_dashboard(summary, errors):
    """Fold one dashboard_errors() result into the mission summary (the worst of each). Pure."""
    summary["dashboard_checks"] = summary.get("dashboard_checks", 0) + 1
    if errors is None:
        summary["dashboard_empty"] = summary.get("dashboard_empty", 0) + 1
        return
    if errors["person_m"] is None:
        summary["dashboard_no_person"] = summary.get("dashboard_no_person", 0) + 1
    summary.setdefault("dashboard_alt_gap_first_m", round(errors["alt_gap_m"], 1))
    drift = abs(errors["alt_gap_m"] - summary["dashboard_alt_gap_first_m"])
    for key, value in (("dashboard_max_age_s", errors["age_s"]),
                       ("dashboard_max_drone_error_m", errors["drone_m"]),
                       ("dashboard_max_alt_drift_m", drift),
                       ("dashboard_max_person_error_m", errors["person_m"]),
                       ("dashboard_max_distance_error_m",
                        None if errors["distance_m"] is None else abs(errors["distance_m"])),
                       ("dashboard_max_flight_time_error_s",
                        None if errors.get("flight_s") is None else abs(errors["flight_s"]))):
        if value is not None:
            summary[key] = round(max(summary.get(key, 0.0), value), 1)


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


def plan_text():
    """The mission plan as text, with distances and rough times (--plan)."""
    search = (SEARCH_ENTRY,) + SEARCH_ROUTE
    transit = math.dist(LAUNCH_XYZ[:2], SEARCH_ENTRY)
    path = PersonPath()
    back = route_length([PERSON_ROUTE[-1][:2]] + home_path(PERSON_ROUTE[-1][:2]))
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
        ("autopilot closes in", "person stands %.0f s, autopilot holds %.0f m"
         % (FOLLOW_SETTLE_S, FOLLOW_DISTANCE_M), FOLLOW_SETTLE_S),
        ("person runs", "%.0f m: streets, footbridge, park; %.1f m/s rising to "
         "%.1f m/s, walking the tight turns" % (path.lead_m, PERSON_WALK_MPS, PERSON_RUN_MPS),
         path.lead_m / (0.9 * PERSON_RUN_MPS)),
        ("fly back, land", "%.0f m at %.0f m/s, %.0f m up" % (back, TRANSIT_SPEED_MPS,
                                                               TRANSIT_ALT_M),
         back / TRANSIT_SPEED_MPS + 80),
    ]
    total = sum(r[2] for r in rows)
    lines = ["%-22s %-74s ~%3.0f s" % row for row in rows]
    lines.append("total: about %.0f minutes if the search flies every track (it usually finds "
                 "the person on the first); the person is stopped early when needed, so it "
                 "ends by %.0f minutes on the wall clock"
                 % (total / 60.0, MISSION_TARGET_S / 60.0))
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


def dashboard_latest():
    """The dashboard's latest telemetry (what its page shows), parsed; None when it has none
    or does not answer. The only place this program reads the dashboard."""
    import json
    import urllib.request
    try:
        with urllib.request.urlopen(DASHBOARD_URL + "/api/telemetry/latest",
                                    timeout=DASHBOARD_TIMEOUT_S) as reply:
            return json.loads(reply.read().decode("utf-8"))
    except (OSError, ValueError):
        return None


def dashboard_up():
    """True when something already answers on the web dashboard's local port."""
    import socket
    try:
        with socket.create_connection(DASHBOARD_ADDRESS, timeout=1.0):
            return True
    except OSError:
        return False


def world_up():
    rc, out = run(["gz", "service", "-l"], timeout=10.0)
    return rc == 0 and ("/world/%s/create" % WORLD) in out.split()


def bring_up(gui):
    say("starting the simulator (%s) in Big Spring Park, drone at x=%.0f y=%.0f"
        % ("with the Gazebo window" if gui else "headless", *LAUNCH_XYZ[:2]))
    env = {"PX4_GZ_WORLDS": WORLDS_DIR, "PX4_GZ_WORLD": WORLD,
           "PX4_GZ_MODEL_POSE": model_pose(), "HALO_SIM_WAIT_S": str(int(WORLD_WAIT_S))}
    if GIMBAL:
        env.update(PX4_SIM_MODEL=GIMBAL_SIM_MODEL, PX4_SYS_AUTOSTART=GIMBAL_AUTOSTART)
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
    if GIMBAL:
        global gimbal
        gimbal = Gimbal()
        gimbal.start()
        say("camera gimbal: stabilising, %.0f deg below the horizon" % -CAMERA_PITCH_DEG)
        # Tracking takes the camera's angle from the gimbal's report, so no fixed mount pitch
        start("tracking", ["ros2", "launch", "tracking", "tracking.launch.py",
                           "use_sim_time:=true", "camera_pitch_deg:=0.0",
                           "gimbal_attitude_topic:=" + GIMBAL_ATTITUDE_TOPIC])
    else:
        # the same arguments as the `tracking` alias: sim clock, camera mounted 15 deg down
        start("tracking", ["ros2", "launch", "tracking", "tracking.launch.py",
                           "use_sim_time:=true", "camera_pitch_deg:=%.1f" % CAMERA_PITCH_DEG])
    start("perception", ["ros2", "launch", "perception", "perception.launch.py",
                         "timing_report_s:=%.0f" % PERCEPTION_TIMING_S]
          + (["overlay:=true"] if gui else []))
    if dashboard_up():
        say("the web dashboard is already running on %s" % DASHBOARD_URL)
    elif os.access(DASHBOARD_PYTHON, os.X_OK):
        start("groundstation", [GROUNDSTATION])
        deadline = time.monotonic() + DASHBOARD_WAIT_S
        while time.monotonic() < deadline and not dashboard_up():
            time.sleep(0.5)
        if dashboard_up():
            say("web dashboard on %s" % DASHBOARD_URL)
        else:
            say("THE WEB DASHBOARD DID NOT START, see %s/groundstation.log; flying without it"
                % LOG_DIR)
    else:
        say("no web dashboard: %s is missing (see GroundstationAPI/README.md)"
            % DASHBOARD_PYTHON)
    start("ui", ["ros2", "launch", "ui", "ui.launch.py"])
    # the camera as Perception sees it, with the detected box drawn on it: the web dashboard
    # shows the same picture, so the window on the desktop is off unless PERCEPTION_WINDOW
    if gui and PERCEPTION_WINDOW:
        start("perception_view", ["ros2", "run", "perception", "debug_view"],
              {"DISPLAY": os.environ.get("DISPLAY", ":0")})


def tear_down():
    say("shutting the simulator down")
    if gimbal is not None:
        gimbal.stop()
    for name in ("movement", "perception_view", "ui", "groundstation", "tracking",
                 "geolocation", "perception", "sim_links", "fly"):
        stop(name)
    run(["ros2", "daemon", "stop"], timeout=15.0)
    time.sleep(2.0)
    left = leftovers()
    say("nothing left running" if not left else "LEFT RUNNING: " + "; ".join(l[:70] for l in left))
    return not left


# ================================================================================================
# The gimbal: keeps the camera level and tells Tracking where it points
# ================================================================================================

class Gimbal:
    """Stabilises the camera gimbal of the simulated drone, from its own thread.

    For every attitude PX4 publishes it commands the gimbal's roll and pitch joints so the
    camera stays level, CAMERA_PITCH_DEG below the horizon, facing where the drone faces; and
    it reports where the camera really points on GIMBAL_ATTITUDE_TOPIC, the way a gimbal
    reports to PX4, for Tracking: the drone's attitude turned by the joint angles the simulator
    measures (the commanded ones until those arrive). It also listens to the camera's own
    motion sensor to measure how steady it is.
    Simulator only: the joint topics are Gazebo's.
    """

    def __init__(self):
        self.commands = 0
        self.measured = 0                          # reports built from measured joint angles
        self.joints = None                         # (roll joint, pitch joint, time.monotonic())
        self.camera_angles = (Spread(), Spread())  # reported camera roll, pitch, degrees
        self.vehicle = (Spread(), Spread())        # roll, pitch of the drone, degrees
        self.camera = (Spread(), Spread())         # roll, pitch of the camera, degrees
        self._thread = None
        self._executor = None
        self.error = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        try:
            import rclpy
            from gz.msgs10.double_pb2 import Double
            from gz.msgs10.imu_pb2 import IMU
            from gz.msgs10.model_pb2 import Model
            from gz.transport13 import Node
            from px4_msgs.msg import GimbalDeviceAttitudeStatus, VehicleAttitude
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
            gz = Node()
            roll_pub = gz.advertise(GIMBAL_COMMAND_TOPIC % "roll", Double)
            pitch_pub = gz.advertise(GIMBAL_COMMAND_TOPIC % "pitch", Double)

            def on_camera(msg):
                o = msg.orientation
                roll, pitch, _ = euler_from_quaternion((o.w, o.x, o.y, o.z))
                self.camera[0].add(math.degrees(roll))
                self.camera[1].add(math.degrees(pitch))

            def on_joints(msg):
                found = {j.name: j.axis1.position for j in msg.joint}
                if GIMBAL_ROLL_JOINT in found and GIMBAL_PITCH_JOINT in found:
                    self.joints = (found[GIMBAL_ROLL_JOINT], found[GIMBAL_PITCH_JOINT],
                                   time.monotonic())

            gz.subscribe(IMU, GIMBAL_IMU_TOPIC, on_camera)
            gz.subscribe(Model, GIMBAL_JOINT_STATE_TOPIC, on_joints)
            self._gz = gz                       # keeps the subscription alive
            context = rclpy.Context()           # its own: the pilot spins the default one
            # no ROS signal handlers: this program handles Ctrl+C itself (see main)
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("bigspring_gimbal", context=context)
            out = node.create_publisher(GimbalDeviceAttitudeStatus, GIMBAL_ATTITUDE_TOPIC,
                                        qos_profile_sensor_data)

            def on_attitude(msg):
                roll, pitch, yaw = euler_from_quaternion(tuple(float(v) for v in msg.q))
                roll_joint, pitch_joint = gimbal_joint_angles(roll, pitch)
                roll_pub.publish(Double(data=roll_joint))
                pitch_pub.publish(Double(data=pitch_joint))
                joints = self.joints
                if joints is not None and time.monotonic() - joints[2] <= GIMBAL_JOINT_FRESH_S:
                    roll_joint, pitch_joint = joints[0], joints[1]
                    self.measured += 1
                q = gimbal_attitude(roll, pitch, roll_joint, pitch_joint)
                report = GimbalDeviceAttitudeStatus()
                report.timestamp = msg.timestamp
                report.device_flags = GIMBAL_FLAG_YAW_IN_VEHICLE_FRAME
                report.q = [float(v) for v in q]
                out.publish(report)
                camera_roll, camera_pitch, _ = euler_from_quaternion(q)
                self.camera_angles[0].add(math.degrees(camera_roll))
                self.camera_angles[1].add(math.degrees(camera_pitch))
                self.commands += 1
                self.vehicle[0].add(math.degrees(roll))
                self.vehicle[1].add(math.degrees(pitch))

            node.create_subscription(VehicleAttitude, VEHICLE_ATTITUDE_TOPIC, on_attitude,
                                     qos_profile_sensor_data)
            self._executor = SingleThreadedExecutor(context=context)
            self._executor.add_node(node)
            self._executor.spin()
        except Exception as err:   # noqa: BLE001 - the mission's checks report a dead gimbal
            self.error = "%s: %s" % (type(err).__name__, err)

    def stop(self):
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)

    def report(self, summary):
        """How steady the camera was against the drone, into the mission summary."""
        summary["gimbal_commands"] = self.commands
        summary["gimbal_measured"] = self.measured
        if self.camera_angles[0].n:
            summary["camera_roll_deg"] = round(self.camera_angles[0].mean(), 2)
            summary["camera_pitch_deg"] = round(self.camera_angles[1].mean(), 2)
            summary["camera_angle_std_deg"] = round(math.hypot(
                self.camera_angles[0].std(), self.camera_angles[1].std()), 2)
        if self.error:
            summary["gimbal_error"] = self.error
        summary["drone_tilt_std_deg"] = round(math.hypot(self.vehicle[0].std(),
                                                         self.vehicle[1].std()), 2)
        if self.camera[0].n:
            summary["camera_tilt_std_deg"] = round(math.hypot(self.camera[0].std(),
                                                              self.camera[1].std()), 2)


gimbal = None      # the running Gimbal, when GIMBAL is on


# ================================================================================================
# The person: the animated actor from Perception/scripts/walk_person.py, driven by PersonScript
# ================================================================================================

class Person:
    """Spawns the animated person and moves him from a thread, on the simulator's clock."""

    def __init__(self):
        spec = importlib.util.spec_from_file_location("walk_person", WALK_PERSON)
        self.wp = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.wp)
        self.script = PersonScript()
        self.lock = threading.Lock()
        self.sim_s = None                  # the simulator's clock, seconds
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
                speed = self.script.speed()
                x, y, z, face = self.script.x, self.script.y, self.script.z, self.script.face
            if moved <= 0.0:
                self._set_anim("idle")
            elif speed >= PERSON_RUN_ANIM_MPS:
                self._set_anim("run")
            else:
                self._set_anim("walk")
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

    def start_moving(self):
        with self.lock:
            self.script.start_moving()
        say("setting off: up the dirt path to the road, round the park by the streets, over "
            "the footbridge and back across the lawn", "person")

    def stop(self):
        with self.lock:
            self.script.stop()

    def distance_m(self):
        with self.lock:
            return self.script.s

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
        self.truth_xy = None       # callable: the person's real world (x, y), set by main()
        self.positions = 0         # Tracking positions checked against it...
        self.off_target = 0        # ...and how many were not the person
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
        from rclpy.signals import SignalHandlerOptions
        self.rclpy = rclpy
        # no ROS signal handlers: on Ctrl+C this program still needs ROS to hand the
        # drone back and land it (see main for its own handlers)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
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
            if self.truth_xy is not None and self.geo and self.local is not None:
                person_xy, drone_xy = self.truth_xy(), self.xy()
                error = off_target_m(drone_xy, person_xy, self.geo, self.tracking)
                self.positions += 1
                self.off_target += is_off_target(error, math.dist(drone_xy, person_xy))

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


def fly_autopilot(pilot, person, summary, end_by=None):
    """Movement flies; the pilot only watches, ready to take over. Runs the person's script:
    stand, set off, run his route (and laps, if PERSON_LOOP has any), and stop: at the end of
    the route, or sooner when the mission would otherwise run past end_by (wall clock, as
    time.monotonic()). With laps he is never stopped before he is on them, and end_by None
    stops him as soon as he is. Raises RuntimeError when the pilot has to take over."""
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

        if gap <= FOLLOW_OK_M and phase != "stopped":
            close_since = close_since if close_since is not None else now
            if now - close_since >= FOLLOW_OK_S and not summary["followed"]:
                summary["followed"] = True
                say("autopilot is following: %.1f m from the person" % gap)
        else:
            close_since = None
        if phase == "stand" and elapsed >= FOLLOW_SETTLE_S:
            person.start_moving()
        elif phase in ("move", "stopping"):
            summary["max_pursuit_gap_m"] = max(summary.get("max_pursuit_gap_m", 0.0), gap)
            on_laps = bool(PERSON_LOOP) and person.distance_m() >= route_length(PERSON_ROUTE)
            if end_by is None:
                time_up = on_laps
            else:
                time_up = ((on_laps or not PERSON_LOOP)
                           and wall >= end_by - wrap_up_s(pilot.xy()))
            if phase == "move" and time_up:
                say("time to wrap up: the person slows to a stand after %.0f m"
                    % person.distance_m())
                person.stop()
        elif phase == "stopped":
            if stopped_at is None:
                stopped_at = now
                say("the person has stopped; autopilot is %.1f m behind" % gap)
            elif now - stopped_at >= PURSUIT_SETTLE_S:
                summary.update(pursued=gap <= PURSUIT_OK_M, pursuit_end_gap_m=gap,
                               person_distance_m=person.distance_m())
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
            if pilot.global_pos is not None:
                import datetime
                shown = dashboard_latest()
                airborne = summary.get("climbed_at")
                errors = dashboard_errors(shown, pilot.global_pos, pilot.xy(), person.xy(),
                                          datetime.datetime.now(datetime.timezone.utc),
                                          None if airborne is None else wall - airborne)
                note_dashboard(summary, errors)
                if errors is None:
                    say("    dashboard: no telemetry")
                else:
                    say("    dashboard: %.1f s old; drone %.1f m off; person %s; battery %s, "
                        "flight time %s"
                        % (errors["age_s"] if errors["age_s"] is not None else float("nan"),
                           errors["drone_m"],
                           "not shown" if errors["person_m"] is None else
                           "%.1f m off, distance %+.1f m" % (errors["person_m"],
                                                             errors["distance_m"] or 0.0),
                           "%.0f %%" % shown["battery_percent"]
                           if shown.get("battery_percent") is not None else "none",
                           "none" if shown.get("flight_time_s") is None else
                           "%.0f s" % shown["flight_time_s"] if errors["flight_s"] is None else
                           "%.0f s (%+.0f s against this program's)"
                           % (shown["flight_time_s"], errors["flight_s"])))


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
    """Climb above everything and fly to the launch point along home_path. Bounded like any
    leg."""
    say("climbing to %.0f m and flying back to the launch point" % TRANSIT_ALT_M)
    pilot.fly_to(pilot.xy(), TRANSIT_ALT_M, TRANSIT_SPEED_MPS, float("nan"))
    way = home_path(pilot.xy())
    for point in way[:-1]:
        if math.dist(pilot.xy(), point) > PASS_M:
            pilot.fly_to(point, TRANSIT_ALT_M, TRANSIT_SPEED_MPS, arrive_m=PASS_M)
    pilot.fly_to(way[-1], TRANSIT_ALT_M, TRANSIT_SPEED_MPS, arrive_m=1.5)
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
    summary["climbed"] = True
    summary["climbed_at"] = time.monotonic()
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
    fly_autopilot(pilot, person, summary, args.end_by)


def bring_down(pilot, summary):
    """Autopilot off, fly home (or, on a second Ctrl+C, stay), land, disarm."""
    if pilot.link is None or pilot.local is None:
        stop("movement", first=signal.SIGINT)
        return
    pilot.pump()
    # height_m() is measured from the launch point and the streets drop up to 5 m below it, so
    # a drone following someone there reads "0.5 m up" while flying: go by the climb instead
    if pilot.armed and (summary.get("climbed") or pilot.height_m() > 1.0):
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
    ap.add_argument("--headless", action="store_true", help="no Gazebo window")
    ap.add_argument("--plan", action="store_true", help="print the plan and exit")
    ap.add_argument("--linger", type=float, default=20.0, metavar="S",
                    help="seconds to keep the window up after landing (default %(default)s)")
    args = ap.parse_args(argv)
    print(plan_text())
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
    args.end_by = started + MISSION_TARGET_S
    pilot, person = Pilot(), Person()
    pilot.truth_xy = person.xy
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
    summary.pop("climbed_at", None)
    if gimbal is not None:
        gimbal.report(summary)
    summary["tracking_positions"] = pilot.positions
    summary["off_target_positions"] = pilot.off_target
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
