# movement

Follows a tracked person: turns to centre them, approaches or retreats to a safe distance, and holds
position while scanning if tracking is lost. It commands the vehicle only over MAVLink (MAVSDK
offboard velocity), never through ROS. The control math is in `include/movement/follow_logic.hpp`.

Language: C++ (MAVSDK, control loop).
Maintainer: Lisa.

## Behaviour

Every 100 ms (`kLoopPeriod`) the node, in this order:
1. Needs a live vehicle that is armed and in the air. It sends nothing otherwise. With
   `auto_arm_takeoff:=true` it arms and takes off first; the default is off, so a human arms in
   QGroundControl.
2. Starts offboard: a zero velocity setpoint, then offboard mode.
3. **Target seen** (tracking and drone position both newer than `target_timeout_ms`, drone heading
   known, camera intrinsics known; see "Input: tracked position"):
   - If the person is more than 3% of the image half-width from centre, turn in place to face them.
     No forward or sideways movement is commanded while turning.
   - Once centred, move forward or backward to hold `safe_distance_m`. Ignore distance errors within
     0.3 m to prevent small range fluctuations from causing constant motion. Speed is capped at
     `max_forward_m_s`, with distance first clamped to `[min_distance_m, max_distance_m]`.
   - No valid range means no forward movement.
   - With `altitude_follow_enabled:=true`, adjust altitude to hold the configured clearance above
     the estimated top of the person. Tracking reports the estimated centre, so the target altitude
     is `person altitude + person_height_m / 2 + head_clearance_m`.
4. **Target lost**: hold position and yaw at `search_yaw_rate_deg_s` until the target returns. If
   `last_known_search_s` is enabled, first sweep around the last known direction, then continue the
   in-place yaw scan.
5. Sends the result as a body-frame velocity. Roll/pitch compensation keeps the vertical component
   aligned with NED despite the vehicle's tilt; speed and acceleration are bounded.

On Ctrl+C or exit it leaves offboard, which returns PX4 to Hold.

### Orbit mode

With `orbit_enabled:=true` (launch: `orbit:=true`) a person in view is circled instead of held in
place. This mode intentionally moves sideways; it is off by default.

- **Radius** is `safe_distance_m`, held with the same forward law as follow.
- **Speed** is sideways, `2 pi r / orbit_period_s`, capped by `max_orbit_speed_m_s`.
- **Direction** is counter-clockwise (seen from above) unless `orbit_clockwise`.
- **Yaw is closed-loop on the image only**: proportional plus integral on the pixel offset of the
  person, nothing guessed open-loop. The camera therefore keeps the person centred wherever they
  are, also when they move. Keeping a fixed forward camera on a point while circling it means the
  heading turns once per lap; that is geometry, and the controller finds the rate itself. The
  integral is cleared whenever the target is lost.
- Without a valid range it only keeps the person centred (no orbit motion).

The default lap is 30 s: at 6 m that is 1.26 m/s sideways. Orbit has its own cap
(`max_orbit_speed_m_s`, default 1.5, hard cap 2.0). A tighter radius or a longer period lowers the
speed; a lap that would need more than the cap simply takes longer.

### Search around the last known direction

With `last_known_search_s > 0` (default 0 = off), losing the target first sweeps the nose by
`last_known_sweep_deg` (60) either side of where the person was last seen, at
`last_known_rate_deg_s` (20), initially toward the side they were drifting to. Only yaw is
commanded. If that finds nothing within `last_known_search_s`, the in-place yaw scan takes over.
Seeing the person again ends the search and resumes following.

### Input: tracked position

Movement follows Tracking's person position, not the camera image. Each control step it turns three
inputs into the pixel column and range the controller uses, then runs the follow or orbit controller:

- person: `/tracking/position` (`tracking_msgs/TrackingState`, LLA)
- drone: `/geolocation/position` (`geolocation_msgs/GeolocationState`, LLA)
- drone heading: MAVSDK telemetry `attitude_euler().yaw_deg` (degrees from true north, clockwise)
- drone roll and pitch: MAVSDK attitude, used to compensate the altitude command

Synthesis (`include/movement/target_geometry.hpp`):
1. North and east offset of the person from the drone (WGS84 radii at the mean latitude).
2. World bearing `atan2(east, north)`, minus the heading, wrapped to (-180, 180].
3. Pixel column `cx + fx * tan(relative bearing)` from `camera_info` (bearing clamped to +-89 deg).
4. Range = horizontal ground distance (altitude is ignored, not the slant range).

Rules:
- **Out of view**: the range is given only while the column is inside the image. A target behind or
  beside the drone gets no range, so follow mode only yaws toward them; forward movement requires a
  valid range. Orbit mode is unchanged.
- **Heading freshness**: the MAVSDK attitude timestamp must keep advancing. If it stops for longer
  than `heading_timeout_s` (the stream died while the link stayed up) the heading counts as
  unknown and the lost-target search runs; a new link also starts without a heading.
- **Too close**: nearer than 0.5 m the bearing is meaningless, so the target is taken as centred with
  no range (hover).
- **Error gate**: `max_target_error_m` (0 = off) drops a tracking message whose 3-sigma ECEF error
  norm is above the limit; non-finite or negative errors are always dropped. A dropped message does
  not refresh the target, so it goes stale and the search starts.
- **Fresh** means tracking and geolocation were both received (node time, never the header stamp)
  within `target_timeout_ms`, the heading is known and `camera_info` is usable. Anything else runs
  the lost-target search above.
- The camera is assumed to face along the body axis (no mount-yaw parameter), so the heading is the
  camera heading. `camera_info` supplies only intrinsics (centre x, focal x, width).
- The follow distance is the horizontal ground range to the tracked person.

Other behaviour:
- Offboard is restarted after a landing and new take-off.
- Search yaw and every movement limit have a hard cap in code (`follow_logic.hpp`), whatever the
  parameters say.
- A lost vehicle link sends nothing and re-enters offboard when it returns.
- `search_timeout_s` (default `0`, scan forever) can hand back to Hold after that long, until the
  target is seen again.
- Timing uses ROS time; arming and take-off are off by default.

## Interface

| Direction | What | Notes |
| --- | --- | --- |
| in | `/tracking/position` (`tracking_msgs/TrackingState`) | person LLA + ECEF 3-sigma error |
| in | `/geolocation/position` (`geolocation_msgs/GeolocationState`) | drone LLA + ECEF 3-sigma error |
| in | `/camera/front/camera_info` (`sensor_msgs/CameraInfo`) | image centre, width, focal length x |
| in | vehicle telemetry | MAVLink: armed, in air, heading |
| out | velocity setpoints, offboard start/stop | MAVLink only |

No topics are published.

## Parameters

| Name | Default | Meaning |
| --- | --- | --- |
| `mavsdk_url` | `udpin://0.0.0.0:14540` | MAVSDK connection (SITL); change for HITL / hardware |
| `heading_timeout_s` | `1.0` | attitude stream older than this (timestamp not advancing) = heading unknown; clamped to 0.1-10 s; read by `main.cpp`, not the node |
| `tracking_topic` | `/tracking/position` | person position input |
| `geolocation_topic` | `/geolocation/position` | drone position input |
| `max_target_error_m` | `0.0` | drop a tracking message whose 3-sigma error norm exceeds this (0 = off, max 1000) |
| `camera_info_topic` | `/camera/front/camera_info` | intrinsics input |
| `safe_distance_m` | `6.0` | distance to hold from the person |
| `min_distance_m` / `max_distance_m` | `4.0` / `9.0` | clamp applied to the measured distance (hard caps 2 / 30) |
| `max_forward_m_s` | `0.7` | forward speed limit (hard cap 8.0) |
| `max_yaw_rate_deg_s` | `45.0` | yaw rate limit (hard cap 90) |
| `target_timeout_ms` | `800` | a tracking or geolocation message older than this counts as lost |
| `search_yaw_rate_deg_s` | `25.0` | yaw rate while scanning in place |
| `last_known_search_s` | `0.0` | time to sweep around the last known direction before scanning (0 = off, max 60) |
| `last_known_sweep_deg` | `60.0` | sweep half-angle (max 180) |
| `last_known_rate_deg_s` | `20.0` | sweep yaw rate (capped at `max_yaw_rate_deg_s`) |
| `orbit_enabled` | `false` | circle the person instead of following |
| `orbit_period_s` | `30.0` | time for one lap (5-600 s) |
| `orbit_clockwise` | `false` | direction, seen from above |
| `max_orbit_speed_m_s` | `1.5` | sideways speed cap while orbiting (hard cap 2.0) |
| `altitude_follow_enabled` | `false` | enable bounded altitude following; false preserves the existing hardware behavior |
| `person_height_m` | `1.75` | assumed height used to convert tracked centre altitude to head altitude |
| `head_clearance_m` | `2.0` | altitude maintained above the estimated head while Tracking is fresh |
| `vertical_gain` | `0.4` | down speed per metre of altitude error |
| `vertical_deadband_m` | `0.5` | altitude error below which vertical motion stops |
| `max_vertical_speed_m_s` | `0.3` | vertical speed cap (hard cap 0.5) |
| `max_vertical_accel_m_s2` | `0.25` | vertical acceleration cap (hard cap 1.0; 0 = off) |
| `search_timeout_s` | `0.0` | `0` = scan until found; otherwise hand back to Hold after this long |
| `auto_arm_takeoff` | `false` | arm and take off by itself; leave off, a human arms the vehicle |

## Run

```
simstack up --gui                    # sim stack: fly, simlinks, perception, geolocation, tracking, ui
                                     # (or start those by hand, see the root README)
# arm and take off in QGroundControl, or: sitl_vehicle arm / sitl_vehicle takeoff 5
movement                             # SITL alias enables bounded altitude follow
ros2 run movement movement_node --ros-args -p safe_distance_m:=8.0
ros2 launch movement movement.launch.py altitude_follow_enabled:=true  # opt in explicitly
```

It needs the whole stack: simlinks, geolocation, tracking (which needs perception) and the vehicle
airborne. The workspace SITL `movement` alias enables bounded altitude follow, while direct launches
and hardware default to altitude hold. Tracking uses the matching 15-degree downward camera mount
in the workspace SITL setup. Without fresh tracking and geolocation it runs the target-lost search
and holds altitude.

### Handoff (pilot to autopilot and back)

```
handoff                 # engage: Movement with config/pursuit.yaml + altitude follow, in this terminal
handoff --force         # engage without the airborne check (only if /fmu topics are unavailable)
handoff release         # from any terminal: stop that Movement, which asks PX4 for Hold (Ctrl+C in
                        # the handoff terminal does the same); check the mode in QGroundControl,
                        # then switch to Position and fly by hand
handoff status          # engaged / released
```

`scripts/handoff` engages only when PX4 reports the vehicle airborne
(`/fmu/out/vehicle_land_detected` says `landed: false`, from `simlinks`); if it cannot tell, it
refuses unless given `--force`. `release` stops only the Movement that `handoff` started (pid in
`/tmp/halo-handoff.pid`). If the vehicle lands while engaged, Movement waits and takes control
again at the next takeoff, so run `handoff release` after landing. Engage only with the person in
view: Movement takes offboard at once and scans in place if it cannot see them.

`config/pursuit.yaml` (SITL only) lets the drone chase a running person: up to 6.5 m/s forward
(the hard ceiling in code is 8 m/s), `forward_gain` 0.8, `max_distance_m` 20, and a 25 m
`max_target_error_m` gate. Whenever an acceleration limit is set, the approach speed is also
capped so the drone can stop before `min_distance_m` after 0.5 s of latency
(`stoppingSpeedCap`), so it trails a 5.9 m/s runner by about 16 m and closes to 6 m when they
stop. The follow law still stops forward motion while the person is more than 3% off centre, so a
runner who turns sharply makes the drone pause to turn. Altitude follow is relative to the
person's ground, so on a downhill chase the drone's own clearance shrinks. The code defaults
(0.7 m/s, no acceleration limit) are unchanged.

## Test

```
cd /opt/ros2_ws && colcon test --packages-select movement && colcon test-result --verbose
```
CI: `.github/workflows/movement-tests.yml`.

## Tuning

The gains are parameters: `forward_gain`, `yaw_gain`, `orbit_yaw_ki`, plus optional
acceleration limits `max_forward_accel_m_s2`, `max_strafe_accel_m_s2`, `max_yaw_accel_deg_s2` (0 = off)
that smooth the commands, and `command_smoothing_s` (low-pass time constant after those limits,
0 = off, at most 2 s) that rounds off the acceleration steps so jerk stays low. The low-pass only lags
the command and never exceeds a speed or acceleration limit, but it adds delay to the control loop:
too large a value makes the follower overshoot or lose the person, so change it only together with
the gains (`movement_tune` scores that). Hard ceilings in `follow_logic.hpp` still apply.

`approach_offset_limit` (default 0, at most 1) sets how follow mode mixes turning and moving. At 0
the drone turns in place until the person is within 3% of the image centre and only then closes
the range, so it stops whenever the person drifts off centre. Above 0 it keeps closing while it
turns: the range speed fades linearly to zero when the person is that fraction of the half image
width off centre (`config/pursuit.yaml` uses 0.5). Every speed and stopping limit still applies.

`hold_brake_accel_m_s2` (default 0 = off, at most 5) stops the drone overshooting the safe distance
when it arrives fast, for example straight after a handover. The approach speed is capped at what
can still be braked to a stop at the safe distance at that rate, after 0.5 s of latency. Keep it
below `max_forward_accel_m_s2` (`config/pursuit.yaml` uses 1.5 with a 2.0 limit). It only lowers
the approach speed: a fast runner is trailed a little further back.

`config/sim_tuned.yaml` holds values tuned **for the simulator**, for smooth motion. Load it with
`ros2 launch movement movement.launch.py params_file:=<path to config/sim_tuned.yaml>`
(`sim_check --tuned` does). They may need retuning for hardware, a different camera rate, or other
PX4 gains.

`movement_tune` (built with the package, no ROS or sim needed) runs the real controller against a
model of the drone and camera and prints the smoothest settings that still keep the person within
12 degrees of the image centre, hold the range within 1 m, settle a step in 12 s and keep orbit laps
on time, on slow, nominal and fast vehicle models:

```bash
ros2 run movement movement_tune              # search
ros2 run movement movement_tune 1.0 0.5 20 0.3 0.3 30 0.2   # yaw fwd ki a_fwd a_str a_yaw [smoothing_s]
```

The plant numbers at the top of `tools/tune_movement.cpp` (velocity and yaw lag, detection rate
and latency) are assumptions: fit them to a flight trace and rerun. Finding: the P-only forward gain
0.35 cannot hold range on a person walking at 0.5 m/s (steady lag about 1.4 m); 0.5 can.
