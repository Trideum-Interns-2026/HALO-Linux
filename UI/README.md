# ui

The UI service's ROS side. A bridge node that reads the drone position (Geolocation) and the
person position (Tracking), translates them to JSON and posts them over HTTP to the ground-station
web API in [`GroundstationAPI/`](../GroundstationAPI/README.md), which serves the website.
The UI never talks to ROS or the vehicle directly, and this node never commands the vehicle.

The dashboard shows only vehicle position, tracked target position and distance, battery remaining
percentage and estimated minutes left, flight time, and last telemetry time. Target distance is
calculated as the straight-line WGS84 distance between the drone and target positions. Flight time
uses PX4's takeoff and system timestamps and freezes when PX4 reports the vehicle landed. When
the two are on different clocks (uXRCE-DDS time synchronisation rewrites the message timestamp
to wall-clock time, while `takeoff_time` stays time since boot) the bridge counts on its own
clock from when it first saw that takeoff, so a bridge started mid-flight under-reports.

## Topics

| Direction | Topic | Type | QoS |
| --- | --- | --- | --- |
| in | `/geolocation/position` | `geolocation_msgs/GeolocationState` | reliable, depth 10 |
| in | `/tracking/position` | `tracking_msgs/TrackingState` | reliable, depth 10 |
| in | `/fmu/out/battery_status_v1` | `px4_msgs/BatteryStatus` | sensor-data QoS |
| in | `/fmu/out/vehicle_status_v4` | `px4_msgs/VehicleStatus` | sensor-data QoS |
| in | `/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | sensor-data QoS |
| in | `/perception/debug_image/compressed` | `sensor_msgs/CompressedImage` | annotated JPEG camera feed |
| out | HTTP `POST` to `api_url` | JSON, see the web API's `Telemetry` model | n/a |
| out | HTTP `POST` to `camera_api_url` | JPEG bytes | n/a |

Nothing is posted until there is a fresh drone position. The person's fields are left out when
Tracking has no fresh position. Error bounds are not forwarded yet.

## Parameters

| Name | Default | Meaning |
| --- | --- | --- |
| `geolocation_topic` | `/geolocation/position` | Drone position input |
| `tracking_topic` | `/tracking/position` | Person position input |
| `battery_status_topic` | `/fmu/out/battery_status_v1` | PX4 battery status input |
| `vehicle_status_topic` | `/fmu/out/vehicle_status_v4` | PX4 takeoff and system timestamps |
| `land_detected_topic` | `/fmu/out/vehicle_land_detected` | Freeze flight time when landed |
| `api_url` | `http://127.0.0.1:8000/api/telemetry` | Web API endpoint (launch arg `api_url:=`) |
| `camera_topic` | `/perception/debug_image/compressed` | Annotated compressed camera image input |
| `camera_api_url` | `http://127.0.0.1:8000/api/camera/frame` | JPEG frame upload endpoint |
| `camera_post_rate_hz` | `10.0` | Maximum rate for forwarding camera frames |
| `post_rate_hz` | `2.0` | How often the latest positions are posted |
| `maximum_input_age_s` | `2.0` | Inputs received longer ago than this are dropped |
| `http_timeout_s` | `1.0` | Per-request timeout; the POST runs off the ROS thread |

If the web API is down the node logs a throttled warning and keeps running.

## Run and test

```bash
groundstation                                   # terminal 1: web API and dashboard on 127.0.0.1:8000
ui                                              # terminal 2 (alias for ros2 launch ui ui.launch.py)

cd /opt/ros2_ws && colcon build --packages-select geolocation_msgs tracking_msgs ui --symlink-install
python3 -m pytest UI/test/ -v                   # from the repo root, workspace sourced
```
