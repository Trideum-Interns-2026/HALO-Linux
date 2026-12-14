# perception

Finds the person in each camera frame using the shared Triton YOLO server, and publishes it as a
`perception_msgs/Detection`. It runs at the camera rate (30 Hz in sim): a running person moves about
15 cm between frames, and the per-frame budget is 33 ms.

## Interface

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| in | `/camera/front/image_raw` | `sensor_msgs/Image` | reliable, depth 1 (exception to sensor-data QoS, see below) |
| out | `/perception/detection` | `perception_msgs/Detection` | only published for a confirmed person; the box is smoothed |

## Parameters

| Name | Default | Meaning |
| --- | --- | --- |
| `triton_url` | `$HALO_TRITON_URL`, else `triton:8001` | Triton gRPC address |
| `model_name` | `yolo_person` | Triton model to call |
| `min_confidence` | `0.7` | score needed to START tracking a person (trees scored about 0.6) |
| `keep_confidence` | `0.5` | score that keeps an already confirmed person tracked (never above `min_confidence`) |
| `confirm_frames` | `3` | consecutive overlapping frames at `min_confidence` before the first `Detection` (about 70 ms at 30 Hz) |
| `max_missed_frames` | `5` | frames without a match before the track is dropped; nothing is published while missed |
| `reconfirm_frames` | `45` | frames a tracked box may go without scoring `min_confidence` again before it is dropped (0 = never); lets go of a tree that scored high for a moment |
| `match_iou` | `0.2` | box overlap with the previous frame that counts as the same person |
| `min_box_height_frac` | `0.03` | boxes shorter than this fraction of the frame height are not people |
| `min_aspect`, `max_aspect` | `1.2`, `6.0` | allowed box height / width; wide, round shapes (tree canopies) are rejected |
| `smooth_box` | `true` | alpha-beta filter on the box (jitter down, no lag on a moving person) |
| `smoothing_alpha`, `smoothing_beta` | `0.7`, `0.3` | position and velocity gain; alpha 1 = no smoothing |
| `async_inference` | `true` | process frames on a worker thread that keeps only the newest frame (old ones are dropped, never queued) |
| `timing_report_s` | `0.0` | `> 0`: log fps and mean/max ms of preprocess, triton, decode and total every this many seconds |
| `triton_timeout_s` | `0.1` | per-frame inference timeout; slow frames are skipped |
| `image_topic` | `/camera/front/image_raw` | camera image input (QoS: see `image_reliability`) |
| `detection_topic` | `/perception/detection` | where `Detection` is published |
| `image_reliability` | `reliable` | `reliable` or `best_effort`; must match the camera publisher |

Why the image is reliable: a 1920x1080 frame is 6 MB, fragmented over UDP. A best-effort reader
drops whole frames when a fragment is lost, so the reader is reliable with depth 1 and gets every
frame the camera sends. A reliable reader cannot connect to a best-effort publisher, so set
`image_reliability:=best_effort` for a camera driver that publishes that way.

## Detection overlay (debug view)

`detection_overlay` is a second node with one job: draw the detected box on the camera image so you
can watch what Perception sees. It is off by default; start it with `overlay:=true`.

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| in | `/camera/front/image_raw` | `sensor_msgs/Image` | same QoS rule as the detector (`image_reliability`) |
| in | `/perception/detection` | `perception_msgs/Detection` | newest box, drawn on the newest image |
| out | `/perception/debug_image` | `sensor_msgs/Image` | bgr8, scaled, header copied from the camera image |
| out | `/perception/debug_image/compressed` | `sensor_msgs/CompressedImage` | JPEG, only with `publish_compressed` (on from the launch file) |

| Name | Default | Meaning |
| --- | --- | --- |
| `image_topic` | `/camera/front/image_raw` | camera image input |
| `detection_topic` | `/perception/detection` | detector output to draw |
| `output_topic` | `/perception/debug_image` | the picture with the box |
| `image_reliability` | `reliable` | `reliable` or `best_effort`; must match the camera publisher |
| `scale` | `0.5` | output size factor, 0.05 to 1.0 (a 1080p frame is shrunk so the viewer stays light) |
| `max_age_s` | `0.5` | a box further than this from the image's timestamp is not drawn |
| `max_predict_s` | `0.15` | the box is moved to each image's timestamp at constant velocity, at most this far ahead of the newest detection |
| `publish_compressed` | `false` (`compressed:=true` in the launch file) | also publish JPEG on `<output_topic>/compressed` |
| `jpeg_quality` | `80` | JPEG quality 0-100 |

View it: start the stack with `overlay:=true` and run `ros2 run perception debug_view`. It reads the
JPEG topic `/perception/debug_image/compressed` and shows only the newest frame in an OpenCV window
(close it or press q / Esc to quit). Parameters: `topic`, `window_name`, `image_reliability`.
`rqt_image_view` cannot read that topic here (no `compressed_image_transport`) and was slow on the
raw image. `sim_check --gui` starts the overlay and `debug_view` for you.

## Run

```
simstack up --gui                     # whole sim stack (or: fly, then perceive in a second terminal)
perceive                              # bridge + node (ros2 launch perception perception.launch.py)
spawn_person                          # optional: a person 5 m ahead
ros2 topic echo /perception/detection
```

Override a parameter: `ros2 run perception yolo_person_detector --ros-args -p min_confidence:=0.8`

## Sim helpers: walk the standing person

Sim only. Both scripts move a person that is already in the Gazebo world, through Gazebo services.
No node calls them. They find the world name from `gz service -l` (set `WORLD` to override). Each
opens a "Walk" window: keep it focused while you drive. Run them with `/usr/bin/python3`, not a
virtualenv. They need `python3-tk`, and `python3-protobuf` for smooth updates.

- `Perception/scripts/walk_person.py [x] [y] [yaw]` spawns the animated person (`animated_person`, a
  Gazebo actor with the standing person's mesh, from `Perception/models/animated_person/`) and drives
  him (defaults `5 0 0`). Keys: W/S walk forward or back, A/D turn, Q/E sidestep, Shift sprint (run
  animation), Space dance, X or Esc quit (he stays in the world). It removes any `standing_person` or
  `red_sphere` first. He carries the `Perception/gz_plugins/actor_pose_control` Gazebo plugin, which
  the script builds with cmake on first run. Gazebo cannot remove actors, so a second run reuses him
  where he stands; restart the sim for a fresh one. He follows the ground of a heightmap world
  (for example Huntsville): the script reads the heightmap from the world's `scene/info` and
  raises or lowers him to it (the status line shows `ground=`). Buildings are not terrain, so he
  walks through them. Flat worlds, or no gz-transport Python bindings: ground at z = 0.
- `Perception/scripts/prepare_actor.py` regenerates `Perception/models/animated_person/` from the
  Mixamo exports in `standing_person_src/anims/` (`walk.dae` required; `run`, `dance`, `idle`
  optional). Re-run it after changing any animation.

## Measure and tune (30 Hz budget = 33 ms per frame)

```
python3 Perception/scripts/bench_cpu_stages.py     # CPU stages on 1080p frames, no sim/Triton (about 2.5 ms)
perceive timing_report_s:=5.0                      # live: fps and ms per stage in the detector log
```
The detector logs `timing: 30.0 fps (mean/max) | decode ..., preprocess ..., total ..., triton ... |
published N frames; person strong in A, weak in B, absent in C`: how many frames had a box at
`min_confidence` (strong), only below it (weak) or none, and how many produced a `Detection`.
The served model is YOLO26x. If `triton` is too slow for the frame budget, serve a smaller one
(`MODEL=yolo26m ./infra/triton/build_engine.sh`); any model whose export is `[84, 8400]` fits.
Tree false positives: lower `reconfirm_frames` or raise `confirm_frames` (5 frames starved the
follow of detections in the Big Spring sim, so measure with the counts above), raise `min_confidence`
toward the gap between tree and person scores, or tighten `min_aspect`. A box that lags on a fast person: raise `smoothing_alpha`/`smoothing_beta`.
Frames dropped by the worker show up as a detector fps below the camera fps.

## Test

```
source /opt/ros2_ws/install/setup.bash
cd /workspace/Perception && python3 -m pytest test/ -v
```
CI runs the same tests on every push: `.github/workflows/perception-tests.yml`.
