# cerberus_vision

This package runs the bundled YOLO11n BPU model in a C++ ROS 2 node on the RDK
X5. `hbDNN` (hobot-dnn) handles model execution on the BPU and CPU OpenCV
handles letterbox resize and the BGR to packed-NV12 conversion. The node uses
bounded queues between preprocessing, inference, and postprocessing so old
frames are dropped instead of building up latency.

## Requirements

- ROS 2 Humble and the `cerberus_msgs` package.
- RDK X5 TogetheROS (TROS) environment, sourced with
  `/opt/tros/humble/setup.bash`.
- The `hobot-dnn` system package, which provides `dnn/hb_dnn.h` under
  `/usr/include` and `libdnn.so` under `/usr/lib`. Set `HOBOT_SDK` if these
  live elsewhere.

The ROS node is split by responsibility: `vision_node.cpp` handles ROS and
pipeline orchestration, `nv12_preprocessor.cpp` prepares camera images, `bpu_inferencer.cpp`
wraps the hbDNN load/infer calls over ion memory, `yolo_postprocessor.cpp`
decodes and annotates detections, and `bounded_queue.hpp` provides the bounded
pipeline queues.

Build from the ROS workspace:

```bash
colcon build --packages-select cerberus_vision
source install/setup.bash
```

Start the vision node:

```bash
ros2 launch cerberus_vision vision.launch.py
```

The launch file uses the bundled `models/yolo11n.bin` by default and publishes
detections on `/cerberus/detections`. It loads defaults from
`config/vision_params.yaml`; launch arguments can override them, or
`params_file` can select another YAML file.

The configured input is `/camera/color/image_raw` (`start_camera:=false`),
provided by the Astra camera in the depth pipeline below. To use a separate
USB camera through the node's V4L2 capture, set `start_camera:=true`; do not do
this while `astra_camera` owns the same device. `camera_width`,
`camera_height`, `camera_fps`, and exposure settings apply to that direct V4L2
mode. Its default capture request is 1280x720 MJPEG at 30 FPS.

Inference defaults to every second input frame (`infer_interval:=2`). The X5
BPU has two cores that hbDNN schedules internally, so the node runs one
synchronous inference instance. Bounded queues discard stale frames instead of
accumulating latency. `perf_log:=true` enables per-stage timing output for
diagnosis.
Annotated images on `/cerberus/vision/debug_image` are published only when
subscribed and are limited to 10 FPS and 640 pixels wide by default; these
limits do not affect detection output.

## Depth camera pipeline

The default image source is the Astra color stream. The
`depth_semantic.launch.py` launch file starts the camera, vision node, and
semantic projection node together. Use direct V4L2 capture only with a separate
USB camera; do not enable `start_camera` while `astra_camera` owns that device.

Responsibilities are kept strictly separate:

| Node | Topic | Job |
|---|---|---|
| `astra_camera` | `/camera/color/image_raw`, `/camera/color/camera_info`, `/camera/depth/points` | data source only |
| `vision_node` | `/cerberus/detections` | YOLOv5 detection only |
| `byte_tracker_node` | `/cerberus/tracks` | IoU association -> stable `track_id` (ByteTrack) |
| `semantic_projection_node` | `/semantic_obstacles` | bbox + depth -> 3D obstacle points |
| Nav2 | local costmap `semantic` source | avoidance decisions |

## Tracking and velocity prediction

`byte_tracker_node` wraps `supervision`'s ByteTrack (two-stage association: high
score IoU first, low score boxes matched afterwards). It republishes the same
`DetectionArray` on `/cerberus/tracks` with `track_id`, `vx_px`, `vy_px` filled
in. Two consumers rely on it:

- `semantic_projection_node` keeps a per-`track_id` history of 3D centres in
  `base_footprint` and estimates a constant-velocity vector with a first-order
  low pass, then replaces the ground disc with an ellipse stretched along the
  velocity (semi-minor = `margin_*`, semi-major = `margin_* + |v|*horizon/2`,
  centre shifted by `|v|*horizon/2`). Below `ellipse_min_speed` it falls back to
  the disc, so a standing person is never given a fake heading.
- `follow_person` locks onto one `track_id`, so two people crossing no longer
  make the chassis switch targets.

Install the Python dependency once on the board. Version is pinned to 0.22.0:
it needs the newer keyword names (`track_activation_threshold` etc.) but must
stay below the releases that pull in `deprecate`, which fails to build on the
board's Python 3.10:

```bash
pip3 install --no-cache-dir --no-deps supervision==0.22.0
pip3 install --no-cache-dir defusedxml   # supervision 0.22 imports it at load
```

`--no-deps` matters: numpy/scipy/matplotlib/av in `~/.local` already satisfy the
package, and letting pip resolve would try to touch the ROS side libraries. If
`supervision` is missing the node exits with the two commands above and nothing
else is affected; `use_byte_tracker:=false` skips it entirely.

Velocity is deliberately **constant velocity, no Kalman**: the motion model is
constant velocity, and a first-order low pass over consecutive observations
handles detector jitter without the initial-covariance transients of a filter
whose state (ByteTrack's `x, y, a, h` in pixels) is not in metric units anyway.

The ellipse is only useful because DWB was adjusted with it: `sim_time` 1.2 ->
1.6 s (`linear_granularity` 0.05 -> 0.06 keeps the query count flat) so the
rollout reaches the predicted region, and `BaseObstacle.scale` 0.10 -> 0.12 so
squeezing past a moving person is not cheaper than going around. `BaseObstacle`
aggregates on trajectory endpoints only; `ObstacleFootprint` would score the
whole path but costs 20-30x and would starve the 3-core board.

The cloud is the **plain XYZ** cloud (`/camera/depth/points`), not the colored
one. The projection node only needs `x/y/z` and `camera_info`, while the
colored cloud costs the driver an extra per-pixel RGB lookup (307200 points per
frame) and measured 66% CPU on the 3-core board — enough to starve the chassis
`/imu` and `/odom` publishers. With `depth_registration:=true` the depth image
is remapped into the color optical frame and `getDepthCameraInfo()` returns the
color intrinsics (`r_intr_p`), so the XYZ cloud is still registered to the color
image. Do not subscribe `/camera/depth/color/points` unless you also enable
`enable_colored_point_cloud`.

Build and run everything at once:

```bash
colcon build --packages-select cerberus_vision cerberus_description
source install/setup.bash
ros2 launch cerberus_vision depth_semantic.launch.py
```

The launch file starts the camera, `vision_node` (subscribed to the color
stream), and `semantic_projection_node`, and adds a static
`base_footprint -> camera_link` transform so it also works without
`cerberus_description`. When running inside `bringup` (the URDF already provides
`camera_link`), pass `publish_mount_tf:=false` to avoid publishing it twice.
Mount offsets can be overridden with `camera_x`, `camera_y`, `camera_z`,
`camera_roll`, `camera_pitch`, `camera_yaw`.

`semantic_projection_node` needs, in `base_frame` (default `base_footprint`),
axes where x is forward, y is left and z is up, because `disc_height` and
`surface_*_height` are ground-relative heights. The camera driver publishes
`camera_link -> camera_color_frame -> camera_color_optical_frame`, so only the
vehicle side of the chain has to exist.

How it decides an object is there:

1. Project every valid cloud point back into the image with the `camera_info`
   intrinsics, keep the points that fall inside a detection box.
2. Take the 15th percentile of their depth as the object's near surface and drop
   points farther than `surface + depth_band`, which removes the background that
   leaks into the box.
3. Publish those points as real geometry and lay a ground disc of radius
   `margin_*` around the object's xy, which covers what the camera cannot see
   (chair base, the gap between a person's legs).

The disc matters because the 2D laser plane sits 19 cm above the floor: chair
bases and other low obstacles are simply invisible to it. Set
`margin_person` / `margin_bicycle` / `margin_car` / `margin_default` to trade
safety distance against the narrowest gap the robot still needs to pass.

### Confidence and track consistency

Two guards keep single-frame false positives out of the costmap:

- **Track hits** — a detection is only projected after its `track_id` has been
  seen in `track_min_hits` consecutive tracking frames (default 3). Detections
  with `track_id == 0` (ByteTrack not running) are passed through, so semantic
  avoidance still works without tracking. Set `track_min_hits: 1` to disable.
- **Confidence shrink** — detections below `low_confidence` (default 0.55) get
  their footprint radius scaled by `low_confidence_margin_scale` (default 0.6)
  instead of taking the full `margin_*`. They still appear, but as a narrower
  medium-cost region rather than a wide lethal patch.

Stale data is still cleared by `detection_timeout` (2 s) plus `detection_hold`
(0.4 s) for short detector dropouts. There is no per-cell decay inside the
costmap: the semantic sources are configured as marking-only, and the laser
`scan` source clears cells once no semantic points are published.

Inspect the output:

```bash
ros2 topic echo /semantic_obstacles --once | head -20
```

The node also logs one line per second with each object's class, distance and
footprint centre, which is the easiest way to check the 1 m chair test.

## Runtime control (no restart)

`vision_node` can be switched and re-tuned while it is running. All three
entry points below write the same state, so `ros2 param get` always shows what
is actually in effect:

| What | Command |
|---|---|
| on/off | `ros2 param set /cerberus_vision vision_enabled false` |
| confidence | `ros2 param set /cerberus_vision confidence_threshold 0.35` |
| inference rate | `ros2 param set /cerberus_vision infer_interval 3` (every 3rd frame) |
| class whitelist | `ros2 param set /cerberus_vision enable_classes "['person']"` |

Or do several at once with the service (sentinel values keep the current
setting: `confidence_threshold <= 0`, `infer_interval <= 0`, and
`set_classes: false`):

```bash
ros2 service call /cerberus/vision/set_vision cerberus_msgs/srv/SetVision \
  "{enabled: true, confidence_threshold: 0.4, infer_interval: 2, \
    set_classes: true, enable_classes: ['person', 'bicycle']}"

# 关掉视觉（停止预处理 + NPU 推理，相机仍取流）
ros2 service call /cerberus/vision/set_vision cerberus_msgs/srv/SetVision \
  "{enabled: false}"
```

When vision is disabled, `/cerberus/detections` stops publishing and
`semantic_projection_node` clears `/semantic_obstacles` after its
`detection_timeout` (2 s), so the costmap does not keep stale obstacles.
Stopping the camera itself still requires stopping `astra_camera`; in the
full-system `bringup` launch, use `use_camera:=false` to skip starting it.
