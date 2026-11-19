# cerberus_vision

This package runs the bundled YOLOv5s OM model in a C++ ROS 2 node. ACLLite
handles model execution and DVPP handles image resizing. The node uses bounded
queues between preprocessing, inference, and postprocessing so old frames are
dropped instead of building up latency.

## Requirements

- ROS 2 Humble and the `cerberus_msgs` package.
- Ascend CANN with `ASCEND_HOME_PATH` pointing to its installation.
- ACLLite's `Common`, `DVPPLite`, and `OMExecute` libraries built under
  `$HOME/ACLLite`, or `ACLLITE_ROOT` set to their parent directory.

The ROS node is split by responsibility: `vision_node.cpp` handles ROS and
pipeline orchestration, `dvpp_preprocessor.cpp` prepares camera images,
`yolov5_postprocessor.cpp` decodes and annotates detections, and
`bounded_queue.hpp` provides the bounded pipeline queues.

Build from the ROS workspace:

```bash
colcon build --packages-select cerberus_vision
source install/setup.bash
```

Start the vision node:

```bash
ros2 launch cerberus_vision vision.launch.py
```

The launch file uses the bundled `models/yolov5s.om` by default and publishes
detections on `/cerberus/detections`. It loads defaults from
`config/vision_params.yaml`; launch arguments can override them, or
`params_file` can select another YAML file.

The configured input is `/camera/color/image_raw` (`start_camera:=false`),
provided by the Astra camera. To use a separate
USB camera through the node's V4L2 capture, set `start_camera:=true`; do not do
this while `astra_camera` owns the same device. `camera_width`,
`camera_height`, `camera_fps`, and exposure settings apply to that direct V4L2
mode. Its default capture request is 1280x720 MJPEG at 30 FPS.

Inference defaults to every second input frame (`infer_interval:=2`) with one
model stream. Bounded queues discard stale frames instead of accumulating
latency. `perf_log:=true` enables per-stage timing output for diagnosis.
Annotated images on `/cerberus/vision/debug_image` are published only when
subscribed and are limited to 10 FPS and 640 pixels wide by default; these
limits do not affect detection output.

## Depth camera source

The default image source is the Astra color stream, started by the
`bringup` launch (`use_camera:=true`). Use direct V4L2 capture only with a
separate USB camera; do not enable `start_camera` while `astra_camera` owns
that device.

Responsibilities are kept strictly separate:

| Node | Topic | Job |
|---|---|---|
| `astra_camera` | `/camera/color/image_raw`, `/camera/color/camera_info` | data source only |
| `vision_node` | `/cerberus/detections` | YOLOv5 detection only |
| `byte_tracker_node` | `/cerberus/tracks` | IoU association -> stable `track_id` (ByteTrack) |

> Note: the semantic-projection pipeline (`semantic_projection_node`,
> `/semantic_obstacles`, `depth_semantic.launch.py`) was removed with the
> "shopping-mall guide" pivot. See the `Ai` branch for that history. Nav2 now
> avoids using the laser `/scan` only.

## Tracking and velocity prediction

`byte_tracker_node` wraps `supervision`'s ByteTrack (two-stage association: high
score IoU first, low score boxes matched afterwards). It republishes the same
`DetectionArray` on `/cerberus/tracks` with `track_id`, `vx_px`, `vy_px` filled
in. The consumer is `follow_person`, which locks onto one `track_id`, so two
people crossing no longer make the chassis switch targets.

Install the Python dependency once on the board (ByteTrack was removed in
`supervision` 0.31, so the version is pinned):

```bash
pip3 install --no-deps supervision==0.30.0
pip3 install opencv-python-headless   # apt cv2 4.5.4 is numpy-1.x ABI
```

`--no-deps` matters: numpy/scipy/matplotlib/av in `~/.local` already satisfy the
package, and letting pip resolve would try to touch the ROS side libraries. If
`supervision` is missing the node exits with the two commands above and nothing
else is affected; `use_byte_tracker:=false` skips it entirely.

Velocity is deliberately **constant velocity, no Kalman**: the motion model is
constant velocity, and a first-order low pass over consecutive observations
handles detector jitter without the initial-covariance transients of a filter
whose state (ByteTrack's `x, y, a, h` in pixels) is not in metric units anyway.

Build and run the vision nodes:

```bash
colcon build --packages-select cerberus_vision cerberus_description
source install/setup.bash
ros2 launch cerberus_vision vision.launch.py
```

`vision.launch.py` starts `vision_node` on the Astra color stream. In the
full-system `bringup` launch the camera and `byte_tracker_node` are started
alongside it.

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
`follow_person` loses its target (and cancels any Nav2 goal after its own
timeout). Stopping the camera itself still requires stopping `astra_camera`; in
the full-system `bringup` launch, use `use_camera:=false` to skip starting it.
