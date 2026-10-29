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

Run the node with its camera:

```bash
ros2 launch cerberus_vision vision.launch.py
```

The launch file defaults to the bundled `models/yolov5s.om`, publishes
detections on `/cerberus/detections`, and publishes annotated images on
`/cerberus/vision/debug_image` when a subscriber is present. Set
`start_camera:=false` to use the external `/image_raw` input instead.
Tunables live in `config/vision_params.yaml`: the launch file reads it as the
default values, so editing the YAML takes effect, while any launch argument can
still override it (or point `params_file` at a different YAML).
Exposure defaults to the camera's auto mode. Because this camera cannot cap
exposure while auto is active, keeping frame rate up in low light requires
setting `exposure_auto:=false` and `exposure_absolute` (units of 100 us) to lock
a manual exposure; `gain` can compensate brightness. Locking exposure gives up
adaptation to changing light.
By default, the node captures MJPEG directly from `/dev/video0` through V4L2
mmap without a ROS camera node or ROS image transport.
The default capture format is 1280x720 MJPEG at 30 FPS. Compressed MJPEG frames
are decoded by DVPP JPEGD to NV12, resized by DVPP, and passed to YOLOv5 on the
NPU. OpenCV JPEG decoding is only used when a debug-image subscriber is present.
Camera resolution and requested rate can be changed with `camera_width`,
`camera_height`, and `camera_fps`. On an Orange Pi Ai Pro 8T (Ascend 310B4) the
1280x720 MJPEG/30 pipeline measured: capture 29.8 FPS, DVPP decode plus resize
3.8 ms, and a single YOLOv5s inference 43 ms, so detections publish at about
23 Hz. Inference is the only bottleneck and the single AI Core is saturated, so
the camera's 30 FPS is the practical ceiling for any further tuning.

Auto exposure on this camera lengthens the exposure time instead of raising
gain (gain stays at its minimum), which dropped capture to about 19 FPS in low
light. Locking manual exposure at 300 (30 ms) with `gain` 40 restores the full
30 FPS capture rate, at the cost of giving up adaptation to changing light.

Every captured frame is offered for inference by default (`infer_interval:=1`);
bounded queues drop stale work if the pipeline cannot keep up, avoiding an
ever-growing latency. `infer_interval` trades detection rate for inference load.
`infer_streams` runs one model instance per stream, but measurements showed no
throughput gain on the single-core 310B4, where two streams simply serialize
(83 ms per frame pair), so it defaults to `1`. Set `perf_log:=true` to print
per-stage timings every 5 seconds when diagnosing performance.
The external ROS image path also supports `rgb8` and `bgr8` inputs with CPU
color conversion before DVPP resizing.
The annotated image topic `/cerberus/vision/debug_image` is intended for
visualization rather than recording: by default it is limited to 10 FPS and
640 pixels wide to reduce the extra CPU JPEG decode, ROS bandwidth, and rqt
rendering load. Detection output is not throttled by these debug-image settings.
Tune them with `debug_image_fps` and `debug_image_width` launch arguments if
needed.

## Depth camera pipeline

The image source is now the Orbbec Astra Pro Plus (`astra_camera`) rather than a
plain USB camera. `config/vision_params.yaml` therefore ships with
`use_camera: false` and `input_topic: /camera/color/image_raw`: the depth camera
owns the UVC device, so `vision_node` must subscribe instead of opening
`/dev/video0` itself. Set `use_camera: true` again to go back to direct V4L2
capture.

Responsibilities are kept strictly separate:

| Node | Topic | Job |
|---|---|---|
| `astra_camera` | `/camera/color/image_raw`, `/camera/color/camera_info`, `/camera/depth/points` | data source only |
| `vision_node` | `/cerberus/detections` | YOLOv5 detection only |
| `semantic_projection_node` | `/semantic_obstacles` | bbox + depth -> 3D obstacle points |
| Nav2 | local costmap `semantic` source | avoidance decisions |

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
Stopping the camera itself still requires stopping `astra_camera`; use
`use_camera:=false` at launch time for that.

