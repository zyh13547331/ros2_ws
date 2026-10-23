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
