#ifndef CERBERUS_VISION__YOLO_POSTPROCESSOR_HPP_
#define CERBERUS_VISION__YOLO_POSTPROCESSOR_HPP_

#include <vector>

#include "cerberus_msgs/msg/detection.hpp"
#include "cerberus_vision_cpp/bpu_inferencer.hpp"
#include "cerberus_vision_cpp/nv12_preprocessor.hpp"
#include "opencv2/core/mat.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace cerberus_vision_cpp
{
// 解码 ultralytics anchor-free DFL 输出（6 个头：每尺度 cls[1,g,g,80] +
// box[1,g,g,64]，NHWC float32），执行阈值筛选与分类别 NMS，
// 并按 letterbox 几何还原到原图坐标。
std::vector<cerberus_msgs::msg::Detection> decode_yolo_dfl(
  const BpuOutputs & outputs,
  const Nv12Frame & geometry,
  double confidence_threshold,
  double iou_threshold);

// 将 ROS 图像按 encoding 转为 OpenCV BGR 图像，用于调试显示。
cv::Mat make_debug_image(const sensor_msgs::msg::Image & message);

// 将检测框和类别名称绘制到 BGR 图像上。
void draw_detections(
  cv::Mat & image,
  const std::vector<cerberus_msgs::msg::Detection> & detections);
}  // namespace cerberus_vision_cpp

#endif  // CERBERUS_VISION__YOLO_POSTPROCESSOR_HPP_
