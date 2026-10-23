#ifndef CERBERUS_VISION__YOLOV5_POSTPROCESSOR_HPP_
#define CERBERUS_VISION__YOLOV5_POSTPROCESSOR_HPP_

#include <vector>

#include "Common.h"
#include "cerberus_msgs/msg/detection.hpp"
#include "opencv2/core/mat.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace cerberus_vision
{
// 解码 YOLOv5 输出并执行置信度筛选、NMS；阈值范围为 [0, 1]。
std::vector<cerberus_msgs::msg::Detection> decode_yolov5(
  const std::vector<acllite::InferenceOutput> & outputs,
  uint32_t image_width,
  uint32_t image_height,
  double confidence_threshold,
  double iou_threshold);

// 将 ROS 图像按 encoding 转为 OpenCV BGR 图像，用于调试显示。
cv::Mat make_debug_image(const sensor_msgs::msg::Image & message);

// 将检测框和类别名称绘制到 BGR 图像上。
void draw_detections(
  cv::Mat & image,
  const std::vector<cerberus_msgs::msg::Detection> & detections);
}  // namespace cerberus_vision

#endif  // CERBERUS_VISION__YOLOV5_POSTPROCESSOR_HPP_
