#ifndef CERBERUS_VISION__NV12_PREPROCESSOR_HPP_
#define CERBERUS_VISION__NV12_PREPROCESSOR_HPP_

#include <cstdint>
#include <vector>

#include "opencv2/core/mat.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace cerberus_vision_cpp
{
// BPU 模型输入用的紧凑 packed NV12 帧（Y 平面 + 交错 UV），
// 以及 letterbox 还原到原图所需的几何变换。
struct Nv12Frame
{
  std::vector<uint8_t> data;  // width*height*3/2 字节
  int width{0};
  int height{0};
  // letterbox 参数：模型坐标 -> 原图坐标用
  // x_src = (x_model - pad_x) / scale, y_src = (y_model - pad_y) / scale
  float scale{1.0F};
  int pad_x{0};
  int pad_y{0};
  int source_width{0};
  int source_height{0};
};

// 将 ROS 图像（rgb8/bgr8/yuyv/yuv422）letterbox 到 size x size 并转 packed NV12。
// 填充色 127 与 rdk_model_zoo ultralytics_yolo C++ runtime 一致。
Nv12Frame preprocess_image(const sensor_msgs::msg::Image & message, int size);

// 将 BGR 图 letterbox 并转 packed NV12（V4L2 直采 MJPEG 解码后走这里）。
Nv12Frame bgr_to_nv12(const cv::Mat & bgr, int size);

// CPU 解码一帧 MJPEG 为 BGR，用于 V4L2 直采路径（X5 无 DVPP JPEGD）。
cv::Mat decode_mjpeg_to_bgr(
  const uint8_t * camera_data, size_t camera_size,
  uint32_t width, uint32_t height);

// 将 packed NV12 转回 BGR，仅用于调试图发布。
cv::Mat nv12_to_bgr(const Nv12Frame & frame);
}  // namespace cerberus_vision_cpp

#endif  // CERBERUS_VISION__NV12_PREPROCESSOR_HPP_
