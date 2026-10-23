#ifndef CERBERUS_VISION__DVPP_PREPROCESSOR_HPP_
#define CERBERUS_VISION__DVPP_PREPROCESSOR_HPP_

#include <cstddef>
#include <cstdint>

#include "Common.h"
#include "ImageProc.h"
#include "opencv2/core/mat.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace cerberus_vision
{
// 将摄像头 MJPEG 通过 DVPP JPEGD 硬解为 NV12；对象持有可复用的 DVPP 通道。
class MjpegDecoder
{
public:
  MjpegDecoder();
  ~MjpegDecoder();

  MjpegDecoder(const MjpegDecoder &) = delete;
  MjpegDecoder & operator=(const MjpegDecoder &) = delete;

  // 解码单帧；期望尺寸须与 V4L2 协商结果一致。
  acllite::ImageData decode(
    const uint8_t * camera_data,
    size_t camera_size,
    uint32_t expected_width,
    uint32_t expected_height);

private:
  void cleanup() noexcept;

  acldvppChannelDesc * channel_desc_{nullptr};
  aclrtStream stream_{nullptr};
  bool channel_created_{false};
};

// 转换外部 ROS 图像为 DVPP 可处理的 YUV，再缩放到模型输入尺寸。
acllite::ImageData preprocess_image(
  const sensor_msgs::msg::Image & message,
  acllite::ImageProc & image_processor);

// 使用 DVPP JPEGD 解码 MJPEG，并用 DVPP resize 生成模型输入。
acllite::ImageData preprocess_mjpeg_camera_frame(
  const uint8_t * camera_data,
  size_t camera_size,
  uint32_t width,
  uint32_t height,
  MjpegDecoder & jpeg_decoder,
  acllite::ImageProc & image_processor);

// 仅用于调试图发布的 CPU JPEG 解码；正常 NPU 推理不经过此函数。
cv::Mat decode_mjpeg_debug_image(
  const uint8_t * camera_data,
  size_t camera_size,
  uint32_t width,
  uint32_t height);
}  // namespace cerberus_vision

#endif  // CERBERUS_VISION__DVPP_PREPROCESSOR_HPP_
