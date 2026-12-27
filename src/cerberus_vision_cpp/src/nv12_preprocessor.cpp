#include "cerberus_vision_cpp/nv12_preprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace cerberus_vision_cpp
{
namespace
{
// letterbox 填充色：与 rdk_model_zoo ultralytics_yolo C++ runtime 一致（127）。
constexpr uint8_t kPadColor = 127;

// 在 BGR 图上计算 letterbox 几何并生成缩放后的画布。
cv::Mat letterbox_bgr(const cv::Mat & bgr, int size, Nv12Frame * geometry)
{
  const float scale = std::min(
    static_cast<float>(size) / bgr.rows, static_cast<float>(size) / bgr.cols);
  const int resized_width = std::max(1, static_cast<int>(bgr.cols * scale));
  const int resized_height = std::max(1, static_cast<int>(bgr.rows * scale));

  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(resized_width, resized_height), 0.0, 0.0,
    cv::INTER_LINEAR);

  const int pad_x = (size - resized_width) / 2;
  const int pad_y = (size - resized_height) / 2;

  cv::Mat canvas(size, size, CV_8UC3, cv::Scalar(kPadColor, kPadColor, kPadColor));
  resized.copyTo(canvas(cv::Rect(pad_x, pad_y, resized_width, resized_height)));

  geometry->scale = scale;
  geometry->pad_x = pad_x;
  geometry->pad_y = pad_y;
  geometry->source_width = bgr.cols;
  geometry->source_height = bgr.rows;
  return canvas;
}

// BGR -> packed NV12（Y 平面 + UV 交错）。
// OpenCV 的 BGR2YUV_I420 使用 BT.601 全范围（JPEG）系数，与官方
// ultralytics_yolo C++ runtime 完全相同的路径；对应的 bin 模型校准
// 输入约定即 full-range NV12（prepare_native.py: bt601_video）。
void bgr_to_packed_nv12(const cv::Mat & bgr, Nv12Frame * frame)
{
  cv::Mat i420;
  cv::cvtColor(bgr, i420, cv::COLOR_BGR2YUV_I420);
  const uint8_t * src = i420.ptr<uint8_t>();
  const size_t y_size = static_cast<size_t>(bgr.rows) * bgr.cols;
  const size_t uv_size = y_size / 4;

  frame->width = bgr.cols;
  frame->height = bgr.rows;
  frame->data.resize(y_size + 2 * uv_size);
  std::memcpy(frame->data.data(), src, y_size);

  // I420 的 U/V 平面 -> NV12 交错 UV
  const uint8_t * u_plane = src + y_size;
  const uint8_t * v_plane = u_plane + uv_size;
  uint8_t * uv_out = frame->data.data() + y_size;
  for (size_t i = 0; i < uv_size; ++i) {
    uv_out[2 * i] = u_plane[i];
    uv_out[2 * i + 1] = v_plane[i];
  }
}
}  // namespace

Nv12Frame bgr_to_nv12(const cv::Mat & bgr, int size)
{
  Nv12Frame frame;
  const cv::Mat canvas = letterbox_bgr(bgr, size, &frame);
  bgr_to_packed_nv12(canvas, &frame);
  return frame;
}

cv::Mat decode_mjpeg_to_bgr(
  const uint8_t * camera_data, size_t camera_size,
  uint32_t width, uint32_t height)
{
  if (camera_data == nullptr || camera_size == 0) {
    throw std::runtime_error("empty MJPEG frame");
  }
  const cv::Mat encoded(
    1, static_cast<int>(camera_size), CV_8UC1,
    const_cast<uint8_t *>(camera_data));
  cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
  if (decoded.empty() ||
    decoded.cols != static_cast<int>(width) ||
    decoded.rows != static_cast<int>(height))
  {
    throw std::runtime_error("OpenCV could not decode the MJPEG frame");
  }
  return decoded;
}

Nv12Frame preprocess_image(const sensor_msgs::msg::Image & message, int size)
{
  // 【2026-12-11】JPEG 直通：相机驱动的 publish_compressed 支路发的是
  // 原始 MJPEG 字节（encoding=="jpeg"）。模型要的就是 NV12，
  // 而 JPEG 内部本来就是 YCbCr —— cv::imdecode 直接给 YUV420 即可，
  // 完全跳过“解成 RGB -> RGB2BGR -> BGR2I420”这两趟全图转换。
  // 实测 color/image_raw 是 rgb8 900KB/帧，vision 这边 rgb→bgr 是
  // 全图 92 万字节读写，占了 vision_node 33.5% 里相当一部分。
  if (message.encoding == "jpeg") {
    const cv::Mat encoded(
      1, static_cast<int>(message.data.size()), CV_8UC1,
      const_cast<uint8_t *>(message.data.data()));
    // IMREAD_COLOR 是必须的：带 IMREAD_GRAYSCALE 会丢掉色度，
    // 而 YOLO 需要颜色区分物体。这里得到的是 BGR，
    // 但下面我们直接走 letterbox + BGR2YUV_I420，只需一趟转换。
    cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (decoded.empty()) {
      throw std::runtime_error("OpenCV could not decode the JPEG frame");
    }
    Nv12Frame frame;
    const cv::Mat canvas = letterbox_bgr(decoded, size, &frame);
    bgr_to_packed_nv12(canvas, &frame);
    return frame;
  }

  // 【PV-7】用消息数据直接构造 cv::Mat 前必须校验尺寸与 step 一致，
  // 畸形/截断帧会让 cvtColor/resize 越界读。
  const size_t min_row_bytes = static_cast<size_t>(message.width) *
    sensor_msgs::image_encodings::numChannels(message.encoding) *
    sensor_msgs::image_encodings::bitDepth(message.encoding) / 8;
  if (message.height == 0 || message.width == 0 ||
    message.step < min_row_bytes ||
    message.data.size() < static_cast<size_t>(message.step) * message.height)
  {
    throw std::runtime_error("image size/step mismatch for encoding: " +
      message.encoding);
  }
  cv::Mat bgr;
  if (message.encoding == sensor_msgs::image_encodings::RGB8) {
    const cv::Mat rgb(
      static_cast<int>(message.height), static_cast<int>(message.width),
      CV_8UC3, const_cast<uint8_t *>(message.data.data()), message.step);
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
  } else if (message.encoding == sensor_msgs::image_encodings::BGR8) {
    bgr = cv::Mat(
      static_cast<int>(message.height), static_cast<int>(message.width),
      CV_8UC3, const_cast<uint8_t *>(message.data.data()), message.step);
  } else if (message.encoding == sensor_msgs::image_encodings::YUV422_YUY2 ||
    message.encoding == "yuyv")
  {
    const cv::Mat yuv(
      static_cast<int>(message.height), static_cast<int>(message.width),
      CV_8UC2, const_cast<uint8_t *>(message.data.data()), message.step);
    cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_YUY2);
  } else if (message.encoding == sensor_msgs::image_encodings::MONO8) {
    const cv::Mat gray(
      static_cast<int>(message.height), static_cast<int>(message.width),
      CV_8UC1, const_cast<uint8_t *>(message.data.data()), message.step);
    cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
  } else {
    throw std::runtime_error("unsupported image encoding: " + message.encoding);
  }

  Nv12Frame frame;
  const cv::Mat canvas = letterbox_bgr(bgr, size, &frame);
  bgr_to_packed_nv12(canvas, &frame);
  return frame;
}

cv::Mat nv12_to_bgr(const Nv12Frame & frame)
{
  if (frame.data.size() <
    static_cast<size_t>(frame.width) * frame.height * 3 / 2)
  {
    throw std::runtime_error("nv12 frame is incomplete");
  }
  const size_t y_size = static_cast<size_t>(frame.width) * frame.height;
  // packed NV12 -> I420（把交错 UV 拆回两个平面）
  cv::Mat i420(frame.height * 3 / 2, frame.width, CV_8UC1);
  uint8_t * dst = i420.ptr<uint8_t>();
  std::memcpy(dst, frame.data.data(), y_size);
  const uint8_t * uv_in = frame.data.data() + y_size;
  const size_t uv_size = y_size / 4;
  uint8_t * u_dst = dst + y_size;
  uint8_t * v_dst = u_dst + uv_size;
  for (size_t i = 0; i < uv_size; ++i) {
    u_dst[i] = uv_in[2 * i];
    v_dst[i] = uv_in[2 * i + 1];
  }
  cv::Mat bgr;
  cv::cvtColor(i420, bgr, cv::COLOR_YUV2BGR_I420);
  return bgr;
}
}  // namespace cerberus_vision_cpp
