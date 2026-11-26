#ifndef CERBERUS_VISION__V4L2_CAMERA_HPP_
#define CERBERUS_VISION__V4L2_CAMERA_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace cerberus_vision_cpp
{
// 一帧 V4L2 mmap 数据；指针只在 requeue 对应缓冲区前有效。
struct V4l2Frame
{
  const uint8_t * data{nullptr};
  size_t size{0};
  uint32_t width{0};
  uint32_t height{0};
  uint32_t buffer_index{0};
};

// 相机控制项。默认全部“不干预”，保持相机自身设置（即自动曝光），
// 与历史行为一致。
struct V4l2Controls
{
  // true: 保持相机自动曝光（默认）；false: 锁定手动曝光
  bool exposure_auto{true};
  // 手动曝光时间，单位 100µs（UVC 约定）。<=0 表示不设置。
  int exposure_absolute{-1};
  // 增益，>=0 时设置；<0 表示不设置。
  int gain{-1};
};

class V4l2Camera
{
public:
  // 打开摄像头并协商 MJPEG 分辨率/帧率；controls 用于可选曝光和增益设置。
  V4l2Camera(
    const std::string & device,
    uint32_t width,
    uint32_t height,
    uint32_t frames_per_second,
    const V4l2Controls & controls = {});
  ~V4l2Camera();

  V4l2Camera(const V4l2Camera &) = delete;
  V4l2Camera & operator=(const V4l2Camera &) = delete;

  // 等待并取出一帧；timeout_ms 为等待上限，超时返回 false。
  bool read(V4l2Frame & frame, int timeout_ms = 1000);
  // 归还 read() 取出的 mmap 缓冲区，之后才能复用。
  void requeue(uint32_t buffer_index);

  // 返回设备实际协商出的图像尺寸、行跨度和帧率。
  uint32_t width() const;
  uint32_t height() const;
  double frames_per_second() const;

private:
  struct Buffer
  {
    void * data{nullptr};
    size_t size{0};
  };

  void initialize(uint32_t width, uint32_t height, uint32_t frames_per_second);
  void apply_controls(const V4l2Controls & controls);
  void set_control(uint32_t control_id, int32_t value);
  void cleanup() noexcept;

  V4l2Controls controls_;
  std::string device_;
  int fd_{-1};
  uint32_t width_{0};
  uint32_t height_{0};
  double frames_per_second_{0.0};
  bool streaming_{false};
  std::vector<Buffer> buffers_;
};
}  // namespace cerberus_vision_cpp

#endif  // CERBERUS_VISION__V4L2_CAMERA_HPP_
