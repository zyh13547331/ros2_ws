#include "cerberus_vision_cpp/v4l2_camera.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>

// 每帧借用一个 mmap 缓冲区；预处理完成后必须重新入队，
// 摄像头才能在后续帧中复用该缓冲区。
namespace
{
int ioctl_retry(int fd, unsigned long request, void * argument)
{
  int result;
  do {
    result = ioctl(fd, request, argument);
  } while (result < 0 && errno == EINTR);
  return result;
}

std::runtime_error system_error(const std::string & operation)
{
  return std::runtime_error(operation + ": " + std::strerror(errno));
}
}  // namespace

namespace cerberus_vision_cpp
{
V4l2Camera::V4l2Camera(
  const std::string & device,
  uint32_t width,
  uint32_t height,
  uint32_t frames_per_second,
  const V4l2Controls & controls)
: controls_(controls),
  device_(device)
{
  try {
    fd_ = open(device_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw system_error("cannot open camera " + device_);
    }
    initialize(width, height, frames_per_second);
  } catch (...) {
    cleanup();
    throw;
  }
}

V4l2Camera::~V4l2Camera()
{
  cleanup();
}

void V4l2Camera::initialize(
  uint32_t requested_width,
  uint32_t requested_height,
  uint32_t frames_per_second)
{
  v4l2_capability capability{};
  if (ioctl_retry(fd_, VIDIOC_QUERYCAP, &capability) < 0) {
    throw system_error("VIDIOC_QUERYCAP failed for " + device_);
  }
  const uint32_t capabilities =
    (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
    capability.device_caps : capability.capabilities;
  if ((capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
    (capabilities & V4L2_CAP_STREAMING) == 0)
  {
    throw std::runtime_error(device_ + " does not support streaming video capture");
  }

  v4l2_format format{};
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  format.fmt.pix.width = requested_width;
  format.fmt.pix.height = requested_height;
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
  format.fmt.pix.field = V4L2_FIELD_ANY;
  if (ioctl_retry(fd_, VIDIOC_S_FMT, &format) < 0) {
    throw system_error("VIDIOC_S_FMT failed for " + device_);
  }
  if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
    throw std::runtime_error(device_ + " did not accept the MJPEG pixel format");
  }
  width_ = format.fmt.pix.width;
  height_ = format.fmt.pix.height;
  if (width_ == 0 || height_ == 0 || width_ % 2 != 0 || height_ % 2 != 0) {
    throw std::runtime_error(device_ + " returned invalid MJPEG dimensions");
  }
  if (frames_per_second == 0) {
    throw std::invalid_argument("camera FPS must be greater than zero");
  }
  v4l2_streamparm stream_parameters{};
  stream_parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  stream_parameters.parm.capture.timeperframe.numerator = 1;
  stream_parameters.parm.capture.timeperframe.denominator = frames_per_second;
  if (ioctl_retry(fd_, VIDIOC_S_PARM, &stream_parameters) < 0) {
    throw system_error("VIDIOC_S_PARM failed for " + device_);
  }
  const auto & frame_interval = stream_parameters.parm.capture.timeperframe;
  if (frame_interval.numerator == 0 || frame_interval.denominator == 0) {
    throw std::runtime_error(device_ + " returned an invalid capture frame interval");
  }
  frames_per_second_ =
    static_cast<double>(frame_interval.denominator) / frame_interval.numerator;

  apply_controls(controls_);

  v4l2_requestbuffers request_buffers{};
  request_buffers.count = 4;
  request_buffers.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  request_buffers.memory = V4L2_MEMORY_MMAP;
  if (ioctl_retry(fd_, VIDIOC_REQBUFS, &request_buffers) < 0) {
    throw system_error("VIDIOC_REQBUFS failed for " + device_);
  }
  if (request_buffers.count < 2) {
    throw std::runtime_error(device_ + " returned fewer than two capture buffers");
  }

  buffers_.resize(request_buffers.count);
  // 开始采集前映射并入队所有内核缓冲区；read() 取出缓冲区后由调用方使用，
  // 再通过 requeue() 归还驱动。
  for (uint32_t index = 0; index < request_buffers.count; ++index) {
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = index;
    if (ioctl_retry(fd_, VIDIOC_QUERYBUF, &buffer) < 0) {
      throw system_error("VIDIOC_QUERYBUF failed for " + device_);
    }
    void * data = mmap(
      nullptr,
      buffer.length,
      PROT_READ | PROT_WRITE,
      MAP_SHARED,
      fd_,
      buffer.m.offset);
    if (data == MAP_FAILED) {
      throw system_error("mmap failed for " + device_);
    }
    buffers_[index] = Buffer{data, buffer.length};
    if (ioctl_retry(fd_, VIDIOC_QBUF, &buffer) < 0) {
      throw system_error("VIDIOC_QBUF failed for " + device_);
    }
  }

  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl_retry(fd_, VIDIOC_STREAMON, &type) < 0) {
    throw system_error("VIDIOC_STREAMON failed for " + device_);
  }
  streaming_ = true;
}

void V4l2Camera::apply_controls(const V4l2Controls & controls)
{
  if (!controls.exposure_auto) {
    if (controls.exposure_absolute <= 0) {
      throw std::invalid_argument(
              "exposure_absolute must be positive when exposure_auto is false");
    }
    // 必须先切到手动，exposure_absolute 才会由 inactive 变可写。
    set_control(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
    set_control(V4L2_CID_EXPOSURE_ABSOLUTE, controls.exposure_absolute);
  }
  if (controls.gain >= 0) {
    set_control(V4L2_CID_GAIN, controls.gain);
  }
}

void V4l2Camera::set_control(uint32_t control_id, int32_t value)
{
  v4l2_control control{};
  control.id = control_id;
  control.value = value;
  if (ioctl_retry(fd_, VIDIOC_S_CTRL, &control) < 0) {
    throw system_error(
            "VIDIOC_S_CTRL failed for control " + std::to_string(control_id));
  }
}

bool V4l2Camera::read(V4l2Frame & frame, int timeout_ms)
{
  pollfd descriptor{fd_, POLLIN | POLLPRI, 0};
  int result;
  do {
    result = poll(&descriptor, 1, timeout_ms);
  } while (result < 0 && errno == EINTR);
  if (result == 0) {
    return false;
  }
  if (result < 0) {
    throw system_error("poll failed for " + device_);
  }

  v4l2_buffer buffer{};
  buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buffer.memory = V4L2_MEMORY_MMAP;
  if (ioctl_retry(fd_, VIDIOC_DQBUF, &buffer) < 0) {
    if (errno == EAGAIN) {
      return false;
    }
    throw system_error("VIDIOC_DQBUF failed for " + device_);
  }
  if (buffer.index >= buffers_.size()) {
    throw std::runtime_error(device_ + " returned an invalid capture buffer index");
  }

  frame.data = static_cast<const uint8_t *>(buffers_[buffer.index].data);
  frame.size = buffer.bytesused;
  frame.width = width_;
  frame.height = height_;
  frame.buffer_index = buffer.index;
  return true;
}

void V4l2Camera::requeue(uint32_t buffer_index)
{
  if (buffer_index >= buffers_.size()) {
    throw std::out_of_range("invalid V4L2 capture buffer index");
  }
  v4l2_buffer buffer{};
  buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buffer.memory = V4L2_MEMORY_MMAP;
  buffer.index = buffer_index;
  if (ioctl_retry(fd_, VIDIOC_QBUF, &buffer) < 0) {
    throw system_error("VIDIOC_QBUF failed for " + device_);
  }
}

uint32_t V4l2Camera::width() const
{
  return width_;
}

uint32_t V4l2Camera::height() const
{
  return height_;
}

double V4l2Camera::frames_per_second() const
{
  return frames_per_second_;
}

void V4l2Camera::cleanup() noexcept
{
  if (fd_ < 0) {
    return;
  }
  if (streaming_) {
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl_retry(fd_, VIDIOC_STREAMOFF, &type);
    streaming_ = false;
  }
  for (auto & buffer : buffers_) {
    if (buffer.data != nullptr) {
      munmap(buffer.data, buffer.size);
      buffer.data = nullptr;
    }
  }
  buffers_.clear();
  close(fd_);
  fd_ = -1;
}
}  // namespace cerberus_vision_cpp
