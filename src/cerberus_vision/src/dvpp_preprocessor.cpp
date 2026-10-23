#include "cerberus_vision/dvpp_preprocessor.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "acl/acl.h"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace
{
// 固定输入尺寸与 NV12 字节数必须和随包 YOLOv5 OM 模型保持一致。
constexpr uint32_t kModelWidth = 640;
constexpr uint32_t kModelHeight = 640;
constexpr uint32_t kModelInputBytes = kModelWidth * kModelHeight * 3 / 2;

void convert_to_dvpp_input(
  const sensor_msgs::msg::Image & message,
  std::vector<uint8_t> & data,
  uint32_t & stride,
  acldvppPixelFormat & format)
{
  if (message.width == 0 || message.height == 0 ||
    message.width % 2 != 0 || message.height % 2 != 0)
  {
    throw std::runtime_error("input image width and height must be positive and even");
  }

  const auto & encoding = message.encoding;
  if (encoding == sensor_msgs::image_encodings::YUV422_YUY2 || encoding == "yuyv") {
    stride = message.step;
    if (stride < message.width * 2 ||
      message.data.size() < static_cast<size_t>(stride) * message.height)
    {
      throw std::runtime_error("malformed YUYV image buffer");
    }
    data.assign(message.data.begin(),
      message.data.begin() + static_cast<size_t>(stride) * message.height);
    format = PIXEL_FORMAT_YUYV_PACKED_422;
    return;
  }

  if (encoding != sensor_msgs::image_encodings::RGB8 &&
    encoding != sensor_msgs::image_encodings::BGR8)
  {
    throw std::runtime_error("unsupported image encoding: " + encoding);
  }
  if (message.step < message.width * 3 ||
    message.data.size() < static_cast<size_t>(message.step) * message.height)
  {
    throw std::runtime_error("malformed RGB/BGR image buffer");
  }

  cv::Mat source(
    static_cast<int>(message.height),
    static_cast<int>(message.width),
    CV_8UC3,
    const_cast<uint8_t *>(message.data.data()),
    message.step);
  cv::Mat i420;
  const int conversion = encoding == sensor_msgs::image_encodings::RGB8 ?
    cv::COLOR_RGB2YUV_I420 : cv::COLOR_BGR2YUV_I420;
  cv::cvtColor(source, i420, conversion);
  const size_t plane_size = static_cast<size_t>(message.width) * message.height;
  const size_t quarter_plane = plane_size / 4;
  data.resize(plane_size + 2 * quarter_plane);
  const uint8_t * y_plane = i420.ptr<uint8_t>(0);
  std::copy(y_plane, y_plane + plane_size, data.begin());
  const uint8_t * u_plane = y_plane + plane_size;
  const uint8_t * v_plane = u_plane + quarter_plane;
  uint8_t * uv_plane = data.data() + plane_size;
  for (size_t index = 0; index < quarter_plane; ++index) {
    uv_plane[index * 2] = u_plane[index];
    uv_plane[index * 2 + 1] = v_plane[index];
  }
  stride = message.width;
  format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
}

void check_acl(aclError status, const std::string & operation)
{
  if (status != ACL_SUCCESS) {
    throw std::runtime_error(operation + " failed: " + std::to_string(status));
  }
}

struct DvppBuffer
{
  void * data{nullptr};

  ~DvppBuffer()
  {
    if (data != nullptr) {
      const aclError status = acldvppFree(data);
      if (status != ACL_SUCCESS) {
        std::fprintf(stderr, "acldvppFree failed: %d\n", status);
      }
    }
  }
};

struct PicDescDeleter
{
  void operator()(acldvppPicDesc * pic_desc) const noexcept
  {
    if (pic_desc != nullptr) {
      const aclError status = acldvppDestroyPicDesc(pic_desc);
      if (status != ACL_SUCCESS) {
        std::fprintf(stderr, "acldvppDestroyPicDesc failed: %d\n", status);
      }
    }
  }
};

acllite::ImageData resize_host_frame(
  const uint8_t * host_data,
  size_t host_size,
  uint32_t width,
  uint32_t height,
  uint32_t stride,
  acldvppPixelFormat format,
  acllite::ImageProc & image_processor)
{
  void * device_buffer = nullptr;
  const aclError alloc_status = acldvppMalloc(&device_buffer, host_size);
  if (alloc_status != ACL_SUCCESS) {
    throw std::runtime_error("acldvppMalloc failed: " + std::to_string(alloc_status));
  }
  std::shared_ptr<uint8_t> input_buffer(
    static_cast<uint8_t *>(device_buffer),
    [](uint8_t * buffer) {
      if (buffer != nullptr) {
        acldvppFree(buffer);
      }
    });
  const aclError copy_status = aclrtMemcpy(
    device_buffer,
    host_size,
    host_data,
    host_size,
    ACL_MEMCPY_HOST_TO_DEVICE);
  if (copy_status != ACL_SUCCESS) {
    throw std::runtime_error(
            "copying camera frame to DVPP failed: " + std::to_string(copy_status));
  }

  acllite::ImageData source(
    input_buffer,
    static_cast<uint32_t>(host_size),
    width,
    height,
    format);
  source.alignWidth = stride;
  source.alignHeight = height;

  acllite::ImageData resized;
  image_processor.Resize(
    source,
    resized,
    acllite::ImageSize(kModelWidth, kModelHeight),
    acllite::RESIZE_PROPORTIONAL_UPPER_LEFT);
  if (!resized.data || resized.size != kModelInputBytes) {
    throw std::runtime_error("DVPP resize returned an invalid model input buffer");
  }
  return resized;
}
}  // namespace

namespace cerberus_vision
{
MjpegDecoder::MjpegDecoder()
{
  try {
    check_acl(aclrtCreateStream(&stream_), "aclrtCreateStream for JPEGD");
    channel_desc_ = acldvppCreateChannelDesc();
    if (channel_desc_ == nullptr) {
      throw std::runtime_error("acldvppCreateChannelDesc for JPEGD failed");
    }
    check_acl(acldvppCreateChannel(channel_desc_), "acldvppCreateChannel for JPEGD");
    channel_created_ = true;
  } catch (...) {
    cleanup();
    throw;
  }
}

MjpegDecoder::~MjpegDecoder()
{
  cleanup();
}

acllite::ImageData MjpegDecoder::decode(
  const uint8_t * camera_data,
  size_t camera_size,
  uint32_t expected_width,
  uint32_t expected_height)
{
  if (camera_data == nullptr || camera_size == 0 ||
    camera_size > std::numeric_limits<uint32_t>::max())
  {
    throw std::runtime_error("invalid MJPEG camera frame");
  }

  uint32_t width = 0;
  uint32_t height = 0;
  int32_t components = 0;
  acldvppJpegFormat jpeg_format{};
  check_acl(
    acldvppJpegGetImageInfoV2(
      camera_data,
      static_cast<uint32_t>(camera_size),
      &width,
      &height,
      &components,
      &jpeg_format),
    "acldvppJpegGetImageInfoV2");
  if (width != expected_width || height != expected_height ||
    width == 0 || height == 0 || width % 2 != 0 || height % 2 != 0)
  {
    throw std::runtime_error("MJPEG frame dimensions do not match the V4L2 format");
  }

  constexpr acldvppPixelFormat output_format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
  uint32_t output_size = 0;
  check_acl(
    acldvppJpegPredictDecSize(
      camera_data, static_cast<uint32_t>(camera_size), output_format, &output_size),
    "acldvppJpegPredictDecSize");
  if (output_size == 0) {
    throw std::runtime_error("DVPP JPEGD predicted an empty output");
  }

  DvppBuffer input_buffer;
  check_acl(acldvppMalloc(&input_buffer.data, camera_size), "acldvppMalloc for JPEGD input");
  check_acl(
    aclrtMemcpy(
      input_buffer.data,
      camera_size,
      camera_data,
      camera_size,
      ACL_MEMCPY_HOST_TO_DEVICE),
    "aclrtMemcpy for JPEGD input");

  DvppBuffer output_buffer;
  check_acl(
    acldvppMalloc(&output_buffer.data, output_size),
    "acldvppMalloc for JPEGD output");

  std::unique_ptr<acldvppPicDesc, PicDescDeleter> output_desc(acldvppCreatePicDesc());
  if (!output_desc) {
    throw std::runtime_error("acldvppCreatePicDesc for JPEGD output failed");
  }

  const std::string soc_name = aclrtGetSocName();
  const bool use_64_byte_stride =
    soc_name.find("Ascend310P") != std::string::npos ||
    soc_name.find("Ascend310B") != std::string::npos ||
    soc_name.find("Ascend910B") != std::string::npos;
  const uint32_t aligned_width = (width + 1U) & ~1U;
  const uint32_t aligned_height = (height + 1U) & ~1U;
  const uint32_t width_stride = use_64_byte_stride ?
    ALIGN_UP64(aligned_width) : ALIGN_UP128(aligned_width);
  const uint32_t height_stride = ALIGN_UP16(aligned_height);
  check_acl(acldvppSetPicDescData(output_desc.get(), output_buffer.data),
    "acldvppSetPicDescData");
  check_acl(acldvppSetPicDescSize(output_desc.get(), output_size),
    "acldvppSetPicDescSize");
  check_acl(acldvppSetPicDescFormat(output_desc.get(), output_format),
    "acldvppSetPicDescFormat");
  check_acl(acldvppSetPicDescWidth(output_desc.get(), aligned_width),
    "acldvppSetPicDescWidth");
  check_acl(acldvppSetPicDescHeight(output_desc.get(), aligned_height),
    "acldvppSetPicDescHeight");
  check_acl(acldvppSetPicDescWidthStride(output_desc.get(), width_stride),
    "acldvppSetPicDescWidthStride");
  check_acl(acldvppSetPicDescHeightStride(output_desc.get(), height_stride),
    "acldvppSetPicDescHeightStride");
  check_acl(
    acldvppJpegDecodeAsync(
      channel_desc_,
      input_buffer.data,
      static_cast<uint32_t>(camera_size),
      output_desc.get(),
      stream_),
    "acldvppJpegDecodeAsync");
  check_acl(aclrtSynchronizeStream(stream_), "aclrtSynchronizeStream after JPEGD");

  auto decoded_data = std::shared_ptr<uint8_t>(
    static_cast<uint8_t *>(output_buffer.data),
    [](uint8_t * data) {
      if (data != nullptr) {
        const aclError status = acldvppFree(data);
        if (status != ACL_SUCCESS) {
          std::fprintf(stderr, "acldvppFree for JPEGD output failed: %d\n", status);
        }
      }
    });
  output_buffer.data = nullptr;
  acllite::ImageData decoded(
    std::move(decoded_data),
    output_size,
    aligned_width,
    aligned_height,
    output_format);
  decoded.alignWidth = width_stride;
  decoded.alignHeight = height_stride;
  return decoded;
}

void MjpegDecoder::cleanup() noexcept
{
  if (channel_created_) {
    const aclError status = acldvppDestroyChannel(channel_desc_);
    if (status != ACL_SUCCESS) {
      std::fprintf(stderr, "acldvppDestroyChannel for JPEGD failed: %d\n", status);
    }
    channel_created_ = false;
  }
  if (channel_desc_ != nullptr) {
    const aclError status = acldvppDestroyChannelDesc(channel_desc_);
    if (status != ACL_SUCCESS) {
      std::fprintf(stderr, "acldvppDestroyChannelDesc for JPEGD failed: %d\n", status);
    }
    channel_desc_ = nullptr;
  }
  if (stream_ != nullptr) {
    const aclError status = aclrtDestroyStream(stream_);
    if (status != ACL_SUCCESS) {
      std::fprintf(stderr, "aclrtDestroyStream for JPEGD failed: %d\n", status);
    }
    stream_ = nullptr;
  }
}

acllite::ImageData preprocess_image(
  const sensor_msgs::msg::Image & message,
  acllite::ImageProc & image_processor)
{
  std::vector<uint8_t> host_yuv;
  uint32_t stride = 0;
  acldvppPixelFormat format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
  convert_to_dvpp_input(message, host_yuv, stride, format);
  return resize_host_frame(
    host_yuv.data(),
    host_yuv.size(),
    message.width,
    message.height,
    stride,
    format,
    image_processor);
}

acllite::ImageData preprocess_mjpeg_camera_frame(
  const uint8_t * camera_data,
  size_t camera_size,
  uint32_t width,
  uint32_t height,
  MjpegDecoder & jpeg_decoder,
  acllite::ImageProc & image_processor)
{
  auto decoded_image = jpeg_decoder.decode(camera_data, camera_size, width, height);
  acllite::ImageData resized;
  image_processor.Resize(
    decoded_image,
    resized,
    acllite::ImageSize(kModelWidth, kModelHeight),
    acllite::RESIZE_PROPORTIONAL_UPPER_LEFT);
  if (!resized.data || resized.size != kModelInputBytes) {
    throw std::runtime_error("DVPP resize returned an invalid model input buffer");
  }
  return resized;
}

cv::Mat decode_mjpeg_debug_image(
  const uint8_t * camera_data,
  size_t camera_size,
  uint32_t width,
  uint32_t height)
{
  if (camera_data == nullptr || camera_size == 0 ||
    camera_size > static_cast<size_t>(std::numeric_limits<int>::max()))
  {
    throw std::runtime_error("invalid MJPEG camera frame for debug rendering");
  }

  const cv::Mat encoded(
    1, static_cast<int>(camera_size), CV_8UC1, const_cast<uint8_t *>(camera_data));
  cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
  if (decoded.empty() ||
    decoded.cols != static_cast<int>(width) ||
    decoded.rows != static_cast<int>(height))
  {
    throw std::runtime_error("OpenCV could not decode the MJPEG debug image");
  }
  return decoded;
}
}  // namespace cerberus_vision
