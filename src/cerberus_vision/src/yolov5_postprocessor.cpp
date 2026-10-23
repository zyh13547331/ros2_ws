#include "cerberus_vision/yolov5_postprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "sensor_msgs/image_encodings.hpp"

// 将随包提供的 640x640 YOLOv5 输出转换为 ROS 检测结果，
// 并提供用于发布标注调试图像的 OpenCV 辅助函数。
namespace
{
constexpr uint32_t kModelWidth = 640;
constexpr uint32_t kModelHeight = 640;
constexpr size_t kCandidateCount = 25200;
constexpr size_t kClassCount = 80;
constexpr size_t kCandidateStride = 5 + kClassCount;
constexpr size_t kMaximumDetections = 300;

const std::vector<std::string> kClassNames = {
  "person", "bicycle", "car", "motorbike", "aeroplane", "bus", "train",
  "truck", "boat", "traffic light", "fire hydrant", "stop sign",
  "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
  "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag",
  "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
  "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
  "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana",
  "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza",
  "donut", "cake", "chair", "sofa", "potted plant", "bed", "dining table",
  "toilet", "TV monitor", "laptop", "mouse", "remote", "keyboard", "cell phone",
  "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock",
  "vase", "scissors", "teddy bear", "hair drier", "toothbrush"
};

struct Candidate
{
  float center_x;
  float center_y;
  float width;
  float height;
  float confidence;
  uint32_t class_id;
};

float intersection_over_union(const Candidate & left, const Candidate & right)
{
  const float left_x1 = left.center_x - left.width / 2.0F;
  const float left_y1 = left.center_y - left.height / 2.0F;
  const float left_x2 = left.center_x + left.width / 2.0F;
  const float left_y2 = left.center_y + left.height / 2.0F;
  const float right_x1 = right.center_x - right.width / 2.0F;
  const float right_y1 = right.center_y - right.height / 2.0F;
  const float right_x2 = right.center_x + right.width / 2.0F;
  const float right_y2 = right.center_y + right.height / 2.0F;

  const float intersection_width =
    std::max(0.0F, std::min(left_x2, right_x2) - std::max(left_x1, right_x1));
  const float intersection_height =
    std::max(0.0F, std::min(left_y2, right_y2) - std::max(left_y1, right_y1));
  const float intersection = intersection_width * intersection_height;
  const float union_area = left.width * left.height + right.width * right.height - intersection;
  return union_area > 0.0F ? intersection / union_area : 0.0F;
}
}  // namespace

namespace cerberus_vision
{
std::vector<cerberus_msgs::msg::Detection> decode_yolov5(
  const std::vector<acllite::InferenceOutput> & outputs,
  uint32_t image_width,
  uint32_t image_height,
  double confidence_threshold,
  double iou_threshold)
{
  if (outputs.empty() || outputs[0].data == nullptr ||
    outputs[0].size < kCandidateCount * kCandidateStride * sizeof(float))
  {
    throw std::runtime_error("YOLOv5 returned an invalid output buffer");
  }

  const auto * values = static_cast<const float *>(outputs[0].data.get());
  std::vector<Candidate> candidates;
  candidates.reserve(1024);
  // 每行输出包含边界框坐标、目标置信度和 80 个类别分数。
  for (size_t row = 0; row < kCandidateCount; ++row) {
    const float * item = values + row * kCandidateStride;
    const float objectness = item[4];
    if (!std::isfinite(objectness) || objectness <= 0.0F) {
      continue;
    }

    float best_score = 0.0F;
    uint32_t best_class = 0;
    for (size_t class_id = 0; class_id < kClassCount; ++class_id) {
      const float score = objectness * item[5 + class_id];
      if (score > best_score) {
        best_score = score;
        best_class = static_cast<uint32_t>(class_id);
      }
    }
    if (best_score < confidence_threshold) {
      continue;
    }
    candidates.push_back(Candidate{
      item[0], item[1], item[2], item[3], best_score, best_class});
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const Candidate & left, const Candidate & right) {
      return left.confidence > right.confidence;
    });

  std::vector<Candidate> selected;
  selected.reserve(std::min(candidates.size(), kMaximumDetections));
  // 按置信度从高到低执行分类别 NMS：同类别的高分框抑制重叠框，
  // 不同类别的检测结果互不影响。
  for (const auto & candidate : candidates) {
    bool suppressed = false;
    for (const auto & kept : selected) {
      if (candidate.class_id == kept.class_id &&
        intersection_over_union(candidate, kept) > iou_threshold)
      {
        suppressed = true;
        break;
      }
    }
    if (!suppressed) {
      selected.push_back(candidate);
      if (selected.size() >= kMaximumDetections) {
        break;
      }
    }
  }

  // 模型采用等比例缩放并左上对齐；按相同缩放比例还原坐标，
  // 再将边界框限制在原图范围内。
  const float scale = std::max(
    static_cast<float>(image_width) / kModelWidth,
    static_cast<float>(image_height) / kModelHeight);
  std::vector<cerberus_msgs::msg::Detection> detections;
  detections.reserve(selected.size());
  for (const auto & candidate : selected) {
    const float half_width = candidate.width * scale / 2.0F;
    const float half_height = candidate.height * scale / 2.0F;
    cerberus_msgs::msg::Detection detection;
    detection.class_id = candidate.class_id;
    detection.class_name = kClassNames[candidate.class_id];
    detection.confidence = candidate.confidence;
    detection.x_min = std::clamp(candidate.center_x * scale - half_width, 0.0F,
      static_cast<float>(image_width));
    detection.y_min = std::clamp(candidate.center_y * scale - half_height, 0.0F,
      static_cast<float>(image_height));
    detection.x_max = std::clamp(candidate.center_x * scale + half_width, 0.0F,
      static_cast<float>(image_width));
    detection.y_max = std::clamp(candidate.center_y * scale + half_height, 0.0F,
      static_cast<float>(image_height));
    detections.push_back(std::move(detection));
  }
  return detections;
}

cv::Mat make_debug_image(const sensor_msgs::msg::Image & message)
{
  if (message.encoding == sensor_msgs::image_encodings::RGB8 ||
    message.encoding == sensor_msgs::image_encodings::BGR8)
  {
    cv::Mat source(
      static_cast<int>(message.height),
      static_cast<int>(message.width),
      CV_8UC3,
      const_cast<uint8_t *>(message.data.data()),
      message.step);
    cv::Mat bgr;
    if (message.encoding == sensor_msgs::image_encodings::RGB8) {
      cv::cvtColor(source, bgr, cv::COLOR_RGB2BGR);
    } else {
      bgr = source.clone();
    }
    return bgr;
  }
  if (message.encoding == sensor_msgs::image_encodings::YUV422_YUY2 ||
    message.encoding == "yuyv")
  {
    cv::Mat source(
      static_cast<int>(message.height),
      static_cast<int>(message.width),
      CV_8UC2,
      const_cast<uint8_t *>(message.data.data()),
      message.step);
    cv::Mat bgr;
    cv::cvtColor(source, bgr, cv::COLOR_YUV2BGR_YUY2);
    return bgr;
  }
  throw std::runtime_error("cannot render debug image for encoding: " + message.encoding);
}

void draw_detections(
  cv::Mat & image,
  const std::vector<cerberus_msgs::msg::Detection> & detections)
{
  for (const auto & detection : detections) {
    const cv::Point top_left(
      static_cast<int>(detection.x_min), static_cast<int>(detection.y_min));
    const cv::Point bottom_right(
      static_cast<int>(detection.x_max), static_cast<int>(detection.y_max));
    cv::rectangle(image, top_left, bottom_right, cv::Scalar(0, 255, 0), 2);
    const auto label = detection.class_name + " " +
      std::to_string(detection.confidence).substr(0, 4);
    cv::putText(
      image,
      label,
      cv::Point(top_left.x, std::max(top_left.y - 5, 10)),
      cv::FONT_HERSHEY_SIMPLEX,
      0.5,
      cv::Scalar(0, 255, 0),
      2);
  }
}
}  // namespace cerberus_vision
