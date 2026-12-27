#include "cerberus_vision_cpp/yolo_postprocessor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "sensor_msgs/image_encodings.hpp"

// 解码随包提供的 640x640 ultralytics anchor-free（DFL）输出，
// 并提供用于发布标注调试图像的 OpenCV 辅助函数。
namespace
{
constexpr int kClasses = 80;
constexpr int kStrides[3] = {8, 16, 32};
constexpr int kDflBins = 16;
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

float sigmoid(float value)
{
  return 1.0F / (1.0F + std::exp(-value));
}

// sigmoid(raw) >= threshold 的等价原始 logit 阈值。
float raw_logit_threshold(double score_threshold)
{
  if (score_threshold <= 0.0) {
    return -std::numeric_limits<float>::infinity();
  }
  if (score_threshold >= 1.0) {
    return std::numeric_limits<float>::infinity();
  }
  const float t = static_cast<float>(score_threshold);
  return std::log(t / (1.0F - t));
}

// DFL：每边 16 个 bin 做 softmax 后取期望距离（数值稳定版）。
void decode_box_dfl(const float * box64, float * ltrb4)
{
  for (int side = 0; side < 4; ++side) {
    const float * bins = box64 + side * kDflBins;
    float max_value = bins[0];
    for (int b = 1; b < kDflBins; ++b) {
      max_value = std::max(max_value, bins[b]);
    }
    float sum = 0.0F;
    float weighted = 0.0F;
    for (int b = 0; b < kDflBins; ++b) {
      const float exp_value = std::exp(bins[b] - max_value);
      sum += exp_value;
      weighted += exp_value * static_cast<float>(b);
    }
    ltrb4[side] = weighted / sum;
  }
}

// 找到与通道数匹配的头索引：cls=80，box=64（DFL）。
int find_head(
  const std::vector<cerberus_vision_cpp::BpuOutputs::Tensor> & tensors,
  const std::vector<bool> & taken, int grid, int channels)
{
  for (size_t i = 0; i < tensors.size(); ++i) {
    if (taken[i]) {
      continue;
    }
    const auto & t = tensors[i];
    if (t.num_dims == 4 && t.shape[1] == grid && t.shape[2] == grid &&
      t.shape[3] == channels)
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}
}  // namespace

namespace cerberus_vision_cpp
{
std::vector<cerberus_msgs::msg::Detection> decode_yolo_dfl(
  const BpuOutputs & outputs,
  const Nv12Frame & geometry,
  double confidence_threshold,
  double iou_threshold)
{
  if (outputs.tensors.size() != 6) {
    throw std::runtime_error("expected 6 output heads for DFL decode");
  }

  std::vector<Candidate> candidates;
  candidates.reserve(256);
  std::vector<bool> taken(6, false);
  const float threshold = raw_logit_threshold(confidence_threshold);

  for (int scale = 0; scale < 3; ++scale) {
    const int stride = kStrides[scale];
    const int grid = geometry.width / stride;  // 模型输入 640 / stride
    const int cls_index = find_head(outputs.tensors, taken, grid, kClasses);
    const int box_index = find_head(outputs.tensors, taken, grid, 4 * kDflBins);
    if (cls_index < 0 || box_index < 0) {
      throw std::runtime_error(
              "cannot locate cls/box heads for stride " + std::to_string(stride));
    }
    taken[cls_index] = true;
    taken[box_index] = true;

    const float * cls_raw = outputs.tensors[cls_index].data.data();
    const float * box_raw = outputs.tensors[box_index].data.data();

    for (int gy = 0; gy < grid; ++gy) {
      for (int gx = 0; gx < grid; ++gx) {
        const size_t cell = static_cast<size_t>(gy) * grid + gx;
        const float * logits = cls_raw + cell * kClasses;
        int class_id = 0;
        for (int c = 1; c < kClasses; ++c) {
          if (logits[c] > logits[class_id]) {
            class_id = c;
          }
        }
        if (logits[class_id] < threshold) {
          continue;
        }

        float ltrb[4];
        decode_box_dfl(box_raw + cell * 4 * kDflBins, ltrb);

        const float cx = (static_cast<float>(gx) + 0.5F) * stride;
        const float cy = (static_cast<float>(gy) + 0.5F) * stride;
        const float x1 = cx - ltrb[0] * stride;
        const float y1 = cy - ltrb[1] * stride;
        const float x2 = cx + ltrb[2] * stride;
        const float y2 = cy + ltrb[3] * stride;
        if (x2 <= x1 || y2 <= y1) {
          continue;
        }

        // 模型坐标 -> 原图坐标（去 letterbox），再 clamp。
        const float sx1 = std::clamp((x1 - geometry.pad_x) / geometry.scale,
            0.0F, static_cast<float>(geometry.source_width));
        const float sy1 = std::clamp((y1 - geometry.pad_y) / geometry.scale,
            0.0F, static_cast<float>(geometry.source_height));
        const float sx2 = std::clamp((x2 - geometry.pad_x) / geometry.scale,
            0.0F, static_cast<float>(geometry.source_width));
        const float sy2 = std::clamp((y2 - geometry.pad_y) / geometry.scale,
            0.0F, static_cast<float>(geometry.source_height));
        if (sx2 <= sx1 || sy2 <= sy1) {
          continue;
        }

        candidates.push_back(Candidate{
          (sx1 + sx2) / 2.0F, (sy1 + sy2) / 2.0F, sx2 - sx1, sy2 - sy1,
          sigmoid(logits[class_id]), static_cast<uint32_t>(class_id)});
      }
    }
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

  std::vector<cerberus_msgs::msg::Detection> detections;
  detections.reserve(selected.size());
  for (const auto & candidate : selected) {
    const float half_width = candidate.width / 2.0F;
    const float half_height = candidate.height / 2.0F;
    cerberus_msgs::msg::Detection detection;
    detection.class_id = candidate.class_id;
    detection.class_name = kClassNames[candidate.class_id];
    detection.confidence = candidate.confidence;
    detection.x_min = std::max(0.0F, candidate.center_x - half_width);
    detection.y_min = std::max(0.0F, candidate.center_y - half_height);
    detection.x_max = std::min(static_cast<float>(geometry.source_width),
        candidate.center_x + half_width);
    detection.y_max = std::min(static_cast<float>(geometry.source_height),
        candidate.center_y + half_height);
    detections.push_back(std::move(detection));
  }
  return detections;
}

cv::Mat make_debug_image(const sensor_msgs::msg::Image & message)
{
  // 【PV-7】用消息数据直接构造 cv::Mat 前校验尺寸与 step 一致，
  // 畸形/截断帧会让 cvtColor 越界读。
  if (message.encoding == sensor_msgs::image_encodings::RGB8 ||
    message.encoding == sensor_msgs::image_encodings::BGR8)
  {
    const size_t min_row = static_cast<size_t>(message.width) * 3;
    if (message.height == 0 || message.width == 0 ||
      message.step < min_row ||
      message.data.size() < static_cast<size_t>(message.step) * message.height)
    {
      throw std::runtime_error("debug image size/step mismatch");
    }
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
    char label[96];
    std::snprintf(
      label, sizeof(label), "%s %.2f", detection.class_name.c_str(),
      static_cast<double>(detection.confidence));
    cv::putText(
      image, label, cv::Point(top_left.x, std::max(0, top_left.y - 6)),
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
  }
}
}  // namespace cerberus_vision_cpp
