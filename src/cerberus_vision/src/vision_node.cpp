#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Common.h"
#include "ModelProc.h"
#include "acl/acl.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cerberus_msgs/msg/detection_array.hpp"
#include "cerberus_msgs/srv/set_mode.hpp"
#include "cerberus_msgs/srv/set_vision.hpp"
#include "cerberus_vision/bounded_queue.hpp"
#include "cerberus_vision/dvpp_preprocessor.hpp"
#include "cerberus_vision/v4l2_camera.hpp"
#include "cerberus_vision/yolov5_postprocessor.hpp"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace
{
constexpr uint32_t kModelWidth = 640;

struct InputFrame
{
  sensor_msgs::msg::Image::ConstSharedPtr image;
  bool publish_debug_image{false};
  std_msgs::msg::Header header;
  uint32_t width{0};
  uint32_t height{0};
};

struct PreparedFrame
{
  InputFrame source;
  acllite::ImageData model_input;
};

struct InferredFrame
{
  InputFrame source;
  std::vector<acllite::InferenceOutput> outputs;
};

// ROS 入口与流水线调度；V4L2 采集、DVPP 预处理、NPU 推理和后处理分线程运行。
class VisionNode final : public rclcpp::Node
{
public:
  VisionNode()
  : Node("cerberus_vision"),
    resource_(0),
    frame_queue_(2),
    prepared_queue_(2),
    inferred_queue_(2)
  {
    const auto default_model =
      ament_index_cpp::get_package_share_directory("cerberus_vision") +
      "/models/yolov5s.om";
    model_path_ = declare_parameter<std::string>("model_path", default_model);
    const auto input_topic = declare_parameter<std::string>("input_topic", "/image_raw");
    use_camera_ = declare_parameter<bool>("use_camera", false);
    camera_device_ = declare_parameter<std::string>("camera_device", "/dev/video0");
    camera_width_ = declare_parameter<int>("camera_width", 1280);
    camera_height_ = declare_parameter<int>("camera_height", 720);
    camera_fps_ = declare_parameter<int>("camera_fps", 30);
    infer_interval_ = declare_parameter<int>("infer_interval", 1);
    // 推理并发流数：>1 时每条流一个模型实例，交替提交填满 NPU 空转；
    // 1 等价于原来的同步单流行为。
    // 实测 310B4 只有单 AI Core，多流只会串行排队（2 流 83ms/2 帧，吞吐不变
    // 而延迟翻倍），所以默认 1。
    infer_streams_ = declare_parameter<int>("infer_streams", 1);
    // 性能日志：每 5s 打印采集/预处理/推理耗时，默认关闭，排查时再开。
    perf_log_ = declare_parameter<bool>("perf_log", false);
    debug_image_fps_ = declare_parameter<double>("debug_image_fps", 10.0);
    debug_image_width_ = declare_parameter<int>("debug_image_width", 640);
    confidence_threshold_ = declare_parameter<double>("confidence_threshold", 0.5);
    iou_threshold_ = declare_parameter<double>("iou_threshold", 0.45);
    const auto input_size = declare_parameter<int>("input_size", kModelWidth);

    // 曝光/增益：默认不干预（保持相机自动曝光）。exposure_auto=false 时
    // 用 exposure_absolute(100µs) 锁手动曝光，可在暗光下保住帧率。
    exposure_auto_ = declare_parameter<bool>("exposure_auto", true);
    exposure_absolute_ = declare_parameter<int>("exposure_absolute", -1);
    gain_ = declare_parameter<int>("gain", -1);

    // 视觉总开关 + 可运行时调整的三个参数。三条路都落到同一组原子上：
    //   启动时：vision_enabled:=false（或 params yaml 里写一行）
    //   运行中：ros2 param set /cerberus_vision vision_enabled false
    //   运行中：ros2 service call /cerberus/vision/set_vision ...
    // 关掉后不再做 DVPP 预处理与 NPU 推理（这是 29% CPU 的来源），
    // 相机线程仍会取流但不再解码，功耗降到很低。
    vision_enabled_.store(declare_parameter<bool>("vision_enabled", true));
    // 目标类别白名单：空 = 全部类别。热切换同样走参数（见回调）。
    {
      const auto classes = declare_parameter<std::vector<std::string>>(
        "enable_classes", std::vector<std::string>{});
      enabled_classes_ = std::set<std::string>(classes.begin(), classes.end());
    }
    param_callback_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        // 先整体校验：任何一项非法就全部拒绝，避免“一半生效”
        for (const auto & param : params) {
          if (param.get_name() == "infer_interval" && param.as_int() < 1) {
            result.successful = false;
            result.reason = "infer_interval must be at least 1";
            return result;
          }
          if (param.get_name() == "confidence_threshold" &&
            (param.as_double() < 0.0 || param.as_double() > 1.0))
          {
            result.successful = false;
            result.reason = "confidence_threshold must be in [0, 1]";
            return result;
          }
        }
        for (const auto & param : params) {
          const auto & name = param.get_name();
          if (name == "vision_enabled") {
            const bool enabled = param.as_bool();
            vision_enabled_.store(enabled);
            RCLCPP_INFO(
              get_logger(), "vision %s (parameter)",
              enabled ? "enabled" : "disabled");
          } else if (name == "confidence_threshold") {
            confidence_threshold_.store(param.as_double());
            RCLCPP_INFO(
              get_logger(), "confidence_threshold -> %.2f",
              confidence_threshold_.load());
          } else if (name == "infer_interval") {
            infer_interval_.store(static_cast<int>(param.as_int()));
            RCLCPP_INFO(
              get_logger(), "infer_interval -> %d", infer_interval_.load());
          } else if (name == "enable_classes") {
            const auto & classes = param.as_string_array();
            {
              std::lock_guard<std::mutex> lock(class_mutex_);
              enabled_classes_ = std::set<std::string>(classes.begin(), classes.end());
              RCLCPP_INFO(
                get_logger(), "enable_classes -> %zu class(es)",
                enabled_classes_.size());
            }
          }
        }
        return result;
      });

    if (infer_interval_.load() < 1) {
      throw std::invalid_argument("infer_interval must be at least 1");
    }
    if (infer_streams_ < 1 || infer_streams_ > 4) {
      throw std::invalid_argument("infer_streams must be in [1, 4]");
    }
    if (camera_width_ <= 0 || camera_height_ <= 0 || camera_fps_ <= 0) {
      throw std::invalid_argument("camera dimensions and FPS must be positive");
    }
    if (debug_image_fps_ <= 0.0 || debug_image_width_ <= 0) {
      throw std::invalid_argument("debug image FPS and width must be positive");
    }
    if (input_size != static_cast<int>(kModelWidth)) {
      throw std::invalid_argument("the bundled YOLOv5 model requires input_size=640");
    }
    if (confidence_threshold_.load() < 0.0 || confidence_threshold_.load() > 1.0 ||
      iou_threshold_ < 0.0 || iou_threshold_ > 1.0)
    {
      throw std::invalid_argument("confidence_threshold and iou_threshold must be in [0, 1]");
    }
    if (!exposure_auto_ && exposure_absolute_ <= 0) {
      throw std::invalid_argument(
              "exposure_absolute must be positive when exposure_auto is false");
    }
    if (gain_ < -1) {
      throw std::invalid_argument("gain must be -1 (unset) or a non-negative value");
    }

    if (!resource_.Init()) {
      throw std::runtime_error("failed to initialize Ascend ACL resource");
    }
    context_ = resource_.GetContext();
    if (!acllite::SetCurContext(context_)) {
      throw std::runtime_error("failed to set Ascend ACL context");
    }
    for (int stream_index = 0; stream_index < infer_streams_; ++stream_index) {
      auto model = std::make_unique<acllite::ModelProc>();
      if (!model->Load(model_path_)) {
        throw std::runtime_error("failed to load YOLOv5 model: " + model_path_);
      }
      models_.push_back(std::move(model));
    }

    detection_publisher_ =
      create_publisher<cerberus_msgs::msg::DetectionArray>("/cerberus/detections", 10);
    debug_publisher_ = create_publisher<sensor_msgs::msg::Image>(
      "/cerberus/vision/debug_image", 10);
    mode_service_ = create_service<cerberus_msgs::srv::SetMode>(
      "/cerberus/vision/set_mode",
      std::bind(
        &VisionNode::set_mode,
        this,
        std::placeholders::_1,
        std::placeholders::_2));
    // 运行时控制入口：开关 + 置信度 + 推理间隔 + 类别白名单，一次调用全改完。
    vision_service_ = create_service<cerberus_msgs::srv::SetVision>(
      "/cerberus/vision/set_vision",
      std::bind(
        &VisionNode::set_vision,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    inference_thread_ = std::thread(&VisionNode::inference_loop, this);
    postprocess_thread_ = std::thread(&VisionNode::postprocess_loop, this);
    if (use_camera_) {
      camera_thread_ = std::thread(&VisionNode::camera_loop, this);
      RCLCPP_INFO(
        get_logger(), "YOLOv5 vision node started; model=%s, camera=%s",
        model_path_.c_str(), camera_device_.c_str());
    } else {
      preprocess_thread_ = std::thread(&VisionNode::preprocess_loop, this);
      const auto image_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
      image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
        input_topic,
        image_qos,
        std::bind(&VisionNode::image_callback, this, std::placeholders::_1));
      RCLCPP_INFO(
        get_logger(), "YOLOv5 vision node started; model=%s, image_topic=%s",
        model_path_.c_str(), input_topic.c_str());
    }
  }

  ~VisionNode() override
  {
    stop_pipeline();
    if (camera_thread_.joinable()) {
      camera_thread_.join();
    }
    if (preprocess_thread_.joinable()) {
      preprocess_thread_.join();
    }
    if (inference_thread_.joinable()) {
      inference_thread_.join();
    }
    if (postprocess_thread_.joinable()) {
      postprocess_thread_.join();
    }
    for (auto & model : models_) {
      if (model) {
        model->DestroyResource();
      }
    }
    resource_.Release();
  }

private:
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr message)
  {
    if (!vision_enabled_.load()) {
      return;
    }
    const uint64_t current_frame = ++frame_count_;
    if (current_frame % static_cast<uint64_t>(infer_interval_.load()) != 0) {
      return;
    }
    InputFrame frame;
    frame.image = message;
    frame.publish_debug_image = should_publish_debug_image();
    frame.header = message->header;
    frame.width = message->width;
    frame.height = message->height;
    frame_queue_.push(std::move(frame));
  }

  bool should_publish_debug_image()
  {
    if (debug_publisher_->get_subscription_count() == 0) {
      return false;
    }

    const auto current_time = std::chrono::steady_clock::now();
    const auto publish_period = std::chrono::duration<double>(1.0 / debug_image_fps_);
    std::lock_guard<std::mutex> lock(debug_image_mutex_);
    if (last_debug_image_time_ != std::chrono::steady_clock::time_point{} &&
      current_time - last_debug_image_time_ < publish_period)
    {
      return false;
    }
    last_debug_image_time_ = current_time;
    return true;
  }

  void camera_loop()
  {
    if (!acllite::SetCurContext(context_)) {
      RCLCPP_ERROR(get_logger(), "camera thread could not set Ascend context");
      stop_pipeline();
      return;
    }
    try {
      cerberus_vision::V4l2Controls controls;
      controls.exposure_auto = exposure_auto_;
      controls.exposure_absolute = exposure_absolute_;
      controls.gain = gain_;
      cerberus_vision::V4l2Camera camera(
        camera_device_,
        static_cast<uint32_t>(camera_width_),
        static_cast<uint32_t>(camera_height_),
        static_cast<uint32_t>(camera_fps_),
        controls);
      cerberus_vision::MjpegDecoder jpeg_decoder;
      acllite::ImageProc image_processor(0);
      RCLCPP_INFO(
        get_logger(), "V4L2 camera ready: %ux%u MJPEG at %.2f FPS",
        camera.width(), camera.height(), camera.frames_per_second());
      if (!exposure_auto_) {
        RCLCPP_INFO(
          get_logger(), "manual exposure locked at %d (100us), gain=%d",
          exposure_absolute_, gain_);
      }
      // 性能统计：区分「等采集」与「预处理」，每 5s 打一条，用于定位瓶颈。
      // read 耗时约等于采集周期，pre 是 DVPP 解码+缩放的净耗时。
      auto stat_start = std::chrono::steady_clock::now();
      double read_ms = 0.0;
      double pre_ms = 0.0;
      double loop_ms = 0.0;
      int looped_frames = 0;
      int inferred_frames = 0;
      while (!stopping_.load()) {
        const auto loop_begin = std::chrono::steady_clock::now();
        cerberus_vision::V4l2Frame camera_frame;
        if (!camera.read(camera_frame)) {
          continue;
        }
        const auto read_done = std::chrono::steady_clock::now();

        try {
          if (vision_enabled_.load()) {
            const uint64_t current_frame = ++frame_count_;
            if (current_frame % static_cast<uint64_t>(infer_interval_.load()) == 0) {
              InputFrame source;
              source.header.stamp = now();
              source.header.frame_id = "camera";
              source.width = camera_frame.width;
              source.height = camera_frame.height;
              const bool publish_debug_image = should_publish_debug_image();
              const auto pre_begin = std::chrono::steady_clock::now();
              auto model_input = cerberus_vision::preprocess_mjpeg_camera_frame(
                camera_frame.data,
                camera_frame.size,
                camera_frame.width,
                camera_frame.height,
                jpeg_decoder,
                image_processor);
              pre_ms += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - pre_begin).count();
              ++inferred_frames;
              if (publish_debug_image) {
                try {
                  const cv::Mat decoded_image = cerberus_vision::decode_mjpeg_debug_image(
                    camera_frame.data,
                    camera_frame.size,
                    camera_frame.width,
                    camera_frame.height);
                  source.image = cv_bridge::CvImage(
                    source.header,
                    sensor_msgs::image_encodings::BGR8,
                    decoded_image).toImageMsg();
                  source.publish_debug_image = true;
                } catch (const std::exception & error) {
                  RCLCPP_WARN(get_logger(), "debug image unavailable: %s", error.what());
                }
              }
              prepared_queue_.push(PreparedFrame{std::move(source), std::move(model_input)});
            }
          }
        } catch (const std::exception & error) {
          RCLCPP_WARN(get_logger(), "skipping camera frame: %s", error.what());
        }
        try {
          camera.requeue(camera_frame.buffer_index);
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "camera buffer requeue failed: %s", error.what());
          stop_pipeline();
          break;
        }

        read_ms += std::chrono::duration<double, std::milli>(read_done - loop_begin).count();
        loop_ms += std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - loop_begin).count();
        ++looped_frames;
        const auto stat_now = std::chrono::steady_clock::now();
        const double stat_span =
          std::chrono::duration<double>(stat_now - stat_start).count();
        if (stat_span >= 5.0) {
          if (perf_log_) {
            RCLCPP_INFO(
              get_logger(),
              "perf: capture=%.1ffps infer=%.1ffps | read=%.1fms pre=%.1fms loop=%.1fms",
              looped_frames / stat_span,
              inferred_frames / stat_span,
              read_ms / std::max(1, looped_frames),
              pre_ms / std::max(1, inferred_frames),
              loop_ms / std::max(1, looped_frames));
          }
          stat_start = stat_now;
          read_ms = 0.0;
          pre_ms = 0.0;
          loop_ms = 0.0;
          looped_frames = 0;
          inferred_frames = 0;
        }
      }
      prepared_queue_.close();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "camera capture stopped: %s", error.what());
      stop_pipeline();
      prepared_queue_.close();
    }
  }

  void set_mode(
    const std::shared_ptr<cerberus_msgs::srv::SetMode::Request> request,
    std::shared_ptr<cerberus_msgs::srv::SetMode::Response> response)
  {
    // 兼容老接口：转成 SetVision 走参数通道，保证 param 与服务状态一致。
    auto forwarded = std::make_shared<cerberus_msgs::srv::SetVision::Request>();
    forwarded->enabled = request->vision_enabled;
    forwarded->set_classes = true;
    forwarded->enable_classes = request->enable_classes;
    forwarded->confidence_threshold = 0.0F;  // 哨兵：不修改
    forwarded->infer_interval = 0;           // 哨兵：不修改
    auto forwarded_response =
      std::make_shared<cerberus_msgs::srv::SetVision::Response>();
    set_vision(forwarded, forwarded_response);
    response->success = forwarded_response->success;
    response->message = forwarded_response->message;
  }

  // 运行时统一入口：把请求映射成参数更新，复用同一套校验与日志。
  // 这样 ros2 param get 看到的永远是当前生效值，不会和服务状态不一致。
  void set_vision(
    const std::shared_ptr<cerberus_msgs::srv::SetVision::Request> request,
    std::shared_ptr<cerberus_msgs::srv::SetVision::Response> response)
  {
    std::vector<rclcpp::Parameter> updates;
    updates.emplace_back("vision_enabled", request->enabled);
    if (request->confidence_threshold > 0.0F) {
      updates.emplace_back(
        "confidence_threshold", static_cast<double>(request->confidence_threshold));
    }
    if (request->infer_interval > 0) {
      updates.emplace_back("infer_interval", request->infer_interval);
    }
    if (request->set_classes) {
      updates.emplace_back("enable_classes", request->enable_classes);
    }

    std::string reason;
    bool accepted = true;
    for (const auto & result : set_parameters(updates)) {
      if (!result.successful) {
        accepted = false;
        reason = result.reason;
      }
    }
    if (!accepted) {
      response->success = false;
      response->message = "rejected: " + reason;
      RCLCPP_WARN(get_logger(), "set_vision rejected: %s", reason.c_str());
      return;
    }

    size_t class_count = 0;
    {
      std::lock_guard<std::mutex> lock(class_mutex_);
      class_count = enabled_classes_.size();
    }
    char summary[192];
    std::snprintf(
      summary, sizeof(summary),
      "vision %s; confidence=%.2f infer_interval=%d classes=%zu",
      vision_enabled_.load() ? "enabled" : "disabled",
      confidence_threshold_.load(), infer_interval_.load(), class_count);
    response->success = true;
    response->message = summary;
    RCLCPP_INFO(get_logger(), "set_vision: %s", summary);
  }

  void stop_pipeline()
  {
    if (stopping_.exchange(true)) {
      return;
    }
    frame_queue_.close();
    prepared_queue_.close();
    inferred_queue_.close();
  }

  void preprocess_loop()
  {
    if (!acllite::SetCurContext(context_)) {
      RCLCPP_ERROR(get_logger(), "preprocess thread could not set Ascend context");
      stop_pipeline();
      return;
    }
    try {
      acllite::ImageProc image_processor(0);
      InputFrame frame;
      while (frame_queue_.pop(frame)) {
        try {
          auto model_input =
            cerberus_vision::preprocess_image(*frame.image, image_processor);
          prepared_queue_.push(PreparedFrame{std::move(frame), std::move(model_input)});
        } catch (const std::exception & error) {
          RCLCPP_WARN(get_logger(), "skipping image frame: %s", error.what());
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "DVPP preprocessing stopped: %s", error.what());
      stop_pipeline();
    }
    prepared_queue_.close();
  }

  // 多流推理：每条 stream 配一个模型实例，各自持有独立的输入/输出 dataset。
  // 一条流在 NPU 上执行时，另一条流可以提交下一帧，把同步推理里等待输入拷贝、
  // 等待同步的空转时间填掉（实测单流 43.2ms/帧、AICore 仅约 50%）。
  void inference_loop()
  {
    if (!acllite::SetCurContext(context_)) {
      RCLCPP_ERROR(get_logger(), "inference thread could not set Ascend context");
      stop_pipeline();
      return;
    }

    struct Slot
    {
      std::unique_ptr<acllite::ModelProc> model;
      aclrtStream stream{nullptr};
      PreparedFrame frame;              // 保活输入缓冲，取回输出前不能释放
      std::chrono::steady_clock::time_point started{};
      bool busy{false};
    };

    std::vector<Slot> slots(static_cast<size_t>(infer_streams_));
    for (size_t i = 0; i < slots.size(); ++i) {
      slots[i].model = std::move(models_[i]);
      if (aclrtCreateStream(&slots[i].stream) != ACL_SUCCESS) {
        RCLCPP_ERROR(get_logger(), "failed to create inference stream %zu", i);
        stop_pipeline();
        return;
      }
    }

    auto release_streams = [&slots]() {
      for (auto & slot : slots) {
        if (slot.stream != nullptr) {
          (void)aclrtDestroyStream(slot.stream);
          slot.stream = nullptr;
        }
      }
    };

    auto stat_start = std::chrono::steady_clock::now();
    double latency_ms = 0.0;
    int finished_frames = 0;

    // 收割一个 slot：同步该流、取回输出并投递后处理
    auto finish = [&](Slot & slot) -> bool {
      std::vector<acllite::InferenceOutput> outputs;
      const bool ok = slot.model->FetchOutputs(slot.stream, outputs);
      if (ok) {
        inferred_queue_.push(
          InferredFrame{std::move(slot.frame.source), std::move(outputs)});
        latency_ms += std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - slot.started).count();
        ++finished_frames;
      }
      slot.frame = PreparedFrame();
      slot.busy = false;

      const auto stat_now = std::chrono::steady_clock::now();
      const double stat_span =
        std::chrono::duration<double>(stat_now - stat_start).count();
      if (stat_span >= 5.0 && finished_frames > 0) {
        if (perf_log_) {
          RCLCPP_INFO(
            get_logger(), "perf: npu_async=%.1fms avg (%d stream), %.1ffps",
            latency_ms / finished_frames, infer_streams_, finished_frames / stat_span);
        }
        stat_start = stat_now;
        latency_ms = 0.0;
        finished_frames = 0;
      }
      return ok;
    };

    PreparedFrame frame;
    while (prepared_queue_.pop(frame)) {
      Slot * target = nullptr;
      for (auto & slot : slots) {
        if (!slot.busy) {
          target = &slot;
          break;
        }
      }
      if (target == nullptr) {
        // 全部在飞：先收割最早提交的那条，给新帧腾位置
        target = &slots[0];
        for (auto & slot : slots) {
          if (slot.started < target->started) {
            target = &slot;
          }
        }
        if (!finish(*target)) {
          RCLCPP_ERROR(get_logger(), "YOLOv5 async inference failed");
          stop_pipeline();
          release_streams();
          return;
        }
      }

      try {
        if (!target->model->CreateInput(
            frame.model_input.data.get(), frame.model_input.size))
        {
          throw std::runtime_error("ACLLite could not create the model input dataset");
        }
        if (!target->model->ExecuteAsync(target->stream)) {
          throw std::runtime_error("ACLLite model async execution failed");
        }
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "YOLOv5 inference failed: %s", error.what());
        stop_pipeline();
        release_streams();
        return;
      }

      target->started = std::chrono::steady_clock::now();
      target->frame = std::move(frame);
      target->busy = true;
    }

    // 队列关闭：收割所有在飞的帧，避免丢最后几帧结果
    for (auto & slot : slots) {
      if (slot.busy) {
        (void)finish(slot);
      }
    }
    release_streams();
    inferred_queue_.close();
  }

  void postprocess_loop()
  {
    InferredFrame frame;
    while (inferred_queue_.pop(frame)) {
      try {
        auto detections = cerberus_vision::decode_yolov5(
          frame.outputs,
          frame.source.width,
          frame.source.height,
          confidence_threshold_.load(),
          iou_threshold_);
        std::set<std::string> enabled_classes;
        {
          std::lock_guard<std::mutex> lock(class_mutex_);
          enabled_classes = enabled_classes_;
        }

        cerberus_msgs::msg::DetectionArray detection_array;
        detection_array.header = frame.source.header;
        for (auto & detection : detections) {
          if (enabled_classes.empty() ||
            enabled_classes.find(detection.class_name) != enabled_classes.end())
          {
            detection_array.detections.push_back(detection);
          }
        }
        detection_publisher_->publish(detection_array);

        if (frame.source.publish_debug_image &&
          debug_publisher_->get_subscription_count() > 0 && frame.source.image)
        {
          cv::Mat image = cerberus_vision::make_debug_image(*frame.source.image);
          cerberus_vision::draw_detections(image, detection_array.detections);
          const int output_width = std::min(debug_image_width_, image.cols);
          if (output_width < image.cols) {
            const int output_height = std::max(
              1,
              static_cast<int>(std::lround(
                static_cast<double>(image.rows) * output_width / image.cols)));
            cv::Mat resized_image;
            cv::resize(
              image,
              resized_image,
              cv::Size(output_width, output_height),
              0.0,
              0.0,
              cv::INTER_AREA);
            image = std::move(resized_image);
          }
          debug_publisher_->publish(
            *cv_bridge::CvImage(
              frame.source.header,
              sensor_msgs::image_encodings::BGR8,
              image).toImageMsg());
        }
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "YOLOv5 postprocessing failed: %s", error.what());
      }
    }
  }

  std::string model_path_;
  std::string camera_device_;
  bool use_camera_{false};
  int camera_width_{1280};
  int camera_height_{720};
  int camera_fps_{30};
  bool exposure_auto_{true};
  int exposure_absolute_{-1};
  int gain_{-1};
  // 运行时会被服务/参数改动，跨线程读写 → 用原子量
  std::atomic<int> infer_interval_{1};
  std::atomic<double> confidence_threshold_{0.5};
  int infer_streams_{1};
  bool perf_log_{false};
  double debug_image_fps_{10.0};
  int debug_image_width_{640};
  double iou_threshold_{0.45};
  std::atomic<uint64_t> frame_count_{0};
  std::atomic<bool> vision_enabled_{true};
  std::atomic<bool> stopping_{false};
  // 保留句柄，否则注销后回调失效（参数热切开关靠它）
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    param_callback_handle_;
  std::mutex class_mutex_;
  std::mutex debug_image_mutex_;
  std::chrono::steady_clock::time_point last_debug_image_time_{};
  std::set<std::string> enabled_classes_;

  acllite::AclLiteResource resource_;
  aclrtContext context_{nullptr};
  std::vector<std::unique_ptr<acllite::ModelProc>> models_;

  cerberus_vision::BoundedQueue<InputFrame> frame_queue_;
  cerberus_vision::BoundedQueue<PreparedFrame> prepared_queue_;
  cerberus_vision::BoundedQueue<InferredFrame> inferred_queue_;
  std::thread preprocess_thread_;
  std::thread inference_thread_;
  std::thread postprocess_thread_;
  std::thread camera_thread_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
  rclcpp::Publisher<cerberus_msgs::msg::DetectionArray>::SharedPtr detection_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_publisher_;
  rclcpp::Service<cerberus_msgs::srv::SetMode>::SharedPtr mode_service_;
  rclcpp::Service<cerberus_msgs::srv::SetVision>::SharedPtr vision_service_;
};
}  // namespace

std::shared_ptr<rclcpp::Node> make_vision_node()
{
  return std::make_shared<VisionNode>();
}
