#ifndef CERBERUS_VISION__BPU_INFERENCER_HPP_
#define CERBERUS_VISION__BPU_INFERENCER_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "cerberus_vision_cpp/nv12_preprocessor.hpp"

namespace cerberus_vision_cpp
{
// 一次推理的输出张量：已按 scale 反量化为 float32 的连续缓冲。
// NHWC 紧凑布局（stride 为 0 时按行主序读取；否则按 stride 逐行拷贝）。
struct BpuOutputs
{
  struct Tensor
  {
    std::vector<float> data;
    int32_t shape[4]{};   // validShape 前 4 维
    int32_t num_dims{0};
  };
  std::vector<Tensor> tensors;
};

// hbDNN 模型句柄的 RAII 封装。进程级 packed 句柄共享，
// 每个实例持有自己的 dnn handle 与输出张量缓存。
class BpuInferencer
{
public:
  // 加载 .bin 并校验：单输入、NV12、输入尺寸与期望一致。
  BpuInferencer(const std::string & model_path, int expected_size);
  ~BpuInferencer();

  BpuInferencer(const BpuInferencer &) = delete;
  BpuInferencer & operator=(const BpuInferencer &) = delete;

  // 同步推理一帧。frame.data 在调用期间必须保持有效。
  BpuOutputs infer(const Nv12Frame & frame);

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace cerberus_vision_cpp

#endif  // CERBERUS_VISION__BPU_INFERENCER_HPP_
