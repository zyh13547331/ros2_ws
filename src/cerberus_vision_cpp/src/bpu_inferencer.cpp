#include "cerberus_vision_cpp/bpu_inferencer.hpp"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "dnn/hb_dnn.h"
#include "dnn/hb_sys.h"

namespace cerberus_vision_cpp
{
namespace
{
void check(int32_t status, const char * what)
{
  if (status != 0) {
    throw std::runtime_error(
            std::string(what) + " failed with hbDNN status " + std::to_string(status));
  }
}

// packed 模型文件在进程内只需初始化一次，多个实例共享。
std::mutex g_packed_mutex;
hbPackedDNNHandle_t g_packed_handle{nullptr};
std::vector<std::string> g_model_names;

const char * model_name_or_throw()
{
  if (g_model_names.empty()) {
    throw std::runtime_error("packed model exposes no model name");
  }
  return g_model_names.front().c_str();
}

// 读取输出张量为连续 float32。官方 X5 bin 的检测头输出为
// HB_DNN_TENSOR_TYPE_F32 / quantiType NONE，NHWC 且按 stride[] 对齐。
// stride 单位是字节；逐维递归展开保证任意对齐都正确。
void walk_tensor(
  const float * base,
  const hbDNNTensorProperties & props,
  int dim,
  size_t offset,
  std::vector<float> & out)
{
  const int32_t size = props.validShape.dimensionSize[dim];
  const bool last = (dim == props.validShape.numDimensions - 1);
  if (last) {
    for (int32_t i = 0; i < size; ++i) {
      out.push_back(base[offset + static_cast<size_t>(i)]);
    }
    return;
  }
  // 【2026-11-27】原来取的是 stride[dim + 1]，整体错一维：
  // 官方 yolo11n 头的 stride 是 [aligned, W*C*4, C*4, 4]，
  // 用 stride[dim+1] 会把 x 轴的 80 元素步长错当成 1，
  // 于是 y*6400 + x*1 + c 三个轴互相重叠 —— 读出来全是垃圾，
  // 所有 logit 都落在 -25 以下，任何阈值都过不了，
  // 表现就是"推理正常但永远 0 个检测"。
  // 正确是第 dim 维自己的 stride：y*6400 + x*80 + c。
  size_t step = 0;
  if (props.stride[dim] > 0) {
    step = static_cast<size_t>(props.stride[dim]) / sizeof(float);
  } else {
    step = 1;
    for (int d = dim + 1; d < props.validShape.numDimensions; ++d) {
      step *= static_cast<size_t>(props.validShape.dimensionSize[d]);
    }
  }
  for (int32_t i = 0; i < size; ++i) {
    walk_tensor(base, props, dim + 1, offset + static_cast<size_t>(i) * step, out);
  }
}

std::vector<float> read_tensor(const hbDNNTensor & tensor)
{
  const hbDNNTensorProperties & props = tensor.properties;
  const int dims = props.validShape.numDimensions;
  if (dims <= 0 || dims > HB_DNN_TENSOR_MAX_DIMENSIONS) {
    throw std::runtime_error("output tensor has invalid dimensions");
  }
  const float * base = static_cast<const float *>(tensor.sysMem[0].virAddr);
  if (base == nullptr) {
    throw std::runtime_error("output tensor has no virtual address");
  }
  if (props.tensorType != HB_DNN_TENSOR_TYPE_F32) {
    throw std::runtime_error(
      "unexpected output tensor type " + std::to_string(props.tensorType) +
      "; this pipeline expects float32 heads");
  }
  if (props.quantiType != NONE) {
    throw std::runtime_error(
      "unexpected quantized output; expected float32 dequantized heads");
  }

  size_t count = 1;
  for (int d = 0; d < dims; ++d) {
    count *= static_cast<size_t>(props.validShape.dimensionSize[d]);
  }
  std::vector<float> out;
  out.reserve(count);
  walk_tensor(base, props, 0, 0, out);
  if (out.size() != count) {
    throw std::runtime_error("output tensor walk produced wrong element count");
  }
  return out;
}
}  // namespace

class BpuInferencer::Impl
{
public:
  int expected_size{640};
  hbDNNHandle_t handle{nullptr};
  hbDNNTensor input{};
  hbDNNTensorProperties input_props{};
  int32_t output_count{0};
  std::vector<hbDNNTensor> outputs;      // ion 内存的输出张量，跨帧复用
  std::vector<hbDNNTensor *> output_ptrs;
  bool mem_ready{false};

  void ensure_packed(const std::string & path)
  {
    std::lock_guard<std::mutex> lock(g_packed_mutex);
    if (g_packed_handle != nullptr) {
      return;
    }
    const char * names[] = {path.c_str()};
    check(
      hbDNNInitializeFromFiles(&g_packed_handle, names, 1),
      "hbDNNInitializeFromFiles");
    char const ** list = nullptr;
    int32_t count = 0;
    check(
      hbDNNGetModelNameList(&list, &count, g_packed_handle),
      "hbDNNGetModelNameList");
    g_model_names.clear();
    for (int32_t i = 0; i < count; ++i) {
      g_model_names.emplace_back(list[i]);
    }
  }
};

BpuInferencer::BpuInferencer(const std::string & model_path, int expected_size)
: impl_(std::make_unique<Impl>())
{
  impl_->expected_size = expected_size;
  impl_->ensure_packed(model_path);

  check(
    hbDNNGetModelHandle(&impl_->handle, g_packed_handle, model_name_or_throw()),
    "hbDNNGetModelHandle");

  int32_t input_count = 0;
  check(hbDNNGetInputCount(&input_count, impl_->handle), "hbDNNGetInputCount");
  if (input_count != 1) {
    throw std::runtime_error(
            "expected a single model input, got " + std::to_string(input_count));
  }

  check(
    hbDNNGetInputTensorProperties(&impl_->input_props, impl_->handle, 0),
    "hbDNNGetInputTensorProperties");

  if (impl_->input_props.tensorType != HB_DNN_IMG_TYPE_NV12) {
    throw std::runtime_error(
      "model input is not NV12 (tensorType=" +
      std::to_string(impl_->input_props.tensorType) +
      "); re-export the model with input_type_rt: nv12");
  }
  if (impl_->input_props.validShape.numDimensions != 4 ||
    impl_->input_props.validShape.dimensionSize[2] != expected_size ||
    impl_->input_props.validShape.dimensionSize[3] != expected_size)
  {
    throw std::runtime_error(
      "model input is not " + std::to_string(expected_size) + "x" +
      std::to_string(expected_size) + " NV12");
  }

  check(
    hbDNNGetOutputCount(&impl_->output_count, impl_->handle),
    "hbDNNGetOutputCount");
  if (impl_->output_count != 6) {
    throw std::runtime_error(
      "expected 6 ultralytics DFL output heads, got " +
      std::to_string(impl_->output_count));
  }

  std::memset(&impl_->input, 0, sizeof(impl_->input));
  impl_->input.properties = impl_->input_props;

  // BPU DMA 只能访问 ion/hbmem 分配的物理连续内存，普通 malloc 内存会触发
  // "Fatal BPU[0] error"。输入与 6 个输出头各分配一次并跨帧复用。
  check(
    hbSysAllocCachedMem(
      &impl_->input.sysMem[0],
      static_cast<uint32_t>(impl_->input_props.alignedByteSize)),
    "hbSysAllocCachedMem(input)");
  impl_->outputs.resize(impl_->output_count);
  impl_->output_ptrs.resize(impl_->output_count);
  for (int32_t i = 0; i < impl_->output_count; ++i) {
    std::memset(&impl_->outputs[i], 0, sizeof(impl_->outputs[i]));
    check(
      hbDNNGetOutputTensorProperties(
        &impl_->outputs[i].properties, impl_->handle, i),
      "hbDNNGetOutputTensorProperties");
    check(
      hbSysAllocCachedMem(
        &impl_->outputs[i].sysMem[0],
        static_cast<uint32_t>(impl_->outputs[i].properties.alignedByteSize)),
      "hbSysAllocCachedMem(output)");
    impl_->output_ptrs[i] = &impl_->outputs[i];
  }
  impl_->mem_ready = true;
}

BpuInferencer::~BpuInferencer()
{
  if (!impl_) {
    return;
  }
  if (impl_->mem_ready) {
    (void)hbSysFreeMem(&impl_->input.sysMem[0]);
    for (auto & output : impl_->outputs) {
      (void)hbSysFreeMem(&output.sysMem[0]);
    }
  }
  if (impl_->handle != nullptr) {
    (void)hbDNNRelease(impl_->handle);
    impl_->handle = nullptr;
  }
}

BpuOutputs BpuInferencer::infer(const Nv12Frame & frame)
{
  if (static_cast<int>(frame.width) != impl_->expected_size ||
    static_cast<int>(frame.height) != impl_->expected_size)
  {
    throw std::runtime_error("nv12 frame size does not match the model input");
  }
  const size_t capacity = static_cast<size_t>(impl_->input_props.alignedByteSize);
  if (frame.data.size() > capacity) {
    throw std::runtime_error("nv12 frame larger than model input buffer");
  }

  // 拷进 ion 缓冲并清 cache，让 BPU 看到最新数据。
  std::memcpy(
    impl_->input.sysMem[0].virAddr, frame.data.data(), frame.data.size());
  if (frame.data.size() < capacity) {
    std::memset(
      static_cast<uint8_t *>(impl_->input.sysMem[0].virAddr) + frame.data.size(),
      0, capacity - frame.data.size());
  }
  check(
    hbSysFlushMem(&impl_->input.sysMem[0], HB_SYS_MEM_CACHE_CLEAN),
    "hbSysFlushMem(input)");

  hbDNNInferCtrlParam ctrl{};
  HB_DNN_INITIALIZE_INFER_CTRL_PARAM(&ctrl);

  hbDNNTaskHandle_t task = nullptr;
  check(
    hbDNNInfer(&task, impl_->output_ptrs.data(), &impl_->input, impl_->handle, &ctrl),
    "hbDNNInfer");
  check(hbDNNWaitTaskDone(task, 0), "hbDNNWaitTaskDone");
  check(hbDNNReleaseTask(task), "hbDNNReleaseTask");

  BpuOutputs outputs;
  outputs.tensors.reserve(impl_->output_count);
  for (int32_t i = 0; i < impl_->output_count; ++i) {
    check(
      hbSysFlushMem(&impl_->outputs[i].sysMem[0], HB_SYS_MEM_CACHE_INVALIDATE),
      "hbSysFlushMem(output)");
    BpuOutputs::Tensor tensor;
    const hbDNNTensorProperties & props = impl_->outputs[i].properties;
    tensor.num_dims = props.validShape.numDimensions;
    for (int d = 0; d < std::min(4, props.validShape.numDimensions); ++d) {
      tensor.shape[d] = props.validShape.dimensionSize[d];
    }
    tensor.data = read_tensor(impl_->outputs[i]);
    outputs.tensors.push_back(std::move(tensor));
  }
  return outputs;
}
}  // namespace cerberus_vision_cpp
