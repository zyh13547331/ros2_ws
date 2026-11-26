#!/usr/bin/env bash
# YOLOv5s onnx -> RDK X5 BPU .bin（OpenExplorer / hb_mapper）
#
# 用法: bash convert_yolov5_to_bin.sh <yolov5s.onnx> <校准图目录>
# 例  : bash TOOLS/migrate_x5/convert_yolov5_to_bin.sh ~/yolov5s.onnx ~/calib_imgs
#
# 前置（在 x86 或 X5 的 OE docker 里跑，需已安装 OpenExplorer 工具链）:
#   source /path/to/openexplorer/hb_mapper_env.sh   # 或 /usr/local/horizon 下的 env
#   hb_mapper --version
#
# 【关键设计决策】优先导出「带 anchor decode + sigmoid」的单输出 onnx：
#   输入 1x3x640x640，输出 1x25200x85
# 这样 src/cerberus_vision_cpp/src/yolov5_postprocessor.cpp 的 NMS/坐标还原逻辑
# 可以几乎原样复用，只需改成按 stride 读取 BPU 输出内存。
# 若导出的是 3 个 head 的原始输出（1x3x80x80x85 等），后处理要整体重写。
set -euo pipefail

ONNX=${1:?用法: $0 <yolov5s.onnx> <校准图目录>}
CALIB=${2:?用法: $0 <yolov5s.onnx> <校准图目录>}
[[ -f "$ONNX" ]] || { echo "!! 找不到 $ONNX"; exit 1; }
[[ -d "$CALIB" ]] || { echo "!! 找不到校准图目录 $CALIB"; exit 1; }

N_CALIB=$(find "$CALIB" -maxdepth 1 -type f \( -iname '*.jpg' -o -iname '*.png' \) | wc -l)
echo "校准图数量: $N_CALIB"
[[ "$N_CALIB" -ge 100 ]] || echo "!! 警告: 校准图 <100 张，量化精度可能明显下降（建议 200~300）"

# X5 的 BPU 架构，march 以所用 OE 版本支持为准（bayes-e / bayes）
MARCH="${MARCH:-bayes-e}"

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$WORK/calib"
# hb_mapper 只认 raw 格式，这里把图片统一转成 640x640 的二进制
if command -v python3 >/dev/null; then
python3 - "$CALIB" "$WORK/calib" <<'PY'
import sys, os, glob, numpy as np, cv2
src, dst = sys.argv[1], sys.argv[2]
files = [p for p in glob.glob(os.path.join(src, '*')) if p.lower().endswith(('.jpg', '.png'))]
for i, f in enumerate(files):
    img = cv2.imread(f)
    if img is None:
        continue
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)          # 模型训练用 RGB
    h, w = img.shape[:2]
    r = min(640 / h, 640 / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
    canvas[(640 - nh) // 2:(640 - nh) // 2 + nh, (640 - nw) // 2:(640 - nw) // 2 + nw] = resized
    canvas.astype(np.float32).tofile(os.path.join(dst, f'calib_{i:04d}.bin'))
print(f'wrote {len(os.listdir(dst))} calib tensors')
PY
else
  echo "!! 需要 python3 + numpy + opencv 生成校准数据"; exit 1
fi

cat > "$WORK/config.yaml" <<YAML
model_parameters:
  onnx_model: '$(realpath "$ONNX")'
  march: '${MARCH}'
  output_model_file_prefix: 'yolov5s_640x640_nv12'
  working_dir: './model_output'
  remove_node_type: 'Dequantize;Quantize'
input_parameters:
  input_name: 'images'
  input_type_rt: 'nv12'
  input_type_train: 'rgb'
  input_layout_train: 'NCHW'
  norm_type: 'data_scale'
  scale_value: 0.003921568627451
  input_shape: '1x3x640x640'
calibration_parameters:
  cal_data_dir: '${WORK}/calib'
  cal_data_type: 'float32'
  calibration_type: 'default'
compiler_parameters:
  compile_mode: 'latency'
  debug: False
  optimize_level: 'O3'
YAML

echo "== 配置 =="
cat "$WORK/config.yaml"

echo "== 转换 =="
( cd "$WORK" && hb_mapper makertbin --config config.yaml --model-type onnx )

BIN=$(find "$WORK/model_output" -name '*.bin' | head -1)
[[ -n "$BIN" ]] || { echo "!! 未生成 .bin"; exit 1; }

DEST="$(dirname "$0")/../../src/cerberus_vision_cpp/models/yolov5s.bin"
cp -v "$BIN" "$DEST"

echo
echo "== 完成: $DEST =="
echo "后续必做:"
echo "  1. 用 hb_perf / hrt_model_exec 在 X5 上跑一遍，确认输入输出 shape 与 stride"
echo "     hrt_model_exec model_info --model_file $DEST"
echo "  2. 按实际 validShape/alignedShape 修改 yolov5_postprocessor 的张量解析"
echo "  3. 用同一张测试图对比 Ascend 与 X5 的 detection 输出（diff < 1e-2）"
