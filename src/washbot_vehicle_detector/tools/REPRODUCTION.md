# 模型复现记录

以下为本次实际执行过的关键子命令；工作目录为开发机项目根目录。训练、剪枝和转换只在 x86 主机上执行。板端不需要这里的训练环境。

## 固定来源与环境

- YOLOv5 `v7.0`：`915bbf294bb74c859f0b41f1c23bc395014ea679`。
- 预训练文件：`https://github.com/ultralytics/yolov5/releases/download/v7.0/yolov5n.pt`。
- 文件 SHA256：`4f180cf23ba0717ada0badd6c685026d73d48f184d00fc159c2641284b2ac0a3`。
- 训练实际环境：Python 3.8.15、PyTorch 2.4.1+cu121（CUDA 不可用，实际在 CPU 执行）、torchvision 0.19.1、Torch-Pruning 1.6.1、ONNX 1.16.2、ONNX Runtime 1.19.2、NumPy 1.24.4、OpenCV 4.10.0。完整快照随 evidence 交付。
- 本次训练虚拟环境位于开发机项目中，通过只读引用现有 PyTorch 并在自己的 site-packages 安装其他依赖，未修改既有训练环境。复现时也应使用独立环境；不同 Python/CPU/线程版本可能带来数值和最佳 epoch 差异，不能期待二进制 SHA 完全相同。
- 代码 `model_pipeline.py` 直接保存实际改变了通道形状的 `nn.Module`，不根据原版 YAML 重建剪后网络。

## 数据与单类别基线

公开标签归档：`https://github.com/ultralytics/yolov5/releases/download/v1.0/coco2017labels.zip`。下载器只取 532 张图，图片从 COCO 官方 S3 存储桶取回，避免图片域名的 TLS 证书问题。训练集 256 有车 + 96 无车；验证集 40+40；独立测试集 50+50。COCO 训练图片与官方 val2017 来源分开，且使用 SHA256 检查所选图片没有字节重复。YOLO 标签 2/5/7 合并为实际类别 0。

```bash
.venv/bin/python src/washbot_vehicle_detector/tools/prepare_coco_subset.py \
  --labels-zip downloads/coco2017labels.zip --output datasets/coco_vehicle

.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py adapt \
  --yolov5 research/yolov5 --weights downloads/yolov5n.pt \
  --output experiments/vehicle_initialized.pt --size 320

.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py train \
  --yolov5 research/yolov5 --weights experiments/vehicle_initialized.pt \
  --output experiments/vehicle_baseline.pt --data datasets/coco_vehicle \
  --size 320 --epochs 12 --batch 8 --threads 6 --lr 0.0002

.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py train \
  --yolov5 research/yolov5 --weights experiments/vehicle_baseline.pt \
  --output experiments/vehicle_baseline_640.pt --data datasets/coco_vehicle \
  --size 640 --epochs 16 --batch 8 --threads 6 --lr 0.00008
```

模型前五个 box/objectness 通道从预训练权重复制，类别通道近似恒 1；实际 vehicle/non-vehicle 判别由 YOLOv5 单类 objectness 的监督损失学习。输出每尺度真实为 18 通道，未保留 80 类后再过滤。

## Taylor 通道剪枝及恢复

先用公开训练样本中的固定 96 张累计梯度估计通道重要性，再在每个瓶颈内部减通道。此步骤发生在添加现场训练派生样本之前。

```bash
.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py prune \
  --yolov5 research/yolov5 --weights experiments/vehicle_baseline_640.pt \
  --output experiments/vehicle_taylor50_raw.pt --data datasets/coco_vehicle \
  --size 640 --ratio 0.5 --strategy bottleneck --importance taylor --threads 3
```

两次采集的原图放在 `tools/site_reference`。它们只作训练，手工框和所有裁剪/亮度派生关系由脚本记录。其余四张存档图是同一辆车的其他采集，不是独立车型泛化证据。24 张派生图也不计为 24 张独立样本。

```bash
.venv/bin/python src/washbot_vehicle_detector/tools/add_site_training.py \
  --data datasets/coco_vehicle --site src/washbot_vehicle_detector/tools/site_reference

.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py train \
  --yolov5 research/yolov5 --weights experiments/vehicle_taylor50_raw.pt \
  --output experiments/vehicle_taylor50_recovered.pt --data datasets/coco_vehicle \
  --size 640 --epochs 16 --batch 8 --threads 6 --lr 0.0002 --site-weight 3

.venv/bin/python src/washbot_vehicle_detector/tools/model_pipeline.py export \
  --yolov5 research/yolov5 --weights experiments/vehicle_taylor50_recovered.pt \
  --output experiments/vehicle_pruned_640.onnx --size 640 --threads 6
```

本次按公开验证集框 F1 选中恢复第 13 epoch。ONNX opset11，输入 RGB NCHW float32 /255，输出是三个 NHWC 原始检测头。导出脚本实际执行 ONNX checker 和 PyTorch/ONNX 数值比对。随包 `models/vehicle_pruned.onnx` 可以直接用于重新编译，不必重新训练。

实际还使用独立脚本检查两个 ONNX 文件中的物理卷积权重维度：

```bash
.venv/bin/python src/washbot_vehicle_detector/tools/verify_pruning_onnx.py \
  --baseline-onnx experiments/vehicle_baseline_640.onnx \
  --pruned-onnx experiments/vehicle_pruned_640.onnx \
  --output experiments/onnx_physical_pruning.json
```

## X5 转换

固定镜像：`openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8`，digest `sha256:088921b996c1dc508883e3aa815855466a43e33833aff2bdddaf21b3f523662a`。实查为 horizon_tc_ui 1.24.3、horizon-nn 1.1.0、hbdk 3.49.15 / HBRT 3.15.55。

该 CPU 镜像缺少 torch，且内置 ONNX/protobuf 与其声明依赖不同。本次在项目自己的 `experiments/toolchain_pydeps` 中补入 CPU torch 2.4.1+cpu、ONNX 1.15.0、protobuf 3.20.3；容器通过 PYTHONPATH 使用它们，没有改动宿主或板端系统 Python。下载轮子和安装的实际记录在 evidence 中。

```bash
.venv/bin/python src/washbot_vehicle_detector/tools/prepare_conversion.py \
  --workspace . --data datasets/coco_vehicle \
  --onnx experiments/vehicle_pruned_640.onnx --output experiments/compile_pruned_max \
  --size 640 --count 96 --site-count 24 --calibration-type max
```

混合量化备选使用同样命令，输出改为 `experiments/compile_pruned_int16`，把 `--calibration-type max` 改为 `--int16-activations`。准确采用的方案见最终报告和 model_info，而不是凭目录名称推断。

校准只用训练数据：RGB float32 NCHW、范围 0..255，不重复做 /255；模型工具链按声明插入归一化。NV12 明确为 `bt601_video`，与 OpenCV I420 的有限范围一致。默认 regular 范围的早期试验仅留作诊断，未作为匹配后的正确性结论。

以项目根目录挂载到 `/work` 后，在对应配置目录中实际执行：

```bash
hb_mapper checker --model-type onnx --march bayes-e --model /work/experiments/vehicle_pruned_640.onnx
hb_mapper makertbin --model-type onnx --config config.yaml
```

完整 Docker 调用、模型编译日志、原始/剪后通道形状、权重与数据 SHA、实际精度及性能数据均随 evidence 提供。`debug_quantization.py` 调用官方量化 ONNX 仿真器进行输入范围和精度诊断；它不是板端推理后端。

同一容器调用封装为 `run_x5_compile.sh`。开发机的隔离补充依赖目录准备后可执行（这里的第二条会重新编译模型）：

```bash
bash src/washbot_vehicle_detector/tools/run_x5_compile.sh . experiments/compile_pruned_int16 check
bash src/washbot_vehicle_detector/tools/run_x5_compile.sh . experiments/compile_pruned_int16 compile
```

该封装的 check 模式已在本次最终模型上运行；原始 makertbin 完整编译日志单独保留，没有把 check 模式算作再次完整编译。无需训练即可使用附带 ONNX：把它复制为开发目录的 `experiments/vehicle_pruned_640.onnx`，按前述数据清单和脚本准备校准文件后重新编译。不得在板端运行这些训练/编译工具。
