# 交接：车辆部件分割 CNN 方案 — 导出全部 `.bin` 并在 RDK X5 全面测速

**收件人**：x86 开发机（OpenExplorer 转换）同事  
**发件环境**：洗车机器人主机 D-Robotics RDK X5（Bayes-e BPU）  
**日期**：2026-08-11  
**本轮范围**：**不训练业务数据**。用公开预训练分割权重（Cityscapes / 同类）转成 X5 `.bin`，在 **RDK X5 实机**上测 FPS。精度（车窗/车门 mIoU）不在本轮。

> **务必先读第 0 节。** 真实 BPU 帧率只能在 RDK X5 上用 `hrt_model_exec` 测。x86 上的 mapper FPS **不能**当验收数字（板上已有反例：mapper 估 35 FPS，实机 2.3 FPS）。

---

## 0. 你要做什么（一句话）

1. 在 **x86 + OpenExplorer X5 v1.2.8** 上，把下面清单里的**全部方案**导出为 `bayes-e` `.bin`。  
2. 把交付包拷到 **RDK X5**（或 SSH 上板）。  
3. 在 **X5 本机**按第 6 节协议跑完全部测速，回传 CSV + 日志。  

x86 上只做：ONNX 导出、checker、`hb_mapper makertbin`、记录 subgraph 数。  
**不要**在 x86 上汇报「能跑多少 FPS」。

---

## 1. 问题（板上已证实）

### 业务需求

- 洗车机器人需要对**车身部件做像素级语义分割**（车门、车窗、前脸、车尾等；标签为 merged8 或 14 类）。
- 质量：大块平整、内部少斑点即可，边缘不必极致。
- 性能：端到端实机 **稳定 10～15 FPS**。
- 硬件：RDK X5，**2.5 GiB RAM、无 swap**；OAK-D Lite **只采图**，推理在主机 BPU。

### 当前困境

现网是 **SegFormer**（Transformer）。板上实测：

| 模型 | 实机推理 FPS | 状态 |
|------|----------------|------|
| SegFormer-B1@384 lowres | **~2.3** | 当前最快，仍远低于 10 |
| SegFormer-B2@384 | ~1.1 | 更慢 |
| 旧 B2@640 14 类 | ~1.35 | 能加载 |
| 部分 B2@640 merged8 | — | **OOM**（`ION_IOC_ALLOC`） |

Profiler：**约 75% 时间在 CPU 子图**（Softmax / LayerNorm 回退），BPU 单路利用率常仅 10～15%。  
不是「板子只有 2 TOPS」，而是 **hybrid 图切分把 BPU 闲置了**。

标称 10 TOPS 是峰值；标准 CNN 压满时有效大约 1.5～2 TOPS。SegFormer 吃不到这个数。

**结论：继续改 SegFormer 到不了 10 FPS。必须换纯 CNN，并且尽量编译成单一 BPU 子图。**

---

## 2. 思路

1. **禁 Transformer**（SegFormer / Mask2Former 等）。  
2. **纯 CNN**，算子尽量只有 Conv / BN / ReLU（及 BPU 能硬解的等价结构）。  
3. 编译目标：**≤ 1 个连续 BPU subgraph**（允许末级 CPU 做 ArgMax / Nearest Resize，不要放进 ONNX）。  
4. 输入：**640×360 或 512×384**，RGB **NHWC uint8**，Mean/Scale 打进 BPU。  
5. 输出：**低分辨率 logits**（例如 1/4：160×90 或 128×96），**ONNX 内禁止 Resize 上采样**。  
6. `compile_mode: bandwidth`（不要 `latency`，板上 DDR/内存扛不住）。  
7. 本轮用**公开预训练权重**只比速度；车辆数据训练是下一阶段。

YOLO：可附带 YOLOv8n-seg / detect 作对照，**不能**代替车窗/车门语义分割主网。

---

## 3. 方案：你需要导出的全部 `.bin`

工具链与板上一致：

- OpenExplorer X5 **v1.2.8**（`hb_mapper` 1.24.x，`march: bayes-e`）
- Docker 可用：`openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8`
- 参考板上已有转换配置：`input_type_rt: rgb`，`input_layout_rt: NHWC`，`compile_mode: bandwidth`

**每个方案尽量打两个分辨率**（有一个失败就保留成功的那个）：

- `640x360`
- `512x384`

公开权重来源不限（PaddleSeg / MMSeg / 官方 Cityscapes ckpt），类别数跟预训练即可（19 类 Cityscapes 可接受）。**不要为了本轮去训车辆数据。**

### 3.1 必做（主候选）

| ID | 架构 | Backbone / 变体 | 注意 |
|----|------|-----------------|------|
| `fastscnn_b0` | Fast-SCNN | 标准 Fast-SCNN 或 EfficientNet-B0 变体 | 板上官方 1024×2048 已有 ~66 FPS 冒烟，需要 **640×360 RGB 版** 才能和规划对齐 |
| `ppliteseg_b_stdc2` | PP-LiteSeg-B | STDC2 | 工业实时分割，优先保证单 subgraph |
| `bisenetv2` | BiSeNetV2 | 官方 | 去掉不能上 BPU 的算子 |
| `deeplabv3p_r18` | DeepLabV3+ | **ResNet18** + ASPP | **不要 MobileNetV3**（Hard-Swish / SE 易 CPU 回退） |
| `deeplabv3p_mnv2` | DeepLabV3+ | **MobileNetV2 + ReLU** + 裁剪 ASPP | ASPP 尽量去掉 **GAP/image-pool 分支**；解码器上采样不要进 ONNX |
| `mobilenet_unet` | MobileNet-UNet | MobileNetV2 encoder | 输出 lowres logits，不要满分辨率内部 upsample |
| `pidnet_s` | PIDNet-S | 三分支小模型 | 先 S；M 容易重 |

### 3.2 选做（有余力再转）

| ID | 架构 | 说明 |
|----|------|------|
| `pidnet_m` | PIDNet-M | 2.5 GiB 可能 OOM，失败也要交日志 |
| `stdc_seg` | STDC-Seg | 与 PP-LiteSeg 近亲 |
| `yolov8n_seg_640` | YOLOv8n-seg | 仅对照「YOLO 行不行」，640×640 即可 |
| `yolov8n_det_640` | YOLOv8n detect | 仅对照检车前置速度 |

### 3.3 不要导出

- 任何 SegFormer / MixTransformer / Mask2Former
- DeepLabV3+ **MobileNetV3 原版**（h-swish/SE）
- `compile_mode: latency` 的包
- ONNX 末尾带 `Resize`/`Softmax` 的图（Softmax 只许出现在训练 Loss）

---

## 4. 转换硬规范（不满足视为失败，不要交付「能 load 但 17 段 subgraph」的包）

### 4.1 YAML 要点

```yaml
model_parameters:
  march: 'bayes-e'
input_parameters:
  input_shape: '1x3x360x640'   # 或 1x3x384x512，按 NCHW 训练布局填写
  input_type_rt: 'rgb'
  input_layout_rt: 'NHWC'
  input_type_train: 'rgb'
  input_layout_train: 'NCHW'
  norm_type: 'data_mean_and_scale'
  # ImageNet：mean 123.675 116.28 103.53 ；scale 0.0171247538 0.0175070028 0.0174291939
compiler_parameters:
  compile_mode: 'bandwidth'
  optimize_level: 'O3'
```

标定：20～50 张 RGB 图即可（公开数据集抽样），`cal_data_type: float32`。

### 4.2 ONNX 图

- 输出：`logits`，形状约 `[1, C, H/4, W/4]` 或 `[1, C, H/8, W/8]`，**float**
- **禁止**图内 `Resize` 到输入分辨率
- **禁止**图内 `Softmax` / `LayerNorm` / `GELU`（能展开成本地 Conv/Add/Mul 的可以展开）
- 空洞卷积、Add、Concat 可以；ASPP 的全局池化若 checker 落到 CPU，**删掉该分支再转**

### 4.3 通过标准（x86 checker）

每个 bin 必须附带 `hb_mapper checker` / convert 日志，并写明：

| 项 | 通过线 |
|----|--------|
| BPU subgraph 数量 | **≤ 1**（可另有 1 个 CPU 尾，但不要 10+ hybrid） |
| 能 `makertbin` 成功 | 是 |
| mapper 估 FPS | 可记录，但必须标注 **estimate only** |
| 预估 DDR | 记入报告；过大需警告 2.5 GiB 风险 |

subgraph > 2 的模型：**标 FAIL**，仍把 log 交来，但不要当候选。

---

## 5. 交付包结构

打一个 tar，例如 `cnn_seg_bins_x86_YYYYMMDD.tar.gz`：

```text
cnn_seg_bins_YYYYMMDD/
├── README.md                 # 清单 + sha256 + 每个模型 subgraph 数
├── SHA256SUMS
├── bins/
│   ├── fastscnn_b0_640x360_bayese.bin
│   ├── fastscnn_b0_512x384_bayese.bin
│   ├── ppliteseg_b_stdc2_640x360_bayese.bin
│   ├── ...
├── onnx/                     # 可选，体积大可只放成功的最终 ONNX
├── yaml/
├── logs/
│   ├── checker_<id>.log
│   └── convert_<id>.log
└── x86_summary.csv           # 见下
```

`x86_summary.csv` 列：

```text
id,arch,backbone,width,height,classes,onnx_ops_note,bpu_subgraphs,cpu_subgraphs,
mapper_fps_est,mapper_latency_us,ddr_bytes,bin_sha256,status,error
```

`status`: `ok` / `checker_fail` / `convert_fail` / `too_many_subgraphs`

---

## 6. 在 RDK X5「本机」全面测速（你导出完成后必须做）

板端已有工具：`/usr/sbin/hrt_model_exec`、`hrut_somstatus`。  
**不要**用 x86 的 `hb_perf` 代替这一步。

### 6.1 环境

```bash
free -h
hrut_somstatus | awk '/bpu0:/ || /BPU/ || /temperature/'
# 确认无其它占 BPU 进程
```

内存约 2.5 GiB。从**小模型到大模型**测，避免 OOM 污染后续。

### 6.2 每个成功 `.bin` 执行

```bash
OUT=~/cnn_seg_bakeoff_$(date +%Y%m%d)
mkdir -p "$OUT/logs" "$OUT/profile"

hrt_model_exec model_info --model_file MODEL.bin \
  2>&1 | tee "$OUT/logs/info_ID.log"

# 主指标：单线程延迟
hrt_model_exec perf --model_file MODEL.bin \
  --thread_num 1 --frame_count 200 \
  2>&1 | tee "$OUT/logs/perf_ID_t1.log"

# 有余量再测吞吐
hrt_model_exec perf --model_file MODEL.bin \
  --thread_num 2 --frame_count 200 \
  2>&1 | tee "$OUT/logs/perf_ID_t2.log"
```

对每个方案里**最快的那个分辨率**加：

```bash
hrt_model_exec perf --model_file MODEL.bin --thread_num 1 --frame_count 100 \
  --profile_path "$OUT/profile/ID"
```

后台采样 BPU 利用率：

```bash
( while true; do date -Iseconds; hrut_somstatus 2>/dev/null | awk '/bpu0:/'; sleep 0.5; done ) \
  > "$OUT/bpu_monitor.txt" &
```

Load 失败（OOM / hybrid init fail）记入 CSV，**不要反复重试把板打挂**。

### 6.3 板端结果表 `board_summary.csv`

```text
id,width,height,thread,load_ok,latency_ms,fps,bpu_ratio_avg,bpu_ratio_max,
cpu_ms,bpu_ms,oom,notes
```

主排序键：**thread=1 的 FPS**（控制闭环用单路延迟）。

### 6.4 解读约定（写进报告）

| 单线程 FPS | 结论 |
|------------|------|
| ≥ 15 | 原规划分辨率已超目标，可作首选，余量可加语义容量 |
| 10～15 | 落在目标带，主候选 |
| 5～10 | 勉强；可试更小输入，但本轮先如实记录 |
| < 5 或大量 CPU 子图 | 与 SegFormer 同类，淘汰 |
| 无法 load | 本板淘汰 |

对照基线（板上已有，可顺手再跑一条）：  
`~/washbot_sight_merged8_bpu/models/bpu/merged8_b1_3_lowres_384_bayese.bin` ≈ **2.3 FPS**。

官方满分辨率模型（`/opt/hobot/model/x5/basic/fastscnn_*` 等）是 **1024×2048 NV12**，与本次 **640×360 RGB** 包不可直接比绝对值；报告里分开两栏。

本轮**不必**接 OAK-D。`hrt_model_exec` 已是 BPU 算力口径；相机约 30 FPS，不会成为这些 CNN 的主瓶颈。

---

## 7. 回传什么

1. `cnn_seg_bins_*.tar.gz`（bin + logs + x86_summary.csv）  
2. `board_summary.csv` + `BAKEOFF_REPORT.md`（每个模型 1 段：能否 load、t1 FPS、subgraph、是否建议进入车辆数据训练）  
3. 明确点名：**推荐进入下一阶段训练的 1～2 个 ID**（必须 t1 ≥ 10 FPS 且 subgraph ≤ 1）

不要把 mapper 估 FPS 写进「实机结论」。

---

## 8. 常见错误（板上已踩过）

1. 只减类别数指望变快 → 无效，瓶颈在骨干与切图。  
2. 不展开 Softmax/LayerNorm → 十几段 subgraph → OOM。  
3. 使用 `compile_mode: latency`。  
4. 把 mapper 35 FPS 当板端 35 FPS。  
5. ONNX 内上采样到 640，DDR 浪费、变慢。  
6. MobileNetV3 原版当「轻量」→ 激活函数回退 CPU。

---

## 9. 下一阶段（你做完测速后，先不要做）

- 用实测 ≥10 FPS 的架构，在 **merged8 / 14 类车辆部件数据**上训练  
- 再转一版业务 bin，接 `washbot_sight` + OAK-D 实机 e2e  

本轮只回答：**哪些 CNN 原始权重，在这块 X5 上、在 640×360/512×384 下，能稳定跑到 10～15 FPS。**
