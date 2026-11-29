# 原始模型全面测速计划（不训练、不改结构）

- **状态**: 计划，待确认后再执行
- **目的**: 用**现成原始 BPU 模型**对比各方案在本机 RDK X5 上能跑到多少 FPS，为后续选型提供板端数字，而不是 mapper 估算。
- **不做**: 训练、微调、ONNX 手术、重新量化编译。
- **日期草案**: 2026-08-11

---

## 1. 测什么、不测什么

### 测

- 官方已编译 `.bin` 的 **BPU 推理 FPS / latency**
- 能否在 2.5 GiB 无 swap 下 **加载成功**
- 单线程延迟（控制用）与双线程吞吐（算力上限）
- 同期 **BPU 利用率**（`hrut_somstatus` ratio）

### 不测（本轮）

- 车辆窗/门 **精度 / mIoU**（原始模型类别不是 merged8）
- 重新导出 640×360 / lowres logits（那属于下一轮转换）
- PP-LiteSeg / PIDNet 等 **没有现成 X5 `.bin` 的方案**（见第 3 节，记为「本轮无法测」）

说明：原始 Cityscapes 类模型输入多为 **1024×2048 NV12**，比规划中的 640×360 更重。本轮数字是「原分辨率上限对照」；若原分辨率已 ≥10 FPS，缩小分辨率后通常只会更快。

---

## 2. 本机已具备、可直接测的方案

路径前缀：`/opt/hobot/model/x5/basic/`

| 编号 | 对应选型讨论 | 原始模型文件 | 输入 | 输出要点 | 体积 |
|------|----------------|--------------|------|----------|------|
| A | DeepLabV3+（轻） | `deeplabv3plus_efficientnetb0_1024x2048_nv12.bin` | NV12 1024×2048 | S8 mask 同尺寸 | 3.9M |
| B | DeepLabV3+（重） | `deeplabv3plus_efficientnetm1_1024x2048_nv12.bin` | 同上 | 同上 | 5.4M |
| C | Fast-SCNN | `fastscnn_efficientnetb0_1024x2048_nv12.bin` | 同上 | S8 mask 同尺寸 | 2.0M |
| D | MobileNet-UNet | `mobilenet_unet_1024x2048_nv12.bin` | 同上 | F32 feature 较大 | 1.8M |
| E | YOLO-Seg（对照「YOLO 是否合适」） | `yolov8_seg_640x640_nv12.bin` | NV12 640×640 | 多头 + proto | 3.9M |
| F | YOLO 检测（仅前置参考） | `yolov8_640x640_nv12.bin` | NV12 640×640 | 检测头 | 3.5M |
| G | 现有业务基线 | `merged8_b1_3_lowres_384_bayese.bin` | RGB 384×384 | logits 96×96 | 17M |

G 的路径：`~/washbot_sight_merged8_bpu/models/bpu/merged8_b1_3_lowres_384_bayese.bin`  
（已有约 2.27 FPS 数据，本轮复测一次以便同一协议对比。）

已做过的快速冒烟（非正式）：Fast-SCNN 单线程约 66 FPS。本轮仍按统一协议重跑，避免口径不一。

---

## 3. 讨论过但本轮测不了的方案

下列**没有**板上现成 `.bin`，不训练、不转换则无法得到真实 BPU FPS：

| 方案 | 原因 | 本轮处理 |
|------|------|----------|
| PP-LiteSeg-B / STDC | 板端 model zoo 无现成 X5 bin | 表格记 N/A，列入下一轮「下载 zoo 或只转换公开权重」 |
| PIDNet-S/M | 同上 | 同上 |
| BiSeNetV2 | 同上 | 同上 |
| DeepLabV3+ MobileNetV3 / ResNet18 @640×360 | 板上只有 EfficientNet 版 @1024×2048 | 用 A/B 作为同族上限对照，不能外推成 640×360 精确 FPS |
| SegFormer 继续加料 | 已否决且慢 | 只保留 G 作反面基线 |

若执行前能从 [rdk_model_zoo](https://github.com/D-Robotics/rdk_model_zoo/tree/rdk_x5) **直接下载**已转换 bin（仍不算训练），可追加进同一套脚本；没有则跳过。

---

## 4. 测试协议（统一口径）

与此前 BPU 测速一致，**以 `hrt_model_exec` 为主**（随机输入、不含相机），避免 OAK 30 FPS 把轻量模型卡死。

### 4.1 环境

- 关闭其它占 BPU/相机的进程
- 记录：`free -h`、`hrut_somstatus`（BPU 频率/温度）、模型 sha256
- 每个模型测完后等 2s，避免热/内存叠加

### 4.2 每个模型三步

1. **Load smoke**  
   `hrt_model_exec model_info --model_file MODEL.bin`  
   失败则记 OOM/hybrid，不再 perf。

2. **单线程延迟（主指标）**  
   ```bash
   hrt_model_exec perf --model_file MODEL.bin --thread_num 1 --frame_count 200
   ```  
   大模型（DeepLab m1、UNet）若偏慢，`frame_count` 可改为 100。

3. **双线程吞吐（算力余量）**  
   仅当步骤 2 成功且 `free` 仍充足时：  
   ```bash
   hrt_model_exec perf --model_file MODEL.bin --thread_num 2 --frame_count 200
   ```  
   内存紧则跳过 thread=2，避免 OOM。

同期后台采样：

```bash
hrut_somstatus | awk '/bpu0:/'
```

对 **A/C/E**（DeepLab-b0、Fast-SCNN、YOLO-Seg）各加一次 `--profile_path`，看 BPU vs CPU 子图耗时（验证是否真「纯 BPU」）。

### 4.3 可选：相机端到端（第二优先级）

官方 bin 输入是 **NV12**，现有 `washbot_sight` 是 RGB，不能直接 `run.py --benchmark`。  
本轮默认**不做** OAK 接模型。若时间允许，仅对最快的 1～2 个模型用官方 `/app/pydev_demo` 分割示例看「取流+推理」是否仍 ≥10 FPS。

### 4.4 明确不比的数字

- mapper HTML 估算 FPS
- CPU ONNX FPS
- 相机 30 FPS 上限下的「假饱和」

---

## 5. 执行顺序（内存从轻到重）

2.5 GiB 下按占用从小到大，降低中途 OOM 污染后续结果：

1. F YOLOv8n detect @640  
2. E YOLOv8n-seg @640  
3. C Fast-SCNN @1024×2048  
4. D MobileNet-UNet @1024×2048  
5. A DeepLabV3+ EfficientNet-B0 @1024×2048  
6. B DeepLabV3+ EfficientNet-M1 @1024×2048  
7. G SegFormer-B1 lowres @384（基线）

每步前 `free -h`；若 available < 400MiB，先停、记状态，再决定是否继续 B/G。

预计总机时：约 **20–40 分钟**（含 DeepLab 满分辨率）。

---

## 6. 产出

目录：`~/washbot_sight_merged8_bpu/results/original_model_bakeoff_YYYYMMDD/`

| 文件 | 内容 |
|------|------|
| `env.txt` | 内存、BPU 频率、温度 |
| `perf_<id>_t1.log` / `_t2.log` | 原始工具输出 |
| `bpu_monitor.txt` | ratio 时序 |
| `bakeoff_summary.csv` | 统一表 |
| `BAKEOFF_REPORT.md` | 结论：谁能稳在 10–15 FPS |

CSV 字段：

```text
id, scheme, model_file, input, thread, load_ok, latency_ms, fps,
bpu_ratio_avg, bpu_ratio_max, cpu_vs_bpu_note, oom, notes
```

归档副本：`src/washbot_sight/board_evidence/`

---

## 7. 如何解读结果（预先约定）

| 结果 | 含义 |
|------|------|
| 单线程 ≥15 FPS | 原分辨率已超目标，640×360 更有余量，优先候选 |
| 单线程 10–15 FPS | 原分辨率刚好落在目标带，缩小分辨率后偏快，可作主选 |
| 单线程 5–10 FPS | 原分辨率不够；**不能**直接判死刑（1024×2048 比 640×360 重很多），记为「需降分辨率再测」 |
| 单线程 <5 FPS 或大量 CPU 子图 | 与 SegFormer 同类风险，不建议作为主网 |
| Load fail / OOM | 本板直接淘汰该原始包 |

YOLO-Seg：FPS 高只说明实例分割快，**不能**替代「车窗/车门语义类」；仅作「YOLO 路线速度上限」参考。

---

## 8. 风险与注意

- DeepLab / UNet 满分辨率输出大，可能慢或涨内存；thread=1 先短跑 50 帧冒烟再拉到 200。
- 官方输入 NV12，与现有 RGB 应用链不同，**本轮只比 BPU 算力，不比接入 washbot_sight 的工程 FPS**。
- Fast-SCNN 可能远超 15 FPS：这是好事，说明算力有余量可换更大语义头，而不是本轮要限帧。
- 安全：纯推理、不控电机。

---

## 9. 确认后的执行命令（预览，现在不跑）

```bash
OUT=~/washbot_sight_merged8_bpu/results/original_model_bakeoff_$(date +%Y%m%d)
mkdir -p "$OUT"
# 对第 2 节每个 MODEL：
hrt_model_exec model_info --model_file "$MODEL" | tee "$OUT/info_ID.log"
hrt_model_exec perf --model_file "$MODEL" --thread_num 1 --frame_count 200 \
  | tee "$OUT/perf_ID_t1.log"
```

---

## 10. 下一轮（本轮明确不做）

- 公开权重 → OpenExplorer 转 640×360 / 512×384 bayes-e（PP-LiteSeg、裁剪 ASPP 的 DeepLab 等）
- 车辆 merged8 训练
- 接入 `run.py` OAK RGB 实机 benchmark

本轮只回答：**现成原始模型在这块 X5 上，各方案大概多少 FPS。**
