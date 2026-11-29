# 洗车机器人视觉：车辆部件分割 — 现状、需求与建议

- **日期**: 2026-08-11
- **平台**: RDK X5（Bayes-e BPU，标称 10 TOPS INT8）+ OAK-D Lite（MyriadX）
- **工程**: `washbot_sight`（当前以 SegFormer 做车辆语义分割）

---

## 1. 我的需求

| 项 | 内容 |
|----|------|
| 任务 | **车辆语义分割**，能区分部件（至少车窗、车门等） |
| 现有标签参考 | 14 类（含左右前后门窗）或 merged8（`side_window` / `door` 等） |
| 性能目标 | 实机推理 **≥ 10 FPS**（端到端尽量接近） |
| 硬件约束 | RDK X5，约 **2.5 GiB RAM、无 swap**；相机为 OAK-D Lite |
| 可接受变更 | **可以更换模型**；可调整分辨率/类别合并策略 |
| 非目标（本次澄清） | 不是行人分割；不是只要检测框 |

业务上需要的是**像素级部件 mask**（洗车路径/避障/作业区域），不是整车一个框。

---

## 2. 目前的困境

### 2.1 速度远低于目标

| 模型/链路 | 实机 Inference FPS | 说明 |
|-----------|-------------------|------|
| SegFormer-B1@384 lowres（当前最优） | **~2.3** | 距 10 FPS 差约 4× |
| SegFormer-B2@384 | ~1.1 | 更慢 |
| 旧 14 类 B2@640 | ~1.35 | 历史基线 |
| B2@640 部分 bin | 加载失败 | 2.5 GiB 下 OOM |

### 2.2 BPU 算力吃不满

板端 profiler（B1 lowres）大致为：

- BPU 子图耗时 ≈ **109 ms**
- CPU 子图耗时 ≈ **377 ms**（约 **75%**）
- 单路应用时 BPU 利用率常仅 **~10–15%**
- 多线程纯 perf 可将吞吐提到 ~8 FPS、BPU ratio 到 ~90%，但仍难满足**单路控制用 ≥10 FPS**

根因：SegFormer 含大量 Softmax / LayerNorm 等，量化后易切成 **CPU+BPU hybrid**，墙钟时间被 CPU 主导，不是「板子只有 2 TOPS」。

### 2.3 标称算力 ≠ 可用帧率

| 单元 | 标称峰值 | 本机有效算力（标准 CNN 压测） |
|------|----------|------------------------------|
| RDK X5 BPU | 10 TOPS INT8 | 约 **1.5–2.0 TOPS**（ResNet18/GoogLeNet 等） |
| OAK MyriadX | 约 1.4 TOPS AI / 4 TOPS 总计 | 轻量模型有效约 **0.12 TOPS** |

说明：

- **mapper 估算 FPS 不能当实机 FPS**（例如曾估 ~35，实机 ~2）
- 有效 TOPS 依赖模型结构；Transformer 分割网利用率极低
- OAK 相机端算力远弱于主机 BPU，大分割应继续放在 **RDK X5 BPU**

### 2.4 类别数不是主矛盾

已验证：8 类 vs 14 类**不会自动变快**；瓶颈在骨干与图切分。只减类别、不换结构，冲不到 10 FPS。

### 2.5 工程约束

- 内存紧：大模型 / 多 subgraph 易 `ION_IOC_ALLOC` OOM  
- 当前链路：OAK-D **只取 RGB**，分割在主机（方向正确）  
- 继续抠 SegFormer lowres / Softmax 展开，只能小幅提升，到不了 10 FPS  

---

## 3. 建议

### 3.1 总策略

> **保留「车辆窗/门等部件语义分割」任务，更换骨干为轻量 CNN 实时分割网；必要时用 YOLO 只做整车检测前置。**

不要用 YOLO 单独承担部件像素分割；不要继续以 SegFormer 作为冲 10 FPS 的主方案。

### 3.2 主模型推荐（按优先级）

| 优先级 | 模型 | 理由 |
|--------|------|------|
| 1 | **Fast-SCNN** | 实时语义分割；本机官方 1024×2048 实测约 **66 FPS** |
| 2 | **PP-LiteSeg / STDC-Seg** | 工业常用，精度与速度平衡，BPU 友好 |
| 3 | **BiSeNetV2** | 双分支实时分割，部件边界任务常见 |
| 4 | **MobileNet + U-Net / DeepLabV3+ 头** | 易训易转；本机官方 MobileNet-UNet 约 **53 FPS** |
| 备选加强 | DDRNet-23-slim / PIDNet-S | 仍远轻于 SegFormer，边界更好时可上 |

**明确不推荐当主网：** SegFormer / Mask2Former；纯 YOLO 检测；仅靠 YOLO-Seg 做车门窗部件。

### 3.3 YOLO 是否合适？

| 用法 | 是否合适 |
|------|----------|
| YOLOv8n/v11n **检测整车**，再 ROI 送给分割网 | ✅ 合适（可选加速） |
| YOLO **检测**门/窗框，代替像素 mask | ❌ 不满足洗车级部件需求 |
| YOLO-Seg 做门/窗实例分割当主方案 | ⚠️ 不优先（标注别扭、不如语义分割干净） |

推荐流水线（可选 YOLO）：

```text
OAK-D RGB
  →（可选）YOLO 检整车框
  → Fast-SCNN / PP-LiteSeg（merged8 或 14 类部件 mask）
  → RDK X5 BPU
```

### 3.4 标签与分辨率

- **标签**：优先继续 **merged8**（已含 `side_window`、`door` 等）；必须分左右前后时保留 14 类（对速度影响很小）
- **输入**：先 **512×384 或 640×360**，达标后再加分辨率
- **输出**：可用 lowres logits + nearest 上采样，减轻解码负担
- **不要**为冲 FPS 把窗/门合并成单一 `foreground`（会丢掉核心需求）

### 3.5 BPU 部署约束（吃满算力）

1. 尽量 **1 个连续 BPU subgraph**（避免大段 CPU Softmax/LayerNorm）  
2. `compile_mode=bandwidth`  
3. 输入 NHWC uint8，预处理进 BPU  
4. 模型体积保持轻量，适配 2.5 GiB  
5. 验收：  
   - `hrt_model_exec perf --thread_num 1` → **≥ 10 FPS**（latency ≲ 100 ms）  
   - `run.sh --benchmark`（10 warmup + 50 frames）→ inference ≥ 10，e2e 尽量 ≥ 8–9  
   - 单路 BPU ratio 应明显高于当前 SegFormer 的 ~15%  

### 3.6 建议落地顺序

1. **冒烟**：用板上已有 Fast-SCNN / MobileNet-UNet 确认 BPU 实时能力（已测，远超 10 FPS）  
2. **训练**：现有车辆部件数据 + Fast-SCNN（或 PP-LiteSeg）+ merged8/14 类 + 512 级输入  
3. **转换**：OpenExplorer → bayes-e `.bin`，检查 subgraph / CPU 算子占比  
4. **板端验收**：`hrt_model_exec` + OAK 实机 benchmark  
5. **可选**：加 YOLO 整车 ROI，进一步降算力或提分辨率  

---

## 4. 一句话结论

**困境**：SegFormer 在 RDK X5 上因 CPU hybrid 导致约 2 FPS，BPU 空转，到不了 10 FPS。  
**需求**：车辆部件（车窗、车门等）像素级语义分割，实机 ≥10 FPS。  
**建议**：换 Fast-SCNN / PP-LiteSeg / BiSeNetV2 等 CNN 实时分割网；YOLO 仅可选作检车前置，不作为部件分割主模型。

---

## 5. 相关实测归档

| 文档 | 内容 |
|------|------|
| `board_evidence/CAPACITY_REPORT_20260810.md` | 主机 BPU 分层测速与 SegFormer 有效算力 |
| `board_evidence/TOPS_REPORT_20260810.md` | RDK X5 有效 TOPS（标准 CNN） |
| `board_evidence/OAK_MYRIADX_TOPS_REPORT_20260811.md` | OAK-D Lite MyriadX 算力 |
| `board_evidence/VERDICT.md` | merged8 各骨干实机 FPS |
| `/opt/hobot/model/x5/basic/fastscnn_*` | 官方 Fast-SCNN，本机 perf ≈ 66 FPS |
