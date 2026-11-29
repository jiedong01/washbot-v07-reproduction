# WashBot 车辆检测部署报告

验收日期：2026-10-31。总体状态 **PARTIAL**：结构化剪枝、精度恢复、ONNX、量化编译、真实 X5 BPU、独立 ROS2 包和图片回放调用已经完成。公开测试仍有误检/漏检，现场数据覆盖不足；最终采用 INT8 权重 / INT16 激活，纯 INT8 激活精度未通过本次现场图片检查。不能据此宣称完成高可靠性的现场验收。用户已确认相机暂不能接回，本次继续图片回放，实时相机链路未测试。

机器可读结论见 [evidence/acceptance.json](evidence/acceptance.json)。所有 PASS 均对应实际运行，编译器估计、PC 测量、图片回放和未测试项分别标明。

## 1. 环境与系统保护

实际设备 `sunrise@10.10.32.112`，工作空间 `/home/sunrise/ros2_ws`，没有创建另一套工作空间。实查 RDK OS **3.4.1**、Ubuntu 22.04.5、aarch64、内核 6.1.83，ROS2 **Humble**，Python 3.10.12。BSP 提供 `hobot_dnn.pyeasy_dnn`、libDNN **1.24.5** / HBRT **3.15.55.0**，不存在 hbm_runtime，因此沿用匹配的旧版运行接口。

根分区 ext4 `/dev/mmcblk1p2` 可读写，初查约 97GB 可用。最后复核 EXT4 errors_count=0，未发现块设备 I/O / EXT4 错误；旧日志中的 systemd journal 非正常关闭记录没有伴随 ext4 错误计数。没有重新挂载、修复文件系统或执行系统升级/清理。见 [最终健康检查](evidence/environment/final_health.json)。

板端未安装 Python 依赖、未修改 BSP、底盘、通信、SLAM、导航、TF 或已有相机驱动。原有审计范围内 **715 个源码文件 SHA256 全部不变**，见 [复核](evidence/environment/final_other_packages_comparison.json)。只向本包及本包的 colcon 构建产物、临时测试目录写入；没有手工修改其他包和生成目录，没有发送运动指令。测试使用隔离 ROS domain 166 / 167。

所有训练、剪枝、ONNX 评测、量化和编译均在 x86 开发机完成。主机为 i7-11700K，训练实际使用 CPU；宿主和工具链的补充依赖均放在项目隔离目录，未替换板端或现有宿主 Python 库。原始环境快照见 `evidence/environment/`。

## 2. 选型和分辨率

至少三个候选的来源、参数/FLOPs、导出、剪枝依赖、X5 支持和许可证对比见 [MODEL_SELECTION.md](evidence/MODEL_SELECTION.md)。选择 **YOLOv5n v7.0**，原因是基础参数少、C3/卷积算子简单、官方 X5 案例成熟，并能保持残差/Concat 接口完成真实通道裁剪。YOLOv8n、YOLO11n 是可行备选，本次未在本板训练/剪枝/测速，不将其公开成绩当成本项目实测。

实际评估原始 COCO 模型的 320/416/640 输入，公开验证集 80 图、置信度 0.35、框 IoU=.50 的 F1 分别为 **0.4623 / 0.5116 / 0.5689**，证据在 `evidence/evaluation/original_val_*.json`。选择 **640** 保留较小车辆和更多图像细节；板端时延远小于 1 秒，没有为吞吐牺牲分辨率。320/416 只完成了 PC 精度比较，没有伪报这些分辨率的 X5 时延。

## 3. 数据、单类别训练和真实剪枝

公开数据为 COCO 2017 / Ultralytics 官方转换标签，固定随机种子 20261030，只下载选中 **532 张**图像。YOLO 类别 car=2、bus=5、truck=7 合并为实际类别 0；摩托车和自行车不属于目标。来源 URL、每张图的原始 split、SHA256 和标签都由 [公开数据清单](evidence/data/public_manifest.json) 记录。

| 数据 | 有车 / 无车 | 来源与用途 |
|---|---:|---|
| 公开训练 | 256 / 96 | COCO train2017，单类训练/剪枝/校准 |
| 公开验证 | 40 / 40 | COCO val2017，选 epoch、分辨率及阈值 |
| 公开测试 | 50 / 50 | 与训练/验证分离，固定阈值评测 |
| 现场训练 | 2 张原图 | 同一白车的两个采集时段，人工框；派生 24 张训练图 |
| 现场功能检查 | 4 张原图 | 未参加训练/校准，但同一辆车；用于部署调试，非盲测 |

三个公开 split 的选图不重合，并检查字节 SHA 无重复。24 张现场裁剪/亮度派生图不计为 24 个独立样本。恢复训练包含 352+24=376 个训练文件、354 个独立来源。现场来源、人工框、派生关系和四张保留图片见 [现场清单](evidence/data/site_training_manifest.json)。六张实拍图均为项目原有 OAK 存档。随包办公室无车图来自原有调试截图，有原叠加显示，只作接口功能检查。

单类检测头从每尺度 255 通道真实改为 **18 通道**。复制预训练 box/objectness，类别权重置零、偏置 8，并按 YOLOv5 nc=1 的损失契约训练 vehicle objectness；不是保留 80 类后改名。原始 80 类过滤仅存在于比较基线测试工具，正式 API 只有 vehicle。

先训练单类基线：320 输入 12 epoch，继以 640 输入 16 epoch，使用验证集选择权重。随后 Torch-Pruning 1.6.1 的依赖图与 Taylor 梯度重要性，从固定 96 张公开训练图片累计梯度；仅剪 C3 Bottleneck 的隐藏通道，目标隐藏通道裁剪 50%、8 通道对齐，同步裁剪 BN 和后继卷积输入。C3 输出、残差、Concat 和检测头接口宽度保留。

| 阶段 | 参数 | 理论 FLOPs，640 | 实际文件 |
|---|---:|---:|---:|
| 原始 COCO 80 类预训练 | 1,872,157 | 4,521,250,400 | PT FP16 4,062,133 B |
| 单类、未剪基线 | 1,765,270 | 4,177,505,600 | PT FP32 7,591,752 B；ONNX 7,080,834 B |
| 剪后、恢复权重 | **1,481,702** | **3,453,332,800** | PT FP32 6,481,730 B；ONNX **5,947,916 B** |

纯通道剪枝相对单类基线减少 **16.06% 参数 / 17.34% FLOPs**。达到参考 15% 参数目标，未达到参考 20% FLOPs 目标；没有把改成单类的收益混入剪枝比例。FLOPs 定义为 Torch-Pruning 统计的 2×MACs，batch=1，包含其计入的 BN/激活操作，不是芯片 profiler OP 数。原始 FP16 PT 与后来的 FP32 PT 精度/序列化不同，不能直接以 PT 字节差计算压缩率。

例如首个 Bottleneck 的 1×1 卷积输出从 16 变为 8，后继 3×3 卷积输入同步从 16 变为 8。全部前后形状、依赖组和通道索引见 [实际剪枝记录](evidence/model/vehicle_taylor50_raw.json)。直接保存改变结构的 nn.Module，再导出 ONNX；没有用零掩码冒充通道裁剪。

此外 `tools/verify_pruning_onnx.py` 已直接读取基线/剪后 ONNX 的 Conv initializer，确认物理张量变小，结果见 [独立ONNX形状检查](evidence/model/onnx_physical_pruning.json)。该项不依赖剪枝掩码或训练框架统计。

剪后恢复使用 AdamW、初始 lr=0.0002、weight_decay=0.0005、batch=8、640 输入、16 epoch，亮度/饱和度扰动和水平翻转，现场训练派生图采样权重 3。按公开验证框 F1 选择第 **13 epoch**，不是按测试集选最佳 epoch。固定阈值 .35 的验证 F1：单类基线 **0.6128** → 刚剪后 **0** → 恢复后 **0.5360**。精度恢复有效，但没有完全恢复基线水平。幅值全网剪枝、瓶颈幅值剪枝、蒸馏等未选中试验保留在 `evidence/diagnostics/`，不作为最终交付模型。

复现脚本和实际命令见 [tools/REPRODUCTION.md](tools/REPRODUCTION.md)。开发机保留原始、单类基线、剪后和恢复 PT；板端包只携带执行所需 BIN、可再编译 ONNX 和小量参考图，不包含训练数据、缓存或虚拟环境。

## 4. 导出、量化和真实 BPU 验证

ONNX opset11，输入 RGB NCHW float32 /255，三尺度原始输出 `[1,80,80,18]`、`[1,40,40,18]`、`[1,20,20,18]`。实际通过 ONNX checker、真实图片 ONNX 推理和 PyTorch/ONNX 数值比对；导出随机输入最大绝对误差约 **2.29e-5**，见 [导出记录](evidence/model/vehicle_pruned_640.json)。

先验证官方原始 80 类 X5 基线 BIN 能在本板运行，再编译自己的单类基线和剪枝模型。采用官方 OpenExplorer CPU Docker v1.2.8，固定 digest `sha256:088921b996c1dc508883e3aa815855466a43e33833aff2bdddaf21b3f523662a`；实际 horizon_tc_ui 1.24.3、horizon-nn 1.1.0、hbdk 3.49.15 / HBRT 3.15.55。目标 **bayes-e / RDK X5**。镜像缺失 torch 与 ONNX/protobuf 版本问题，通过项目独立 PYTHONPATH 目录解决，没有修改 BSP。

校准只用 **96 张公开训练图 + 24 张现场训练派生图**，不使用公开验证/测试或四张保留现场图。校准 RGB NCHW float32 范围 0..255，编译器插入 /255。预处理为 BGR → 保持比例 letterbox114 → OpenCV I420 → 交错 UV 的 NV12；明确匹配 **BT.601 video 范围**。早期 regular/full 与 OpenCV video 范围不一致的问题已通过 A/B 和 FP32 NV12 roundtrip 诊断，正式模型及运行端现已一致。

纯 INT8 激活模型成功编译，但在六张现场原图中只检出 3 张，官方量化仿真与硬件原始分数一致，不能以“编译通过”代替精度通过。最终选择 **INT8 权重 / INT16 激活（W8A16）**：量化图实查所有 1,472,841 个卷积权重元素为 INT8，128 处显式 output_bits=16，输出接口为反量化 FLOAT32 logits。配置为 `set_all_nodes_int16`，不是纯 W8A8，也不是 CPU FP32 推理。

| 编译产物 | 字节数 | 现场原图检出 | 结论 |
|---|---:|---:|---|
| 剪枝 W8A8，max 校准 | 1,968,563 | 3/6 | 可运行，精度不足，未选中 |
| **剪枝 W8A16，最终交付** | **6,818,039** | **6/6** | 4 张未训练图片为功能检查，另 2 张是训练源诊断 |

W8A16 比 W8A8 更大、更慢，是本次保留现场检出能力的实际取舍；最终 BIN 仍低于 10MB。模型文件 `models/vehicle_pruned_int8w_int16a.bin`，SHA256：

```text
ad0d72dccc5bea80611afc4aa727f1767c4ba0b5f20a1ac47cdf820c136d1a55
```

ONNX SHA256：`d13a98177a7efaba17641afa7bb27d559057556a5cca6952ca92e6c190f6343a`。固定权重、所有阶段文件 SHA 见 [artifact_hashes.json](evidence/model/artifact_hashes.json)。编译配置、校准清单、量化类型和完整日志见 `evidence/compile/`、`evidence/logs/compile_pruned_int16.log`。网络映射为一个 BPU 子图，没有发现网络算子 CPU 回退；CPU 只承担明确的图像转换、解码和 NMS。

当前混合量化输出存在 SDK 布局标记差异：标记 NCHW，实际维度及连续字节步长为 NHWC `[1,H,W,18]`。实测最大尺度步长 `[460800,5760,72,4]`，其他尺度也逐一核对，并在六张图片上与官方量化仿真的框和分数一致。运行端先校验模型 SHA、输出维度、dtype 和连续缓冲区，再按实际 ONNX 契约解码，没有盲目按标记转置。证据为 `evidence/logs/x5_mixed_layout_probe.log`。

后处理采用 sigmoid(objectness)×sigmoid(vehicle)、YOLOv5 anchor/stride 解码、IoU NMS、letterbox 逆变换和原图边界裁剪。输出仅含 vehicle 和原图像素 xyxy；初始化仅一次。不存在模拟推理函数或自动 CPU fallback。

## 5. 精度和功能结果

下表均为同一公开独立于训练的 **100 图（50 正、50 负），阈值 .40、NMS .45、框 IoU .50**。属于小样本固定阈值 Precision/Recall，**不是 COCO mAP**；评测集在调试中已被多次观察，不宣称盲测结果。image TP 只表示该有车图上有至少一个预测，定位正确性必须看框指标。

| 模型 / 平台 | 有车检出/50 | 无车误报/50 | 框 Precision | 框 Recall | 框 F1 |
|---|---:|---:|---:|---:|---:|
| 原始 80 类 FP32，PC | 33 | 0 | .8462 | .3188 | .4632 |
| 单类基线 FP32，PC | 36 | 1 | .7625 | .2947 | .4251 |
| 剪枝恢复 FP32，PC | 36 | 4 | .5636 | .2995 | .3912 |
| 官方原始 80 类 INT8，X5 | 32 | 0 | .8406 | .2802 | .4203 |
| 单类基线 INT8，X5 | 32 | 1 | .7500 | .2754 | .4028 |
| 剪枝 W8A8，X5，未选中 | 34 | 3 | .6495 | .3043 | .4145 |
| **剪枝 W8A16，X5，交付** | **39** | **6** | **.5872** | **.3092** | **.4051** |

最终图像存在性 Precision **86.67%**，Recall **78.00%**；无车正确 **44/50**，无车误报率 **12%**。框 TP=64、FP=45、FN=143；大量 COCO 远小车/拥挤背景限制了框 Recall。数据在 `evidence/evaluation/*_fp32_final.json`、`evidence/x5/*final*.json`，逐图保留真值、框、分数及耗时。

人工查看六张负样本误报，包含食物纹理、围栏/设备、室内小物件、消防栓等非车辆。误报图 ID 为 000000008629、231580、266206、356347、520707、580757。这一结果未达到“空场景不轻易误判”的充分可靠性证据，不能隐藏。测试中 36 图有多车标注，22 图输出多个框；多车数目不能视为逐车全部识别正确。

现场六张原始图全部检出，其中四张未训练图片检出 4/4；覆盖近距离暗车窗、车头局部、车尾等，但都是同一白车。亮度 ×0.4、×1.4 两个派生检查检出，右半幅局部裁剪漏检；这三个派生结果不计入独立测试数。样本不足以给出轿车/SUV/MPV/面包车/皮卡各车型、黑车、反光遮挡和空洗车工位的正式指标。办公室无车回放正确返回 present=false。

## 6. 性能与稳定性

X5 同一 benchmark，单进程，先预加载图像、warmup30、连续调用1000次。下面的端到端是 Python detect 内的预处理到 NMS/坐标恢复，**不含读文件、采图和 ROS 通信**；ROS 服务往返单独记录。原始/未剪 INT8 基线使用其实际 regular/full 范围，正式剪后模型用 video 范围；不同范围转换开销不同，不把整体时延差全归因于剪枝。

| X5 模型 | 预处理 ms | BPU runtime 调用 ms | 后处理 ms | 端到端平均 / P95 ms | 压测 CPU，单核100%计 | 峰值 RSS KiB |
|---|---:|---:|---:|---:|---:|---:|
| 原始官方 80 类 INT8 | 14.916 | 12.108 | 8.517 | 35.541 / 35.827 | 90.66% | 104,092 |
| 单类基线 INT8 | 14.903 | 4.085 | 2.824 | 21.812 / 22.133 | 89.73% | 94,348 |
| 剪枝 W8A8，未选中 | 6.719 | 3.812 | 2.796 | 13.327 / 13.556 | 84.49% | 96,992 |
| **剪枝 W8A16，交付** | **8.835** | **18.702** | **5.927** | **33.464 / 35.479** | **53.85%** | **100,544** |

正式模型首次加载 **457.5ms**；每次 detect 不重新加载。最后64个内核 BPU fc_time 任务的硬件时间平均 **15.837ms**，BPU ratio 10Hz 采样压测均值 **49.34%**；它们不等于完整调用耗时。18.702ms 包含绑定、传输和模型调用，完整检测平均33.464ms。编译器 profile 的16.7ms只是估计，未冒充上述实测。

53.85% 是连续压测时进程 CPU/墙钟，相当于整块8核板计算能力 **6.73%**；不是单次请求后持续占用。ROS 节点空闲 CPU 实测 **1.345% 单核**、RSS **152,860 KiB（约149.3MiB）**，5.2秒空闲期间 BPU fc_time 未变化。推理进程峰值 **100,544 KiB（约98.2MiB）** 包含 Python/OpenCV/运行库，不是单独模型内存。

5,000次连续正式模型调用，耗时 **172.501秒**；warmup100后RSS98,928KiB，第1000/2000/3000/4000/5000次均为 **99,744KiB**，GC未回收对象；早期增长816KiB后保持平台，未观察到持续泄漏。见 [memory_final.json](evidence/x5/memory_final.json)。这不是无限时长泄漏证明。

另外在 **x86 i7-11700K、PyTorch FP32、6线程、200次**实测：

| PC 模型 | FP32 forward ms | 端到端平均 / P95 ms | 峰值RSS KiB | CPU，单核100%计 |
|---|---:|---:|---:|---:|
| 原始80类 | 22.996 | 25.301 / 27.826 | 676,288 | 599.72% |
| 单类基线 | 24.844 | 26.367 / 30.622 | 662,960 | 598.97% |
| 剪枝恢复 | 22.079 | 23.445 / 24.974 | 675,000 | 599.63% |

PC 使用不同图像/框架和6线程，内存包括 PyTorch，不与 X5 绝对时间或内存混成同平台加速比。理论 FLOPs 下降也不保证各后端同比提速。

## 7. ROS2 与可执行交付

源码实际位置：**`/home/sunrise/ros2_ws/src/washbot_vehicle_detector`**。包含 BIN、ONNX、model_info、Python API、节点、launch、配置、小样本、复现工具、6个数值测试和证据。推理仅依赖现有 BSP/ROS2/OpenCV/NumPy，不依赖训练框架、Model Zoo、临时目录或在线下载。

`colcon build --packages-select washbot_vehicle_detector` 实际成功，ament 识别为 ros.ament_python；`colcon test --packages-select washbot_vehicle_detector --python-testing pytest` 实际 **6 passed**，test-result 0 errors / 0 failures。没有把默认发现0测试算作通过；见 [构建和测试日志](evidence/logs/colcon_selected_build_test.log)。

Python `VehicleDetector().detect(BGR)` 实际通过，默认加载单一模型；结果严格为 present/detections，坐标回到原图。支持 confidence_threshold、nms_threshold、input_size、model_path，输入尺寸必须匹配编译模型。

ROS 图像 Topic `/washbot/camera/color/image_raw` 来自对已有 WashBot 配置的审计，非凭空假设。当前无 OAK-D USB 枚举或相机图像 Topic，用户已确认暂不接回。本次用存档实拍图发布 `sensor_msgs/Image` 完成真实 ROS2→BPU 回放。

| 实际检查 | 结果 |
|---|---|
| 模型加载一次、节点启动 | PASS，初始化成功日志1次 |
| 订阅图片、Trigger 服务、有车框、Bool=True、JSON结果 | PASS，实拍回放 |
| 无车服务成功且Bool=False | PASS |
| 无图像 / 无效编码 / 过期缓存 | PASS，success=false，失败不发布假阴性Bool |
| 模型路径缺失 | PASS，FATAL并非零退出，不输出初始化成功日志 |
| 空闲不发起BPU任务 | PASS |
| SIGINT正常退出 | PASS，退出码0 |
| README launch / replay / service call / topic echo 命令 | PASS，两张图及所有自建进程退出码0 |
| 真实相机实时输入 | **NOT RUN，用户确认图片回放** |

正式生命周期验收中有车服务往返 **39.25ms**、无车 **76.98ms**，包含图像转换/ROS调用，样本数各1，只是功能验收时延，不是统计P95。见 [ros2_final.json](evidence/x5/ros2_final.json)、[cli_final.json](evidence/x5/cli_final.json) 及相应节点日志。调用方式、三终端回放命令和完整 Python 示例见 [README.md](README.md)。

## 8. 最终验收与未解决项

| 项目 | 状态 | 依据 |
|---|---|---|
| A：真实结构剪枝、单类输出、有效检测 | PASS（精度局限见上） | 物理通道记录、ONNX、BPU逐图结果 |
| B：X5部署、实际BPU、实测日志 | PASS | BIN、内核任务、分段耗时及5000次稳定性 |
| C：完整src包、构建、API/ROS调用、原包保护 | PASS | colcon/pytest、回放服务、715文件复核 |
| D：可执行模型、文档、版本校验和记录 | PASS | 本包及evidence，无临时运行路径依赖 |
| 高可靠性现场精度证明 | **未通过** | 无车误报6/50；现场同一白车、无空工位测试集 |
| 全激活INT8优先目标 | **未通过** | W8A8现场检出不足，交付明确为W8A16 |
| 参考剪枝FLOPs≥20% | **未达到** | 实测17.34%，参数减16.06%达到参考目标 |
| 实时相机链路 | **未测试** | 用户允许图片回放继续验收 |

下一步需要不同车辆/车色、车头车尾侧面、遮挡反光、真实空工位和非车辆干扰物的独立标注数据，恢复单类模型的负样本区分能力，并用新的现场留出集验收。提高阈值会减少部分误报，也会漏掉当前约0.412分的现场车辆，不能仅调阈值宣称解决可靠性。此次没有扩展跟踪、品牌、车牌、分割、深度或机器人控制。

许可证与来源：YOLOv5 v7.0 及派生代码/模型按 GPL-3.0 记录，LICENSE随包；Torch-Pruning MIT，D-Robotics 示例 Apache-2.0。COCO标注 CC BY4.0，图片遵循各自 Flickr 来源许可，转换标签归档另有 GPL-3.0；本包不包含整套 COCO 图片。项目存档图用于内部研发。官方80类比较BIN来自 [D-Robotics X5存档](https://archive.d-robotics.cc/downloads/rdk_model_zoo/rdk_x5/yolov5n_tag_v7.0_detect_640x640_bayese_nv12.bin)，其HBRT构建版本3.15.54与本板3.15.55的提示保留在日志；最终自编译模型与本板HBRT3.15.55匹配。
