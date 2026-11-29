# 模型选型与来源

参考资料核对日期：2026-10-30。下表的规模和 COCO mAP 是原作者公布的 **640 输入、80 类**参考数据，不是本项目剪枝后精度，也不是本机或 X5 实测时延。

| 候选 | 参数量 / FLOPs（作者参考值） | 单类车辆 / 结构化剪枝 | ONNX、INT8、X5 | 工程判断 |
|---|---|---|---|---|
| YOLOv5n v7.0 | 约 1.9M / 4.5G；本次下载 PT 实际大小另外记录 SHA256 和字节数 | 可重建 nc=1 的 18 通道三尺度检测头；C3、残差、Concat 可做依赖通道剪枝 | 官方 v7.0 + opset11 + 原始 NHWC 检测头；Model Zoo 提供 bayes-e 编译案例和 nano BIN | **主方案**。候选中参数少，算子简单；保留锚框并在 CPU 完成小规模解码/NMS |
| YOLOv8n | 约 3.2M / 8.7G；纯 FP16 参数净载荷约 6.4MB，非实测 PT 文件大小 | 可单类；C2f 的 chunk/split 依赖需专门处理，Torch-Pruning 有将 C2f 改成可剪结构的示例 | 官方 Ultralytics ONNX；X5 Model Zoo 的统一 YOLO 案例支持 INT8，需适配原始 head / DFL 解码 | 可行备选，规模更大，剪枝改造和部署后处理更多 |
| YOLO11n | 约 2.6M / 6.5G；纯 FP16 参数净载荷约 5.2MB，非实测 PT 文件大小 | 可单类；C3k2/C2PSA、分支及注意力使依赖剪枝更复杂 | 官方 ONNX；X5 统一 YOLO 案例支持 INT8，需按实际 head 协议导出 | 可行备选，原作者 COCO 精度较好；本任务优先更简单、更小的成熟基线 |

YOLOv8n、YOLO11n 在本任务中未训练、未剪枝、未做本板性能实测；不能用官方吞吐量代替本项目的测量。未另加候选：当前任务对吞吐要求很低，更换检测框架会增加验证成本。

## 运行环境决定接口

目标板实查为 RDK OS 3.4.1、Ubuntu 22.04.5 aarch64、ROS2 Humble，libDNN 1.24.5 / HBRT 3.15.55.0；存在 `hobot_dnn.pyeasy_dnn`，不存在 `hbm_runtime`。沿用 BSP 运行库，没有升级 BSP、Python 或 ROS2。Model Zoo 当前 `rdk_x5` 的新版示例以 RDK OS >=3.5.0 / hbm_runtime 为主，不能直接照搬运行时。转换目标为 **bayes-e (X5)**，非 X3、S100 或其他平台。

## 剪枝与单类训练方法

1. 使用固定 YOLOv5 v7.0 提交与 COCO 预训练 nano 权重。
2. 每尺度输出卷积从 `3*(5+80)=255` 改为 `3*(5+1)=18`。复制原 box/objectness 权重，类别输出置为恒近 1，再使用 vehicle 标注和无车负样本微调 objectness；这是 YOLOv5 nc=1 的损失契约，不是把 80 类名称改掉。
3. 实验比较了全网络幅值剪枝、C3 瓶颈幅值剪枝，以及训练数据驱动的 Taylor 剪枝。最终使用 Torch-Pruning 1.6.1 的 GroupTaylorImportance / MagnitudePruner，只缩减 Bottleneck 内部的隐藏通道，并同步裁剪 BN 与后继卷积的输入；保持 C3 输出、残差、Concat 和检测头接口宽度。隐藏通道目标裁掉 50%，以 8 通道对齐，并非整网裁掉 50%。
4. 直接保存改变了 Conv2d 形状的模型对象，导出原始 head ONNX，保留每层通道形状、剪枝组、参数量和 MACs/FLOPs 记录。复原训练从这个对象加载，绝不根据原 YAML 重建后冒充剪枝。
5. 编译前后使用相同的 letterbox、RGB/BGR/NV12 和框坐标还原契约。实际精度、分辨率选择及编译结果见 DEPLOYMENT_REPORT.md。

结构化剪枝实测：单类基线 1,765,270 参数 / 4,177,505,600 FLOPs，剪后 1,481,702 参数 / 3,453,332,800 FLOPs，分别减少 **16.06% / 17.34%**。参数量达到参考 15% 目标；纯剪枝计算量未达到参考 20%，没有把单类别检测头的缩减混入这个百分比。相对于最初的 COCO 80 类预训练网络，总体计算量减少更多，但属于两项改造的合计。

640 输入在实际验证中保留了更多小目标：原始模型在固定阈值下的验证框 F1 为 320: 0.4623、416: 0.5116、640: 0.5689。非实时场景有足够时延余量，因此选择 640。更强剪枝和更低分辨率均有可行路径，但本次实验精度不占优。推理不需要动态分辨率框架。

## 主要一手来源

- [D-Robotics Model Zoo rdk_x5](https://github.com/D-Robotics/rdk_model_zoo/tree/rdk_x5)
- [X5 YOLOv5 转换说明](https://github.com/D-Robotics/rdk_model_zoo/blob/rdk_x5/samples/vision/yolov5/conversion/README.md)
- [X5 统一 YOLO 转换](https://github.com/D-Robotics/rdk_model_zoo/tree/rdk_x5/samples/vision/ultralytics_yolo)
- [RDK 系统发布记录：3.4.1 与 3.5.0 的运行时差别](https://developer.d-robotics.cc/rdk_x_doc/Release_Note/release_note)
- [X5 OpenExplorer v1.2.8](https://developer.d-robotics.cc/rdk_x_doc/en/Advanced_development/toolchain_development/rdk_x5/oe_toolchain_v1.2.8)
- [YOLOv5 v7.0](https://github.com/ultralytics/yolov5/tree/v7.0)
- [YOLOv8 官方规模表](https://docs.ultralytics.com/models/yolov8/)
- [YOLO11 官方规模表](https://docs.ultralytics.com/models/yolo11/)
- [Torch-Pruning 官方 YOLOv5 示例](https://github.com/VainF/Torch-Pruning/tree/master/examples/yolov5)
- [Torch-Pruning 官方 YOLOv8 C2f 适配](https://github.com/VainF/Torch-Pruning/tree/master/examples/yolov8)
- [COCO 下载与数据来源](https://cocodataset.org/#download)

YOLOv5 v7.0 源码及其本次派生模型按 GPL-3.0 记录，许可证随包提供。Torch-Pruning 使用其上游 MIT 许可；D-Robotics 示例为 Apache-2.0。COCO 原始标注为 CC BY 4.0，图像受各自 Flickr 来源许可约束；Ultralytics 标签转换归档内另附 GPL-3.0。最终包不携带整套 COCO 图像。项目相机原图来自用户已有 WashBot 采集，仅作内部研发验证。
