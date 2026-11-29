# WashBot 车辆检测器

接手与集成优先阅读 **[HANDOVER.md](HANDOVER.md)**，包含可复制的Python/ROS2调用、错误语义及参数说明。最新两段视频测试存在严重漏检（12/201、23/600帧有输出），详见交接文档和随包视频测试报告；接口可调用不代表现场识别效果已通过。

独立 ROS2 Humble / Python 软件包。输入 OpenCV BGR 图像，输出单类别 `vehicle` 的二维检测框。运行端使用 **RDK X5 BPU**，不需要 PyTorch、Ultralytics、ONNX Runtime 或 Model Zoo 仓库。模型在对象初始化时加载一次，节点只在服务请求到达时推理。

本包适配的是实查的 **RDK OS 3.4.1、libDNN 1.24.5 / HBRT 3.15.55.0、Python 3.10、hobot_dnn.pyeasy_dnn**。没有通过本任务验证 RDK OS 3.5 的 hbm_runtime 接口。模型实际规模、剪枝方法、量化与验收数据见 [DEPLOYMENT_REPORT.md](DEPLOYMENT_REPORT.md) 和 [模型选型](evidence/MODEL_SELECTION.md)。

交付模型为真实通道剪枝的 YOLOv5n 单类网络，输入 640，参数 1,481,702。文件 `vehicle_pruned_int8w_int16a.bin` 使用 **INT8 权重 / INT16 激活**，大小 6,818,039 字节。纯 INT8 激活版本可以编译和运行，但本次出现现场图片漏检，因此未选为默认模型。默认置信度阈值 0.40；公开独立测试中有车检出 39/50、无车正确 44/50，仍有误检和漏检，不能据此认定达到所有洗车工位条件的可靠性。

## 构建

在已经交付本包的 X5 上执行：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select washbot_vehicle_detector
source install/setup.bash
ros2 pkg prefix washbot_vehicle_detector
```

只构建本包，不修改现有 install_v2、底盘、相机、SLAM、导航或 TF 配置。运行依赖包括 BSP 的 `hobot_dnn` / libDNN / BPU 驱动，以及现有 ROS2 的 rclpy、cv_bridge、sensor_msgs、std_msgs、std_srvs、ament_index_python 和系统 OpenCV / NumPy。此次部署没有在板上安装 Python 库或升级系统。兼容 X5 上可以完整拷贝本目录再构建；不需要联网下载推理模型。

## Python 调用

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 - <<'PY'
from pathlib import Path
import cv2
from ament_index_python.packages import get_package_share_directory
from washbot_vehicle_detector.detector import VehicleDetector

share = Path(get_package_share_directory('washbot_vehicle_detector'))
detector = VehicleDetector()
image = cv2.imread(str(share / 'samples/vehicle_oak.png'))
print(detector.detect(image))
print(detector.last_timings_ms)
PY
```

成功时返回：

```python
{
    "present": True,
    "detections": [
        {"bbox": [x1, y1, x2, y2], "score": 0.9, "class_name": "vehicle"}
    ]
}
```

无车时为 `{"present": False, "detections": []}`。框坐标为原图浮点像素坐标，经过 letterbox 还原和边界裁剪；`score` 是 objectness 与类别概率的乘积。无效图像、模型/校验/形状错误或 BPU 失败会抛出异常，不能把异常解释成无车。

可使用 `VehicleDetector(confidence_threshold=0.40, nms_threshold=0.45, input_size=640, model_path=...)`。`model_path` 的同级目录必须包含匹配的 `model_info.json`，启动时验证 SHA256、单类输出、输入布局及尺寸。`input_size` 必须与已编译 BIN 一致，改分辨率需要重新编译。默认从 ament share 查找模型；源码直接导入时可从包内相对目录找到模型。API 使用线程锁串行访问同一个 BPU 模型，并把当前进程的 OpenCV 线程数设为 1。

## ROS2 按需服务

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch washbot_vehicle_detector vehicle_detector.launch.py
```

相机 Topic 默认 `/washbot/camera/color/image_raw`，来自现有 `washbot_sight` 相机配置的实际审计。节点以 best effort、depth=1 订阅并只缓存一帧，不启动新相机驱动。可覆盖：

```bash
ros2 launch washbot_vehicle_detector vehicle_detector.launch.py image_topic:=/another/image
```

先在另一终端 source 同样环境并订阅（等待下一次识别）：

```bash
ros2 topic echo /vehicle/detected std_msgs/msg/Bool --once
```

再在第三个终端 source 同样环境并触发：

```bash
ros2 service call /vehicle/detect std_srvs/srv/Trigger '{}'
```

| 接口 | 类型 | 语义 |
|---|---|---|
| `/vehicle/detect` | `std_srvs/srv/Trigger` | `success=true` 表示识别执行成功，`message` 为上述检测结果 JSON；`present=false` 是成功的无车结果 |
| `/vehicle/detected` | `std_msgs/msg/Bool` | 每次成功识别发布一次；失败时不发布 `false` 冒充无车 |
| `/vehicle/result` | `std_msgs/msg/String` | 每次成功识别发布 JSON，含 `present`、框、置信度、输入图像 header 和分段耗时 |

无图像返回 `success=false`、`error=no_image`；接收缓存超过默认 5 秒返回 `stale_image`；解码或推理失败返回 `inference_failed`。失败时不发布 Bool 或检测结果。订阅结果 Topic 应在调用服务前开始；消费者必须检查服务的 success。缓存年龄按本节点单调时钟的接收时间计算。模型初始化失败时节点退出，不创建一个会返回假阴性的服务。

## 图片回放与验收

目前 OAK-D 未连接，用户已确认本次使用回放；不宣称完成实时相机验证。两个终端都 source 上述环境。在节点已启动时运行：

```bash
python3 install/washbot_vehicle_detector/share/washbot_vehicle_detector/scripts/replay_image.py \
  install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/vehicle_oak.png
```

该发布器每秒发布一张存档实拍图，frame_id 显式标为 `vehicle_test_image_replay`；检测依然只由服务触发。使用 `Ctrl-C` 退出发布器和检测节点。它们不发送任何运动指令。

完整的真实 BPU / ROS2 生命周期验收脚本（默认使用隔离 ROS domain）：

```bash
ROS_DOMAIN_ID=166 python3 \
  install/washbot_vehicle_detector/share/washbot_vehicle_detector/tools/ros2_acceptance.py \
  --positive install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/vehicle_oak.png \
  --negative install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/no_vehicle_office.jpg \
  --output /tmp/washbot_vehicle_ros2_acceptance.json
```

脚本实际启动已安装节点，测试无图像、有车、无车、损坏输入、过期缓存、结果 Topic、空闲不执行 BPU 和 SIGINT 正常退出。它不模拟 BPU。随包两张图片来自已有 WashBot 采集/调试记录，办公室图有原有显示叠加，仅作无车接口功能测试。

数值单元测试：

```bash
python3 -m pytest -q src/washbot_vehicle_detector/test/test_geometry_decode.py
colcon test --packages-select washbot_vehicle_detector --python-testing pytest
colcon test-result --verbose
```

`tools/benchmark_x5.py` 用独立标签计算固定阈值 IoU=0.5 Precision/Recall，并测量预处理、BPU runtime 调用、后处理、端到端耗时、CPU、RSS 和连续调用。测试集和训练缓存不放入 src 包；复现数据来源及拆分由 evidence 中的 manifest 记录。这里的固定阈值指标不是 COCO mAP。

## 复现与限制

`tools/` 包含数据选取、单类适配、结构剪枝、微调/蒸馏、ONNX 导出、校准与编译准备工具，均在 x86 训练环境使用。完整命令和实际选中产物见交付报告；`models/model_info.json` 提供版本、张量契约、模型校验及统计。运行端只加载 BIN，附带的 ONNX 用于开发机检查和重新编译。

OpenCV 预处理输出 BT.601 video 范围 NV12，与编译配置一致。当前工具链的混合量化输出布局标记为 NCHW，但实际维度和连续缓冲区为 `[1,H,W,18]`；板端原始输出已与官方量化仿真逐图核对。运行时按经过 SHA 校验的模型、实际形状和连续步长解码，不盲目按标记转置。

公开 COCO 子集与两次同车采集不足以证明各类黑色车辆、所有反光/遮挡、空洗车工位等现场条件的现场可靠性。训练派生图不计为独立测试图。没有车牌、品牌、颜色、跟踪、分割、深度、三维或运动控制功能。
