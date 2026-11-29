# WashBot 车辆检测器交接与调用

更新日期：2026-10-31。接手人可先完成第2节自检，再按自己的程序选择Python API或ROS2服务。

## 1. 当前交付状态与适用范围

软件包已在RDK X5 BPU上运行，Python API、ROS2图片订阅/按需服务、错误处理和构建均已实测。任务仅为检测图像中的车辆，统一输出 `vehicle` 和二维框。

**当前识别效果尚未通过洗车视频验证。** 最新洗车视频201帧只有12帧有检测输出，主要检出背景经过车辆；雨天车辆侧面局部视频600帧只有23帧有输出。两段均无推理异常，但存在严重漏检。因此 `present=false` 只表示这次模型未检出目标，不能作为可靠的“工位一定没有车辆”结论。有框帧数也不是定位正确帧数或mAP。

最新证据：[视频测试报告PDF](evidence/video_test_20261031/TEST_REPORT.pdf)、[视频测试摘要](evidence/video_test_20261031/summary.json)。[原部署报告](DEPLOYMENT_REPORT.md)记录先前静态图片、剪枝与部署验收；视频结果以本交接文档及最新视频报告为准。实时OAK-D相机链路尚未验证，当前已完成图片回放和离线视频到BPU的测试。

完整原视频和推理视频保存在开发电脑的 `/home/yuandong/Desktop/WashBot_车辆视频测试_20261031_153229`。本ROS包只附最新摘要和PDF；推理运行不依赖该开发电脑目录。

| 项目 | 当前实际值 |
|---|---|
| 源码目录 | `/home/sunrise/ros2_ws/src/washbot_vehicle_detector` |
| 已安装共享文件 | `/home/sunrise/ros2_ws/install/washbot_vehicle_detector/share/washbot_vehicle_detector` |
| 目标环境 | RDK X5 / ARM64，RDK OS 3.4.1，ROS2 Humble，Python 3.10 |
| BPU接口 | BSP提供的 `hobot_dnn.pyeasy_dnn`，libDNN 1.24.5 / HBRT 3.15.55 |
| 模型 | YOLOv5n v7.0，真实通道剪枝，单类vehicle，1,481,702参数 |
| 量化与输入 | INT8权重 / INT16激活，640×640，内部BT.601 video NV12 |
| 模型文件 | `models/vehicle_pruned_int8w_int16a.bin`，6,818,039字节 |
| 默认阈值 | confidence=0.40，NMS=0.45 |

运行端不需要PyTorch、Ultralytics、ONNX Runtime、训练数据或Model Zoo仓库。当前BSP没有hbm_runtime，本包采用已实测的pyeasy_dnn接口；升级BSP/运行库后需要重新验收。

## 2. 最快上手：构建与Python自检

在X5上执行：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select washbot_vehicle_detector
source install/setup.bash
ros2 pkg prefix --share washbot_vehicle_detector
```

在同一终端直接运行以下自检。它使用包内实拍图片，实际调用BPU，一次初始化后检测两张图片：

```bash
python3 - <<'PY'
import json
from pathlib import Path
import cv2
from ament_index_python.packages import get_package_share_directory
from washbot_vehicle_detector.detector import VehicleDetector

share = Path(get_package_share_directory('washbot_vehicle_detector'))
detector = VehicleDetector()
for filename, expected in [('vehicle_oak.png', True), ('no_vehicle_office.jpg', False)]:
    image = cv2.imread(str(share / 'samples' / filename))
    if image is None:
        raise RuntimeError('Cannot read ' + filename)
    result = detector.detect(image)
    print(filename, json.dumps(result, ensure_ascii=False))
    print('timings_ms:', detector.last_timings_ms)
    assert result['present'] is expected, (filename, result)
print('BPU Python API self-check passed')
PY
```

两个样本的预期分别是有车、无车。这个小自检只验证调用链路，不代表模型已适应其他车辆和工位。运行模型的进程必须使用上述X5系统Python环境；开发电脑没有BPU运行库时会报错，不会自动切换为CPU推理。

每个新终端都需要source ROS2和本工作空间。源码修改后重新构建；默认非symlink安装时，运行的是install中的拷贝。

## 3. Python API：已有图像的程序直接导入

最小接入代码：

```python
from washbot_vehicle_detector.detector import VehicleDetector

# 放到程序/节点的初始化中，只创建一次。
detector = VehicleDetector(confidence_threshold=0.40, nms_threshold=0.45)

# image为OpenCV BGR图像。
result = detector.detect(image)
if result['present']:
    for item in result['detections']:
        print(item['bbox'], item['score'], item['class_name'])
```

输入必须是非空 `numpy.ndarray`，dtype=`uint8`，形状为 `(height, width, 3)`，通道顺序BGR。调用者传原图即可，包内完成resize/letterbox、NV12转换、解码/NMS和坐标还原；不要先归一化或改成RGB/NV12再交给detect。

成功返回的类型固定：

```python
{
    'present': True,
    'detections': [
        {
            'bbox': [x1, y1, x2, y2],  # 原图浮点像素xyxy，非归一化坐标
            'score': score,           # float，范围0..1
            'class_name': 'vehicle'
        }
    ]
}
```

成功但未检出：`{'present': False, 'detections': []}`。原图框满足 `0 <= x1 < x2 <= width`、`0 <= y1 < y2 <= height`，类别只会是vehicle。`score`为objectness与类别概率的乘积，不是经过现场标定的可靠性概率。

初始化、校验、图像格式或推理失败会抛异常。调用方应将异常保留为“结果不可用”，不能在except中返回present=false：

```python
try:
    result = detector.detect(image)
except Exception as error:
    result = None  # 不可用，与成功的无车结果区分
    logger.error('Vehicle detection unavailable: %s', error)
```

`last_timings_ms`保存上一次成功调用的preprocess、bpu_runtime_call、postprocess、end_to_end耗时，单位毫秒。构造器内部设OpenCV线程数为1，这会影响同一进程中的OpenCV。共享一个detector的调用由锁串行处理；需要严格配对结果和耗时时也应由调用者串行读取。

## 4. ROS2服务：推荐给其他决策节点

让检测节点常驻，其他程序只请求服务，可以复用同一个已加载模型。订阅相机只更新最新帧，默认不连续推理。

| 接口 | 类型 | 内容 |
|---|---|---|
| 输入 `/washbot/camera/color/image_raw` | `sensor_msgs/msg/Image` | 默认相机Topic，订阅best effort、depth=1 |
| 服务 `/vehicle/detect` | `std_srvs/srv/Trigger` | 空请求；success表示本次检测是否成功执行，message是结果或错误JSON |
| 输出 `/vehicle/detected` | `std_msgs/msg/Bool` | 每次成功检测发布一次present；失败时不发布 |
| 输出 `/vehicle/result` | `std_msgs/msg/String` | 成功时发布结果JSON，额外含image_header和timings_ms |

**必须先检查response.success，再读取message中的present。** `success=True`不等于有车；`success=False`不等于无车。

| 状态 | success | message示例 | Bool |
|---|---|---|---|
| 检出车辆 | true | `{"present": true, "detections": [...]}` | true |
| 成功但未检出 | true | `{"present": false, "detections": []}` | false |
| 尚未收到图像 | false | `{"error": "no_image", "detail": "..."}` | 不发布 |
| 缓存过期 | false | `{"error": "stale_image", "detail": "..."}` | 不发布 |
| 图像转换/推理异常 | false | `{"error": "inference_failed", "detail": "..."}` | 不发布 |
| 模型初始化失败 | 服务不会创建 | 节点FATAL并非零退出 | 不发布 |

缓存默认5秒过期，按本节点收到图像的单调时钟时间计算，不是按图像header时间戳。服务没有图片参数，检测的是已缓存的最新一帧；程序已经持有自己的BGR图像时可直接用Python API。

结果Topic是volatile、非锁存消息，接手人应在触发服务前订阅。失败不会清除先前发布的Bool，消费者应以本次服务状态为准，不能把旧Bool当作新结果。header/frame_id只沿用图像元信息，检测框始终是二维图像像素，不提供TF/机器人坐标。

## 5. 三个终端完成图片回放调用

当前相机未接回。以下用包内存档实拍图复现，保持机器人静止，不需要启动新相机驱动。

终端A，启动按需检测节点：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch washbot_vehicle_detector vehicle_detector.launch.py
```

终端B，每秒发布一次实拍图，检测本身仍由服务触发：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 install/washbot_vehicle_detector/share/washbot_vehicle_detector/scripts/replay_image.py \
  install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/vehicle_oak.png
```

终端C，回放启动约2秒后触发：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /vehicle/detect std_srvs/srv/Trigger '{}'
```

预期success=true，message里的present=true并带框。将终端B的回放图片改成同目录 `no_vehicle_office.jpg`，应返回success=true、present=false。没有回放或相机时，no_image/stale_image属于预期错误，不能写成识别正常但无车。

如需观察Bool，可在另一个已source环境的终端、触发服务前运行：

```bash
ros2 topic echo /vehicle/detected std_msgs/msg/Bool
```

如需完整结果与图像header，另选一个终端运行：

```bash
ros2 topic echo /vehicle/result std_msgs/msg/String --full-length
```

用Ctrl-C退出节点和回放程序。正常停止回放后等待超过5秒，后续请求应返回stale_image。

## 6. 其他ROS2程序如何调用

下面是独立Python客户端，可在检测节点和相机/回放运行时直接执行。它把服务错误抛出，不伪装成无车：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 - <<'PY'
import json
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

rclpy.init()
node = Node('handover_vehicle_client')
client = node.create_client(Trigger, '/vehicle/detect')
try:
    if not client.wait_for_service(timeout_sec=10.0):
        raise TimeoutError('Vehicle detector service unavailable')
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        raise TimeoutError('Vehicle detector response timed out')
    response = future.result()
    if response is None or not response.success:
        raise RuntimeError(response.message if response else 'No response')
    result = json.loads(response.message)
    print(json.dumps(result, ensure_ascii=False))
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

已在spin的现有节点内应复用自身Node和executor，通过 `self.create_client(Trigger, '/vehicle/detect')`、`call_async()`及 `future.add_done_callback(...)` 接入；不要复制上面独立程序的rclpy.init，也不要在单线程回调中同步等待同一个executor的响应。错误分支把本次结果标为不可用，再由决策层处理。按需发起请求，避免高频轮询或堆积并发请求。

消费方package.xml按自身使用方式声明依赖。例如直接导入API/launch本包时添加：

```xml
<exec_depend>washbot_vehicle_detector</exec_depend>
```

ROS2 Python服务客户端还需要其自己的rclpy、std_srvs依赖；订阅Bool/String时需要std_msgs。本次没有修改任何消费方软件包。

## 7. 参数与相机接入

| 参数 | Python默认 / ROS默认 | 说明 |
|---|---|---|
| confidence_threshold | 0.40 / 0.40 | 有限数，0<值<1；调低会增加误检，不代表修复精度 |
| nms_threshold | 0.45 / 0.45 | IoU NMS阈值，0<值<1 |
| input_size | 从模型元数据读取640 / 640 | 当前BIN只支持640，不能仅改成320/416 |
| model_path | None / 空字符串 | 默认从ament share/models及model_info.json解析，非临时绝对路径 |
| image_topic | 不适用 / `/washbot/camera/color/image_raw` | 来自既有WashBot配置审计；接相机时核实真实Topic |
| max_image_age_seconds | 不适用 / 5.0 | 缓存接收年龄上限，必须>0 |

相机接回后先用 `ros2 topic list -t` 和 `ros2 topic info /washbot/camera/color/image_raw` 检查实际发布情况，再复用原有图像节点。若Topic不同，通过launch的 `image_topic:=实际Topic` 覆盖；不要另写相机驱动。

配置文件为 `config/detector.yaml`。当前launch仅声明config、image_topic两个参数。image_topic的launch参数优先于YAML；其他检测参数从YAML或ros2 run的ROS参数传入，例如：

```bash
ros2 run washbot_vehicle_detector vehicle_detector --ros-args \
  -p confidence_threshold:=0.40 -p nms_threshold:=0.45 \
  -p image_topic:=/washbot/camera/color/image_raw
```

参数在初始化时读取；当前没有动态更新detector的参数回调。修改参数后应重启节点，不能以ros2 param set返回成功认定运行中的阈值已经改变。`ros2 launch ... confidence_threshold:=...`不是当前launch的有效配置方式。

替换模型时必须同时提供匹配的model_info.json，保留单类三尺度18通道输出、anchor/stride契约及X5兼容性。构造器校验BIN SHA256，不要只覆盖BIN或只改类名。源码models中的有效文件为：

```text
vehicle_pruned_int8w_int16a.bin
model_info.json
vehicle_pruned.onnx
```

最终BIN SHA256：

```text
ad0d72dccc5bea80611afc4aa727f1767c4ba0b5f20a1ac47cdf820c136d1a55
```

## 8. 测试、性能与维护入口

原有数值测试实际执行6项通过；真实BPU/ROS2回放记录位于evidence。需要重新检查时：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select washbot_vehicle_detector --python-testing pytest
colcon test-result --verbose
```

完整生命周期回放验收会自动启动/停止自己的节点，使用隔离domain，和上面手动运行的默认domain分开：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=166 python3 \
  install/washbot_vehicle_detector/share/washbot_vehicle_detector/tools/ros2_acceptance.py \
  --positive install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/vehicle_oak.png \
  --negative install/washbot_vehicle_detector/share/washbot_vehicle_detector/samples/no_vehicle_office.jpg \
  --output /tmp/washbot_vehicle_handover_acceptance.json
```

该脚本验证接口与两张已知图片，可能PASS；它不验证最新视频中的漏检问题。不要把接口验收通过当成精度验收通过。

性能参考：先前1000次重复静态图检测平均端到端33.46ms、P95 35.48ms；本次两段视频detect平均35.27/45.97ms，包含预处理、BPU runtime、后处理，不含视频解码。含解码/记录的离线处理速度分别16.44/9.30FPS。模型初始化约0.5秒；输入尺寸、解码和系统负载会改变实测。Python推理进程约98MiB、ROS节点约149MiB为先前测试环境参考，不是内存上限。5000次连续调用未观察到持续RSS增长。

| 文件/目录 | 接手人用途 |
|---|---|
| `washbot_vehicle_detector/detector.py` | Python公开入口 |
| `inference.py`、`preprocessing.py`、`postprocessing.py` | BPU绑定、预处理及框解码；修改后需重新验收 |
| `washbot_vehicle_detector/node.py` | ROS2缓存、服务和结果发布 |
| `config/`、`launch/` | 参数及节点启动 |
| `models/model_info.json` | 模型版本、SHA、量化与张量契约 |
| `evidence/`、`DEPLOYMENT_REPORT.md` | 原始运行证据及限制 |
| `evidence/video_test_20261031/` | 最新视频摘要和PDF报告 |
| `tools/REPRODUCTION.md` | x86训练、结构剪枝、导出和编译复现 |
| `MANIFEST.sha256` | 当前源码/模型文件完整性清单 |

查阅已安装交接文档：

```bash
washbot_share=$(ros2 pkg prefix --share washbot_vehicle_detector)
cat "$washbot_share/HANDOVER.md"
```

完整复制本源码目录可在兼容X5上重新构建，不需要联网下载模型。根分区若出现EROFS、EXT4异常或I/O错误，停止板端写入，交由设备维护处理；不要自行强制重挂载或修复。板端运行不需要安装训练框架，也不要为调用本包升级系统Python或BSP。

## 9. 常见故障速查

| 现象 | 优先检查 |
|---|---|
| 找不到washbot_vehicle_detector | 是否构建成功，并在当前终端source install/setup.bash |
| 找不到hobot_dnn/BPU加载失败 | 是否在匹配的X5 BSP系统Python中运行，检查节点FATAL和模型SHA |
| 服务一直不存在 | 模型初始化是否失败、节点是否启动、客户端与服务端ROS_DOMAIN_ID是否一致 |
| no_image | 输入Topic是否真实存在、类型是否为Image、发布端/节点是否在同一domain |
| stale_image | 相机/回放是否停止，缓存是否已超过5秒；不是正常无车 |
| inference_failed | 查看detail和节点日志，检查图像编码；作为结果不可用处理 |
| 订阅不到Bool | 是否在触发前订阅，服务是否成功；默认不会持续发布或锁存历史值 |
| 明明有车却present=false | 最新视频已证实有严重漏检，需要改进数据/模型；不能仅凭该输出判断无车 |
| 改参数后结果没变 | 初始化时读取，重启节点；launch只支持已声明的参数入口 |

