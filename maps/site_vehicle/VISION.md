# 车辆视觉检测与工位关联

本模块运行随仓库交付的 `washbot_vehicle_detector/models/vehicle_pruned.onnx`，复用该包的 letterbox、YOLOv5 三头解码和 NMS。网络标签为 `vehicle`，公开测试集将 car、bus、truck 合并为这个标签。FP32 模型的 SHA256 为 `d13a98177a7efaba17641afa7bb27d559057556a5cca6952ca92e6c190f6343a`。XPS 使用 ONNX Runtime CPU，菜单 6 的实机接口使用已交付的 BPU 量化模型。各自的测量值随运行平台和输入预处理保存。

## 运行与复现

从工作树根目录执行。XPS 上已存在项目隔离的推理环境。

```bash
vision_python=../washbot_vehicle_detector_delivery/.venv/bin/python
vision_out=site_runs/20261124_site_v1/vehicle/vision
"$vision_python" -m maps.site_vehicle.vision --out "$vision_out"
"$vision_python" -m maps.site_vehicle.vision --out "$vision_out" --image ../washbot_vehicle_detector_delivery/datasets/site/rgb_0001_20260927_154027_907246.png
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q maps/site_vehicle/test_vision.py src/washbot_debug_control/test/test_dual_bay.py::test_thirty_seconds_requires_fresh_distinct_geometric_track src/washbot_debug_control/test/test_dual_bay.py::test_confirmation_resets_on_each_invalid_observation
```

新 Ubuntu 22.04 工作树可用 Python 3.10 建立本地 CPU 环境。完整视频验证需要 `ffprobe`，Ubuntu 包名为 `ffmpeg`。已装 ROS Python 的服务器可直接使用系统 pytest 运行菜单 6 契约。独立新环境可设置 `WASHBOT_TEST_PYTHON=$vision_python`。系统 Python 3.8 的类型标注支持不足以加载原菜单 6 完整测试模块。

```bash
/usr/bin/python3 -m venv .venv-vehicle
vision_python="$PWD/.venv-vehicle/bin/python"
"$vision_python" -m pip install numpy==1.24.4 opencv-python-headless==4.10.0.84 onnxruntime==1.19.2 PyYAML==6.0.2 pytest==7.4.4
export WASHBOT_TEST_PYTHON="$vision_python"
vision_out=site_runs/20261124_site_v1/vehicle/vision
"$vision_python" -m maps.site_vehicle.vision --help
"$vision_python" -m maps.site_vehicle.vision --out "$vision_out" --download-public
```

`--download-public` 仅在本地缺少公开测试图时，从仓库既有清单获取对应 COCO JPEG，并检查每张 SHA256。任何文件校验失败都会记录为 FAIL。其他组缺少私有输入时分别标记 BLOCKED。单帧模式可直接使用有权访问的图片。XPS 以外的机器按下表配置相应数据目录。

| 参数 | 输入与来源 |
|---|---|
| `--public-images` | 历史检测器交付目录 `datasets/coco_vehicle/images/test`，拆分、原始标注、URL 和 SHA256 见 `src/washbot_vehicle_detector/evidence/data/public_manifest.json` |
| `--site-images` | 历史项目的 `datasets/site`。仅读取 `site_training_manifest.json` 中列出的四张同一车辆、同一场景的留出图 |
| `--video-dir` | 历史授权原片所在目录。XPS 自动从同级工程 `video_test_current.json` 读取。其他机器放入 `01_原始洗车视频.mp4` 与 `04_原始雨天停车视频.mp4`，二者的固定校验值位于 `src/washbot_vehicle_detector/evidence/video_test_20261031/summary.json`。两个镜头分别评估 |
| `--archive-vision` | 上一阶段由本场 RTAB-Map 生成的 `site_runs/20261124_site_v1/vision`。含 RGB、已注册深度、相机参数、优化位姿和 `frames.json` |

## Python 接口

```python
import cv2
from maps.site_vehicle.vision import OnnxVehicleDetector

model = OnnxVehicleDetector(threads=2)
image = cv2.imread("../washbot_vehicle_detector_delivery/datasets/site/rgb_0001_20260927_154027_907246.png")
prediction = model.detect(image)
print(prediction["detections"])
```

输入为原图的 uint8 BGR 数组。输出的 `bbox = [x_min, y_min, x_max, y_max]` 采用原图浮点像素，左上原点，向右为 x 正、向下为 y 正。`score` 为模型 objectness 与单类概率的乘积。`raw_peak_score` 保留三个原始头的最高分，即使所有候选都低于输出门槛。`forward_ms` 仅覆盖 ONNX 调用。`total_ms` 覆盖单帧预处理、前向推理、解码和分数审计。

取得同一采集时间的已注册深度、标定和定位后，按以下接口关联工位。

```python
from washbot_mapping.semantic_bays import load_confirmed_bays
from maps.site_vehicle.vision import associate_bays

bays = load_confirmed_bays("site_runs/20261124_site_v1/review/bays.yaml",
                          "maps/real_world/20261124_site_v1/occupancy/map.yaml")
assignments = associate_bays(
    prediction["detections"], image_shape=image.shape, depth=registered_depth,
    intrinsics=K, base_from_optical=base_from_optical, map_from_optical=map_from_optical,
    bays=bays, stamp_ns=acquisition_stamp_ns)
```

`registered_depth` 的像素必须与推理 RGB 对齐，格式为 uint16 毫米或 float32 米的光轴 Z 深度。变换为刚体 4×4 矩阵，平移单位为米。矩阵作用于相机光学坐标（右、下、前），目标分别为 `base_footprint` 和 `map`。输入工位读取器强制检查现场确认状态和地图校验值。复用菜单 6 的匹配方法，在检测框内每三像素抽样，保留深度 0.3～7.0 m 和底盘坐标系高度 0.15～2.5 m 之间的样本，至少需要 30 个，按可见点 XY 中位数唯一落入的多边形关联。返回 `bay_id`、`support_median_map_m`、`support_point_count`、原始置信度、时间戳和 `association`。支持点的中位数只描述视线可见的表面。缺位姿、深度不足、多工位重叠或落在工位外时，返回未分配和原因。单帧漏检也不足以判定工位清空。

`make_confirmation()` 直接加载菜单 6 配置并返回原 `VehicleConfirmation`。输入观察必须有真实的唯一车辆轨迹、采集时间戳、地图位置与角度。本轮真实视觉材料缺少可与同车雷达同时关联的这些数据。上述函数与独立雷达识别可分别调用，后续应使用同一时刻、同一现场工位的观察建立对应关系。

## XPS 实测

2026-11-26，CPU 使用 2 个推理线程、1 个 OpenCV 线程，未使用在线模型 API。同一输入连续跑两遍，五个数据组逐帧 SHA256、框坐标和原始分数的摘要全部一致。第二轮 1,233 帧总墙钟 37.08 s，单帧端到端中位 25.36 ms，P95 26.93 ms，主进程峰值 RSS 462.7 MiB。网络执行耗时另存于每帧结果。

| 真实输入 | 候选门槛 0.40 | 业务门槛 0.90 |
|---|---|---|
| COCO 留出 50 正、50 负 | TP 36、FP 4、TN 46、FN 14，图像级召回 72% | TP 9、FP 0、TN 50、FN 41，图像级召回 18% |
| OAK-D 同车留出 4 张 | 四张最高分依次 0.8255、0.5125、0.6618、0.8518 | 0/4 |
| 本场 RTAB 空场 328 帧，其中 122 帧有优化位姿 | 节点 233 的画面为地坪、排水格栅和地面线缆，模型对近整幅图给出 0.5032，构成一次误报 | 0/328 |
| Skinny Tie Media 洗车原片 8.383 s | 16/201 帧 | 3/201 帧，最高 0.9834，连续达标首末帧相差 0.0834 s |
| Nelson Axigoth 雨天停车原片 20.020 s | 74/600 帧 | 0/600 帧，最高 0.7879 |

项目已有的八项菜单 6 时序契约测试通过，包括低分、过期、重帧、身份改变、车辆移动和断流。新增三项测试覆盖 RGB-D 工位关联、计量单位、异常输入及原配置读取。真实业务要求置信度 ≥0.90、同一静止车辆连续 ≥30 s。正例原片各自少于 30 s，且缺少本场工位坐标，有车且地图已绑定的真实持续确认状态为 **BLOCKED**。雷达观测与上述真实图像缺少同步同车身份，现场多传感器融合为 **NOT TESTED**。现场人工确认文件在本次视觉验收时为 `pending`。

## 证据文件

根目录为 `site_runs/20261124_site_v1/vehicle/vision/`。完整运行写入 `result.json`，含 `model`、`gallery`、`metrics`、`confirmation`、`fusion`、`resources` 和重复运行摘要。`gallery[].image` 是以此目录为基准的 JPEG 相对路径。`records/*.json` 按帧保存原图 SHA256 或视频校验值与 PTS、检测框、未经门槛截断的原始最高分、检测置信度和耗时。菜单 6 契约日志为 `menu6_contract.log`。单图运行独立写入 `images/<原图SHA256>.json`。图像和可再生逐帧结果只存于本地。

公开原片来源分别为 [洗车现场](https://www.pexels.com/video/man-doing-a-car-wash-4849141/) 和 [雨天停车场](https://www.pexels.com/video/a-white-car-parked-in-a-parking-lot-while-raining-5652726/)。
