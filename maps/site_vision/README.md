# 从归档 RGB-D 生成局部地面正射与观测索引

在服务器仓库根目录执行。依赖 ROS Humble 提供的 RTAB-Map Core 和 `rtabmap_python`、SQLite3 开发库、CMake、C++17、OpenCV、NumPy、SciPy 和 PyYAML。使用系统 Python。图像处理和质量检查均可在没有 Gazebo、ROS 节点或模型服务的情况下运行。

```bash
source /opt/ros/humble/setup.bash
site=maps/real_world/20261124_site_v1
db=../washbot_real_data/rtab_test.db
out=site_runs/20261124_site_v1/vision
/usr/bin/python3 maps/site_vision/orthomosaic.py --site "$site" --db "$db" --out "$out"
/usr/bin/python3 -m unittest discover -s maps/site_vision -p 'test_*.py' -v
/usr/bin/python3 maps/site_vision/verify.py --site "$site" --db "$db" --out "$out" --repeat
```

## 解码、坐标和关联

程序首先对比 `metadata.yaml` 的数据库 SHA256。SQLite 以只读方式读取压缩流。原库版本为 0.24.2，XPS 的 RTAB-Map Core 0.22.1 可直接使用 `CameraModel::deserialize` 和 `uncompressImage` 解码该库的模型及 DEPTHRVL 毫米深度。RGB 导出保存归档 JPEG 的每一个字节。数据库中的每个 ID、时间戳、地图序号、相机内外参和优化矩阵都与现场归档逐项核对。标定中 R 为单位矩阵，D 为零，图像和注册深度均为 640 × 400。RTAB 的 `Admin.opt_ids`、`Admin.opt_poses` 由官方 `rtabmap_python.compression` 解出。原始 Data 行给出成对 RGB、深度和标定，时间来自同 ID 的 Node.stamp。采集使用 approximate sync，数据库未留每流独立曝光时间，精确的 RGB 与深度时差仍未知。

`frames.json` 包含全部 328 对 RGB 和深度。无优化位姿的 206 帧保留图像和时间戳，`map_from_base` 及 `map_from_optical` 均为 null。正射使用其余 122 帧。每个 4 × 4 齐次矩阵把右侧命名的坐标变换到左侧命名的坐标。光学系 X 向右、Y 向下、Z 向前。单帧变换是 `map_from_base @ base_from_optical`。归档的相机模型已经包含 URDF 光学系转动，可直接进入这项矩阵乘法。

`manifest.json` 保存地图原点、正射图尺寸、分辨率和双向变换。像素按中心编号。整数 (0,0) 为左上首个像元的中心。左下外角为 (−0.5,H−0.5)。默认每个 5 cm 栅格对应 4 × 4 个正射像元，边界与 PGM 一致。当前原点 yaw 为零，横坐标向右增大、纵坐标向上增大。对于整数或小数像素，`map_from_pixel_center @ [u,v,1]` 给出地图平面坐标。

## 地面证据与融合

程序用每帧的有效深度度量图像中的地坪。排除黑边和原始图像底部 23% 内反复出现的近摄机身。均匀抽取深度点，使用确定性 RANSAC 和正交最小二乘拟合地面。假设相机到地面的垂直距离接近归档光心高度，候选法向与竖直夹角在 45° 内。法向残差容许 7 cm 或深度的 3.5% 中较大者，涵盖立体视差量化。房间内其他满足相同条件的斜面可能混入，因此也保留每帧的支持率、残差和遮罩。

直接深度支持的像素需位于相机前方，入射角小于 65° 且符合局部平面。深度为零的像素需在 10 px 内找到颜色相近的直接支持像素，17 × 17 邻域有至少 8 个直接支持，并避开任何有深度、偏离地面的像素邻域。深度可见的遮挡物及大块无支持区域留空。这些条件描述近邻地面纹理证据；现场地物识别仍有误差。

被接受的 RGB 射线与该帧拟合表面求交，然后把点投到地图 XY。这样能保留稀疏视差直接测量，同时用有深度支撑的局部平面抑制量化条带。地图 ROI 不会给无观测的 RGB 填色。每个像元保留最高权重来源。权重综合深度支持、入射角、影像边缘距离和清晰度。次高权重至少达到最高的 75% 且色差每通道不超过 20 时才混合两帧。所有有效观测均进入计数。

## 本次采集的限制

归档 URDF 光心在 `base_footprint` 的高度为 2.03 m，下俯 35°。使用这组采集期外参时，同一地坪的表观平面倾角随相机方位变化，中位约 29.84°，P95 为 34.90°。在地图坐标原点外推单帧表面的截距范围约 −0.80 至 2.09 m。单一 `z=0` 平面无法解释这些深度。正射使用各帧自己的光学测量面，并保留采集外参。该数据不足以判定误差在安装姿态、深度、位姿或同步中所占的比例。

全幅 812 × 668，采样约 1.25 cm/px，有效纹理覆盖 22.695 m²，占全图 26.78%，占已知自由区 39.32%。至少一帧直接深度支持的面积为 17.208 m²。其余有效像元依赖有邻域深度支持的射线。图上可以看到白线、地坪和排水格栅，也能看到格栅重复、阴影与局部错位。相同纹理的 252 个帧对中有 10,989 条双向 SIFT 匹配记录。先用不依赖地图位姿的图像单应性筛选匹配，之后才计算两原帧映射到 `map` 的 XY 间距。中位为 0.174 m，P95 为 0.725 m。SLAM 的绝对精度缺少外部测量。周期性格栅有重复纹理，单个特征位置可能有多种 SIFT 方向。

`quality.consistency.status=keyframes_required`。程序把两格宽的误差（本图 0.10 m）作为使用正射边缘作精细边界依据的判断尺度。工位语义应结合有位姿的原始关键帧、二维地图及现场知识。`verification.json` 同时记录了同一弧形白线处局部接缝的原始像素、各帧 map 坐标及差值，并输出双帧标记图。节点 224 的像素 (209,54) 和节点 238 的像素 (289,30) 分别落在 (3.302, −0.718) m 和 (3.536, −0.800) m，间距 0.248 m；两次图像点选的不确定度约 3 px。这个点用于检查拼接。工位边界由现场人员另行确认。

## 文件接口

| 文件 | 读取方式与用途 |
|---|---|
| `manifest.json` | 地图校验、像元坐标、122 个参与帧、统计及适用性标记。运行耗时与内存位于独立的 `resource.json` |
| `frames.json`、`rgb/`、`depth/` | 按 ID 和时间戳组织的全量图像及标定，深度 PNG 为单通道 uint16，毫米，0 表示缺失 |
| `orthomosaic_raw.png` | 四通道彩色正射，未提升亮度，alpha=0 表示无支持 |
| `orthomosaic.png` | 同一正射的显示版本，固定幂律 1/1.6 提亮 |
| `mask.png`、`counts.png`、`depth_counts.png` | 二值观测掩膜、uint16 总观测帧数、其中的直接深度计数 |
| `quality.png` | Viridis 颜色由多视图观测计数和直接深度占比决定，0 alpha 为未观测 |
| `source_ids.png` | uint16 为权重最大的原始 RTAB 节点 ID。0 为无来源 |
| `masks/NNNN.png`、`footprints/NNNN.png` | 逐帧 RGB 地面支持掩膜，以及对齐 203 × 167 地图的观测比例（0–255） |
| `database-cameras.csv` | 由数据库原始相机模型解出的逐帧内外参，供对照归档 |
| `reprojection_matches.csv`、`reprojection_pairs.json` | 原像素、map 坐标、空间差，及每个匹配帧对的基线、转角和统计 |
| `verification.json`、`landmark_check.png` | 真实内容读回、TF 核对、逐帧来源回查、具体地标和可选二次生成校验 |

原始 RGB、深度、缩略图和正射图只在本地运行目录保存。本阶段模型调用次数为 0。
