# 从现场栅格推测工位

在仓库根目录运行。输入为归档地图和已有双工位配置。结果可脱离 ROS 和 Gazebo 供地图网页读取。运行依赖 Ubuntu 的 Python 3、NumPy、PyYAML 和 OpenCV。

```bash
site=maps/real_world/20261124_site_v1
out=site_runs/20261124_site_v1/geometry
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m maps.site_geometry.generate --site "$site" --out "$out"
/usr/bin/python3 -m unittest -v maps.site_geometry.test_geometry
```

`candidates.json` 记录地图 PGM 与 YAML 的校验、工位角点、几何量、评分分量、覆盖和未知、拟合边与观测限制。`overlay.png` 在原图 4 倍最近邻放大的坐标系中绘出橙色拟合边和青色候选。`resource.json` 记录 Linux 进程资源，便于独立复核。

## 从已有几何模块到局部候选

1. 将占据格中心变换到 `map`，复用 `washbot_decision.workbay_geometry.detect_workbay` 的 RANSAC、线段分割和合并。聚合格子已失去逐点扫描来源，所有格采用一个观测 ID。保留原探测器的验收标志和原因。
2. 在该探测器的线段中寻找方向相近、投影区间有交叠的相对长边。沿用 `GeometryConfig` 的最小长度、宽度、角度容差。在每对测得边之间搜索矩形。长轴跟随无向平均切线。备选长度来自较长投影区间、平均投影长度和双工位尺寸先验。宽度来自观测间距、向内一到两格及宽度先验，各检查两端对齐和居中。
3. 已观测自由地面须覆盖矩形半数以上。各分量使用 0 到 1 的无量纲评分，等权几何均值能避免宽度先验掩盖完全缺失的观测依据。指标用于候选排序，现场精度有待人工标注评价。

| 分量 | 计算依据 |
|---|---|
| `size_fit` | 分别计算长和宽与 `dual_bay.yaml` 先验的较小值/较大值，再相乘 |
| `axis_agreement` | 两条观测长边单位切线点积的绝对值 |
| `observed_free` | 自由区域与矩形的交叠面积/矩形面积，图幅外计未知 |
| `obstacle_agreement` | `exp(-occupied_ratio × width / resolution)`，以一条沿长边、宽一格的占据带面积归一化 |
| `side_support` | 沿两条侧边按分辨率取样，计算在已有线段合并容差内遇到占据的比例，选两边中较低值 |
| `end_approach` | 在两端外侧一个参考底盘半径处跨宽度取样，用至占据、未知和图外的距离估计有底盘净空的比例，选较高一端 |

各线对保留最高分方案。两工位联合排序要求主方向在既有平行容差内，且交叠面积至多相当于沿较短工位长边的一格条带。实际数量为零至二。上述先验、净空和阈值只作用于离线候选排序。正式工位及车辆方向均需另外确定。

## 现场地图结果

现场栅格有 577 个占据单元。相同归档输入稳定拟合出 6.04、5.33、2.83 m 三段，前两段构成一对平行长边。旧版 U 形探测器返回 `insufficient_observations`，其报告保留在 `detector.diagnostics`。对这组 U 形边界实际调用既有 `dual_bay_core.bay_layout`，它以有效范围约 6.08 × 2.91 m 报告 `two_bays_do_not_fit`。因此离线结果单独输出待审核多边形。

本次选择 `bay_01`，面积 15.99 m²、中心约 (1.407, 0.585) m、长宽 6.000 × 2.665 m、长轴 10.25°。自由/占据/未知的面积占比分别为 99.8824%、0.0256%、0.0921%，另有 0% 在图幅外。未知计入面积分母。候选覆盖统计使用倾斜多边形与每格的实际交面积。图幅西侧的扇形自由观测缺少第二组可辨识平行边。地面标线的内缩距离、开放端位置和工位实际数量需要结合实拍图像及现场判断。

## 地图编辑器接口

`OccupancyMap.load(yaml_path)` 保留 PGM 行序和 Nav2 三值分类。`pixel_to_map(uv)` 和 `map_to_pixel(xy)` 接受一对坐标或一批坐标，整数 (u,v) 为像元中心。左上外角为 (−0.5,−0.5)，同范围放大 S 倍的像元中心按 `(uv + 0.5) / S − 0.5` 映回 PGM。转换包含 YAML 原点 yaw。图层在网页平移、缩放时使用相同的投影。

`coverage(corners_m)` 支持周界顺序给出的简单四边形，精确积分斜边切过的格子，图外面积包含在 `unknown_ratio` 中并单列 `outside_map_ratio`。`quad_metrics` 计算面积形心、真实面积、对边平均长度和模 π 长轴。`polygon_iou` 按两四边形交并面积比较角点修改。每个候选以 `status: pending` 进入网页，由人工操作生成后续模块可读取的确认记录。
