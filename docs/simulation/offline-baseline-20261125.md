# 2026-11-25 实机场地离线仿真基线

本版本交付 RDK X5 的现场代码、采集时的 TF、建图参数、地图及离线回放所需资产。建图会话在北京时间 11 月 24 日 18:08:33–18:12:33 成功保存。采集时的 HEAD 为 `189c2b0`，其工作树含现场修改。11 月 25 日归档的源码为 `8da22117b82af4f93202a0e9b4f8a9c116b3cacc`，原地图固定于 `82e1be7ba64f88253cb3deb716bd74180308a972`。采集与归档时的五组静态 TF 和四份建图配置已对照一致。

RDK 在本轮研发中未连接 MCU。实体通信、停车反馈、实机运动和喷枪作业均未验收。模拟 MCU 与真实 MCU 的结果分别记账。配置文件 `config/field/manual_p6.yaml` 保存实机值，网页续约 200 ms、输入有效期 2,000 ms、断线 20 s、反馈超时 0.5 s、停车等待 2 s。该输入有效期属于主机端，不是下位机运动租期。期望以旧 Bash 数字模式启动的测试与现行六项菜单是不同的契约。

## 在另一台 Linux 电脑获取

使用有私库权限的 GitHub 账号。需要 Git、Git LFS、GitHub CLI、gzip 和 sha256sum。在空目录执行以下 Bash 命令。GitHub 备份分支中的两卷可无损还原原始 RTAB 数据库。数据库含现场 RGB，仅在获准的设备上保存。

```bash
set -euo pipefail
umask 077
gh auth status -h github.com || gh auth login -h github.com -p https --web
gh auth setup-git -h github.com
tag=washbot-offline-sim-20261125
GIT_LFS_SKIP_SMUDGE=1 git clone --single-branch --branch "$tag" \
  https://github.com/Aatrox114/washbot_ros2.git washbot_ros2
cd washbot_ros2
git lfs install --local
git lfs pull
git lfs fsck
lidar=34300099fadfc772965962dec837bf436706188f
git init -q src/sllidar_ros2
git -C src/sllidar_ros2 fetch --depth=1 https://github.com/Slamtec/sllidar_ros2.git "$lidar"
git -C src/sllidar_ros2 checkout --detach FETCH_HEAD
test "$(git -C src/sllidar_ros2 rev-parse HEAD)" = "$lidar"
site=maps/real_world/20261124_site_v1
(cd "$site" && sha256sum --strict -c SHA256SUMS)
data=f57efb07b7d6c3de201c13701296951f187215fd
git fetch --no-tags --depth=1 origin "$data"
test "$(git rev-parse FETCH_HEAD)" = "$data"
out=$(mktemp -d "$PWD/../washbot-rtab-XXXXXXXX")
for f in SHA256SUMS rtab_test.db.gz.part-00 rtab_test.db.gz.part-01; do
  git show "$data:$f" > "$out/$f"
done
(cd "$out" && sha256sum --strict -c SHA256SUMS)
cat "$out"/rtab_test.db.gz.part-{00,01} | gzip -dc > "$out/rtab_test.db"
(cd "$out" && echo '2ffa239c66b27450e5e091e67dc9f308b3fa0749599541e3d8e677b971d19350  rtab_test.db' | sha256sum -c -)
printf '%s\n' "$PWD/$site/occupancy/map.yaml" "$PWD/$site/calibration/washbot_navigation.urdf" "$out/rtab_test.db"
```

Nav2 加载 `occupancy/map.yaml`，静态 TF 使用同一地图目录的 `calibration/washbot_navigation.urdf`，参数见 `parameters/`。在安装了 ROS 2 Humble 和 Nav2 Map Server 的仿真电脑上运行以下命令，可在回环域内检查发布的 33,901 个单元。场地覆盖面积约 29.64 m²，缺少实测 HOME 和场地边界。[地图及坐标说明](../../maps/real_world/20261124_site_v1/README.md)

```bash
source /opt/ros/humble/setup.bash
python3 maps/verify_nav2.py maps/real_world/20261124_site_v1
```

## 回归边界

离线基线的验收包括干净检出、实际 LFS 模型、外部雷达版本、全量地图校验、原始数据库恢复、Nav2 全栅格读取和隔离构建。控制与其他 ROS 包的全量回归独立记录原始结果。输入过期叠加方向切换时，测试与现场实现对主机 STOP 意图数量的期望不同。固件交接记录将重复与重叠 STOP 的具体受理留给后续确认。保留了相关断言、控制代码和阈值。

旧的 597 文件冻结清单还被菜单 4 的点云导出等流程用来核验实际工具，因此保留原始哈希。与检查点的源码差异不能代替当前仿真数据和运行入口的验证。两份未编译的补丁备份和仅验证已移除 Bash 数字入口的测试可从原现场提交检索。P6 引用的共用编解码器、几何、感知、导航和独立回环工具保留。
