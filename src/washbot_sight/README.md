> **大数据不在本包内**：测试集 / 评测结果 / 历史 tar 见 `/home/sunrise/washbot_sight_external/`（说明：`DATA_PATHS.md`）。

# Washbot Sight — OAK-D + SegFormer-B2（RDK X5 BPU）

**当前生产模型：merged8 SegFormer-B2 @640×640 FP32 ONNX（原模型）。**

- 默认后端：**CPU FP32** `models/b2_6.onnx`（与训练 best.pt 对齐，`max_abs_diff≈5e-6`）
- 输入：**640×640** stretch；ImageNet mean/std
- 输出：logits **`[1, 8, 640, 640]`**
- 板端 A55 约 **0.07–0.08 FPS**（~13 s/帧）；质量远好于 BPU 量化
- BPU 量化版仍保留：`models/bpu/merged8_b2_6_640_bayese_v2.bin`，需显式 `--backend bpu`（约 1.4 FPS，类别会塌）
- 启动：`./run.sh --headless`（自动用 `~/.venvs/washbot_sight`）

---

# （历史）SegFormer-B2 说明

OAK-D Lite 只负责采集 RGB；旧路径 SegFormer-B2（`models/best2.onnx`）在上位机用 ONNX Runtime 做车辆部件语义分割，并弹出实时 UI。

## 目录

```text
washbot_sight/
  run.py                 # 主程序
  run.sh                 # 快捷启动
  config.json            # 模型 / 类别 / 输入尺寸
  requirements.txt       # Python 依赖
  models/
    best2.onnx           # SegFormer-B2（约 105MB）
  README.md              # 本说明
```

## 环境需求

### 硬件

| 项目 | 要求 |
|------|------|
| 相机 | OAK-D Lite，建议 USB3 口 |
| 主机 | x86_64 Linux（已在 Ubuntu 类系统验证） |
| 显示 | 需要桌面/`DISPLAY`（弹窗）；无显示器可用 `--headless` |
| GPU | 可选。CPU 可跑但 B2 较慢；有 NVIDIA 建议装 GPU 版 Runtime |

### 系统软件

- Python **3.10+**（推荐 3.10，与现网一致）
- Conda 或系统 Python 均可（推荐 conda 独立环境）
- 常见系统库：

```bash
sudo apt update
sudo apt install -y libusb-1.0-0 libgtk-3-0
```

有 NVIDIA GPU 时：安装匹配的驱动（及 CUDA，按 `onnxruntime-gpu` 版本要求）。

### Python 依赖

见 `requirements.txt`：

| 包 | 用途 |
|----|------|
| `depthai` | OAK 取流（不上板跑 NN） |
| `opencv-python` | 实时窗口（**不要**装 `opencv-python-headless`） |
| `numpy` | 数组运算 |
| `onnxruntime` | CPU 推理 |

GPU 加速时：

```bash
pip uninstall -y onnxruntime
pip install onnxruntime-gpu
```

## 安装（新设备）

```bash
# 1. 创建环境
conda create -n wash python=3.10 -y
conda activate wash

# 2. 进入本包并安装依赖
cd /path/to/washbot_sight
pip install -r requirements.txt

# 3. 确认相机
lsusb | grep -iE 'movidius|luxonis'

# 4. 自检
python -c "import depthai,cv2,onnxruntime as ort; print(depthai.__version__, cv2.__version__, ort.get_available_providers())"
```

## 运行

```bash
conda activate wash
cd /path/to/washbot_sight
python run.py
# 或
./run.sh
```

若存在 `~/.venvs/washbot_sight`，`run.sh` 会自动使用该虚拟环境；也可通过
`WASHBOT_SIGHT_PYTHON=/path/to/python` 指定解释器。

作为 ROS 2 工作空间包构建和运行：

```bash
cd ~/ros2_ws
colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_sight --symlink-install
source install_v2/setup.bash
ros2 run washbot_sight washbot_sight --headless
```

常用参数：

```bash
python run.py --headless          # 无 GUI，终端打印占比
python run.py --cpu               # 强制 CPU
python run.py --save out.jpg      # 保存一帧后退出
python run.py --config config.json
python run.py --model models/best2.onnx
```

窗口操作：`q` 退出，`s` 保存截图。

## 模型说明

模型二进制不随普通 Git 克隆分发：ONNX 文件超过 GitHub 单文件 100 MB 限制，
BPU 文件与标定数据属于部署/生成产物。请按 `models/README.md` 放置本地模型，
并使用 `models/SHA256SUMS` 校验。转换脚本和运行源码仍纳入仓库。

- 骨干：`nvidia/mit-b2`（SegFormer-B2）
- 输入：`pixel_values`，`[1,3,640,640]`，ImageNet mean/std
- 输出：`logits`，`[1,14,640,640]`，上位机 `argmax` 得类别图
- 14 类：`background` + 车身/牌照/轮毂/各门窗等（见 `config.json` → `labels`）

## 故障排查

| 现象 | 处理 |
|------|------|
| `No available devices` | 检查 USB、线材、`lsusb`；避免被其他进程占用 |
| `imshow` / GUI 报错 | 安装 `opencv-python`（非 headless）；确认有 `DISPLAY` |
| 极慢 | 安装 `onnxruntime-gpu`，或降低 `config.json` 里 `fps` |
| 类别全错 / 糊成一片 | 确认用的是 `best2.onnx` 且 `backend` 为 `segformer` |
| 权限 / USB | 将用户加入 `plugdev`，或按 Luxonis 文档配置 udev |

## 许可注意

本包程序用于洗车视觉联调。`best2.onnx` 与训练数据的许可以实际训练工程为准。
