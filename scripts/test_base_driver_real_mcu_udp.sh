#!/usr/bin/env bash
set -e

WS="$HOME/ros2_ws"

MCU_IP="192.168.10.5"
MCU_PORT="20001"
MOVE_FLAG=""

DRIVER_PID=""

usage() {
    echo "用法："
    echo "  $0"
    echo "  $0 --move"
    echo "  $0 --ip 192.168.10.5 --port 20001"
    echo "  $0 --ip 192.168.10.5 --port 20001 --move"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --ip)
            MCU_IP="$2"
            shift 2
            ;;
        --port)
            MCU_PORT="$2"
            shift 2
            ;;
        --move)
            MOVE_FLAG="--move"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $1"
            usage
            exit 1
            ;;
    esac
done

cleanup() {
    echo ""
    echo "[CLEANUP] 正在关闭真实下位机 UDP 测试..."

    echo "[CLEANUP] 发送停车指令..."

    timeout 1s ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    -r 10 >/dev/null 2>&1 || true

    if [ -n "$DRIVER_PID" ]; then
        kill "$DRIVER_PID" 2>/dev/null || true
        wait "$DRIVER_PID" 2>/dev/null || true
    fi

    echo "[CLEANUP] 完成"
}

trap cleanup EXIT INT TERM

echo "======================================"
echo "真实下位机 UDP 网口测试"
echo "下位机 IP: $MCU_IP"
echo "下位机端口: $MCU_PORT"
echo "运动模式: ${MOVE_FLAG:-默认不运动}"
echo "======================================"

echo "[1/8] 检查本机是否在 192.168.10.x 网段..."

if ip -4 addr | grep -q "192.168.10."; then
    echo "[OK] 本机已有 192.168.10.x 网段地址"
else
    echo "[WARN] 本机似乎没有 192.168.10.x 网段地址"
    echo ""
    echo "请先确认主机网口 IP，例如设置为 192.168.10.100/24："
    echo "  ip -4 addr"
    echo "  ip link"
    echo ""
    echo "临时设置示例，假设网口叫 eno1："
    echo "  sudo ip addr add 192.168.10.100/24 dev eno1"
    echo "  sudo ip link set eno1 up"
    echo ""
    echo "如果你已经通过路由或其他网卡连通，可以忽略此警告"
fi

echo "[2/8] 检查下位机 IP 是否能 ping 通..."

if ping -c 1 -W 1 "$MCU_IP" >/dev/null 2>&1; then
    echo "[OK] 可以 ping 通下位机: $MCU_IP"
else
    echo "[WARN] 暂时 ping 不通下位机: $MCU_IP"
    echo ""
    echo "可能原因："
    echo "1. 本机网口 IP 没有设到 192.168.10.x 网段"
    echo "2. 网线没插好"
    echo "3. 下位机还没上电"
    echo "4. 下位机禁用了 ICMP，但 UDP 仍可能可用"
    echo ""
    echo "继续尝试启动驱动..."
fi

echo "[3/8] 检查 UDP 端口参数..."

if ! [[ "$MCU_PORT" =~ ^[0-9]+$ ]]; then
    echo "[ERROR] 端口不是数字: $MCU_PORT"
    exit 1
fi

if [ "$MCU_PORT" -lt 1 ] || [ "$MCU_PORT" -gt 65535 ]; then
    echo "[ERROR] 端口范围错误: $MCU_PORT"
    exit 1
fi

echo "[OK] UDP 端口参数正常: $MCU_PORT"

echo "[4/8] 加载 ROS2 环境..."

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

echo "[5/8] 启动 base_driver_node，使用 UDP 网口..."

ros2 launch washbot_base_driver base_driver.launch.py \
    transport:=udp \
    mcu_ip:="$MCU_IP" \
    mcu_port:="$MCU_PORT" &
DRIVER_PID=$!

sleep 3

if kill -0 "$DRIVER_PID" 2>/dev/null; then
    echo "[OK] base_driver_node 已启动"
else
    echo "[ERROR] base_driver_node 启动后退出"
    echo ""
    echo "重点检查："
    echo "1. base_driver.launch.py 是否支持 transport 参数"
    echo "2. base_driver.launch.py 是否支持 mcu_ip 参数"
    echo "3. base_driver.launch.py 是否支持 mcu_port 参数"
    echo "4. C++ 节点里是否已经实现 UDP 模式"
    exit 1
fi

echo "[6/8] 发送停车指令，确认上电后不会乱动..."

timeout 2s ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
-r 10 || true

echo "[7/8] 检查 /base_status 和 /odom 是否有输出..."

echo ""
echo "---- 检查 /base_status ----"

if timeout 3s ros2 topic echo /base_status --once; then
    echo "[OK] /base_status 有输出，说明下位机状态帧已经返回"
else
    echo "[WARN] /base_status 暂时没有输出"
    echo ""
    echo "可能原因："
    echo "1. 下位机还没有实现 status 返回帧"
    echo "2. UDP 目标 IP/端口不一致"
    echo "3. 上位机发送端口和下位机监听端口不一致"
    echo "4. 下位机回包目标 IP 不对"
    echo "5. 协议帧头、长度、CRC 不一致"
fi

echo ""
echo "---- 检查 /odom ----"

if timeout 5s ros2 topic echo /odom --once; then
    echo "[OK] /odom 有输出，说明真实下位机已经返回里程计帧"
else
    echo "[WARN] /odom 没有输出"
    echo ""
    echo "可能原因："
    echo "1. 下位机还没有实现 odom 返回帧"
    echo "2. 下位机返回协议和上位机解析协议不一致"
    echo "3. CRC16 不一致"
    echo "4. UDP 回包 IP 或端口不对"
    echo "5. base_driver_node 没有正确进入 UDP 接收循环"
fi

echo "[8/8] 是否进行小速度运动测试..."

if [ "$MOVE_FLAG" = "--move" ]; then
    echo "[MOVE] 发送非常小的前进速度 0.03 m/s，持续 1 秒"
    echo "[MOVE] 第一次实机测试建议轮子离地或底盘架空"

    timeout 1s ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.03, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    -r 10 || true

    echo "[MOVE] 发送停车指令 2 秒"

    timeout 2s ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    -r 10 || true

    echo "[MOVE] 小速度运动测试结束"
else
    echo "[SAFE] 默认不发运动速度"
    echo ""
    echo "确认下位机协议、急停、轮子架空都没问题后，再运行："
    echo "  ./scripts/test_base_driver_real_mcu_udp.sh --move"
fi

echo ""
echo "======================================"
echo "真实下位机 UDP 网口测试流程结束"
echo "======================================"
