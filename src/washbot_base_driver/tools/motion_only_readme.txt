在 washbot 上运行（仅本轮已验证的架空台架范围）：

cd /home/sunrise/ros2_ws/src/washbot_base_driver/tools
bash motion_only.sh start
bash motion_only.sh status
bash motion_only.sh prepare
bash motion_only.sh selfcheck

start 只启动真实 base_driver_node，不发布模式或非零速度。
prepare 是显式的当前通信代次恢复确认和 mode=2 请求，只允许在停稳且现场条件就绪时运行。
selfcheck 默认只订阅，不发布任何控制消息；成功只说明底层当前就绪，不说明实际运动或落地安全通过。

必须显式请求架空低速动作：
bash motion_only.sh bench --bench forward
bash motion_only.sh bench --bench reverse
bash motion_only.sh bench --bench left
bash motion_only.sh bench --bench right

每次只有一个动作、最长0.7秒：前后0.03m/s，左右0.08rad/s；随后发送零速。每段必须核对真实反馈并由现场确认方向。
不允许由本入口推导出落地、无人看管或导航已可用；Host 外部碰撞保护尚未验证。

停车退出：
bash motion_only.sh stop

此命令仅停止由 start 启动且 PID/可执行路径匹配的驱动。若链路断开，软件无法保证 STOP 已送达；本轮 MCU watchdog 与现场独立断电保护仍必需。
状态和日志位于 /home/sunrise/washbot_joint_20260915_b9SuPQ/operator。
原始联调捕获也在上一级证据目录中。
