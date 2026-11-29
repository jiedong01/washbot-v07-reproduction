# RDK X5 现场配置

`manual_p6.yaml` 是 2026-11-25 从正式上位机读取的菜单 2 配置。原件位置为 `/home/sunrise/.config/washbot/manual_p6.yaml`，SHA256 为 `6360a79f94e481040839706dffb9483574dae43658281568603729ca5cda6730`。网页续约间隔为 200 ms，输入超时为 2000 ms，断线超时为 20 s，反馈与停车确认超时分别为 0.5 s 和 2 s。菜单 2 的实机行为还取决于本机 P6 owner 持久状态。该状态与具体设备绑定，按原流程配置；地图回放不使用它。

`src/washbot_debug_control/config/manual_heading.yaml` 与本机的同名用户配置逐字节相符。实机入口为 `src/washbot_debug_control/scripts/debug-v2`，正式 ROS 环境为 `install_v2`。菜单 6 保留现场版本中的实机 P6 门控，支持的模拟工作流由源码中的双工位测试覆盖。

`washbot_vehicle_detector` 来自同一台 X5，包含推理代码、配置、模型和现场交付记录。其原始 `MANIFEST.sha256` 同时登记了两张样例、两张现场参考照片和一份含照片的 PDF。这五项留存在受控现场备份中。离线几何测试和模型加载使用仓库内的代码与模型；需要重放上述图片的历史步骤需要单独取得授权原件。
