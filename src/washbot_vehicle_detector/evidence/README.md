# 证据索引

- `acceptance.json`：当前交付结论、最终模型SHA、性能和限制。
- `MODEL_SELECTION.md`：三个候选与官方来源；公开模型规模不等同本次实测。
- `model/`：真实前后通道、参数/FLOPs、训练历史、导出数值比对、各阶段文件SHA。
- `data/`：公开532图的来源、split、标签及SHA；现场两训练源/24派生/四功能保留图关系。
- `evaluation/`：PC公开验证/测试准确率及6线程FP32性能；分别明确阈值和平台。
- `compile/`：正式W8A16配置、W8A8备选配置、120张训练校准清单、量化图类型；compiler_estimate只为编译器估计。
- `x5/final_benchmark.json`：正式W8A16的100图逐图结果、6原始现场图、3派生检查、1000次耗时/CPU/RSS/BPU内核记录。
- `x5/original80_final.json`、`baseline_final.json`、`pruned_pure_int8_final.json`：相同阈值.40的X5比较模型。后者不是默认交付模型。
- `x5/memory_final.json`：正式模型5000次调用；`ros2_final.json`、`cli_final.json`：真实已安装节点的图片回放服务/Topic/异常语义/退出检查。
- `environment/`：板端环境、文件系统保护与715个原有文件未变复核。toolchain_versions.txt包含初始CPU镜像缺torch的诊断，随后隔离修复，正式编译成功日志单独保留。
- `logs/`：原始构建、测试、编译、BPU和ROS日志。`colcon_selected_build_test.log`中6项pytest确实执行，不是0测试。
- `diagnostics/`：早期未选中剪枝、量化/范围诊断和官方CPU仿真。不得把这些备选或仿真成绩描述为正式模型硬件成绩。

公开测试指标是固定阈值IoU=.50的Precision/Recall/F1，不是COCO mAP。所有现场检查是存档实拍回放；同一辆车的训练源和保留帧在结果中显式区分。训练派生、亮度派生、裁剪派生不增加独立样本数。
