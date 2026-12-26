> 2026-12-26 最新提示：先读 [P27-A](reviews/P27A_20261226.md)、[分支索引](BRANCHES.md)，不要使用下文旧 P26-R 入口作为当前基线。请从用户确认的 `p26u-robust-vision@77f1432d099df9265ecf188269e92aa5d727525f` 或 P27-A SHA 自建 `deepseek/p27-<topic>`。P27-A 有独立 C++ 滑窗与同包特征采集，仅离线；不要在该分支直接提交或将 EKF 位姿重复融合。ToF 先完成原始量测与标定/模型、真值回归及弱纹理、缺测、饱和检验，随后主设计决定直接使用 ToF 因子图或独立滤波候选。不要未经许可新建依赖或把旧 ESKF P27.1 直接移植到新图。下文保留此前完整任务边界作为历史提示。

> 2026-12-25 更新：用户尚未交接 DeepSeek。先完成 P26-P 复核；后续接手时从用户确认的冻结 SHA 创建候选，而不是自行选未验收版本。

# 可直接复制给 DeepSeek 的提示词

你是 RAVIRO 的独立候选开发者（ROS2 Humble、C++17、目标 Radxa A7Z/ARM64）。项目为飞行机器人多传感器里程计，前向双目+下视单目+IMU，计划加入下视 8×8 ToF。ChatGPT 是主设计与最终代码复核方。用户负责硬件录包与台架测试。

请先拉取 Spaaaace-yyj/RAVIRO 的 `p26r-stereo-priority-recovery` 分支，核实最新 SHA，读 AGENTS.md、README.md、ALGORITHM.md、TESTS.md、docs/DEVELOPMENT_HANDOFF.md、docs/reviews/P26R_20261225.md、docs/TOF_HANDOFF.md。先列出基线状态、现有 range.cpp 及 batch_gauge 的约束，明确哪些实验你实际跑得动、哪些数据缺失。P26-R 实测回放 LOST 消失但下视饥饿，P26-P 是后续性能候选（见 docs/reviews/P26P_20261225.md）；先询问用户采用哪一个冻结 SHA，不把未验收版本等同已成功；保留 P25-R/P26/P26-R 原分支，不改 main。创建 deepseek/p27-tof-<topic>，每一阶段独立、可回滚 commit。

你的优先任务：P27.0 先完成 ToF 驱动协议/时间戳/zone 光线/质量诊断以及可重复观测模型测试；没有真实标定和传感器协议则向我索要，先做可完成的接口及合成测试。P27.1 正确接入 ESKF 的 ToF 平面约束：保留未知平面及状态的完整协方差和 gauge，做数值差分、H*N、PSD、增广/边缘化和无重复测量检验。不得简单删 batch_gauge 与 tof_enabled 的互斥检查、回退到 P25-A transported gauge、硬锁 yaw 或放松 LOST 判据。ToF 在平地主要提供相对高度，不能直接提供绝对 XY/yaw；与下视视觉联合约束时需考虑共享 plane 的相关性。先正确小规模 ESKF，只有独立证据表明有收益时才提出固定滞后因子图，不直接重写系统。P27.2 按 TOF_HANDOFF 的故障矩阵验证未知地面、坡面、遮挡、超距、混合像素、通信延迟、IMU 削顶和真实恢复。启用 ToF 需要可独立关闭，关闭必须不影响原 P26-R。

性能目标是 A7Z 与相机驱动及规划共载仍有余量，先量化后优化。记录 1× 同原始输入的精度、yaw、静止位置、四状态/LOST 事件、恢复、协方差、每相机实际融合数、ToF 质量、处理频率、跳帧、队列与最大缺口、每线程 CPU/RSS/热。不要只看平均 CPU。不能从仅有输出的 rosbag 重新运行 VIO，不能把无真值的回环误差说成 ATE；没有实际结果就写未测，不得伪造或删去失败实验。回放 ToF off/on 需同一原始三相机+IMU+ToF 输入，同窗口同标定，留存哈希；原始数据和详细时序用户私下保留。

交付：代码分支及 SHA、改动/数学原理、测试命令与实际结果、失败及未验证清单、启动/回滚命令、性能和风险，完善 README、ALGORITHM、TESTS、交接及 review 文档。不要自行合并主分支，不改飞控、不直接闭环飞行。ChatGPT 将独立复核决定采用。请先落实 P27.0 和正确性测试，再推进 P27.1；遇到无法安全解决的标定或观测假设，明确提出缺失信息，不要猜测。
