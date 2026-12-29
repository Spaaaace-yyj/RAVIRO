# RAVIRO 协作开发规则（所有 AI/开发者）

## P28-E 当前开发规则
冻结 p28d-realtime@ebb5ee423e64c46ef6a9540d27b62960bfbecd86，新候选 p28e-robust-realtime。先读 [P28-E](docs/reviews/P28E_20261229.md)；前双目静止证据与 IMU 一次 seed，不重复融合 bias prior。冲击不伪造 IMU 原始均值，保持 joint covariance 和独立 fast 一致。真实 accepted correction 与健康门控，不以隐藏或放宽 LOST 代替修复；原始候选只诊断，无闭环。ToF off/observe，fuse 仍禁止与独立 fast 组合。仅拆桨台架，完整 ROS/原始图像回归和 A7Z 共载验证前不得合并或用于飞控。

## P28-D 当前开发规则
冻结 p28c-hardware-bringup@62847d74bf52c618fe59cc3d957db04272656137；独立 p28d-realtime。先读 [P28-D 实机复核/测试](docs/reviews/P28D_20261228.md)。独立 fast 仅值快照与原始 IMU，禁止跨线程访问 native EKF/活 DB，不改数学/标定；过期图像、预测抑制显式计数。ToF 暂 off；独立预测与 ToF fuse 组合未验收禁止开启。通过实机 A/B、同包精度和规划共载才考虑采用，保留历史分支。

## P28-C 当前开发规则
冻结 p28b-bias-tof@aed76c91ec56d89a6857bce1d43a99e1c3d439fc。只增强诊断、粗外参验证和可选实机搜索配置；ToF 默认 off / observe，不伪造外参和时间戳。先读 [P28-C](docs/reviews/P28C_20261228.md)，按实际原包/台架测量审核，无验证不得用飞控。


## P28-B 当前开发规则
冻结 p28a-async-multicamera@4e9d2126dc8b1f084107305549036eb66052206e；当前 p28b-bias-tof 仅新增显式可选启动 bias prior 与 ToF。保留 vendor GPL 和数学、默认行为及前/下视计数。不得伪造外参/ToF 厂商内参、用假 world Z/yaw、重复消费或把同源平面/像素当独立。先按 [P28-B](docs/reviews/P28B_20261228.md) 和 [标定](docs/TOF_CALIBRATION.md) 验证，另建经用户确认的分支；缺原生依赖与实物不能宣称通过。


## P28-A 当前开发规则
当前主候选 `p28a-async-multicamera` 从冻结 `p28-openvins@9deea1b0b8ab432484ba4e2253ec6e2cce21a0d6` 独立派生。保持双目默认、标定、原生数学及 GPLv3+ 许可，三目变更可消融。原始 upstream blobs 不重写；显式 patch 清单校验。必须按分相机实际接受量与同包闭合/延迟/CPU 证据验收，不用伪造路标或降低健康标准；缺原始输入或 ROS 依赖不得宣称真实修复。参阅 [P28-A](docs/reviews/P28A_20261228.md)。


## P28 当前开发规则

独立分支 `p28-openvins` 基于 P27-C；保留 P26/P27，不改 main。用户明确 GPLv3，
固定原生 OpenVINS 源码与原作者许可、hash manifest。P28 ONLY stereo / stereo+down 共用原生核心，
不得未经实测替换旧估计器、发送飞控指令或引入 ToF/tag/map、伪造健康。后续修改数学核心需先作原版对照，
记录 patch 与验证。ROS 构建、A7Z 与原始包未验证，不能宣称已解决 yaw。
[P28 设计与测试](docs/reviews/P28_20261227.md)。


本仓库由杨昱杰负责实物测试、需求及最终仓库操作。ChatGPT 是当前 P27 主设计/技术复核方；DeepSeek 或其他开发者提出独立候选改进，后续由 ChatGPT 交叉审查是否采用。所有结论以可重复证据为准，不因模型名称而自动认可/否决。**先读 docs/DEVELOPMENT_HANDOFF.md、ALGORITHM.md、TESTS.md、README.md。**

## 不可违反的工程边界

- 当前 P27-C：[实测复盘与消融](docs/reviews/P27C_20261227.md)，独立 `p27c-observability` 从冻结 `p27b-independent-frontend@dab249192472a1552afc11753eaeb3248973feaf` 派生。只有明确的双目+IMU连续静止证据才允许有限噪声的相对旋转/零速度假设；不锁 yaw、bias 或位置，不重复使用传感器残差，边缘化后不重复计算。真实精度选项保持默认关闭，P26-U 输出/LOST/标定不改；无原始图像不能验证新前端或视觉闭环，0.5×笔记本不代表 A7Z 实时。

- 当前 P27-B：[真实 P27A 复盘、独立视觉前端及验证](docs/reviews/P27B_20261227.md)，独立 `p27b-independent-frontend` 从 P27-A 冻结 `e3a99d8d27ec3533ff4ccda439d6943032b35ebd` 派生。新前端仅用于离线捕获，默认 shared，原 P26-U/图求解器/标定/LOST 不改。native 模式只用已验证原始像素与对应单点去畸变的 K/原光轴；真实同包与 A7Z 未复测前不声称精度/实时性已解决。失败消融记录不删除。

- 历史 P27-A：[真实 U03 复盘、开发/验证/启动](docs/reviews/P27A_20261226.md)。从冻结 `p26u-robust-vision@77f1432d099df9265ecf188269e92aa5d727525f` 派生独立 `p27a-fixed-lag`；P26-U 不重写、不合并 main。P27-A 只支持独立离线求解，无 ROS odom/TF/反馈，不加入已经融合的 EKF 位姿。图中每个像素与 IMU 区间只消费一次，重线性化不是重复融合。若窗口吸收轨迹则整段像素退役，不把 LM 阻尼保留为先验。P27 编译/实测/性能未验证不得宣称通过，禁止 .partial 作为完整结果；不能用图优化实验代替健康判据。DeepSeek 自建 `deepseek/p27-<topic>`，主审查方按证据接纳。

- 冻结算法基线：`b677414ef8d332b47f55cd27ce57b0544bcf63d5`（`p23-rotation-bias-guard`）；交接基于该 commit 的独立文档分支 `handoff/p23-review-20261223`。在各自独立的候选分支工作（参阅 [分支索引](docs/BRANCHES.md)，当前候选 `p27c-observability`，后续 `deepseek/p27-<topic>`）；不得 force push、删除、改写 main / P23 / 他人分支或擅自合并。每个变更一个可审查 commit，保留可回滚参数。未经用户认可，不安装新依赖、不改变其他仓库、真实标定、飞控配置或用户文件。
- 冻结 P26-U：[分析与默认决策](docs/reviews/P26U_20261226.md)，独立分支 `p26u-robust-vision`。从 P26-S 混合路标恢复，分离相机量测噪声、质量门控消融。用户确认 VINS-Fusion 新外参 yaw <1°；P26-T 真实数据退化，不默认采用 T-4。先笔记本同包、再 A7Z 共载；健康/标定/IMU/ToF 不变。
- 历史 P26-T：[复核报告](docs/reviews/P26T_20261226.md)，独立 `p26t-openvins-feature-consistency`；先同包复核 MSCKF-only T-4、混合路标 T-3 及原生 OpenVINS stereo，对比相同输入、固定标定与 CPU/健康阈值。不得声称完整 FEJ、真实 yaw 已解决或直接合并。
- 历史 P26-S：[候选与测试](docs/reviews/P26S_20261226.md)，基于已复核 P26P-DS `146cd78901bcde06ed79bf8b141ffaa67f3314db`，独立 `p26s-pipeline-joint-landmarks`；先同包回放及三个模块独立消融（联合路标默认关闭），不宣称真实 yaw/性能改善，不改 LOST 判据。历史 P26-P：[性能与下视公平预算](docs/reviews/P26P_20261225.md)，先 A7Z 实测及 yaw 归因，未验证原生并行提速前不承诺性能；历史 P26-R：[稳定性候选](docs/reviews/P26R_20261225.md)，P26-R 原始包复测前不得宣称修复成功；DeepSeek 后续遵照 [ToF 交接](docs/TOF_HANDOFF.md)，独立 `deepseek/p27-tof-<topic>` 分支。历史 P26：[三相机融合与性能候选](docs/reviews/P26_20261225.md)，基于 P25-R，保留旧分支，不回退到 P25-A 长期 gauge transport。不改变健康阈值、不冻结 yaw、不隐藏 LOST；先做三相机同包回放及 A7Z 性能复核，ToF、冲击整机验证后续独立进行。
- 不伪造测试、精度、CPU、CI 或真值，不把旧仿真结果/旧 VINS 外参当当前对照。不删失败结果，不改历史基线统计，不以单一有利指标替代全部验收。原始录包、完整姿态/偏置时间线和详细指标 JSON 由用户私下保管，未经明确授权不提交外部仓库；仓库保留必要汇总和可复算脚本。使用固定原始输入、时间窗、软件版本、标定和评估脚本，记录所有改动；没有图像的输出袋不是原始 VIO 输入。
- 保持 ROS2 Humble / Ubuntu 22.04 / C++17 / ARM64 A7Z 可构建；默认保留现有话题、时间戳、数据类型、坐标约定和诊断接口。新增诊断必须可关闭、内存/队列有界，不能影响常态实时性；不得用无限队列掩盖积压。
- 数学不变量：右扰动、旋转矩阵合法、联合协方差及交叉项完整、PSD/对称、gauge 平移和 yaw 不可观、像素只消费一次、已吸收 IMU 不重复融合、健康 gyro 输入与削顶回退语义一致。不能硬锁 yaw/所有 bias，不能在未知运动时强设位置/速度为零，不能把 PnP、同一深度及重投影当独立数据重复融合。任何部分增益必须保持实际状态和后验协方差一致；误差坐标、F/H/J、增广/边缘化/重置要有数值差分或严格单测。
- P23 不用于实机闭环。未验证失效隔离/恢复之前，只做离线 replay、仿真或拆桨台架。保证 health/pose_valid/predicted/epoch 语义，不隐藏 LOST、重置、缺口，不发布伪健康估计，不自动控制/解锁飞控。
- 参考开源算法时保留来源与许可，说明为何适用于现有系统，不为省事整仓换 VINS/Fusion 或无依据调参。

## 开发及复核方式

1. 先核对 git HEAD、工作树、分支；仅修改范围内文件，先提出假设、实验证据、预计收益和风险。
2. 新增失败复现/回归，再进行单变量改动。对照 P23 默认和 P22；尽量包含慢转、真实时变 bias、纯旋转、低视差、单传感器失效、短遮挡、饱和、突发时间缺口。只在结构正确、测试通过时推进。
3. 编译 C++ core/cmake/ctest，能访问 ROS Humble 时运行 ROS测试；如没有环境标记未运行，不声称通过。以用户原始包 1× 验证位置、yaw、视觉频率、跳帧、高频/后端年龄和最大缺口、健康，另在 A7Z测线程及规划共载。
4. 更新 README（现状/启动）、ALGORITHM（数学/实现）、TESTS（可重复基线和结果）、交接文件中的后续状态；保留历史记录。新提交附 docs/REVIEW_TEMPLATE.md 的完整报告；另存候选 ID、参数文件、原始输入哈希和失败/通过日志。
5. 推送到自己分支或开 PR，请用户提供候选 SHA 和测试袋。复核方以冻结 SHA 做 diff、独立复测和代码审查，不合并有未解释退化的方案；可拆分 cherry-pick 某个有证据的提交。

遇到数据、标定或环境缺失，先说明限制并执行可完成的安全诊断；不要猜测外参或假装已复现视觉测试。
