# RAVIRO 交叉开发交接与 P2.3 实测复盘

## 2026-12-29：P28-E 稳定性与预处理
P28-D 实物 6 次运行，fast P95 相对年龄5.51ms，但多次初始化大速度、冲击后视觉 accepted 停滞。冻结 P28-D，在独立 E 分支新增一次静止初始化、两条原生传播噪声自适应、健康门控与预处理流水线。先看候选原始位姿是否真正改善，不能只看有效话题；勿放松健康门控掩盖发散。详见 [P28-E](reviews/P28E_20261229.md)；完整 ROS、固定原始输入、A7Z 共载待测。

## 2026-12-28：P28-D A7Z 实时性
P28-C 30/30Hz 驱动时输出年龄超过1s，15/10Hz 降至 fast P95 78ms（中位 IMU clock offset 定义）；不能只按输出 header hz 判断实时性。P28-D 独立预测/IMU callback、去除可选输出计算、图像共享和 deadline。先 ToF off 及 15/10 同负载，优化有效后再升频，并按分组耗时确定是否进一步分离 KLT。详见 [P28-D](reviews/P28D_20261228.md)。后续 ToF observe 必须先验证驱动、外参/时间和有效几何；独立 fast 与 fuse 暂不组合。

## 2026-12-28：P28-C A7Z 接入
P28-B bias 未实际进入 EKF，6.97→7.27° 非有效先验消融。冻结 P28-B；诊断静止失败及 ToF 拟合/时钟，比较下视粗外参方向，台架 observe/fuse 逐步审核。下一步用 A7Z 实际输入录一个原始包和小输出包，同包对照。详见 [P28-C](reviews/P28C_20261228.md)。


## 2026-12-28：P28-B 当前候选
P28-A 同原包三目闭合较双目/P28 三目改善但 yaw 6.97°、Z 0.468m，固定 P28-A。当前 p28b-bias-tof 将启动独立 bias 先验单独消融；ToF 驱动读取、观测/标定及联合局部平面高度。默认 off，禁止未核实外参融合；先旧包 A/B，后实际 ToF 模型和标定，最后相同新包 off/fuse 与 A7Z。后续精确异步、下视 metric 深度相关性、冲击和恢复验证。入口：[P28-B](reviews/P28B_20261228.md)、[ToF 标定](TOF_CALIBRATION.md)。


## 2026-12-28：P28-A 当前独立候选
冻结原生移植 P28 双目，三目通过 camera-local clone coverage、独立路标容量、下视限频/排序和确切融合计数解决结构性退化。所有原生数学未调整；实际精度未知。先在笔记本旧包比较三个消融，然后新纹理普通运动和同纹理平缓运动，最后 A7Z 共载，后续 ToF/冲击/恢复独立验证。入口 [P28-A 复盘、测试和指令](reviews/P28A_20261228.md)。保留 P28 原分支和历史失败。


## 当前 P28 迁移（2026-12-27）

用户指定从原生 OpenVINS 核心复制式移植，保留 P27-C / U 历史。
独立分支 `p28-openvins` / `raviro_openvins_node`；
单 VioManager 接前双目及异步下视，固定标定，GPLv3+，不接飞控、ToF 或外部地图。
调度/标定测试通过，原生核心冒烟和 ROS2 构建待实际依赖环境；不能直接飞行。
先严格按 [P28 复核与命令](reviews/P28_20261227.md) 采集 A/B，再决定三目预算及后续 ToF。


## 2026-12-27：P27-C 当前独立候选

先读 [P27-C 复盘与测试](reviews/P27C_20261227.md)。父 B SHA `dab249192472a1552afc11753eaeb3248973feaf`，新独立 `p27c-observability`。确认用户最新 Native capture 已重新编译：初圈闭合改善但运动 yaw 仍大。静止条件速度/相对旋转约束通过 math，但真实第二圈仅 10.218→10.178°，不可默认启用。默认只做有效预算前置排序等价提速。继续独立评估时间跨度、噪声模型，保留失败。P26-U 不改；不冻结 yaw、bias 或把回点位置注入因子。后续若需真实图像/回环描述子，请求用户新捕获，避免用输出袋伪造原图。

## 2026-12-27：P27-B 历史独立候选

[P27-B 最新复盘、实验结果与启动](reviews/P27B_20261227.md)。P27A 实测三目第二圈9.162°、累计16.764°，不是可采用主里程计。基于 `p27a-fixed-lag@e3a99d8d27ec3533ff4ccda439d6943032b35ebd` 新建 `p27b-independent-frontend`；独立 tracking、native 与 rectified 消融、输入签名审计；保持 P26-U 与原图求解器。先真实同原始图像输入复测，失败网格版不可采用，不以合成结果代替实际精度/实时性。下一步真实角尺度/静止证据/时间跨度/性能、ToF 和冲击独立复核；DeepSeek 自建分支，不直接提交 ChatGPT 候选。


## 2026-12-26：P27-A 历史候选（离线验证）
已发布 P26-U `77f1432d099df9265ecf188269e92aa5d727525f` 作为固定基线：U03 真三目第二圈 yaw 10.35°，OpenVINS 9.16°，VINS 新外参用户报告 <1°。不再默认调滤波增益。
当前分支 `p27a-fixed-lag`，先读 [P27-A 复核报告/启动](reviews/P27A_20261226.md)。独立 raw KLT/IMU capture + 固定滞后非线性求解器，默认禁用采集，原 ROS 估计输出不变。离线 graph 不能用作健康或飞控输出。下次真实录包一次导出 features，反复对照双目/三目和窗口；只让持续改善且误差/失效有证据的方案成为在线主估计器。P27-B 前端生命周期/解析稀疏求解，P27-C 高速传播/冲击与可靠输出，ToF 另做退化约束及测试。
DeepSeek 与其他开发者仅从冻住的 P26-U 或经确认的 P27A SHA 建立独立 `deepseek/p27-<topic>`，不要提交到 ChatGPT 分支，不改 calibration/LOST；交接时提供完整 diff、运行命令、失败和通过日志。不擅自合并。

## 2026-12-26：P26-U 冻结基线

先读 [P26-U 真实复盘和回归](reviews/P26U_20261226.md)。
最新 P26-T/OpenVINS 均为笔记本测试；用户确认 VINS-Fusion 新标定 yaw <1°，下视为低纹理瓷砖。
T-4 真实闭合较差，回到 P26-S 路标与批次先验。历史候选 P26-U 独立分支 `p26u-robust-vision`，
不叠加 P26-T 参数层。量测可靠性各模块独立消融；根据真实同包与 A7Z 共载再决定接纳。
后续 ToF 仍需独立开发、物理测量模型与冲击回归；如果实际 yaw 仍偏，优先考虑固定滞后非线性后端，
不要以延长 LOST、冻结 yaw/gyro bias 或增加低纹理伪观测来掩盖偏差。

## 2026-12-26：P26-T 后续复核（历史候选）

P26-S 4 线程实测 yaw 仍约 10.20°，真实下视几何长期中断。
P26-T 独立分支 `p26t-openvins-feature-consistency` 基于 S tip。
先按 [P26-T 报告](reviews/P26T_20261226.md) 跑 MSCKF-only T-4，同包再回混合路标 T-3，
利用独立 OpenVINS 双目配置导出比较，不宣称实机修好。保留原校准/健康/IMU。
若原生 OpenVINS 有显著优势，则应考虑独立 fork 验证混合视觉前端及 IMU 饱和回退，
不盲目重新开启 P25-A transport。ToF/飞行验证仍须独立分支和安全台架。


## 最新接手入口 — P26-S（2026-12-26）

以经过用户同包验证的 P26P-DS `146cd78901bcde06ed79bf8b141ffaa67f3314db` 为父版本。P26-S 在独立分支 `p26s-pipeline-joint-landmarks` 开发有界图像预处理流水线、双目时序几何校验与默认关闭的共同先验成熟路标联合更新，原四层配置后追加 P26-S overlay。保留 DS 稳定基线，三项可独立回滚，先复测后决定合并。详见 [P26-S 审查](reviews/P26S_20261226.md)。真实 YAW 10.31°/最后水平闭合差 .851m，36.6 s 断流仍是目标，不通过放宽阈值/冻结 yaw 来解决。ToF、规划共载、冲击和进一步 FEJ 仍独立，后续 DeepSeek 不在此分支直接提交。


更新：2026-12-23（北京时间）。适用对象：接手开发的 DeepSeek/其他 AI、实测负责人杨昱杰，以及回归审查的 ChatGPT。**先读本文件、[AGENTS.md](../AGENTS.md)、[ALGORITHM.md](../ALGORITHM.md)、[TESTS.md](../TESTS.md)，再改代码。**


## 最新接手入口 — P26-P（2026-12-25）
先复测 [P26-P](reviews/P26P_20261225.md)：P26-R 同包 LOST 消失，但下视显著饥饿/yaw 仍偏。P26-P 是独立性能候选；未完成 A7Z/ROS 实测前不作为 DeepSeek 已验收基线。ToF 仍按原交接原则，冻结最新经用户认可的 SHA 后才开始接手。

## 历史接手入口 — P26-R（2026-12-25）
- [P26-R 实测分析、修复及启动](reviews/P26R_20261225.md)：独立分支 `p26r-stereo-priority-recovery`，不覆盖 P26。待真实原始数据回放及 A7Z 共载验证，不放松 LOST 门限。
- DeepSeek 后续仅在独立候选分支工作：[ToF 开发、优化、测试交接](TOF_HANDOFF.md)；[复制提示词](DEEPSEEK_PROMPT.md)。先处理量测模型/gauge/正确性，再融合；禁止简单开启冲突配置。

## 历史接手入口 — P26（2026-12-25）

- [P26 三相机融合与性能候选](reviews/P26_20261225.md) 是当前入口，基于 P25-R；不覆盖 P25-R/P25-A 或 DeepSeek 独立分支。
- 先做同原始三相机+IMU数据的 P25-R / P26 双目性能 / P26 三相机对照，再决定是否采用。保留 P25-R 算法及原标定；禁止用放宽健康阈值、重置协方差或锁死 yaw 掩盖失效。当前 ToF 未启用，冲击与 A7Z 共载尚待验证。

## P25-A 历史接手入口（2026-12-24）

- ChatGPT P25-A 新候选：`p25a-transported-gauge`；父版本 DeepSeek P24-D `5e6c8d35af0690f6ef762bc9fd7e55eef24434e5`。不覆盖 main、P23、DeepSeek D/E/F。
- [独立复核、实现和实验矩阵](reviews/P25A_20261224.md) 为当前入口；P24-D 审查保留不变。P24-E/F 的降权和过滤不自动集成。
- 先用相同原始数据进行 P24-D、P25-A（2轮）、P25-A（单轮消融）、新外参 VINS 1× 对照。每项至少 3 次，记录版本/参数/有效处理帧数/LEDGER，未提供图像的输出包不能重跑滤波器。
- P25-A 实现 transported OC；不是完整 OpenVINS FEJ。若先验一致了但闭合仍差，下一步检查真实视觉相对旋转、三角化与低视差、标定/时序、成熟路标条件数与年龄构成，必要时考虑 anchored inverse-depth 或一致的 FEJ clone/SLAM 结构；不要以年龄裁剪或缩小增益替代根因。
- 下视/ToF 后续专项：单一平面距离只观法向高度及可见姿态，并不能约束平面内全局 XY 与 yaw；下视图像的时间匹配与深度/多帧三角化可约束相对 XY。若引入 bounded fixed-lag 因子图，应使用原始 range 因子与协方差、多区几何/鲁棒数据关联并避免与 EKF 重复融合。不在本轮实现。

## 1. 项目目标、范围和接手状态

RAVIRO 是 C++17 / ROS 2 Humble 的轻量联合状态多传感器里程计，最终面向 Radxa A7Z (ARM64) 无人机；目标是相对定位精度至少达到、争取超过 VINS-Fusion，同时在某一健康传感器短时失效、运动剧烈或 IMU 削顶时有界退化、尽快恢复，不把不可信估计传给飞控。还需为规划保留 CPU、内存和调度余量。**目前这些是目标，不是已验收的能力。**

硬件规划：前视双目 + 下视独立单目 + 下视 8×8 ToF + PX4 IMU（最终布局可能调整，取决于安装和实测）。双目有实测 D435 标定，第三相机 IMX214 有标定，ToF 尚缺实物标定。传感器轴、TF、时间同步和量程都必须验证。当前 P2.3 真机实验只使用前视双目 + IMU；单目和 ToF 关闭，不能为了获得好看的结果启用未标定传感器，也不能把旧仿真表现当实物结果。

### 1.1 冻结基线与分支管理

| 用途 | 仓库 / 分支 / 提交 |
|---|---|
| 主算法历史基线 P2.2 | RAVIRO `13063a633e3b650370325a93f41a607195e8a9c9` |
| 当前 ChatGPT 算法基线 P2.3 | RAVIRO [`p23-rotation-bias-guard`](https://github.com/Spaaaace-yyj/RAVIRO/tree/p23-rotation-bias-guard) / [`b677414ef8d332b47f55cd27ce57b0544bcf63d5`](https://github.com/Spaaaace-yyj/RAVIRO/commit/b677414ef8d332b47f55cd27ce57b0544bcf63d5) |
| 交接文档及分析工具 | `handoff/p23-review-20261223`（从 P2.3 精确提交派生，不动原分支） |
| DeepSeek 工作分支（请自行建立） | `deepseek/p24-diagnostics`；后续 `deepseek/p24-<topic>`；禁止直接推送 main 或 P2.3 基线 |
| ChatGPT 复核集成（尚未建立） | `review/p24-integration`，逐个 cherry-pick 或合并通过审查的候选提交 |
| VINS-Fusion 公平对照 | RM_flying_robot_control [`vins-raviro-calibration`](https://github.com/Spaaaace-yyj/RM_flying_robot_control/tree/vins-raviro-calibration) / `92487388f1170f04ee49cdf80c4b55748a93a3c7` |
| 仿真依赖 | RM_Dron_mujoco_sim `b1201b22187ac33f42a978eaba3714e63b17e3ca`（原回归固定版本） |

从最新交接分支开始（保证工作树干净，先备份自己的改动，不要强制 reset）：

```bash
git fetch origin
git switch -c deepseek/p24-diagnostics origin/handoff/p23-review-20261223
git log -3 --oneline
git diff --stat b677414ef8d332b47f55cd27ce57b0544bcf63d5..HEAD
```

交接分支只增加/更新文档、只读评估脚本和汇总基线表；没有改估计器或默认运行参数。复核时比较 **候选相对 P2.3 的真实 diff**，不要用任意更新的 main 替代基线。测试通过也不等于自动采纳；ChatGPT 负责最终技术复核与建议采用/拒绝/部分采用，用户保有仓库与合并决定权。

## 2. 当前代码结构与必须保持的机制

| 路径 | 作用、审查重点 |
|---|---|
| `src/raviro.hpp` | 状态/误差坐标、Config、Estimate、Estimator、Stats、GyroGuard；注意索引和协方差维度 |
| `src/motion.cpp` | SO(3)、传播、输入式健康 IMU/观测式削顶回退、状态修正、gauge reset、零角速率部分更新 |
| `src/vision.cpp` | 三角化、多视图重投影、QR 消除路标、两轮迭代、创新门控、结构无关轨迹融合 |
| `src/landmarks.cpp` | 成熟路标增广、后续像素观测、地图路标裁剪；和 MSCKF 有区别的更新路径 |
| `src/frontend.cpp` | 图像金字塔、KLT、双目匹配、时间轨迹、路标升格/融合，P2.3 PnP 旋转证据 |
| `src/bias.cpp` | 短 IMU 窗口、相对旋转预积分及 bias Jacobian、证据稳健检验、静止/偏置门控 |
| `src/range.cpp`、`src/impact.cpp` | ToF 多区平面、冲击候选与判决；非本轮首先改动的模块 |
| `src/node.cpp`、`src/predictor.hpp` | ROS 订阅/异步排序、配对/跳帧、估计线程、IMU 高频预测、健康/状态、时间戳 |
| `src/calibration.hpp`、`src/pinhole.hpp` | 标定、去畸变和双目校正 |
| `tests/{core,calibration,p2,p21,p22,p23}.cpp` | 核心、标定、P2–P2.3 确定性回归 |
| `tests/check_config_ros.py`、`.github/workflows/verify.yml` | ROS 实际参数、订阅、消息流及仿真集成验证 |

状态 $x=(R,p,v,a,\omega,b_g,b_a)$ 21维；后接平面3维、可选冲击状态9维、每个 clone 6维和每个成熟路标3维。右扰动 $R\leftarrow R\exp(\delta\theta)$，R 为 IMU→局部世界、重力世界 +Z，健康陀螺时 $\omega=\omega_m-b_g$。不同轴被裁剪时按照 P2.1 分组回退，不允许把量程端点当精确输入。P2的持久更新保证每个像素只消费一次，P2.2约束全局平移和全局 yaw 四个不可观方向；P2.3 的 PnP 只作 gate/诊断，不能作为独立位姿观测重复融合相同像素。

P2.3 默认 `config/rm_flying_robot_p23.yaml`：120 特征/相机、10 clone、每相机最多18成熟路标，健康 IMU 输入、持久视觉、创新门控、gauge consistency，初始化1s，gyro bias guard ±0.0005 rad/s（可信观测允许向当前锚的 ±0.002 扩张），视觉增益上限1，零速率 sigma 0.1 rad/s，vision_threads=3、opencv_threads=1、reorder 15ms、max_visual_lag 100ms、coalesce_stereo=true。实验性的浅层旋转预测 LK 和 PnP 硬剔除曾降低合成精度，最终默认没有启用。禁止把这些消融分支当作未尝试的新方案直接启用。

P2.3 与 VINS-Fusion 共用标定：cam0/left 为 infra2，cam1/right 为 infra1，已按实物驱动旋转 180° 后的图像标定；IMU 为 FLU，矩阵为相机→IMU，左右时间偏移 +0.003368048662688498/+0.0033381537889897025 s，VINS 单一 td 用左目。RAVIRO 校正后基线 51.4658 mm，原标定尺寸 640×480。不要反转外参、重复整流或重复补偿时间。主项目 VINS 分支固定标定，其他求解参数未变。后续验收必须使用 **新标定的 VINS 同包结果**。

## 3. 最新实测结果 RAVIRO_01_P23_1

### 3.1 数据协议

用户手持缓慢晃动走动两圈，每圈回到物理出发点并停顿。四个袋均为 ROS 2 SQLite3 **输出**录包，有 IMU、里程计、status、prediction_status、TF；没有原始图像或 CPU/温度/进程分线程日志。P2.1/P2.2/P2.2 gain=0.25/P2.3 的 26102 条 IMU header stamp 与 6轴数值逐值一致。原始图像输入是否每帧相同及 DDS 到达顺序不能从输出袋独立确认；用户确认同原始录包。固定时间窗（相对第一条原始 IMU header）初始 [3,12]s、第一圈 [60,69]s、第二圈 [114,120]s、末段 [132,136]s。各窗按位置中位数、Euler yaw 中位数差计算，yaw wrap 到 [-180,180)，不做闭环/终点对齐、SE(3)/Sim(3)拟合。各版本初始 yaw 规范不同，不能直接比较绝对数值。用户未提供独立真值或机械姿态定位标记，**闭合差不等于 ATE/RPE/绝对姿态误差**，静止窗口为测试协议近似。不能从本包验证强冲击性能（clips=0、jumps=0）。

源文件：
- RAVIRO_01_P21_1.zip（P2.1）：SHA256 beaa640faa8dc1d81cf2d6564c3cbfb3257abed452eda37ad5474bd46b3b2c94
- RAVIRO_01_P22_1.zip：8701d77d92e807f672663c91562cd5667f12af2578658cc4f12ede6d6cf93048
- RAVIRO_01_P22_2_vision_gyro_bias025.zip：1f4aae22493b93b7a85a7384ffbc8649a6c42dc17fa6ea64806cae1930fe8243
- RAVIRO_01_P23_1.zip（收到的文件名前缀为 01-）：7c574566940bbca55c5fbc3ec89fe78a680765f3b9a785923783e0023907915b

原始数据由用户本地保管；详细逐窗口/时间线 JSON（RAVIRO_P23_same_bag_metrics_2026-12-23.json）单独私有保存，不提交 GitHub。仓库仅保留本文件中的指标汇总及 [复算脚本](../tools/compare_output_bags.py)。请用户在可信环境中单独分享所需结果；未经用户明确授权，不向外部仓库提交原始包或完整时间序列。

### 3.2 对比表：后端 /raviro/odometry

| 指标 | P2.1 | P2.2 | P2.2 gain=.25 | **P2.3** | 旧 VINS（旧外参，不作为公平验收） |
|---|---:|---:|---:|---:|---:|
| 第一圈 yaw 差 ° | 4.98 | 5.12 | 5.89 | **4.83** | -0.47 |
| 第二圈 yaw 差 ° | 20.96 | 19.40 | 22.59 | **20.04** | -0.68 |
| 末段 yaw 差 ° | 20.83 | 19.65 | 22.94 | **20.62** | -1.21 |
| 第一圈水平 m | .443 | .319 | .394 | **.485** | .258 |
| 第二圈水平 m | .863 | 1.099 | 1.429 | **1.196** | .864 |
| 末段水平 m | .890 | 1.217 | 1.524 | **1.343** | .699 |
| 第一圈 3D m | .697 | .602 | .674 | **.751** | .543 |
| 第二圈 3D m | 1.434 | 1.510 | 1.816 | **1.661** | 1.624 |
| 末段 3D m | 1.431 | 1.566 | 1.872 | **1.761** | 1.526 |
| 第二圈 Z 差 m | 1.146 | 1.036 | 1.122 | **1.152** | 1.375 |
| 有效视觉更新 Hz（age_visual 回跳估算） | 16.57 | 15.59 | 16.24 | **15.21** | 未知 |
| 后端输出 Hz | 83.80 | 83.24 | 84.18 | **82.57** | — |
| 高频输出 Hz | 188.62 | 188.87 | 189.35 | **187.80** | — |
| 跟踪耗时 P95 ms（status 快照） | 45.09 | 43.22 | 41.43 | **44.05** | — |
| 双目跳过比例（stereo_skipped/async_pairs） | 33.80% | 37.28% | 34.29% | **38.64%** | — |
| 后端最新 IMU 相对年龄 P95 ms | 102.80 | 104.08 | 102.19 | **105.72** | — |
| 高频最新 IMU 相对年龄 P95 ms | 4.52 | 4.51 | 4.51 | **5.97** | — |
| 高频最大输出 header 间隔 ms | 439 | 539 | 305 | **1004** | — |
| prediction_status invalid/total | 39/2548 | 32/2540 | 27/2547 | **68/2529** | — |
| LOST / reset / clips | 0/0/0 | 0/0/0 | 0/0/0 | **0/0/0** | — |

旧 VINS 从 test-report01.zip 的 vins_odom.csv / vins_imu.csv 用相同四窗重新计算，旧报告标定未同步且少 54 条 IMU，不可用于最终公平排名。最新标定的 VINS 结果尚未收到。P2.3 相比 P2.2 默认第二圈 yaw 差增约0.64°、3D闭合差增约10%、水平差增约8.9%；没有达到 P2.3 目标。P2.3 first odom header 2.275s（P2.2 0.475s），健康状态计数 INITIALIZING 115/TRACKING 10049/DEGRADED 1087/COASTING 118/LOST 0，采样频度非均匀，不是各状态持续时间。P2.3 配置日志 gauge_consistency=1、gyro_bias_gain=1、rotation_tracking=1、gyro_bias_guard=1、enabled_mask=19、imu_input_mask=63，可确认开关。不能仅凭 status 认定 SHA。高频和后端闭合差几乎一致，预测接口不是主要航向误差来源。

### 3.3 最重要的发现：错误转移到视觉姿态修正通道

独立诊断：原始角速度扣除固定均值或插值的 **状态日志 bg**；以 SO(3) 逐 IMU 时间积分，取四个相同窗口的相对 yaw。同一原始 IMU 用首约0.989s均值，第二圈 -0.728°、末段 -0.982°；用 [3,12]s 均值，第二圈 +0.183°、末段 +0.129°（后一种是事后诊断，不是在线初始化方案/姿态真值）。

| 版本 | bg_z 最小 rad/s | 在线 bg 重新积分 第二圈 / 末段 ° | 完整里程计 第二圈 / 末段 ° | status 视觉校正向量世界 Z 近似累加 12–120 / 12–136s ° |
|---|---:|---:|---:|---:|
| P2.1 | -.01343 | 20.54 / 22.11 | 20.96 / 20.83 | -.38 / -1.45 |
| P2.2 | -.01365 | 20.18 / 21.89 | 19.40 / 19.65 | -1.77 / -2.56 |
| P2.2 gain=.25 | -.00696 | 14.56 / 17.65 | 22.59 / 22.94 | +6.96 / +4.86 |
| **P2.3** | **-.00144** | **1.87 / 1.81** | **20.04 / 20.62** | **+17.02 / +17.57** |

P2.3 bg_z 的错误极值明显收敛；起始/第一圈/第二圈/末段 bg_z 中位数分别约 +.000329/+.000488/+.000177/+.000546 rad/s。**但漂移没有消失，而是直接视觉姿态修正显著增大。** 这不是证明视觉本身一定错误：可能来自错误的视觉几何、与 IMU/外参时序的不一致、不同线性化/协方差反馈或滤波将同一残差转移到不同状态。视觉修正近似之算法：取 `visual_dtheta_xyz=Log(R_before^T R_after)`，以 correction signature 变化去除反复发布快照，用最近后端输出姿态把小旋转向量转到世界系，再累加 Z。P2.3 12–120s 约1936个可辨别校正签名，世界Z累加17.02°；不是严格的姿态误差分解，可能漏帧且使用近邻姿态，不能直接逐项相加作为精确真值。状态记录没有每个子更新的时间和来源，下一步务必新增真实事件账本。

PnP：按不同 stereo_pairs 计数的可见状态抽样，1437/2338（61.46%）有效，内点中位35，重投影中位 .2405px；这是状态抽样，不是完整处理帧计数。有效样本的 PnP–IMU 相对旋转 residual 中位约 .082°、P95 .237°（去重签名近似），支持独立几何尚有信号，但不是绝对 yaw 真值；短基线 PnP/连续帧相关性不能忽略。Z 轴 bias_uncertainty 多数为 1（代码 sentinel，表示该轴未通过可信证据检验，不是 1 rad/s 实际方差）。静止门控仅触发 21 次零角速度更新，初始和多数回点窗的 angular_static 中位数都是0，初始窗 PnP 有效率约7%（不同 correction signature 抽样）。初始 anchor_x -0.00486947、y .00146073、z .00079367首次在约1.745s状态出现，与整包开头约1s的原始IMU均值 [-.0015893, .00059617, .00063399] 不同；之后 X anchor 有漂移。该现象需审计节点开始消费 IMU 的时刻、初始化实际窗口以及静止判定，不能假设算法用的是录包第一秒。手持微动不是理想静止。

实时性：P2.3 最大后端间隔 .911s、高频 1.004s，均位于原始时间约36.5–37.5s；前几版也在36–38s有间隔尖峰。原始 IMU 最大间隔仅10.597ms，全程 late_imu=0 / ingress_drop=0 / reset=0；不能从输出袋把尖峰直接归因为 CPU 或驱动断流。P2.3 最终 async_pairs=3825、stereo_pairs=2347、stereo_skipped=1478、late_left/right=77/118。需要记录实际等待/处理时间、原始相机输入序列及 OS 性能数据。CPU 优化不等于提高占用；目标是有效处理帧和延迟、尾部缺口以及为规划留下确定的资源预算。

## 4. 下一轮开发路线（按优先级，不一次全部重写）

### P24-D：先审计，先不改数学模型（必做）

1. 复现 P23 同包结果；保存 SHA、完整加载参数（ros2 param dump /raviro）、标定哈希、重放命令、硬件、CPU governor/温度等。现有袋无法重放视觉，必须让用户使用原始图像+IMU包，不得用输出里程计作为估计器输入。
2. 在 `Estimator::images`、`observeLandmark`、`promote`、`fuse`、`Estimate::updateImu`、`zeroAngularRate`、`correct`、`advance`/预测锚同步构建 **可选且低开销的 event ledger**。至少记录唯一 frame_seq、sensor event stamp（整数 ns）、kind（propagate/imu/landmark_promote/landmark_observe/msckf_final/zero_rate/reset/anchor），R_before/R_after 或 SO(3) δθ、p/v/bg/ba before/after、每阶段累计 yaw-world-z、实际 dt、H 行数、创新/NIS、接受/拒绝、信息量、协方差相关块摘要、耗时和队列年龄。记录 pass 0 只是线性化试探，不计入已施加的状态更新；只在最终提交帧上计数；禁止逐 IMU 打印海量 stdout 造成负载。高频诊断默认关闭或批量有界缓存，包含 drop counter。记录有效性和 reset_id。
3. 检查整条旋转链：在相同原始 IMU 时间轴上重建 body 旋转增量、每帧实际视觉修正（严格复合 SO(3)，不是将 Euler yaw 相加）、预测锚重放，与后端 R 逐事件对账；无视觉、无 ToF 且健康 IMU 时，应与同一传播离散化的直接积分一致。检查 visual update 后 w+bg 与最近有效 gyro 的关系、是否在传播期间被改变导致重复/额外转角。
4. 记录各类视觉更新的累计贡献，尤其区分成熟路标（observe/promotion）和 MSCKF。输出逐源统计对比；验证 gauge consistency 的本意是四个全局不可观方向，**不是直接把真实相对 yaw 的增量归零**。
5. 用固定种子的离线最小测试复现偏置受限时误差转移现象，包含正常运动、固定 bias、真实缓慢时变 bias、纯旋转+平面、低视差、回点和实物噪声近似；先增加失败复现/数值一致性测试，再做改动。

建议先做如下单变量消融，每次均从同一原始包、同一 SHA 和默认 P23 参数开始：

| 组 | 目的 | 变动 |
|---|---|---|
| D0 | 当前基线 | P23 默认，1× 回放 |
| D1 | 区分计算调度/丢帧 | P23 默认，0.25× 回放做精度诊断；另离线禁用 coalesce 与 max_visual_lag（不能用作线上实时配置） |
| D2 | 成熟路标是不是误差主要来源 | 单独 `-p landmarks_per_camera:=0`，保留结构无关轨迹融合（注意观测量变化混杂） |
| D3 | 视觉偏置反馈是否只改变误差分配 | `-p vision.gyro_bias_gain:=0.0`；此项仅冻结视觉 bg gain，静止/IMU 路径可能仍变 bias，不等同固定 bg |
| D4 | gauge 机制是否有错误（诊断非长期配置） | `-p vision.gauge_consistency:=false`；比较 H*N、F*N、P/状态变化 |
| D5 | 只验证标定、时钟及初始化 | 分别验证图像尺寸、TF/外参、图像实际 stamp、配对差、首个被消费 IMU 时间；不在同一提交里同时调时延、噪声、外参 |
| D6 | 静止 bias 数据有效性 | 新增单独零角速度更新开关以消融，不必关闭整个 guard；比较可靠静止窗口，不把手持慢转误认成静止 |

以 D1 为例，真实 CPU 无法通过降低回放速度证明实时性，所有最终性能结论都需 1×/实机测量。禁止把 D3 或 D4 成功的单次闭合当成最终修复。若未获得原始包，不继续盲调测量参数，先完成诊断和可控仿真。

### P24-E：定位根因后再做估计器修复

优先排查以下假设（均未证实）：(a) clone/landmark 的 H 在当前/历史姿态线性化时混用了误差坐标；(b) 运动传播、增广/边缘化和协方差 reset 没有在同一不可观子空间保持一致；(c) landmark promotion/observe 被错误消费、协方差变化过乐观；(d) 视觉残差重投影/时序/标定系统性偏置；(e) 部分增益限制 bg 后，其他状态吸收了错误残差。

具体工作：
- 对 `project`、`factor`、增广 W、运动 F/J、right Jacobian、reset 逐项中心差分；对 SE(3) 变换、世界 yaw/平移变换做残差不变性测试。在观测路径各处检查 $H N\approx0$、传播 $F_k N_k\approx N_{k+1}$、增广与边缘化和 reset 的 gauge transport。结构无关因子和成熟路标因子都检查，不只看后者的 P PSD；测试相同观测的第一次与第二次线性化。注意不同 gauge 基选择可右乘非奇异变换，不要盲目直接比较两个坐标基矩阵。
- 参考 [OpenVINS](https://docs.openvins.com/) FEJ、MSCKF 的不可观一致性（[FEJ 说明](https://docs.openvins.com/fej.html)）、[VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) 预积分与滑窗边缘化、[VINS-Mono](https://arxiv.org/abs/1708.03852)；必要时对照 [GTSAM IMU factors](https://gtsam.org/) 思路。必须解释引入方案与现有右扰动/扩展状态/冲击回退的兼容性，并记录出处。不要在没有基线/测试的情况下整仓换成 VINS-Fusion，也不要直接复制 GPL 或不同许可证实现。
- 若 FEJ/OC-EKF 审计证实问题，先为 clone 提供清晰的固定线性化参考或明确统一的 observability-constrained 更新；保持联合协方差，正确处理跨 clone/landmark 的误差和测量相关性。若引入部分姿态增益，必须有统计上合理的模型与完整 Joseph 形式，不得裁掉 yaw 增量使姿态“好看”。任何雅可比、测量模型变更都必须增设解析/差分/不变性回归。
- 若视觉几何是主因，独立评估 PnP 相对旋转、对极残差、深度、内点分布、曝光和运动模糊、像素不确定度、时间偏移与相机-IMU 外参。以相对旋转结果作一致性诊断或替代/重新设计原观测的一部分；不得把同一像素的 PnP 位姿、深度和原重投影当独立观测重复融合。
- 在 yaw 问题解决后，检查 Z 方向与 (b_a) 的系统偏差、重力对齐与加速度模型，再处理三维位置闭合。对快速运动和真实时变 bias 必须能学习，不能锁死 bias、硬设速度为零或整体降低全部修正。

### P24-R：实时性，独立提交及性能审计

先记录时间分布和实际线程，不把高频预测输出当视觉更新率。前端 KLT/双目关联/金字塔/重投影、结构无关因子 QR、逐地图点更新、P复制/重置、节点队列等待均需拆开 profiling（P50/P95/P99/max，处理帧/丢帧/迟到原因），检查异步 coalesce、OpenMP 是否启用、线程 CPU、blocking、调度/温度及内存。初期优先低风险：复用已算金字塔和临时缓冲，缩减不必要协方差复制，批量可并行、确定性合并的独立几何任务，评估 1/2/3/4 线程，避免 Eigen、OpenCV、OpenMP 嵌套过度订阅。只有基线指标和数学等价验证通过才改变处理策略。A7Z 实机 1× 目标建议：视觉有效更新 ≥24Hz（若实际输入不足则 ≥90%健康配对率），跳帧 ≤10%，高频年龄 P95 ≤10ms，后端年龄 P95 ≤70ms，高频不出现>100ms中断，保持稳定 CPU 温度/频率并为规划预留资源；这些是初始工程验收线，不是现状或保证。报告总CPU以“一个核心=100%”和全板总容量两种口径，规划实际同时跑并测其延迟，建议至少预留约30%可用 CPU/调度余量，最终由 A7Z 实测决定。禁止关闭健康检查、降低精度目标、通过重复/虚构发布提高赫兹。

### P3（后续阶段，不与 P24 混改）

基础双目可靠后才引入三相机和 ToF：第三相机独立几何轨迹、共视场不足也参与联合状态；ToF 平面量测只约束可观方向；对不同传感器质量独立判别；协方差传播正确处理冲击饱和、遮挡、无观测时间。不保证所有传感器都退化时仍然定位。先复用仿真单传感器失效矩阵、引入真实样本/可控模糊与噪声、分阶段台架回放，然后安全隔离和恢复。历史待实现安全架构见 ALGORITHM.md；禁止越过台架/仿真验证就接飞控闭环。

## 5. 验收门槛与报告

以下为下一阶段目标，**不是现有成绩**。必须在同一原始数据集、相同参数（除明确消融项）、同一时段固定窗口、同一硬件条件下比较；最好各版本≥3次重复，报告中位数和范围，有真实真值则新增不改变对齐口径的 ATE/RPE。先做同包固定窗口，再做不同运动和光照的保留包，避免过拟合手持两圈。

| 项目 | 最低进入复核门槛/目标 |
|---|---|
| 航向 | 第二圈与最终闭合都 ≤3°，争取 ≤1°，第一圈不得明显恶化；同时保留实际 yaw 运动，不以锁 yaw 达成 |
| 位置 | 优于 P2.2 默认与 P2.3 的水平/3D闭合；阶段目标第二圈水平 ≤0.5m / 三维 ≤0.8m，最终也检查。新 VINS 同标定结果获得后，以其为对照要求重复精度优于 VINS（未达要明确）；不可用旧 VINS 当最终阈值 |
| 估计完整性 | 同包无 LOST、重置、NaN/Inf、时间倒退；短遮挡和真实 bias drift 测试通过，IMU 削顶不作为真观测；健康状态不能假报 |
| 正确性 | CTest 核心、标定、P2/P21/P22/P23 和新增失败复现通过；ROS2 Humble 测试与仿真回归结果真实；数学改动必须有数值差分/不变性/PSD证据 |
| 性能 | P24-D 诊断模式关闭不得明显退化；估计器候选先报告与 P23 的视觉Hz、跳帧、相对年龄、缺口；P24-R 以上述 A7Z 工程目标定量验收；CPU/规划余量待实测 |
| 安全 | 仅仿真/离线/拆桨台架；需要故障隔离和恢复验证才允许下一阶段受控飞行 |

任何未达项明确列出，不允许只报改善指标。若 only 仿真通过，结论为“合成回归通过，实测待验证”；若真实同包改善但其他工况退化，则提交为候选、暂不合并。不改历史 JSON、历史文档数字、原始袋；新增日期/提交的报告。记录清晰的变更范围、失败实验、回滚方法，使用 [交叉审查模板](REVIEW_TEMPLATE.md)。

## 6. 重现、构建和给用户的测试操作

ROS Humble 环境中：
```bash
colcon build --packages-select raviro --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run raviro raviro_node --ros-args --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p23.yaml"
```
基线标志 `hybrid_input=1 gauge_consistency=1 gyro_bias_gain=1 rotation_tracking=1 gyro_bias_guard=1 init_duration=1s`。先启动节点、确认正确参数和输入不存在其他发布者，然后启动录制，最后 1×播放同一原始包（不同运行只播放一个估计器，保持上游 QoS/clock 设置一致）：
```bash
ros2 param dump /raviro > p23_params.yaml
ros2 bag record -o RAVIRO_01_P23_REPEAT_1 /raviro/odometry /raviro/imu_propagate /raviro/status /raviro/prediction_status /px4/imu /tf /tf_static
# 另终端，示意：设为真实原始包路径。若需要 /clock 请始终采用一致设置。
ros2 bag play <原始图像和IMU录包目录> --rate 1.0
```
P24-D trace topic/文件应另行记录；留好启动日志、实际完整参数、录包 metadata、`git rev-parse HEAD`、`git diff --stat` 和传感器性能日志。建议在独立 ROS_DOMAIN_ID 进行无飞控的 replay，避免同时启动驱动和回放形成重复输入。CPU 测量用 pidstat -t 或 top -H / perf（按板卡权限），采样频率固定，记录是否启用可视化、规划负载和频率/温度。原始相机图像很大，不需每次重复上传；用户保存同一原始包供双方本地重放，将输出袋和统计文件提交给审查者。

VINS 对照：在 RM_flying_robot_control 新标定分支重新构建 `vins_fusion_ros2` 后，以其自带 launch 或直接传该分支的 YAML 绝对路径，保持同一 replay clock 语义、关闭额外干扰。其 `/odometry`、`/imu_propagate`、`/px4/imu` 及相应 status/TF 记录；确认 `estimate_extrinsic=0`、`estimate_td=0`。原始输出采用同一时间窗；不同估计器初始坐标分别扣中位数，不进行终点强制对齐。

无需 ROS 的结果袋统计：
```bash
python3 -m pip install numpy scipy
python3 tools/compare_output_bags.py /path/RAVIRO_01_P22_1 /path/RAVIRO_01_P23_1 /path/RAVIRO_01_P24_1 --json result.json
```
默认是该固定数据集四窗，可用 --windows 3 12 60 69 114 120 132 136 显式指定。脚本仅支持 Humble SQLite3 已知 little-endian CDR 消息，不是一般 ROS bag reader；原有 tools/benchmark_bag.py（需要 ROS）保留。直接积分依赖日志较近的 bias 与近似时间对齐，事件累加只是诊断，不能代替 P24-D 精确账本。详细基线 JSON 可向用户申请私下提供，或使用同一原始输出包复算。

C++ 回归（不依赖 ROS节点）：
```bash
cmake -S . -B build/regression -DRAVIRO_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/regression -j2
ctest --test-dir build/regression --output-on-failure
```
MuJoCo 集成按 TESTS.md、工作流固定依赖；在 ROS 环境补 `python3 tests/check_config_ros.py`、launch 试跑。P23 上次已通过本地编译与 P23测试（其合成时变 bias/短遮挡 568 个有效融合帧、无 LOST，末端 yaw 1.57°，最大2.32°，P22 对照 -0.85°/0.86°，故合成没有优于 P22）；此前核心等回归通过，当前交接只改文档与脚本，未重跑 ROS Humble 或 A7Z。

## 7. 下一位 AI 开始时应回答

先向用户提交不超过一页的计划：已读的基线 SHA、测试结果、你要验证哪个假设、准备修改哪些文件、如何复现、实验与回滚方案。第一阶段只做 **P24-D** 可观察性诊断和对照，不直接重写滤波器。若拿不到原始包，明确缺什么，先写可重复的诊断和合成测试。完成后新建候选 PR 或分支，并附 REVIEW_TEMPLATE.md 的各项数据；由用户把候选 SHA、diff、输出袋、日志/评估报告交回 ChatGPT 复核。复核前不合并、不覆盖冻结分支、不删除失败实验。若遇到另一个 AI 的判断与本文件冲突，要求用代码/公式/可复测实验澄清，不凭模型身份认定任何结论。

## P26-P 前端延迟修复候选（DeepSeek，2026-12-26）
父版本 P26-P `b10cc02`，独立分支 `deepseek/p26p-frontend-latency`，候选提交 `474d6d8`（后续文档提交单独记录）。修复 A7Z 上 hold=15 ms 导致的 late 丢帧（overlay hold=40）、OpenCV 原生线程与全节点大核亲和性、可回滚视觉预算 880 ms；新增 `cpu_affinity_node_selection`、`p26p_config_contract` 和 `tools/analyze_frontend_run.py`。完整 A/B、失败实验、回归结果、未达项和回滚见 [2026-12-26 审查](reviews/2026-12-26_474d6d8.md)：A7Z 最终配置 0 LOST、front 约 16.4 Hz、down 约 11.1 Hz；高频最大缺口 345–451 ms 未达 <250 ms（36.6 s 低视差 metric 缺口），yaw 约 9–10° 未解决，规划共载/RSS/真实断流未测。A7Z 失败项 `yaw_consistency_p22` 在未修改的 core 代码上可复现，未放宽阈值。下一候选优先查 36.6 s 的有效 metric 缺口和 yaw，不重复盲目加线程；规划共载需实际 deadline 测试。仅离线/拆桨台架，未合并。
