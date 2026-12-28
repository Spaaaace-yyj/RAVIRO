> 2026-12-26 最新决策：先读 [P27-A 复核](reviews/P27A_20261226.md) 和 [分支索引](BRANCHES.md)。P26-U `77f1432d099df9265ecf188269e92aa5d727525f` 为当前冻结实测滤波基线，独立 `p27a-fixed-lag` 为非线性后端候选（只离线）。ToF 优先完成原始观测、zone/时间戳/标定及可重复模型；后续由主设计选择图优化因子还是独立 ESKF 候选。本文 P27.1/2 原为 ESKF 路线历史设计，不能直接在 P27-A 中开启 ToF 或删除互斥检查。并行开发须用户确认父 SHA，单独分支，不改主候选。

## P28-C 最新入口
无需精测所有姿态高度即可用六个独立静止倾角验证 TOF 光学自转，见 [P28-C](reviews/P28C_20261228.md)。粗平移基于 cam2 和实测毫米偏移，坚持 observe/unconfirmed 起步。实际原始 ToF 数据尚未获得。


## 2026-12-28 当前候选（优先于下文历史方案）
P28-B 已在原生 OpenVINS 节点加入独立 ToF 模型、observe 与显式外参 fuse 入口，以 unknown horizontal plane Vec(1) 联合更新，不涉及旧 ESKF 中的 batch gauge guard。参考 [P28-B](reviews/P28B_20261228.md) 和 [标定](TOF_CALIBRATION.md)。下一阶段从用户确认的冻结 SHA 分支做真实模型/外参/时间配准与原生 covariance 测试；后续精确异步、共享 plane 的下视深度更新、冲击失效隔离。下文仅保留 P27 历史设计，不可直接修改旧 ESKF 开关。


> 2026-12-25 更新：用户尚未交接 DeepSeek。先完成 P26-P 复核；后续接手时从用户确认的冻结 SHA 创建候选，而不是自行选未验收版本。

# DeepSeek 后续工作：P27 ToF 融合与稳定性/性能

## 0. 前提和权限

主设计/最终复核为 ChatGPT，DeepSeek 提交独立候选；用户做原始输入录包与台架验证。在用户确认的 P26-U 或 P27-A 明确 SHA 上建 `deepseek/p27-tof-<topic>`，不要改写/合并任何既有分支。先读 AGENTS、README、ALGORITHM、TESTS、DEVELOPMENT_HANDOFF、P26/P26R review。**P26-R 已完成同包回放，LOST 消失但下视严重饥饿、位置/yaw 仍偏；P26-P 是尚待 A7Z 实测的后续候选。当前不要宣称已通过或把 ToF 加上后掩盖视觉退化。** 先独立评估并保留 P26-U（或同 SHA P27-A）作为 ToF-off 基线。无权限更改实物标定、飞控、不擅自下载依赖、不直接闭环飞行。

## 1. 现状与风险

前双目（尺度和前方特征）+ 下视独立单目 + IMU 共享联合误差状态及 clone，非重叠视野不需要像素跨相机关联；当前算法 batch gauge 在 `Estimator` 构造函数明确禁止 ToF 同时开启。不得简单删检查或静默退回 P25-A transported gauge。P26-R 改善资源调度/轨迹和真实健康证据，位置/yaw 长期精度仍待提高。现有 `src/range.cpp` 有 8×8 距离到临时平面、RANSAC、增广、更新逻辑，是旧研究实现；不代表满足 P25-R gauge/时序/冲击一致性。

## 2. 设计次序

### P27.0：接口、标定及观测模型（先不融合）

- 核实实际 ToF 驱动消息、64 zone 排列、FOV/每 zone 光线、距离是沿光线 range 还是光轴 depth、单位、状态/置信度/信号强度、时间戳与曝光时间，和下视相机视场/外参。逐 zone 标定量程、偏置、温度/材质、坏点；标定文件由用户提供。不能凭空编写数值。
- 保留原始距离及有效性，输出可关闭、低频 debug（8×8 深度颜色、有效掩码、平面残差/法线、质量、新鲜度、拒绝原因），不要将绝对距离当作世界 Z。定义明确坐标 `T_I_T`（ToF→IMU）及右扰动。
- 对归一化 ToF 射线 u_j、量程 r_j，点 q_I = p_IT + R_IT u_j r_j。世界点 q_W = p_WI + R_WI q_I。平面 n_W^T q_W+d=0（单位 n）。预测 r = -(n^T(p_WI+R_WI p_IT)+d)/(n^T R_WI R_IT u)。拒绝接近平行、负距离、超量程，遮挡/混合像素、非平面、多平面。若设备输出轴向 depth 则按其定义转换，不直接套 range。
- 平地世界 Z 仅在地面参考明确时可作为相对高度；坡地正确使用法线。水平未知平面 **不能直接约束平行于平面的 X/Y 或绝对 yaw**。未知世界平面和姿态联合估计还存在整体平移与世界 yaw gauge；不要伪造绝对高度/位置。
- 自然纹理地面由下视视觉提供切向/旋转相对约束，与 ToF metric 深度组合改善尺度与 XY 漂移；但下视视觉纹理不足时不创造信息。纯旋转和动态物体需诚实降级。

### P27.1：正确 ESKF 平面观测（独立开关）

1. 先画状态与误差坐标，分析 `gaugeBasis/activeGaugeBasis`、plane 2D tangent + d、clone/landmark、hybrid IMU/jump。明确世界平移/绕重力 yaw 下 plane 随世界变换：n'=R_g n，d'=d-n'^T t_g。H*N≈0，含增广及边缘化、reset、batch prior 上的 Jacobian。采用数值差分和随机 SE(3) gauge 不变量检验。不要给未知 plane 注入假固定世界先验。
2. 估计高质量平面压缩观测（法线两维 + 距离）及其完整 3x3 协方差；按每 zone 置信度鲁棒加权，保守考虑像素相关/共同偏差，避免低估。或只选一个经证明与现有框架一致的 raw ray residual 接入。不能将同一帧 raw rays、拟合平面、派生高度各独立更新一次。
3. 平面初始化保留状态与平面完整交叉协方差；重初始化/切换平面是显式事件，不可强设世界高度或清空姿态协方差。检查现有 `range.cpp` 双副本循环对 persistent 模式是否一致，更新一次 prior 后同步 output；避免重复应用同一观测。
4. 使用真实采集时间、有界队列，处理过期/丢失 ToF。用创新门限、有限值、有效 zone 数、空间分布、残差、法线可观性与持续一致性门控；无地面或超量程只拒绝 ToF，前双目和 IMU 继续。ToF 有效但视觉失效时只能约束可观分量，不能把 health 标成完整 TRACKING。
5. 保持 P26-R 关闭 ToF 时逐样本回归不变；ToF enable 配置仅在上述测试完备后解除 batch_gauge guard，新增明确模式/参数。异常关断/恢复不得直接 reset odom、不允许隐藏 LOST。
6. 禁止复用同一观测组：ToF 图像辅助视觉点深度时，必须说明与 plane/height 的相关性和联合更新；MSCKF pixel 只能一次消费；PnP 仅作独立证据和 bias 守护，不重复作姿态测量。
7. 本阶段优先 ESKF。因子图不是天然更准确：仅在正确 ESKF baseline 及量化瓶颈明确后设计固定滞后优化（相机/IMU/ToF factor、先验边缘化、gauge、失效隔离与算力上限）。必须独立分支比较，不能把实时性未验的全窗口求解替换主后端。

### P27.2：下视+ToF 协同与冲击验证

允许通过相对地面几何将有质量的下视像素变成 metric 约束，但严格核实与共享 ToF plane 的联合 covariance；非平面换面与纹理缺失时优雅降级。IMU 削顶保留原 axis mask、impact state、真实 covariance 传播；独立视觉/ToF 观测可帮助恢复可观分量，不能伪造从饱和 IMU 得到的丢失运动。出现不可观状态须保持诚实不确定性，不保证任何冲击必不发散。目标稳定性与精度、延迟有量化置信证据。

## 3. 测试矩阵

| 层级 | 用例 | 必检 |
|---|---|---|
| 数学 | 右扰动差分，平面切空间，gauge 平移/yaw，增广边缘化 | Jacobian 误差阈值、H*N、交叉项、PSD |
| 合成静止/运动 | 高度变化、平地 XY、偏航、坡面、纯旋转 | 真值 RMSE/误差增长、非观方向不收缩、无重复使用 |
| 合成故障 | 无地面、超距、缺失、混合 zone、突变 plane、延迟/乱序、单相机遮挡、IMU clipping | 质量门控，状态不发散，真实健康及自动恢复 |
| 原始数据 | 同一三相机+IMU+ToF 输入，P26-R(ToF off) vs P27(ToF on) 1× 各≥2次 | XY/Z/yaw 回环、各停留窗口，LOST 段及持续时间，恢复延迟，状态覆盖率 |
| 实机目标 | A7Z 驱动 + RAVIRO + 规划，共载 ≥2–3 分钟 | 各线程 CPU、RSS、P95/P99 处理和队列、最大高频缺口、规划 deadline、热/频率 |

无真值时只能汇报相对重复定位/静止漂移，不写 ATE 或“超过 VINS”。同数据、正确同步外参、统一对齐和窗口下与 VINS-Fusion 比较；目标正常路径 0 LOST，精度不退化且明确改善 z，XY/yaw 不靠假约束；真实故障允许 LOST 并记录。快输出不能用插值假造输入时刻。禁止为了优化指标缩小测试窗口。原始袋、细粒度时序不提交公开仓库；提供实验命令、哈希、汇总和失败报告待复核。

## 4. 交付

每阶段独立 commit，更新 README/ALGORITHM/TESTS/DEVELOPMENT_HANDOFF 和 review（使用 REVIEW_TEMPLATE），附开关和回滚指令；提供明确 SHA、代码差异、数学推导、实际运行结果和未运行测试、性能/精度风险，以及后续最小改进计划。ChatGPT 下次读取这些材料、独立复测并决定 cherry-pick/拒绝/继续修复；DeepSeek 不自行合入主线。具体提示词见 DEEPSEEK_PROMPT.md。
