# RAVIRO v0.1 实现说明

## P28-E：静止 seed、冲击量测不确定性与健康门控
仅当同一静止窗口的前双目共同 ID/像素和 IMU 均通过才初始化 native G→I/FEJ/协方差，yaw 与平移为任意 gauge；不重复融合 prior。按原始 IMU 峰值给 gyro/accel white noise 方差乘数、插值取较保守端点，后端及 fast 一致地进入 GQGᵀ，未裁剪原始量测亦未假定已知 clipping mask。健康以 actual accepted corrections、时间与协方差判定，冲击降级、恢复要新视觉校正，严重失效锁存。KLT 预处理流水线不改变 native 像素/金字塔，DB/State仍单 owner。见 [P28-E](docs/reviews/P28E_20261229.md)。

## P28-D：独立实时预测与有界调度
仅后端线程写 native EKF/feature DB，向私有 15D IMU State/Propagator 值拷贝后验和完整 IMU marginal covariance，并统一 IMU clock；独立原始 IMU 流仅预测，不反馈。以 anchor age、raw IMU gap 和 bracketing 门控，不伪造时间戳。另分离 ROS IMU callback、共享图像生命周期，关闭可选输出重建而不改量测数学；显式 deadline 丢图/IMU 优先，保留计数及回退。KLT 与后端仍单 owner。见 [P28-D](docs/reviews/P28D_20261228.md)。

## P28-C：可诊断性和 ToF 粗外参
保持 P28-B 先验、平面模型和原生数学，扩展诊断而不降低拒绝门限。用多姿态静止重力和 ToF 平面法向 Wahba 拟合旋转，cam2 光轴 0/90/180/270 候选及留一检验；粗平移由 cam2 光心加已测偏移。平移非标定，配置仍 observe。详见 [P28-C](docs/reviews/P28C_20261228.md)。


## P28-B：独立 gyro bias 观测与联合 ToF 平面
详见 [P28-B 推导、可观性、时间配准与门控](docs/reviews/P28B_20261228.md)。启动双目+IMU 静止证据仅在不重叠原生初始化窗口时用于一次带有限协方差的 gyro bias EKF 更新。未知平面高程使用 OpenVINS Vec(1) 增广，保留全交叉协方差，并以同一联合状态更新。无已知世界高度、全局 XY/yaw 先验；不重复融合原始 zone 与派生高度。ToF 距离模式可切换，时间仅近邻 camera epoch，异常退役。下视深度协同、精确异步与冲击恢复留待实测后续，非健康保证。


## P28-A 异步多相机修正
原生 P28 三目因交错 clone 的全局长度判断不能充分晋升路标。P28-A 仅三目默认按各相机实际观测覆盖和时间基线晋升、在真实 marginalization 时退役，已有 SLAM 路标不重复进 MSCKF；延迟初始化和原生 FEJ/EKF 数学不变。前视路标原容量 50、下视额外 10，MSCKF 总预算 40、下视机会 10 可回流。下视独立抖动容忍相位门限及 70 ms 重排。无健康保证，定量诊断与消融见 [P28-A](docs/reviews/P28A_20261228.md)。


## P28：OpenVINS 原生核心

独立 P28 估计器直接使用 pinned OpenVINS `VioManager`，不再重写这一套数学。
同一原生 MSCKF 状态包含所有相机的固定外参/内参、全局 IMU 与随机克隆；
输入组 (0,1) 触发原生 stereo KLT；输入组 (2) 触发原生 mono KLT，
共用数据库与 MSCKF/SLAM 更新，利用 IMU 时间水位排序。
下视时戳先减共同偏移，再加自身标定偏移；OV 内部只加一次共同偏移。
三目按原版特征总数语义扩大预算及 clone 数以近似保留每相机资源与时间窗口。
详情及限制见 [P28 复核](docs/reviews/P28_20261227.md)。


## P27-C：静止条件运动先验与有效路标预算

[推导和实测](docs/reviews/P27C_20261227.md)。只有连续双目近静止+正常 IMU 证据才可提出有限协方差的速度/相对旋转软先验；不硬锁偏置、位置或全局 yaw，边缘化后约束退役。可选跨时间轨迹排序和有限 bias 随机游走消融。默认先轻量排序再按有效预算进行原三角化与点 LM，保留原集合、顺序与消费规则。所有新精度选项默认关闭，保持独立离线。

## P27-B：独立多相机特征生命周期（离线）

见 [P27-B 设计与真实 P27-A 复盘](docs/reviews/P27B_20261227.md)。每眼独立 KLT/金字塔/时间历史，ID 与 EKF 生命周期分离；全局质量地板和空间补点，拒绝失配、遮挡、缺口，前左右用实际外参和归一化极线、正深度进行合法同批关联。原始畸变图上跟踪，单点去畸变输出到原光轴的理想 K，或者在原校正图上跟踪；C 记录与对应像素一致的相机模型。右目单独视野与下视异步观察有效，但不把 PnP 或估计位姿作为额外因子。图中原有去重/边缘化及 IMU 区间不重叠规则不变；原在线滤波器不读取本前端。默认 shared，独立只在显式采集时运行，仍是实验，不是飞控状态。


## P27-A 独立滑窗（实验，非在线输出）
设计参考 VINS-Mono 与 SO(3) 预积分，详见 [P27-A](docs/reviews/P27A_20261226.md)。`src/p27_imu.cpp` / `p27_window.cpp`：状态 (R,p,v,b_g,b_a)，右扰动；IMU 区间 SO(3) 中点积分及 15×15 噪声传播、偏置一阶修正与活跃区间重积分，解析 IMU 残差 Jacobian（已数值差分复核）。每个真实相机时刻用对应 (T_{IMU,c}) 投影，Huber 白化残差，Schur 消点、LM 同目标验收。边缘化最老状态时，仅吸收其相邻 IMU、旧先验和涉及它的已选择路标，整段像素退役，避免重复计数。固定先验参考点与旋转 tangent 变换；不对实时 EKF 二次融合。没有 GPS/已知地图时全局平移/yaw gauge 仍不可观。本阶段初始化定义局部坐标；不锁未来 yaw 或 bias。
采集现有前端在视觉更新前的同一 ID/时间戳/相机像素，不以过滤后位姿作约束。异步下视使用真实批次戳；不复制前视 pose，低视差和弱几何拒绝。共享 P26-U track 生命周期，图优化独立前端及在线恢复后续实现。输出仅 CSV，未校准可信协方差和健康状态，不可用于实际控制。

## P26-U：分相机量测可靠性

[详细推导、消融和工程边界](docs/reviews/P26U_20261226.md)。
P26-T 真实闭合精度退化，恢复原混合路标与两次同先验 MSCKF。
每路视觉噪声可独立建模：下视 sigma_mono 与全局 sigma 不同时，MSCKF 的 J/z 同乘
sigma/sigma_mono 后堆叠，共用 R=sigma² I 与原完整 P、交叉项；推广、逐路标与批量观测同理。
该权重不等于冻结 yaw/选择性缩小状态增益；不制造低视差深度。可选的 F/H 共识（只拒绝当前错误匹配）、
Huber 逆深度 LM、拟合几何视差门控、同 prior 轨迹 NIS 权重、同一路标双眼联合 NIS
均须通过独立消融，不自动启用。真实下视光滑瓷砖特征不足时允许无约束；
不修改健康判据、饱和/冲击处理、标定、ToF、排序和飞控配置。

## P26-T：特征生命周期与参考线性化

见 [P26-T 设计/数学/测试](docs/reviews/P26T_20261226.md)。
KLT reference-only 像素不进入下一 EKF 段，合法两视单目轨迹消元得到一行运动约束，
锚点逆深度 LM 保留几何门控；可选 clone immutable reference Jacobian 经当前右扰动映射，
用当前残差、共同先验单次 MSCKF 更新，并保留当前 gauge 投影。
这不是完整 OpenVINS FEJ，不重新启用长期 transported gauge，不锁 yaw；
不改变混合 IMU、健康阈值、ToF 或像素消费规则。可经第二层关闭持久路标比较估计一致性/CPU。


## P26-S：分阶段并行、双目时序校验与可选共同先验观测

- 仅不可变 YAML 相机校正图与原始图像 buffer 可提前传给 ImagePrepPool。后台产生同一 OpenCV 去畸变和 19×19、3 层 LK 金字塔；票据与消息身份绑定，双目配对同步搬移票据。每路最多 3 个有效票据，最多 3 个后台线程，过时/重置/失效的投机结果取消，原图仍按原始排序/预算规则处理。估计器从不等待后台：未完成或出错即走原同步路径。动态 CameraInfo/TF、ToF 不参加投机。OpenCV 全局线程上限不在 worker 中动态修改。
- P26-S 第一段仅把无状态图像预处理移出估计器临界路径。KLT 轨迹依赖 clone 淘汰、路标提升与 hand-off，仍由有序 worker 提交，不允许异步线程修改轨迹/滤波状态。保留同一 40ms reorder、100ms hard stale、健康与 fast predictor 判据。后台的 prep CPU 亲和性只是调用线程的请求，OpenCV 全局团队实际分布需 A7Z 实测。
- `vision.stereo_temporal_gate`：复用既有前视双目 PnP RANSAC 的前帧双目深度与当前左目像素；已有 PnP 合法性与空间分布检查通过，额外要求 ≥25 个 inlier、≥80% 一致率、中值残差 ≤1 px、历史视差 ≥8 px。对非共识点把历史视差 ±1.5 px 传播至当前像素；只有实际残差超过 4 px + 深度引入的预测像素不确定度才拒绝当前匹配。不给 PnP 额外滤波测量、不删除既有历史观测；弱共识、小视差、无有效双目时保持原路径。
- 可选 `vision.batch_landmark_observations`：收集已经存在的成熟路标 **当前时刻** 未消费像素（提升时消费过的历史像素不再进入），在本帧提升/跟踪处理完后对同一先验构造每个观测 H_i、r_i。旧的每个像素 8px gross / 2D 9.21 NIS gate 不变。堆叠 H、r，S=HPHᵀ+σ²I，完整 S 保留交叉相关；沿用 visualUpdate 的部分 gyro-bias gain 与 Joseph excess、右旋转一次注入及协方差重置。通过门限的像素只消费一次；无有效像素的轨迹退役。批量诊断事件的相机 flags 为参与像素并集，混合批次不可人为拆分。仅允许 persistent + innovation gate + batch gauge，不开启 transported gauge。
- 这是共同先验 EKF 更新，不是完整 FEJ，不引入额外 PnP 姿态因子、不冻结航向，也不声称绝对 yaw 可观。与原 sequential update 的门限判定时刻/顺序不同，合成常态/单相机遮挡回放有小幅 yaw 退化，因此联合更新默认关闭，真实图像闭合差必须独立消融。新增有效融合批次、票据命中/回退/驱逐和联合路标批次/行数诊断。


## P25-A：沿误差坐标一致输运不可观方向（候选，2026-12-24）

参考 [OpenVINS FEJ](https://docs.openvins.com/fej.html)、[analytic propagation](https://docs.openvins.com/propagation_analytical.html)、[MSCKF nullspace projection](https://docs.openvins.com/update-null.html)。OpenVINS FEJ 在指定的 first-estimate 线性化点形成一致的状态转移/观测雅可比；RAVIRO 的右扰动、健康 IMU 随机输入替代、21 维运动状态和持久世界路标不同，**本实现不是完整 FEJ，更不是复制 OpenVINS 源码**。

本地重力对齐 VIO 在没有先验地图等外部观测时，对整个状态的三维平移和绕重力轴旋转不敏感。令不可观基 N 为联合误差坐标下的 n×4 矩阵。初始化由物理 gauge 生成一次，沿实际线性化状态变换输运：传播 N←FN；随机输入替换用与协方差相同的 J；clone 插入复制姿态行；路标条件增广追加 WN；状态边缘化删除对应行；SO(3) 右扰动重置使用实际 Jr；冲击状态增广初始独立误差行置零。临时迭代线性化不改变基准 N，最终后验只做实际 reset，不再做额外的 covariance-only rank-four 修正。

MSCKF 仍先逐轨迹消去路标，第二轮雅可比映回原 prior 坐标并以原始导数构造线性化残差。对实际观测支持内的 N_s 做带列主元 QR 得正交 Q，H←H−HQQᵀ；完全未观测的列保持零。第一轮门控和最终压缩观测使用同一约束；成熟路标增广的余空间因子及后续像素观测同样在当前协方差坐标投影。路标增广 W 不人为修改，N_new=W N。账本 v3 保存投影前及实际最终压缩/增广后的 ||HN||，而非只记录当前几何线性化处的数值；轨迹构造并行，诊断最大值串行归约避免数据竞争。

这一机制保持所选择的线性不可观子空间，并不证明非线性全局一致性或消除所有真实测量噪声、时序和几何误差。相对 yaw、速度、深度仍从原始图像与 IMU 估计。运行时开关 `vision.transported_gauge` 默认 false；候选要求 hybrid IMU、persistent stereo、gauge consistency/projection 且 ToF 关闭。ToF 平面新建/重置尚未适配，禁止在 P25-A 中混入。可独立消融 `vision.fixed_linearization`（单轮观测，默认 false）；不使用 P24-F robust S scaling 或年龄门控。详见 [审查](docs/reviews/P25A_20261224.md)。


## 当前 P2.3 实现增量与已知问题（2026-12-23）

本文后半保留 v0.1 基础设计/历史未实现方案。以下为 P2.3 实机配置相对早期方案的关键变化，冲突处以此段和源码为准。当前冻结提交 `b677414ef8d332b47f55cd27ce57b0544bcf63d5`，实测新基线及后续实施顺序见 [交接文档](docs/DEVELOPMENT_HANDOFF.md)。

- **P2 持久视觉与异步计算**：对已结束/达到处理时限的轨迹一次性消费像素，保持成熟路标的联合协方差。P2.3 默认 `persistent_updates=true`，不是旧版每帧重算活动轨迹；高频预测从估计器 anchor 重放尚未吸收的健康 IMU，不作为第二套视觉后端。相机/ToF/IMU按校正后的独立时间排序，双目允许3ms近似配对，reorder=15ms，积压超过100ms可跳过陈旧视觉，不跳过 IMU/ToF。
- **P2.1 混合 IMU 模型**：健康 gyro 组以量测减去 bias 的随机变换设置角速度（保留与 bias/clone 等交叉项），健康 accel 组设置世界加速度；健康组各加入一次输入测量噪声，传播用中间姿态。量程削顶/缺失时退回扩展状态观测，保留有效观测轴；不要把 rail 当精确运动。完整传播与增益雅可比见 motion.cpp、tests/p21.cpp。
- **P2.2 一致性**：全局平移3维和绕世界重力轴yaw一维均不可观。构造 gaugeBasis N；结构无关因子在迭代 pass 中映射到原先验误差坐标约束测量子空间，误差重置协方差 transport 保持 N（非完整 FEJ）。成熟路标另一路径有独立 H 而非直接使用同一投影；P24-D 实测其 `H*N` 约 `1e-11`，但把协方差-only gauge reset 逐次用于每个路标更新会在真实包注入约 7.5° yaw 偏差。因此 P2.3 实机配置显式 `vision.gauge_reset_landmarks=false`（代码默认仍为 true 以兼容 P2.2/P2.3 既有合成回归），仅 MSCKF 结构无关更新保留 reset/projection；这不是关闭 gauge consistency，也不是 yaw 硬约束。不能把 gauge consistency 误解为禁止观测真实相对转动。
- **P2.3 bias guard**（bias.cpp）：从先前双目深度/当前左图通过 PnP 求相对 body 旋转 $R_i^T R_j$，对短 IMU 窗口逐步预积分。对右扰动，bias Jacobian 递推 $J_{k+1}=U_k^T J_k-h_k J_r(\phi_k)$，PnP/IMU 相对残差只作门控证据而非独立观测。稳健中位/MAD、时间跨度、两半方向一致及有效性检验按轴判断；1 为不可信 uncertainty sentinel。没有可信证据时以独立静止 IMU 均值为 anchor 约束视觉 bias 增益，可信时最多向 anchor ±0.002 rad/s 扩张；默认保护带0.0005 rad/s。只限制视觉增量，不锁死 physics/IMU 与静止校准。增益变化用同一 nominal/posterior K，Joseph excess 保留正确协方差；健康 gyro 保持相应 w+bg 增益关系。饱和、冲击、已确认静止时不进行视觉 bias 学习。
- **静止零角速率**：P23 初始化用连续1s IMU统计窗口（实际第一被消费样本可能非录包第一样本）；静止时另要求低视觉流、PnP 累计旋转和安静 IMU，不能以加速度模长单独判定。约50Hz有条件的软约束 w=0，其更新仅限角速度与 bg 块，保留部分增益的完整协方差；不强制位置/速度或历史姿态回零。独立原始 IMU 静止均值缓慢更新 anchor，不用视觉后验做自反馈。仅21次零速率更新在本次实测触发，静止覆盖不足待审计。
- **实测更重要的误差通道**：P23 的在线 bg_z 最小 -0.00144 rad/s，显著好于 P22 -0.01365；但完整 yaw 第二圈仍20.04°；独立积分 P23 日志 bg 得1.87°，近似逐视觉事件投影世界Z的修正累计约+17.02°。P24-D 首先分解 map/structureless/propagation/gyro 路径，检查 H*N、F*N、reset、QR/重投影、w+bg、重复观测和真实时间戳，不把现象当作已证明单一模块存在 bug。不要继续盲调 bias gain，不要强行抹掉 yaw 修正；保留 P2.3 的 LK，浅层旋转预测和 PnP 硬删特征试验已回退。

当前实机配置窗口10 clone、120特征/相机、18成熟路标；独立单目和 ToF关闭；实际未验证 A7Z 性能、完整冲击工况和恢复/飞控安全。历史文档中的默认值是相应早期配置，不是 P23 的实际值。

## 状态、时钟与计算路径

记 B 为 IMU 原生系，W 为局部重力对齐坐标系，D 为 base_link。姿态把 B 向量转到 W，右扰动旋转。状态顺序固定为

$$x=(R,p,v,a,\omega,b_g,b_a).$$

p、v、a 在 W 表达，后三个三维量在 B 表达。初始位置为 IMU 静止起点。静止检测窗口至少 0.15 s 和 20 个样本，检查角速度、比力模长和比力相对均值变化。用比力均值对齐重力，估计陀螺仪静态偏置。匀速仍可通过此检测，因此实际启动需确保静止。至少 5 条带同步双目观测并延伸至当前时刻的轨迹通过几何检查后允许米制输出。

设计稿的全节点批量 MAP 在工程中采用固定时滞的位姿克隆和迭代线性高斯更新近似。当前状态 21 维，局部平面 3 维，每个图像时间增加 6 维，存在事件候选时再增 9 维。默认最多保留 8 个历史位姿；普通轨迹最长 0.32 秒，低基线退化时可在相同容量内暂留一个最长 1.2 秒的锚帧。每个参考相机最多再增广 8 个三维成熟路标。高频节点逐步消元，保留当前状态与历史位姿、平面、事件之间的交叉协方差。只重新线性化活动视觉因子，已吸收的 IMU 和 ToF 不做全窗口回算。迟到观测由 ROS 节点短时排序，越过已处理时间的包丢弃。相机与 ToF 具有独立采样时间，双目按相同时间戳配对。

## 运动和 IMU

实现位于 [motion.cpp](src/motion.cpp)。每次以不超过 5 ms 的步长预测。常角速度及常世界加速度均值满足

$$R'=R\exp([\omega h]_\times),\quad p'=p+hv+\tfrac12 h^2 a,\quad v'=v+ha.$$

平移白噪声 jerk 的协方差按完整积分链计算。角速度随机游走的旋转交叉项对 $A(t)=tJ_r(t\omega)$ 构成的协方差积分做两点 Gauss–Legendre 求积。偏置做随机游走。IMU 直接观测

$$h_g=\omega+b_g,\qquad h_a=R^T(a-g)+b_a.$$

各轴独立检查非有限值和量程的 99.5% 阈值，删除无效行。imu_mask 从最低位依次为陀螺 XYZ 和加速度 XYZ，63 表示都可用。剩余样本按瞬时量处理，适用本仿真默认 2 ms 物理步与 500 Hz IMU。实物的区间均值、带宽、削顶顺序和振铃需要另行建模。没有 IMU 时由相机或 ToF 的到达推进运动模型。

## 视觉与边缘化

[frontend.cpp](src/frontend.cpp) 提取分布受最小间距限制的 Shi–Tomasi 角点，用双向 KLT 检验时间对应和双目对应。左右必须满足校正后的正视差和垂直误差门限。右图已用于双目匹配时不重复构造独立轨迹，左图缺失、纯色遮挡或没有有效双目匹配时启用右目时间跟踪。图像灰度标准差低于 2 时排除该帧并结束被遮挡相机的轨迹，避免跨遮挡跟踪。独立单目始终单独跟踪，不要求与双目重叠。

[vision.cpp](src/vision.cpp) 从相交射线初始化路标，再迭代重投影。相机到 B 的标定为 $(R_i,t_i)$，预测像素为

$$u=\pi_i(R_i^T[R^T(P-p)-t_i]).$$

用 Huber 权重白化局部线性系统 $r=H\delta x+G\delta P+e$。对 G 做 QR，取路标列空间的正交补投影。这样直接消除未知三维点，左右像素不会再作为独立深度使用。对叠加的位姿与平面列再次 QR 压缩，两轮迭代更新同一个高斯先验。位姿的修正通过交叉协方差传递到速度、加速度、角速度、偏置等状态。

持久先验只吸收已结束的轨迹。活动轨迹每帧从持久先验副本重算，得到当前输出。轨迹结束或最老位姿移出前将相关视觉因子一次性写回持久先验。协方差表示下取保留变量的主子矩阵即完成高斯边缘化。当前没有长期关键帧重匹配或全局地图。活跃、成熟的局部路标可跨越滑窗，详见下节。

## 成熟局部路标与低基线锚帧

借鉴 [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)（[论文](https://arxiv.org/abs/1708.03852)）中保留已初始化特征深度和按几何选择关键帧的做法，而不是引入第二套 VIO 或照搬其 IMU 预积分。RAVIRO 使用三维世界坐标路标（等价的有限深度参数化），避免在锚帧移除时重锚定逆深度。路标位置和完整交叉协方差进入联合状态，不将历史三角化点当作已知真值。

对待结束但仍可见的轨迹拟合 $P_l$，建立像素线性系统

$$r=J\delta x+G\delta P_l+e,\quad e\sim\mathcal N(0,\sigma^2I).$$

若几何、深度和重投影合格，令 $A=-(G^TG)^{-1}G^TJ$, $N=\sigma^2(G^TG)^{-1}$，以

$$\mathcal P_{aug}=\begin{bmatrix}\mathcal P&\mathcal P A^T\\ A\mathcal P&A\mathcal P A^T+N\end{bmatrix}$$

增广路标。路标列空间和正交补像素噪声相互独立：增广使用前者，QR 投影更新原状态使用后者。升级时消费历史像素一次，后续只用当前帧的新像素对联合状态做 EKF 更新。采用 2 维 99% 创新门控与绝对像素门限；跟踪丢失即边缘化，不进行描述子重匹配。若左目失效而右目仍可用，上一帧带右眼观测的成熟路标通过已知像素与右眼图像接管（同一 ID、同一三维状态与协方差），不重新消费先前的右眼像素。深度可观测性检测使用相对于锚点的误差协方差（近似忽略旋转杆臂项），防止远处不可靠路标进入状态。

当近期双目约束缺少、健康相机路标不足 5 且整个克隆窗口平移小于 0.12 m 时，保留最多 1.2 s 的老锚，移除次老克隆与其未消费像素；状态维数仍不超过配置窗口。正常高视差路径不依赖该策略。如果过去从未有足够基线，又没有共视 ToF 平面，则仍不能建立可靠深度，不使用无依据的零速度、伪平移或固定深度约束。

ROS 输出与健康状态解耦：位姿尺度已建立且时间、数值有效时，仿真可连续发布 COASTING/LOST 预测；这些状态的 status 标明 pose_valid=0。真实飞控接入必须独立处理无效定位。

## 多区测距

[range.cpp](src/range.cpp) 用单位射线乘斜距得到有效点，转到 IMU 坐标。确定性 RANSAC 和协方差最小特征向量提取主平面，要求至少 16 个内点、覆盖至少一半有效区并且有二维分布。压缩成法向与有向距离后不再使用原射线因子。测量协方差由距离下限、拟合散布和点集展开尺度近似。

设 B 系面方程为 $n_B^TX+h=0$，世界系为 $n^TX+d=0$。初次观测用 $n=Rn_B, d=h-n^Tp$ 增广平面和交叉协方差，保持原位姿协方差不变。之后比较法向的二维切空间差异以及 $h-n^Tp-d$。连续三次法向或距离不一致时替换局部平面。单平面不提供沿平面平移及绕法向旋转的信息。为缓解悬停或低视差时的单目退化，增加共视平面辅助视觉因子。若非双目轨迹三角化退化或首尾位置差小于 8 cm，且当前 ToF 平面距离上次有效融合不超过 0.12 s、至少 56/64 区有效并为平面内点，则尝试从首个相机射线和当前平面交点初始化路标。相机与 ToF 光轴夹角需小于约 37°，轨迹各时刻的交点须落在 ToF 内部视场和量程内，轨迹不得早于当前平面的初始化时间。

向重投影残差附加软平面关联：

$$r_\pi=-(n^TP+d),\quad \sigma_\pi=0.06\ \mathrm{m}.$$

该项是局部表面共面假设，而非独立的 ToF 深度测量。其对平面切空间、距离及路标的雅可比均保留到路标消元，视觉更新仍对共享平面及位姿的联合协方差进行计算。若重投影误差超过 4 px 或平面残差超过 2 倍条件标准差，放弃该假设并尝试普通三角化。ToF 数据不重复作为已知深度吸收。平面辅助不替代首次双目尺度初始化；发生单眼遮挡仍以 DEGRADED 输出。对不共视的相机仍使用普通时间多视图几何，完全静止、无深度时不能保证输出；场景非平面或遮挡区内存在未解析的小物体时可能发生错误关联，不能仅凭内点数保证真实表面对应。

## 碰撞候选

[impact.cpp](src/impact.cpp) 在加速度计削顶时提出有限方差跳变。单独陀螺仪削顶只剔除相应轴。候选与位姿共享同一时间，保持 p 和 R 连续，给速度、加速度和角速度添加独立零均值增量 $j=(\Delta v,\Delta a,\Delta\omega)$，同时保留 j 及其互协方差。随后 12 ms 内允许常规加速度快速重设，避免未饱和轴的短脉冲被解释成姿态变化。时间和噪声为当前 500 Hz 仿真经验值。

正常模型相当于约束 $j=0$。令先验协方差为 Q，候选的高斯后验为 $(m,S)$，按零点密度比计算分数

$$L=\tfrac12(m^TS^{-1}m+\log|S|-\log|Q|).$$

这在固定线性高斯模型下对应两模型对数证据比。鲁棒权重、非线性和接触期额外噪声使实际分数只适合作判据。候选至少存在 65 ms，要求后续视觉信息和速度增量方差收缩。L 大于 4 时保留跳变，小于 −2 时通过零跳变条件更新回到平滑模型；280 ms 仍无结论时按不确定事件边缘化。没有宣称测出了真实碰撞力。完全没有削顶信号的碰撞暂不主动提议事件。

## 输出与限制

[node.cpp](src/node.cpp) 从静态外参得到 B 到 D 的杠杆臂 $t_{BD}$，输出 $p_D=p+Rt_{BD}$ 和 $v_D=v+R(\omega\times t_{BD})$，再把 twist 旋到 D。协方差用同一变换的雅可比映射。协方差尚未通过 NEES 校准，健康状态来自观测年龄、有效轴和位置方差阈值。窗口内关联一旦全部丢失，后续重新出现特征不保证回到原始轨迹。现阶段不具备飞控安全认证或任意故障下的可观测性保证。


## 后续设计：自主恢复与飞行安全（Deferred / 未实现）

> 2026-12-19 设计记录。先冻结本方案，开展当前版本的实物传感器、标定、时序和离线/旁路定位测试，待取得数据后再决定实现参数与顺序。本节是待实现的设计，不代表当前版本具备自动重初始化、可靠飞控输出隔离或安全降落能力。当前静止初始化、已有健康状态及时间异常 reset_id 机制保持不变。

### 背景与设计目标

2026-12-19 的 MuJoCo 拉拽测试录包约 120 s。第一次异常（录包相对时间约 36.7 s）同时出现加速度计与陀螺仪量程削顶，视觉地图点丢失，冲击候选未获得充分证据；约 46 s 人工重启。第二次异常（约 105–111 s）没有削顶，但视觉约束丢失且 late 累计计数快速增长，随后估计姿态与重力方向明显不一致，里程计速度和位置严重发散。该包只包含 IMU、状态、里程计等，没有原始视觉/ToF 和真值，无法确认因果顺序或计算绝对误差。现有冲击候选只由加速度计削顶触发，成熟路标丢失后无描述子重定位。

优先级：P0 隔离不可信估计、防止错误定位进入控制器；P1 在观测重新可用时自主恢复或重新初始化；P2 恢复可信的局部运动估计；P3 抗冲击与部分传感器失效；P4 尽可能维持原局部坐标系与精度；P5 由外部全局定位恢复导航。允许失去全局坐标连续性，但不得把失效预测或伪造的零速度当作可靠定位。没有足够观测时不能保证悬停，也不能保证重初始化成功或安全降落。

### 多级恢复和健康监测

1. **软恢复**：独立剔除失效测量轴和低质量几何；对健康传感器保持融合。采用有界的短时预测及自适应过程噪声。
2. **局部重定位**：利用仍可靠的历史关键帧/成熟路标、描述子匹配、几何验证，尝试恢复原坐标系；相关性未知时保守融合，避免重复计数。此功能不同于当前持续跟踪的成熟路标。
3. **完全重初始化**：严重发散且原状态无法可信恢复时，隔离旧输出，清除不可信的运动状态、轨迹/路标、平面、冲击候选及相关先验；保留经验证的固定标定和配置，按新观测建立局部坐标系。不可把进程重启等同于安全的空中初始化。

拟引入独立的 EstimatorHealthMonitor，综合有限性/协方差合理性、物理可行的速度与变化率、视觉创新和几何可观测性、IMU 重力一致性、各传感器最后有效融合年龄、队列/时间戳延迟、跨传感器一致性。协方差单独不能证明状态正确；运动检测不可仅使用加速度模长接近 g 判断静止。阈值、滞回、持续时间和恢复判据待实测标定，不预设为已验证参数。NaN/Inf 等明确错误立即隔离；短暂退化可以限时预测但必须标注不可信；持久不可观测或严重不一致则进入恢复。监测需有独立墙钟超时，不能只在传感器消息到达时更新。

建议状态流程（不是当前枚举）：

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> VALIDATING: initialization succeeds
    VALIDATING --> TRACKING: health checks pass
    TRACKING --> DEGRADED: partial observations lost
    DEGRADED --> TRACKING: observations recover
    DEGRADED --> COASTING: geometry lost
    COASTING --> RECOVERY: bounded prediction expires
    TRACKING --> RECOVERY: severe inconsistency
    DEGRADED --> RECOVERY: severe inconsistency
    RECOVERY --> VALIDATING: local relocalization succeeds
    RECOVERY --> RESETTING: failed or state unusable
    RESETTING --> REINITIALIZING
    REINITIALIZING --> VALIDATING: new local estimate
    VALIDATING --> RECOVERY: validation fails
    REINITIALIZING --> LOST: timeout / unobservable
    LOST --> REINITIALIZING: usable observations return
```

进入 RECOVERY/RESETTING/REINITIALIZING/VALIDATING 或 LOST 时默认关闭控制级定位输出，直到相应位姿、速度、尺度和观测可靠性通过独立验证；诊断数据仍可带时间戳和无效标志发布。初始化不可强制零速度：新坐标的原点可以为零，但空中速度只有在可观测且通过验证时才有效，姿态需重新建立可信重力对齐，局部 yaw 可选择参考方向。不得通过填零或低协方差掩盖未知状态。重试应有节流、超时和异常锁存，避免频繁重启；恢复失败时保持无效并通知外部安全管理模块。

### 局部坐标系与外部全局定位

RAVIRO 负责局部运动估计，外部标志点定位（如 AprilTag 或已知场地特征）负责 map 对当前 odom 的关系，控制器负责安全策略。遵循 [ROS REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)：同一 odom epoch 内保持局部连续，map 可经全局观测校正。完全重初始化建立新 epoch（例如 odom_0 -> odom_1），而不是在相同 frame_id 下静默归零。可用会话 ID + 重置计数生成唯一 frame_id；TF 中同一机体系不得同时存在相互冲突的父节点，桥接层切换/清除历史缓存的具体接口待定义。缺乏可信变换时不发布假定的新旧坐标关系，不沿用旧 map 对齐；全局导航暂停，但通过验证的新局部定位不依赖全局标志点。从原坐标系重定位成功则无需新 epoch，若存在位姿/速度不连续仍应显式报告重置。

约定 T^A_B 将 B 坐标变换到 A。新 epoch O1 中，在同一时刻 t 取得外部经验证的 map 位姿与 RAVIRO 局部位姿：

$$
{}^M T_{O_1}(t) = {}^M T_D(t)\left({}^{O_1}T_D(t)\right)^{-1}.
$$

时间对齐、外参和全局观测质量必须验证；更新后丢弃旧轨迹，重新计算新坐标系中的控制目标并重新规划。全局对齐不可用时 global_alignment_required=true，不把局部原点解释为全局位置。

### 拟议 ROS 2 接口（未实现）

| Topic | 类型 | 语义 |
|---|---|---|
| /raviro/odometry | nav_msgs/Odometry | 保留诊断/兼容输出；允许配置预测，但预测不得被当作有效定位 |
| /raviro/odometry_valid | nav_msgs/Odometry | 只提供经验证且处于当前 epoch 的定位；无效时停止，接收端必须另行监测超时 |
| /raviro/estimator_status | EstimatorStatus | 有时间戳、会话、epoch、细分有效性、故障原因的结构化状态 |
| /raviro/reset_event | OdometryReset | 显式通知重置和坐标切换；考虑可靠、transient-local QoS，旧事件按 session/epoch 检查 |
| /raviro/status | std_msgs/String | 兼容现有日志，不能作为飞控唯一安全依据 |

拟议 EstimatorStatus.msg：Header，state，uint32 reset_counter，string session_id，string odom_frame_id，pose_valid、velocity_valid、attitude_valid、scale_valid、predicted、global_alignment_required，position/velocity/attitude 的不确定度，fault_flags。拟议 OdometryReset.msg：Header，session_id，reset_counter，old_frame_id、new_frame_id，reason，frame_transform_valid，old_to_new（仅在可信时提供）。具体 IDL、枚举、QoS、事件/观测切换顺序、丢消息恢复策略和坐标变换方向需在实现阶段固化；不能假设现有 ROS Odometry 能携带有效性或重置字段。

### 与飞控及安全管理的边界

- 在进入故障态时停止向飞控转发不可信外部定位，暂停导航和旧轨迹；外部独立 watchdog 检查有效性、消息时间戳、会话/epoch 与飞控自身估计状态。
- 恢复后先验证新局部估计，再协调飞控估计重置和控制目标切换。不得直接复用旧坐标系的悬停设定点或控制积分项，也不得因全局对齐恢复就自动恢复旧任务。
- PX4 v1.17 [VehicleOdometry](https://docs.px4.io/v1.17/en/msg_docs/VehicleOdometry) 有 reset_counter；桥接需验证实际 EKF2/控制器对重置、NED/FRD 坐标转换、重置计数回绕和无效/超时的处理，不能仅靠 reset_counter、quality 或协方差保证安全。参见 [PX4 失效保护](https://docs.px4.io/v1.17/en/config/safety) 与 [Land 模式](https://docs.px4.io/v1.17/en/flight_modes_mc/land)。
- 局部位置、速度都不可用时无法保证定点悬停；仅有可信高度/姿态时按已验证的独立降级策略处理。正常 Land 模式需要有效局部位置；不能假设任何故障都允许安全降落。独立的飞控保护和人工接管须在封闭受控环境验证。RAVIRO 不负责直接发控制/解锁指令。

### 延后改进与验收清单

- [ ] 健康监测、即时隔离、重置与失效期间超时处理；记录逐传感器 late/drop、创新、观测时间和处理耗时。
- [ ] 可观测的新状态初始化、稳定性验证及坐标 epoch/事件通知；验证反复撞击、长时间遮挡、观测恢复失败及进程重启。
- [ ] 自适应过程噪声 Q_k = Q_base + lambda_k Q_dynamic，lambda_k 由逐轴饱和（包括陀螺仪）、jerk、角加速度、归一化创新等联合决定并受限；不把未削顶的剧烈运动误认为正常。饱和轴不作为精确观测。
- [ ] 有效陀螺旋转辅助图像跟踪、描述子重匹配、局部关键帧恢复，分别验证不同相机观测和 ToF 几何退化。
- [ ] 外部标志点重新对齐 map，旧导航轨迹清理及 PX4 安全桥接（先闭环仿真）。
- [ ] 完整 rosbag 回放与真值对照：三路图像/CameraInfo、ToF、IMU、TF、clock、/ground_truth/odometry、/raviro/odometry、/raviro/status；统计检测/隔离延迟、错误有效输出次数、重初始化耗时、重置后误差及恢复成功率。
- [ ] 可选短时备用估计器：评估 A7Z 资源与共同故障风险，独立健康检查及切换坐标对齐；暂不实现。

**当前实物测试边界：** 此原型未具备本节所述安全保护。先在拆桨/不解锁条件下记录传感器与定位，检查实际量程、单位、方向、硬件时间戳、内外参及静态/手持轨迹，使用独立真值或标志点对照；再考虑受控环境下旁路记录（不反馈飞控）。在安全机制与闭环仿真、飞控保护通过验证之前，不使用 RAVIRO 作为唯一实机定位反馈，也不在人员附近进行自主飞行或主动撞击试验。后续测试结果应记入 TESTS.md，而非将本节的设计目标写成已通过的指标。


## P26-R：异步观测健康与预算（候选）
状态方程、gauge 及批次更新数学保持 P25-R。独立相机的采样间隔不等同融合时钟；到达的图像本身不是有效观测。仅以实际应用的 MSCKF/相关 landmark 观测（含晋升时独立残差）刷新 rolling evidence。取最近 0.12 s 的不同 track ID，>=5 才更新 visual timestamp 为真实最新观察时刻；不改变 stereo metric 或 health 阈值。不桥接丢失 clone，短轨只在有界窗口内等待实际时间点。预算按前向完整双目服务时间和下视独立批次 EWMA 控制 down admission，保持原始测量时间与硬丢弃条件。下视独立 tick 不应冒充无效前视旋转测量；真实遮挡/缺口仍使 guard 失效。详见 docs/reviews/P26R_20261225.md。ToF/平面 gauge 的下一步数学及测试要求见 docs/TOF_HANDOFF.md，不直接启用尚不兼容的 batch gauge+ToF。


## P26-P：前端纯计算与调度候选
反向 LK 的候选集合为原正向校验及 stereo epipolar gates 的交集；仅已不可能通过原最终门限的点不再计算反向，保留有效点和原图像时间戳。OpenCV 内部并行与独立图像 job 共用 OpenCV bounded team，因子 OpenMP 属于独立 phase。公平预算按两路服务时间 EWMA 保留前双目与下视 deadline，不牺牲真实健康或改变联合状态方程；硬 stale 不变。ledger v3 flags bits 8–10 标记真实视觉残差来源；混合 batch 的实际旋转修正不能拆成彼此独立的相机修正。详见 docs/reviews/P26P_20261225.md。

## P26-P 前端延迟修复与 CPU 亲和性（DeepSeek，2026-12-26）
前端数学、状态方程、gauge、几何/像素门限、健康判据与视觉修正拆分方式均不变。A7Z 上相机消息到达比 header stamp 晚约 30–38 ms、IMU 约 3 ms；ordered worker 在追赶 IMU frontier 时 15 ms hold 会把相机 stamp 推到 `last` 之后并误判 late。overlay 将 `reorder_ms` 设为 40 ms，仍小于 100 ms hard visual deadline；`enqueue()` 的时间顺序规则本身不变。`compute.cpu_affinity` 在 Node 构造期读取当前 affinity mask 与 `cpu_capacity`，`auto` 选择最高容量的 CPU（A7Z 为 6×A55 + 2×A76，两者容量 1024 与 385），pin 当前线程并把已存在的 DDS/rclcpp 线程全部 pin 到该集合，新建的 worker/OpenCV 线程继承；空值关闭。`compute.visual_budget_ms` 把原来的 820 ms/s 视觉服务预算参数化（默认 820，overlay 为 880，范围 600–950）；预算只改变两路 admission 的速率目标，不改变测量、硬 stale 或状态方程。`native_image_parallel=true` + `opencv_threads=4` 使用 OpenCV 原生 bounded team；GFTT 本身不随线程扩展，LK/rectify 可扩展，因此 A7Z 节点固定在两个 A76 上、六个 A55 留给相机驱动、录制和规划/系统负载，而不是为了占满 8 核把不适合并行的阶段拆到小核。详见 docs/reviews/2026-12-26_474d6d8.md；A7Z 仍有约 36.6 s 的低视差 metric 缺口（fast 最大 header 缺口 >250 ms）和约 9–10° 的 yaw 闭合差，未通过调整几何/健康门限掩盖。
