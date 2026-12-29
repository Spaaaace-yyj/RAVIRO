# RAVIRO

## P28-E A7Z 稳定性和性能候选（当前）
基于 P28-D，加入前双目与 IMU 共同静止初始化、冲击 white-noise 自适应、真实视觉修正健康门控、异步预处理。ToF off，原标定、快速预测保留。仅拆桨台架；启动及双/三目、录包与消融见 [P28-E](docs/reviews/P28E_20261229.md)。健康不可靠时可信输出停发，候选输出仅用于诊断；完整 ROS/A7Z 性能与实物精度尚未验证。

## P28-D A7Z 实时性候选（当前）
冻结 P28-C 实机结果，新增独立原生 IMU 高频预测、分离 IMU ROS 回调、可选关闭不参与估计的活跃点云重建、图像共享及有界图像 deadline。ToF 保持 off，原生 EKF/标定不变。先 15/10Hz 同负载 A/B，再阶梯提高实际驱动频率。详见 [P28-D 复盘、启动/测试命令](docs/reviews/P28D_20261228.md)。本地隔离数值与队列测试通过；ROS/A7Z 性能待测，不能用于飞控闭环。

## P28-C A7Z 实机接入候选（当前）
P28-B bias 实测 no_static_evidence，实际未更新；相对第二圈 0.520m / 7.27°。冻结 P28-B，P28-C 增加 bias/ToF 拒绝诊断、分相机耗时、8s 可选 live prior 搜索及 cam2 粗外参方向验证工具；不改原生估计器和门限。参见 [P28-C](docs/reviews/P28C_20261228.md) 与 [ToF 标定](docs/TOF_CALIBRATION.md)。台架/手持拆桨验收，未经实物与 A7Z 验证不用于闭环。


## P28-B 启动零偏先验与 TOFSense-M（当前独立候选）
P28-A 三目真实同包第二圈相对闭合 XY 0.243m、3D 0.527m、yaw 6.97°。冻结 P28-A，从其派生 p28b-bias-tof；新增可消融启动静止 gyro prior、ToF observe / 已核实外参后 fuse（默认都关闭），将未知局部平面高程增广到 native OpenVINS 状态。详见 [P28-B 复盘与启动](docs/reviews/P28B_20261228.md) 和 [ToF 标定](docs/TOF_CALIBRATION.md)。真实增益、原生构建与 A7Z 未验收，禁止用于飞控。


## P28-A 异步三目融合候选（当前）
从冻结 `p28-openvins` 派生 `p28a-async-multicamera`。真实 P28 双目已接近原生 OpenVINS；三目活动 SLAM 近乎消失且下视丢帧较多。三目按实际各相机 clone epochs 晋升、前/下路标预算分离、下视相位限频和有界 70ms 排序，并增加分相机真实融合计数。双目默认行为不改。详见 [分析、测试与启动](docs/reviews/P28A_20261228.md)。本地纯策略、配置审计通过；原生 ROS 构建、原始包、真实收益及 A7Z 未验收，不用于飞控。


## P28 原生 OpenVINS 实验分支（当前新增）

用户选择迁移原生 OpenVINS 核心，保持原有 RAVIRO 估计器和 P27 流程。P28 独立可选
`raviro_openvins_node`：原版 stereo KLT + MSCKF/SLAM/FEJ，第二种配置加异步下视 mono，
不使用 ToF 或全局 tag。上游 GPLv3+ 版权、许可及原始 SHA 保存在
`third_party/open_vins`。详见 [P28 双目/三目构建、复测及风险说明](docs/reviews/P28_20261227.md)。
**尚未完成 ROS/Ceres 构建和真实录包验证，不得用于飞控。**


## P27-C：静止可观性与固定预算求解（当前离线候选）

[实测复盘及复现指令](docs/reviews/P27C_20261227.md)。在已重新编译的 Native 特征数据上消融软零速度/相对静止旋转、跨时间轨迹排序及窗口/偏置噪声。保持 P26-U 在线节点不变；默认只优化候选三角化的预算顺序，不改变有效集合。实验约束均须显式开启。未达到 VINS-Fusion 的精度，不用于飞控。

## P27-B：独立视觉前端（历史候选）

[P27-B 最新复盘/测试/启动](docs/reviews/P27B_20261227.md)；从 P27-A 冻结 SHA 派生独立分支。三目 graph 实测相对第二圈 yaw 优于双目，但累计仍不达标；P27-B 独立特征生命周期、全图质量补点、真实校准的 native/rectified 两种图像输入。仅采集/离线 CSV，默认 P26-U 在线估计及 P27-A shared capture 不变。先笔记本原始同包比较两种前端，不宣称实际精度已经解决。


## P27-A：固定滞后非线性后端（历史候选）
P26-U 真三目 U03 同包第二圈相对第一圈 XY 0.553m、3D 0.784m、Yaw 10.35°，仍未达到 VINS-Fusion 新外参 yaw <1°。保持 [P26-U 冻结分支](https://github.com/Spaaaace-yyj/RAVIRO/tree/p26u-robust-vision)，独立 `p27a-fixed-lag`（[分支索引](docs/BRANCHES.md)），新增默认关闭的像素/IMU 采集与独立 `raviro_p27_replay` 非线性滑窗。不是在线主估计器，不发布 odometry/TF、不修改 LOST/标定。先用同一个录包做双目/三目、窗口消融，详细启动指令、分支规则、数据格式与验收见 [P27-A 报告](docs/reviews/P27A_20261226.md)。

## P26-U：冻结实测基线（重复定位精度）

P26-T 真实同包闭合退化；回到 P26-S 混合路标和双次同 prior 更新。
新的独立量测噪声模型、前端共识筛选、稳健三角化、低视差门控和双目配对更新
均可消融，依据低纹理及遮挡合成回归选择默认；不再推荐 T-4。
**VINS-Fusion 的较早测试已经使用新标定，用户报告 yaw <1°。**
最新测试为笔记本输出录包，并非 A7Z 性能证据。
在原 P26-S 五层配置之后追加 `p26u_robust_vision.yaml`，不再叠加 P26-T 配置。
完整启动、真实对照、默认决策及回滚见 [P26-U 复核报告](docs/reviews/P26U_20261226.md)。
仅离线回放 / 拆桨测试，不承诺实际 yaw 已达到目标。

## P26-T：OpenVINS 思路的特征生命周期与一次 MSCKF 更新（历史候选）

P26-S 同包 4 线程复测 0 LOST，末 yaw 10.20°、3D 闭合 1.53 m，尚未满足要求。
新增特征分段/仅跟踪参考、下视合法两视因子、锚点逆深度、参考 clone Jacobian（非完整 FEJ）、
稀疏观测计算和单次 MSCKF 更新。保留 4 OpenCV 线程、原健康/标定/排序。
当时建议 T-4 MSCKF-only 实包试验（现已否决作为默认）（追加 `p26t_openvins_consistency.yaml` 和 `p26t_msckf_only.yaml`），
不代表已解决实机 yaw；混合路标 T-3 为对照。新增原生 OpenVINS 双目标定导出工具，
完整启动、原始包对照与回滚见 [P26-T 复核报告](docs/reviews/P26T_20261226.md)。


## P26-S：有界图像预处理流水线 + 双目时序几何校验（候选）

基线为独立 DeepSeek P26P-DS `146cd78901bcde06ed79bf8b141ffaa67f3314db`，用户同包复核 0 LOST/0 reset，但高频最大缺口 354.1 ms、最终 yaw 闭合差 10.31°。P26-S 不修改健康/预测阈值、时间标定、ToF 或飞控配置。新增 YAML 相机的后台去畸变及 LK 金字塔，最多每路三份投机票据，未就绪立即同步回退；KLT/特征生命周期和状态提交仍为有序 worker。新增高置信双目 PnP 共识校验，仅对明确的时序错误匹配拒绝当前像素；PnP 本身仍不进入滤波器。成熟路标共同先验联合更新保留为可选实验，合成遮挡回放出现轻微 yaw 退化，因此默认关闭。不锁 yaw。独立候选，未宣称实机提速/精度已改善。详见 [P26-S 复核及测试](docs/reviews/P26S_20261226.md)。

在原四层参数后追加 `p26s_pipeline.yaml`；启动命令见报告。可分别追加 `-p compute.preprocess_threads:=0` 或 `-p vision.stereo_temporal_gate:=false`；联合更新默认关闭，三个开关全关闭回到 P26P-DS 算法路径。


Resilient Asynchronous Visual–Inertial–Range Odometry。面向无人机的 C++17 局部里程计，包含 ROS 2 Humble 节点和 MuJoCo 可复现测试。

当前是仿真原型。默认前视双目、下视单目和下视 8×8 ToF，也支持下视双目、前视单目。前视和下视不需要公共视场。传感器安装方向由静态 TF 或 YAML 固定外参决定。估计器不读取真值里程计、PX4 位置、完整深度图或碰撞事件。

- [状态估计实现与近似](ALGORITHM.md)
- [测试条件、实测误差和限制](TESTS.md)
- [仿真接口与传感器布局](https://github.com/Spaaaace-yyj/RM_Dron_mujoco_sim/blob/b1201b22187ac33f42a978eaba3714e63b17e3ca/src/drone_sim/docs/SENSOR_RIG.md)

## 当前候选 — P26-P 前端延迟修复（DeepSeek，2026-12-26）
在 P26-P `b10cc02` 之上修复 A7Z 频繁 LOST：相机到达延迟约 30–38 ms，15 ms hold 把帧误判为 late；overlay 改为 `reorder_ms=40`、OpenCV 原生线程 4、A7Z 大核自动亲和性（6×A55 + 2×A76，不是 8×A55）及 880 ms/s 视觉预算。独立分支 `deepseek/p26p-frontend-latency`，候选提交 `474d6d8`。见 [完整审查、失败/未达项与 A7Z 数据](docs/reviews/2026-12-26_474d6d8.md)。
A7Z 同包最终配置重复：0 LOST、late 106–113（父层 4278）、前视 16.3–16.5 Hz（父层 7.6）、下视 11.1 Hz（父层 7.2）、track P95 28 ms（P26-R 46 ms）；但高频最大缺口 345–451 ms（目标 <250 ms，来自约 36.6 s 的低视差 metric 缺口），yaw 闭合差仍约 9–10°，规划共载/RSS 未测。仅离线/拆桨台架验证，不改标定、ToF 或飞控。

## 历史候选 — P26-P (2026-12-25)
P26-R 同包 LOST 已消失，但下视有效融合严重不足。P26-P 加入双流预算、反向 LK 有效候选压缩、可选 OpenCV 原生并行及分项耗时/相机来源 yaw 诊断。见 [P26-P 实测评估、启动、A/B](docs/reviews/P26P_20261225.md)。在原 P26-R 三层参数后追加 p26p_performance.yaml，只做离线/拆桨台架验证。

## 历史候选 — P26-R (2026-12-25)
P26 三相机实测发现视觉更新超时导致间歇 LOST；P26-R 在独立分支中加入双目优先预算、短轨迹保留与真实 rolling evidence。见 [分析、启动、回归与复测](docs/reviews/P26R_20261225.md)。依次加载 rm_flying_robot_p25a.yaml、p26_three_camera.yaml、p26r_stability.yaml。尚需实机回放核验；仅离线/拆桨台架。后续 ToF 开发见 [交接](docs/TOF_HANDOFF.md) 与 [DeepSeek 提示词](docs/DEEPSEEK_PROMPT.md)。

## 历史开发状态 — P26 (2026-12-25)

P26 is a separate three-camera candidate based on P25-R. See [P26 integration, startup and regression](docs/reviews/P26_20261225.md) for instructions, limitations and target-board A/B tests. Load the existing calibrated P25-A YAML followed by `config/p26_three_camera.yaml`; the overlay selects P25-R batch gauge, enables down-camera fusion and bounds compute. No ToF or flight-controller integration is enabled by this candidate. Older P25-A instructions below are historical, not recommended for current tests.

## P25-A 历史状态（2026-12-24）

**P25-A 独立候选：优先真实相对 yaw 和位置的一致性。** 以 DeepSeek P24-D 为父版本，参考 [OpenVINS FEJ](https://docs.openvins.com/fej.html) 实现 transported gauge OC（不是完整 FEJ 移植）。保留四个不可观方向，使用与协方差相同的传播、增广、边缘化、重置变换；视觉因子在 prior 坐标内约束实际使用的雅可比。保留视觉修正和在线 gyro bias，不把 yaw 锁死。暂不启用 ToF 和下视。参见 [P25-A 独立审查与实验方案](docs/reviews/P25A_20261224.md)。

候选参数文件（仅离线/拆桨测试，同包跑至少三次）：

```bash
ros2 run raviro raviro_node --ros-args \
  --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p25a.yaml" \
  -p diagnostics.ledger_path:=/tmp/p25a.bin
```

- 本分支的 `rm_flying_robot_p23.yaml` 是 P24-D 实机对照配置（不是冻结 P23）；P25-A 可选 `-p vision.fixed_linearization:=true` 做单次线性化性能消融，不默认启用。
- P25-A 未完成原始图像包实测及 A7Z 规划共载验收，不能宣称超过 VINS-Fusion 或可安全飞行；固定测试窗和原标定。
- 完整历史基线如下，不覆盖。

### P23 冻结交接历史（2026-12-23）

**P2.3 是冻结实验基线，不是合格飞控定位版本。** 最新同包实测：其 Z 轴陀螺零偏下限由 P2.2 -0.01365 改善至 -0.00144 rad/s；将日志在线零偏代回原始 IMU 独立积分，第二圈 yaw 闭合差由 20.18° 降到 1.87°，但完整里程计第二圈 yaw 仍为 20.04°、三维闭合仍1.661m，视觉姿态修正通道需进一步审计。实际视觉约15.21Hz、双目跳过38.64%，未达到 A7Z 性能指标。

- 保留算法原分支 [p23-rotation-bias-guard](https://github.com/Spaaaace-yyj/RAVIRO/tree/p23-rotation-bias-guard) / `b677414ef8d332b47f55cd27ce57b0544bcf63d5`，本交接分支仅文档和只读统计。
- DeepSeek/任何接手 agent 首先阅读 [协作规则](AGENTS.md)、[完整交接文档](docs/DEVELOPMENT_HANDOFF.md) 与 [审查模板](docs/REVIEW_TEMPLATE.md)，从交接分支建立各自候选分支；不直接覆盖算法基线。
- P24 优先逐来源姿态更新诊断和同包消融，后续再修估计器/实时性。不默认启用额外单目和 ToF。
- [实物同包基线、评估方法及历史测试](TESTS.md)；详细同包 JSON 由用户私下保管，不提交仓库；[无需 ROS 的统计脚本](tools/compare_output_bags.py)。
- 公平 VINS 对照使用 [新标定分支](https://github.com/Spaaaace-yyj/RM_flying_robot_control/tree/vins-raviro-calibration)，旧 VINS 结果仅作历史参考。

默认实测配置仍用 `config/rm_flying_robot_p23.yaml`（静止启动、双目+IMU、拆桨/离线回放）。不再附加旧 `vision.gyro_bias_gain:=0.25`。

## 编译与运行

Ubuntu 22.04，ROS 2 Humble。在已有的无人机仿真工作区根目录执行。仿真仓库应包含双目、单目和 ToF 改造，首次构建仿真请先按其 README 安装 MuJoCo 等依赖。

```bash
source /opt/ros/humble/setup.bash
git clone https://github.com/Spaaaace-yyj/RAVIRO.git src/raviro
sudo apt install libeigen3-dev libopencv-dev ros-humble-tf2-msgs ros-humble-rosgraph-msgs ros-humble-nav-msgs ros-humble-sensor-msgs
colcon build --packages-up-to raviro drone_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch drone_sim sim.launch.py joy:=false
```

另一终端进入同一工作区，保持无人机静止，等初始化完成后再起飞。默认配置启动时需有效的 IMU 和满足几何条件的同步双目；可配置为共视单目与 ToF 辅助启动。估计器单独运行时只需构建 raviro。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch raviro raviro.launch.py
```

查看输出。默认仿真控制器仍用真值控制，运行 RAVIRO 不会切换飞行反馈或发送解锁命令。

```bash
ros2 topic echo /raviro/status --once
ros2 topic hz /raviro/odometry
ros2 run tf2_ros tf2_echo odom base_link
```

切换为下视双目时，重启两个进程，仿真启动命令改成以下形式。RAVIRO 保持同一套配置。

```bash
ros2 launch drone_sim sim.launch.py joy:=false \
  sensors:=$(ros2 pkg prefix --share drone_sim)/config/sensors_down_stereo.yaml
```

## ROS 2 接口

| 输入 | 消息和约定 |
|---|---|
| /sensors/stereo/left、/sensors/stereo/right、/sensors/mono | 每个前缀下读取 image_raw（mono8）和 camera_info，双目左右采集时间戳严格相同 |
| /sensors/tof/range、/sensors/tof/camera_info | 8×8 32FC1，单位米，沿单位射线的斜距，NaN 无效 |
| /imu/data | sensor_msgs/Imu，imu_link 原生轴，角速度 rad/s，加速度计比力 m/s²，不读取消息姿态 |
| /tf_static | base_link 直接连接 imu_link、stereo_left_optical_frame、stereo_right_optical_frame、mono_optical_frame、tof_optical_frame |
| /clock | 仿真时间回退检测 |

| 输出 | 含义 |
|---|---|
| /raviro/odometry | nav_msgs/Odometry，位姿在 odom，线速度与角速度在 base_link，包含一阶传播的协方差 |
| /tf | odom → base_link，可在配置关闭，避免重复 TF 发布 |
| /raviro/status | std_msgs/String，健康状态、运动模式、累计计数、观测年龄和 reset_id |

`INITIALIZING` 时不输出米制里程计。初始化完成后，仿真配置默认 `publish_prediction: true`，即使进入 COASTING/LOST 也继续发布有限的预测位姿、协方差和状态；`pose_valid=0 predicted=1` 表示不能当作可靠定位使用。节点本身默认 `publish_prediction: false`（非仿真配置），只发布 TRACKING/DEGRADED。状态数据中的 stereo、mono、right 统计已结束并融合的轨迹，planes 统计有效平面帧，clips 包含饱和和非有限轴。jumps 是候选计数，confirmed、rejected、uncertain 是判别结果。年龄以秒计，首次观测前使用大于等于 100 的哨兵值。scale 表示本次初始化中曾建立米制尺度，当前可用性还需结合健康状态判断。

`config/sim.yaml` 中默认重排 40 ms，按采集时刻输出，没有外推到系统当前时刻。缓存上限 512 个不同时间，过晚数据计入 late。若所有传感器均停止，消息也会停止，下游必须单独检查时间戳超时。仿真回退或已处理数据间隔大于 1 s 时清空状态并增加 reset_id。配置文件可通过 `ros2 launch raviro raviro.launch.py config:=/absolute/path.yaml` 覆盖。

## 实机外参与可选传感器

复制 [config/hardware.yaml](config/hardware.yaml)，填写实测外参、话题与 frame_id。无需修改源代码，也无需为了里程计单独发布静态 TF。原仿真配置仍使用 TF。

```bash
cp config/hardware.yaml ~/raviro_hardware.yaml  # 在 RAVIRO 仓库根目录
# 编辑 ~/raviro_hardware.yaml，填写实际外参
ros2 launch raviro raviro.launch.py config:=$HOME/raviro_hardware.yaml
```

### 外参方向与坐标约定

`extrinsics.source: tf` 保留原有模式：订阅 `/tf_static`，读取 base_link 到各传感器直接连接的静态变换（不解析多级 TF 链）。`extrinsics.source: yaml` 时完全不订阅 `/tf_static`，外参在启动时读取并校验。两种模式都可以独立通过 `publish_tf` 控制输出 odom → base_link。YAML 只供估计器内部使用，不额外广播传感器静态 TF；RViz 等其他节点如需传感器 TF，可由 URDF/robot_state_publisher 统一发布。

YAML 使用 ROS 2 双精度数组（16 个按行展开的数值，不是 OpenCV FileStorage 的 rows/cols/data 格式）；平移单位为米。T_parent_child 表示将 child 中的坐标变换到 parent：

```text
p_parent = R_parent_child * p_child + t_parent_child
T_base_cam = T_base_imu * T_imu_cam
```

| 参数 | 含义 |
|---|---|
| extrinsics.T_base_imu | IMU 原生坐标系到 base_link；只有两系原点及轴方向一致时才填单位阵 |
| extrinsics.T_imu_left | 左目输入光学坐标系到 IMU |
| extrinsics.T_imu_right | 右目输入光学坐标系到 IMU |
| extrinsics.T_imu_mono | 独立单目输入光学坐标系到 IMU |
| extrinsics.T_imu_tof | ToF 8×8 射线光学坐标系到 IMU |

相机光学坐标采用右/下/前（RDF），IMU 使用实际消息中的原生坐标。VINS-Fusion 的 body_T_cam0 若 body 即 IMU 且 cam0 即标定输入图像光学系，可直接取 data 数组作为 T_imu_left；Kalibr 的 T_cam_imu 是反向变换，须求逆，T_ic 则可直接使用。若使用 CameraInfo 模式，输入必须已经完成去畸变和双目校正，外参需对应校正后的光学系，右目 CameraInfo.p[3] = -fx * baseline。若使用 YAML 内参，输入外参应对应送入的原始标定像素，内部根据相对位姿和 radtan 内参计算双目校正映射，并更新校正光学系到 IMU 的旋转；单目只去畸变，不改变外参方向。ToF 的 CameraInfo 必须描述实际 8×8 射线顺序，range 必须是沿射线的斜距而非光轴 Z 深度。

矩阵必须有限，最后一行为 [0, 0, 0, 1]，旋转在 SO(3) 内。硬件模板中示例矩阵均为注释，未提供实际外参时节点拒绝启动，防止将示例误当实机标定。禁用传感器的外参可省略。若 IMU 消息 frame_id 就是 base_link，需确认两系完全一致（YAML 模式强制 T_base_imu 为单位阵）。话题与 frame_id 在 `topics.*`、`frames.*` 配置，必须和消息实际字段一致。

### 传感器组合

以下开关在启动时读取，修改后重启节点。主动禁用的传感器不订阅图像/CameraInfo、不需要外参、不进入状态估计、不计入健康超时。IMU 目前仍为必需，初始化需静止。

| 配置（IMU 均接入） | left | right | mono | tof | 冷启动 |
|---|---|---|---|---|---|
| 全传感器 | true | true | true | true | 双目 |
| 不接 ToF | true | true | true | false | 双目 |
| 不接独立单目 | true | true | false | true | 双目 |
| 仅双目 | true | true | false | false | 双目 |
| 不接左/右目之一 | false/true | true/false | true | true | 共视相机+ToF 平面 |
| 仅下视单目+ToF | false | false | true | true | 共视相机+ToF 平面 |
| 无双目且无 ToF | — | — | — | false | 暂不支持，拒绝配置 |
| 无任何相机 | false | false | false | true/false | 不支持 |

配置无双目时，需要 ToF 和至少一台相机共视近似平面，并通过现有几何/重投影门控；在短时间内获得至少三次有效平面视觉更新（每次至少 5 条轨迹、间隔至多 0.15 s），且 ToF 新鲜，才建立米制尺度。单独收到 ToF 平面、无共视、纯色图像或超距都不能触发尺度初始化。该模式不是通用单目 VIO 的运动尺度初始化，对地面平整度、纹理和距离有要求。运行中有双目配置但暂时遮挡的处理保持原样，正常启动仍依赖双目；未启用传感器和运行中失效的传感器是不同概念。

`/raviro/status` 增加 `enabled_mask`（低 5 位依次为左、右、单目、ToF、IMU，例如仅双目+IMU 为 19）和 `scale_source`（0 未初始化、1 双目、2 共视平面视觉）。主动禁用在 RX 中显示 `disabled`，不接入 ToF/单目不会仅因此进入 DEGRADED。已启用传感器掉线仍按原健康规则判断。

### YAML 内参与时间外参（实机）

可使用 [config/rm_flying_robot.yaml](config/rm_flying_robot.yaml) 启动 RM_flying_robot_control 项目的实际标定：

```bash
ros2 launch raviro raviro.launch.py config:=$(ros2 pkg prefix --share raviro)/config/rm_flying_robot.yaml
```

文件保存 2026-12-21 重新进行的 Kalibr 前视双目-IMU 标定（infra2 与 infra1 分别标定）及原 Kalibr 下视 IMX214 标定；默认 IMU、双目及单目启用，未标定 ToF 禁用。D435 两份标定文件均使用 cam0，按 rostopic 区分：旋转后 infra2 为左目，infra1 为右目；T_cam_imu 求逆后写入 T_imu_left/right。左右基线长度约 51.47 mm，原始相对旋转约 0.492°，不能把它们强行简化为平行理想双目。输入为两份 Kalibr 文件记录的 640×480 图像，双目内参与畸变系数和上一版一致。下视 IMX214 按项目驱动的 640×480 默认尺寸配置，标定文本未显式给出尺寸，须实机确认；固定相机焦位、转向和裁剪。三组矩阵的 IMU 坐标均假设为同一 /px4/imu FLU。base_link 暂取 IMU 原点与轴向，未测量机体几何中心杆臂。

- `intrinsics.source: yaml`：不需要 CameraInfo；每路 `width`、`height`、`K: [fx, fy, cx, cy]`（像素）和 `D: [k1,k2,p1,p2]`（可添加 k3）描述实际输入图像。使用同一份标定的传感器外参。两眼必须用同一种内参源；YAML 内参要求 YAML 外参，避免运行时 TF 变化与预计算映射不一致。
- `intrinsics.source: camera_info`：默认兼容仿真，按原零畸变 K/P 接口；每路还可以用 `intrinsics.<sensor>.source` 单独覆盖，例如 ToF 继续读取 CameraInfo。ToF 不做重采样；YAML 模式只接受 8×8、零 D 的射线针孔近似。
- `timing.<sensor>_offset_sec`：图像头时间戳加上标定偏移后进入时间排序。左目 +3.368049 ms、右目 +3.338154 ms（独立标定，差约 29.9 μs），下视 -5.995879 ms；上游不能重复补偿，PX4/ROS 必须已经共用时间基准。
- `timing.stereo_tolerance_ms`：默认 0（严格同戳），实机配置 3 ms。缓存中取最接近的后续异眼帧，使用较早的校正时间作为共同曝光时刻近似；不保证高速转动下不受时间误差影响。未配对图像走独立视觉跟踪，不丢弃其他时间戳的 IMU、单目或 ToF。status 提供 stereo_pairs 和 async_pairs。
- 实机配置默认不发布 odom→base_link TF、不发布 LOST/COASTING 预测 odom，便于和 VINS 在台架上并行验证；不要在没有完成输入同步、位姿/轴向验证和失效保护之前接入飞控闭环。

## 工程边界

目前只支持已校正无畸变针孔图、固定外参和同一采集时钟。启动需要静止，空中启动、彻底丢失后的全局重定位、滤波前削顶建模、时延标定、飞控估计反馈和实机安全性均未验证。请勿直接把此版本接入实机控制。

## 运行日志与排障

默认 INFO 日志每 1 秒（墙钟）输出一组摘要，仿真暂停或者没有收到数据时仍会输出。初始化、标定、碰撞候选与判定另外记录事件日志。

```bash
ros2 launch raviro raviro.launch.py
# 查看更多位姿、世界系速度、位置标准差及窗口大小
ros2 launch raviro raviro.launch.py log_level:=debug
# 保存控制台日志，便于复盘
ros2 launch raviro raviro.launch.py log_level:=debug 2>&1 | tee raviro.log
```

日志周期由 `config/sim.yaml` 下的 `log_period_sec` 控制，启动时读取，取值限制为 0.2–60 秒。日志频率为接收/发布次数除以实际墙钟时间，仿真运行速度较慢时可能低于标称传感器频率。

| 日志 | 含义 |
|---|---|
| START / CALIB | 启动参数、收到的静态外参及相机内参、内部校正结果、双目基线校验 |
| INIT | WAIT_IMU_TF（缺少 IMU 外参）、WAIT_IMU（未收到 IMU）、WAIT_STATIONARY_IMU（等待静止初始化）、WAIT_STEREO_SCALE（等待有效双目尺度）或 WAIT_PLANE_VISUAL_SCALE（等待共视平面视觉尺度） |
| RX | 五路数据的接收频率、最近接收距当前墙钟的时间、累计拒收数；never 表示尚未收到。收到数据不代表参与融合 |
| INPUT | 图像编码、尺寸、内参、frame_id 或外参不匹配等拒收原因 |
| TRACK | 当前健康状态、最近图像帧特征数、各相机实际参与融合的轨迹数、平面辅助轨迹数、纯色标记及有效视觉/双目轨迹、最近 ToF 有效区/平面内点数和拟合结果、IMU 有效轴与累计削顶 |
| STATE / HEALTH | 健康状态变化及降级时的有效观测年龄、位置方差和碰撞候选状态 |
| IMPACT | 碰撞候选、证据评分、确认/拒绝/不确定累计数 |
| COMPUTE | 接收/估计线程分离、视觉线程配置值和 OpenCV 线程上限、视觉积压保护阈值 |
| PERF | 实际里程计频率、排序队列、累计晚到/溢出丢包、处理批次平均/最大耗时、最近视觉、相机解码/校正和 ToF 更新耗时、接收队列与视觉积压指标 |
| EST (DEBUG) | IMU 状态原点在 odom 中的位置、世界系速度、位置标准差、历史位姿数量 |

TRACK 中的特征和 ToF 内点数保留最近处理帧的结果，断流时请结合 RX 的年龄判断数据是否仍新鲜。IMU mask 的低 6 位依次是陀螺仪 XYZ、加速度计 XYZ，`0x3f` 表示全部有效。健康状态基于估计器的采集时间，仿真停止时它可能保持最后状态，但 RX 会报告超过 1 秒的断流。PERF 中的耗时不包含排序缓冲等待和 ROS 传输时间。原有 `/raviro/status` 与 `/raviro/odometry` 接口保持不变。


### 多核计算与 A7Z 性能测试

ROS 2 executor 仅接收消息并将共享指针放入有界接收队列，不在回调中执行光流或滤波。
独立估计线程负责时间戳排序、标定读取、滤波、发布。队列锁不覆盖视觉计算或滤波。
同一批次存在左目和单目时，独立前端轨迹并行跟踪；右目仍由双目匹配结果决定是否使用独立跟踪。
两次视觉迭代各自以同一个只读状态计算不同轨迹的三角化、残差、雅可比和消元。
按原轨迹顺序组装矩阵，状态/协方差更新、路标维护、IMU/ToF 融合仍由一个线程串行执行。
OpenMP 可选：编译环境不支持时自动回退单线程视觉任务且启动日志提示；Eigen 内部并行关闭，避免额外嵌套线程。

| 参数（启动时读取） | 用途 | 实机初始值 |
|---|---|---|
| `compute.vision_threads` | 1–8，OpenMP 并行任务线程数（含调用线程）；1 为串行 | 3 |
| `compute.opencv_threads` | 1–8，OpenCV 内部线程上限（具体并行能力由 OpenCV 构建决定） | 2 |
| `compute.max_visual_lag_ms` | 0–5000 ms，0 禁止按积压丢弃相机帧，正值须大于 reorder_ms | 250 |

接收队列按 1024 条消息设上限，满时优先丢旧相机消息；若只能丢非视觉数据，则显式重置，
而不是将其当作完整观测继续融合。排序队列也有上限（2048 个时间批次），优先丢弃纯视觉批次。
视觉积压保护仅跳过相对于最新已接收并排序的传感器时间戳过旧的相机观测（已配对双目共同跳过），
不因该项策略丢 IMU/ToF；不能替代时间同步和传感器故障检测。
持续超负荷时可能失去视觉约束，不能靠预测输出保证定位有效。仿真配置默认不启用计算并行或按积压跳帧。

`[RX]` 现在统计实际 ROS 接收回调次数及年龄，而非估计线程处理速率。
`[PERF]` 新增：
- `ingress` / `peak`：最近取出的接收批次数 / 当前日志周期最大值；
- `ingress_wait_max`：消息到执行入队回调的最大等待时间，毫秒；
- `ingress_drop`：接收队列因满而累计丢弃消息数；
- `queue_lag`：排序队列最新接收时间与最近处理时间差，毫秒（正常包含 reorder_ms）；
- `visual_skipped`：积压保护或排序队列溢出累计跳过的相机图像张数。

在无桨台架、相同 rosbag 以及相同编译 Release 配置下，保持其它估计参数不变，逐次尝试
视觉线程 1/2/3/4 和 OpenCV 线程 1/2，对比位姿、实际融合频率、延迟以及每线程 CPU：

```bash
pidstat -t -u -r -w -p "$(pgrep -n -x raviro_node)" 1 120 | tee raviro_threads.log
top -H -p "$(pgrep -n -x raviro_node)"
```

不要只追求 CPU 利用率；应优先看到接收频率接近传感器发布速率、
`late` / `ingress_drop` / `visual_skipped` 不持续增长、`queue_lag` 有界、轨迹正常且不发散。
当多个 OpenCV 工作线程与 OpenMP 前端任务竞争时，可先把 OpenCV 设为 1。
实机线程数是待验证的初始选择，不代表在 A7Z 上已经获得某个确定加速比。

### 遮挡诊断

- `features(L/R/M)` 是检测/跟踪数，不代表成功融合；`used(L/R/M)` 是最近图像时刻实际接受的轨迹数（双目轨迹按左目计，右目独立跟踪按右目计），`plane_visual` 统计使用共视 ToF 平面辅助的视觉轨迹，`blank(L/R/M)` 表示最近收到的对应图像是否近似纯色。
- 遮挡双目任一眼时，健康相机继续跟踪。在存在可观测视觉几何时，预期 DEGRADED 并继续输出里程计，移除遮挡后恢复 TRACKING。`metric` 融合年龄指最近双目尺度约束，`plane_metric` 指最近至少 5 条平面辅助视觉轨迹融合的年龄，两者不混淆。
- 下视相机与下视 ToF 共视且地面近似平面时，低视差视觉可借助软平面关联。仅剩与 ToF 不共视且尚未建立成熟路标的单目时，静止仍不能保证维持跟踪。LOST 的连续预测输出由 `publish_prediction` 控制，不表示定位有效。


### 持久化路标与单目退化

- 每个参考相机最多保留 `landmarks_per_camera`（默认 8）个独立三维路标。已建立可靠尺度、三角化和相对深度不确定度合格的活跃轨迹可升级至持久路标，不随 0.32 s 普通轨迹窗口消失。其位置及与位姿的交叉协方差进入状态，后续只吸收新像素。跟踪丢失或创新门控失败即移除，不进行全局重定位。左目失效时，已有右目像素对应的成熟路标通过上一个右图像交给右目独立跟踪，不复制地图点。
- 当双目尺度约束近期不可用、当前健康相机的路标不足时，可暂时保留一个老锚帧，低基线时淘汰次老帧，仍限制在默认 8 个位姿内，锚帧最多保留 1.2 s。纯静止且没有成熟深度时，并不会伪造平移观测。
- `[TRACK]` 的 `map(L/R/M)` 为三路仍跟踪的成熟地图点数，`map_visual` 为当前图像实际使用的地图点数；status 的 `map_added`、`map_rejected`、`retained_anchors` 分别为累计升级数、门控拒绝数、锚帧保留次数。
- `COASTING` 表示视觉缺少超过 0.6 s、但距最后视觉不超过 1.5 s，且 IMU 全轴有效和位置协方差合格。超出则 LOST。正常单目 VIO 应保持 DEGRADED，而不是 COASTING。真实飞控使用前必须验证状态、协方差和时间戳，并在无效时采取独立安全策略；ROS Odometry 消息本身没有 validity 字段，PX4 不会自动读取此字符串。

## P0–P2 双目评估（实验分支）

与实测基线 `1c14b46` 对照，不改变 D435/PX4 标定、原始话题或原有
`rm_flying_robot.yaml`。三个新配置均关闭下视和 ToF，保持双目+IMU 输入一致：

| 配置文件 | 用途 |
|---|---|
| `rm_flying_robot_stereo_baseline.yaml` | 原配置仅关闭下视/ToF |
| `rm_flying_robot_p1.yaml` | P1：15 ms 排序窗口、有界积压、完整双目对调度与高频预测 |
| `rm_flying_robot_p2.yaml` | P2 实验：P1 + 持久视觉更新、逐轨迹创新门控、120 特征/10 克隆/18 路标 |

所有配置保持原发布话题 `/raviro/odometry` 和 `/raviro/status`。
开启 `compute.fast_prediction` 时另发布 `/raviro/imu_propagate` 和
`/raviro/prediction_status`（含 valid、实际 IMU 时间戳、后端锚点年龄和视觉年龄）。
预测器只在最新真实 IMU 到达时发布；从后端锚点重放有界 IMU 历史，
不改历史状态时间戳、不重复融合已消费的 IMU。不在 IMU 削顶、长断流、
锚点过旧、定位失效或重置时继续宣称有效预测。它不另外发布 TF。

P2 实验模式启用 `vision.persistent_updates` 和 `vision.innovation_gate`：
轨迹成熟后一次性融合或晋升为相关路标，避免每帧用不同活动轨迹重新生成
一份临时输出；历史约束仍保留在后验协方差中。按轨迹的创新协方差门控，
对结构过差/重投影残差过大的特征拒绝，限制每次参与更新的轨迹数量。
本阶段没有引入完整 FEJ（传播、克隆、边缘化、路标的一致性需要独立验证），
也没有更改 ToF、IMU 冲击模型或加入回环。

### 同输入回放

所有测试仅在隔离 ROS_DOMAIN_ID、无桨/不接飞控反馈的环境下进行；不要同时运行
真实驱动与回放。先录制完整原始图像、IMU、CameraInfo 和 /tf_static。
每组单独启动算法，例如：

```bash
ros2 launch raviro raviro.launch.py config:=$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p2.yaml
```

另一个终端先录输出，再在第三个终端以 1x 播放同一个输入包（不要使用输出包回灌）：

```bash
ros2 bag record -o p2_result /px4/imu /raviro/odometry /raviro/imu_propagate /raviro/status /raviro/prediction_status
# 在第三个终端，替换为同一个输入包目录
ros2 bag play /path/to/input_bag
```

`--start` / `--end` 应替换成物理起终点静止窗口（相对包内首个 IMU 的秒数），
在源码目录使用：

```bash
python3 tools/benchmark_bag.py p2_result --start 5 8 --end 45 48 --json p2_result.json
```

脚本计算闭合误差、输出频率、相邻位移、非单调时间戳及相对最新 IMU 的状态年龄。
相对 IMU 状态年龄反映算法跟随输入的能力，不是绝对采集到控制端的延迟；
回放时不能用当前墙钟直接减原录包的时间戳。

最初对比原 baseline 提交与新分支的 baseline 配置，再看 P1、P2；
新分支 baseline 也受共同的 IMU 稀疏运算和金字塔缓存优化影响。
比较精度时用同一组窗口，比较实时性时保持 1x 播放和同样 A7Z 负载。
不使用合成短轨迹的结果作为实飞验收，不将新预测输出直接切换至 PX4。

## P2.1 健康 IMU 输入与饱和回退（实验）

P2.1 针对实测中明显的航向漂移，不增加传感器、不改变标定，不覆盖 P2 配置。
采用 VINS-Fusion / OpenVINS 的健康 IMU 运动学输入思路，以及 Point-LIO
将可能饱和的 IMU 作为扩展运动状态观测的思路，但这里仍是 RAVIRO 的
有界 EKF/MSCKF 后端（不是直接移植 VINS 的滑窗预积分优化，也不是 Point-LIO）。

- 健康三轴陀螺仪：角速度 = 原始角速度 - 零偏；
  健康三轴加速度计：世界加速度 = R(比力 - 零偏) - 重力。
  将旧速率块按新 IMU 样本作随机状态变换，保留零偏、姿态、克隆和路标的交叉
  协方差，加入一次样本噪声，不再把同一健康组作为旧速率的 EKF 观测。
- 两组均健康时，短时间零阶保持机体系比力，使用中点姿态积分平移，
  对状态转移雅可比做数值差分验证；不是需要未来样本的双端预积分。
  健康陀螺组暂不叠加角速度随机游走；两组均健康时才关闭加速度随机游走，避免重复建模噪声。
- 任一轴无效或接近量程时，该组三轴退出输入模式、放宽速率不确定性，
  余下合法轴仍作观测，饱和轴不融合。另一健康组可继续作输入；
  保留原有冲击候选、视觉/ToF 更新和状态健康逻辑。
  IMU 输入超过 25 ms 未更新即恢复原过程噪声。
- 后端锚点包含输入模式和样本年龄，快速预测用同一传播模型；削顶时
  仍保守停止发布有效快速预测，收到新健康锚点后恢复。不能保证所有
  传感器同时失效时仍正确定位，未验证以前不可直接接入飞控。
- 左、右、第三相机的光流金字塔/梯度单独并行构建，右目回退复用当帧缓存，
  保持每个像素只参加一次相应更新，不并行修改 EKF 后验。
- /raviro/status 增加 imu_input_mask（7=陀螺输入，56=加速度输入，
  63=全部，0=估计模式）、bg_x/y/z、ba_x/y/z、w_x/y/z、a_x/y/z，
  带符号的 visual_dtheta_*（rad，右乘局部旋转）、visual_dbg_*、
  visual_dba_*；geometry_rejected 与 innovation_rejected 分开统计
  MSCKF 轨迹的几何/创新失败。仍保留其他 map_rejected 诊断。

### 配置 / 消融

在相同原始输入包、同一硬件、禁止 VINS-Fusion 独立回环修正、相同标定、
相同初末静止窗口下，分别跑原 P2 提交、P2.1 健康 IMU 输入和下述
P2.1 关闭混合模型（隔离运动模型的贡献）。P2.1 默认保持 P2 的特征数量、
窗口、噪声参数和初始化时长；噪声标准差是暂定的每样本噪声，不是 Kalibr
连续时间密度的直接值。

```bash
# 启用新模型，台架/隔离 ROS domain
ros2 launch raviro raviro.launch.py config:=$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p21.yaml

# 正常结束上一组进程后，关闭新模型，其余参数完全一致
ros2 run raviro raviro_node --ros-args \
  --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p21.yaml" \
  -p imu.hybrid_input:=false
```

两组都需录制 /raviro/odometry、/raviro/imu_propagate、/raviro/status、
/raviro/prediction_status、/px4/imu。对比每次回归的 XY/XYZ、航向偏差、
bg 漂移、视觉修正方向、有效视觉频率、相对 IMU 状态年龄、无效输出持续时间、
逐线程 CPU 时间及总 CPU。无外部真值时不把轨迹回归误差声称为绝对 ATE。
仅回放精度尚不能作为 A7Z 带规划器运行的验收。

### 已验证与未验证

新增 hybrid_imu_p21 CTest：完整状态协方差随机变换、传播雅可比数值差分、
延迟 IMU 重放等价、削顶回退/恢复，以及有多轴转动、平移和噪声的
两次闭合合成轨迹（含额外 30 ms 传感器削顶注入）。
旧版测试仍覆盖原配置；core_test 同时检查新旧运动模型的并行一致性和
可选传感器初始化。合成测试只是算法回归，不等同真实冲击或飞机闭环试验。
FEJ 完整一致性、真实高速碰撞、长期地图/回环和 A7Z 并发性能仍需单独验证。

参考：
- VINS-Fusion: https://github.com/HKUST-Aerial-Robotics/VINS-Fusion
- OpenVINS IMU propagation: https://docs.openvins.com/propagation.html
- OpenVINS FEJ: https://docs.openvins.com/fej.html
- Point-LIO: https://doi.org/10.1002/aisy.202200459

## P2.2 航向一致性与零偏更新保护（实验）

P2.1 实测同一输入包健康 IMU 模式的第二次回归航向误差仍约 21°，
对照 VINS-Fusion 约 0.7°。运动过程中 bg_z 曾到 -0.0134 rad/s，
停止后零偏恢复但累计转角未恢复。此为输出日志中的相关性，不是
已确定的根因；仍需用原始图像检验外参、时差和特征匹配。

本阶段保持 P2.1 的标定、特征数、窗口、IMU 模型、传感器开关和
计算配置，独立引入两个开关：

- `vision.gauge_consistency`：重线性化的结构消元视觉 Jacobian
  约束在同一先验的三维平移和世界重力轴旋转零空间中。只在该
  轨迹实际测量的列上投影，不给未使用的克隆/平面/跳变增加观测。
  误差重置使用秩四的最小修正，使旧线性化的 gauge 方向映射到
  新状态；适用于姿态、速度、加速度、平面、克隆、路标和跳变。
  固定平面时平移 gauge 已精确保持，使用等价的对称秩二协方差更新
  （只修正 yaw 方向），减少每次路标观测的额外开销。
  这是实验性的 observability-constrained reset，而非实现了完整 FEJ，
  也不是绝对 yaw 观测或回环。视觉的第一轮迭代仅更新名义状态，
  不再进行随后会丢弃的协方差重置；最终轮才执行协方差更新。
  **P24-D 实测修正**：成熟路标的 `H*N` 实测约 `1e-11`，无需对每次
  路标更新再做协方差 gauge reset；在真实包上对 5 万次 observe/promote
  逐次执行该协方差修正会累积约 7.5° yaw 误差（D0 19.52°→Final 中位 11.57°）。
  因此 P2.3 实机配置显式设置 `vision.gauge_reset_landmarks=false`，仅对
  结构无关的 MSCKF 最终重线性化保留 reset（`vision.gauge_reset_msckf=true`
  与 Jacobian projection 不变）。代码默认保留 `true` 以兼容 P2.2/P2.3
  既有合成回归；`vision.gauge_reset_landmarks=true` 可恢复逐路标协方差
  重置。详见
  [P24-D 审查报告](docs/reviews/2026-12-23_e17d728.md)。
- `vision.gyro_bias_gain`：只对视觉 MSCKF 和路标更新的陀螺零偏
  增益进行部分更新。不把减小的增益错误地当作完整后验，使用
  精确 Joseph 等价式 P(K')=P(K)+(K'-K)S(K'-K)^T。
  健康陀螺组同步修正角速度的增益以维持 w+bg 的输入关系；
  削顶时不限制独立角速度增益。不冻结零偏、不添加假航向观测、
  不用已知起点修正结果。1.0 为默认完整更新；0.25 仅作为实测可选消融，避免在实际零偏变化时过度限制学习。

参考 OpenVINS FEJ (https://docs.openvins.com/fej.html) 以及 Huang
等的可观测性约束 EKF (https://www.cs.cmu.edu/~kaess/pub/Huang14icra.html)。
测试 `yaw_consistency_p22` 包含 gauge reset、增益与完整 Joseph
协方差等价、健康输入关系及前视双目三维房间两圈合成回放。
该场景不是用户实测录包，也不能验证真实冲击中的传感器失效。

### 启动与对照

```bash
# 默认 P2.2，健康 IMU + gauge + 完整 gyro bias gain
ros2 launch raviro raviro.launch.py config:=$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p22.yaml

# 附加零偏部分更新，隔离零偏保护项；先停止前一个节点
ros2 run raviro raviro_node --ros-args \
  --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p22.yaml" \
  -p vision.gyro_bias_gain:=0.25

# 同一代码恢复 P2.1 模型供控制变量对照（两个新开关关闭）
ros2 run raviro raviro_node --ros-args \
  --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p21.yaml"
```

启动日志和 /raviro/status 标记 gauge_consistency、gyro_bias_gain，
imu_input_mask=63 表示健康 IMU 双组输入。建议同一原始输入包 1x
分别跑三组，重复记录初始、每圈末和最终静止窗口的 XY/XYZ、yaw、
bg_z、视觉增益修正、TRACKING/LOST、fast 输出年龄与最长间隔、
CPU（逐线程）和 RSS。不要将 yaw 漂移改善误认为绝对定向，
也不要在实机回放和冲击测试验收前接入飞控。A7Z 预算需在规划器
同时运行时测量，不能用 x86 合成测试替代。

本地 x86 单线程 C++ 合成房间测试（320x240 双目 25 Hz、IMU 200 Hz，
持续 22 s、含缓慢变化的真实陀螺零偏；不含 ROS、A7Z 或规划器）：
P2.1 对照最终相对 yaw 7.36°，最大 7.36°，回归位置 0.464 m；
P2.2 默认一致性修正最终 -0.24°，最大 1.96°，回归位置 0.364 m；
两组均 526 个有效视觉帧、0 个 LOST 帧。本地单次视觉更新 P95
约 23 ms（含后端、不含图像渲染），但受主机负载影响，不能用作 A7Z 性能承诺。
额外将零偏增益降至 0.25 在缓慢变化零偏的合成场景反而增加误差，
因此默认保留完整零偏学习。实物同包复测前不声称达到 VINS-Fusion。


### P2.3 双目相对旋转与陀螺零偏保护（实验分支）

P2.2 的固定 bias gain=0.25 消融未改善实测两圈航向闭合，
因此 P2.3 保留 gauge consistency，改为按轴、按证据调整增益。
启动前保持设备静止（建议 3–5 秒）；初始化采用连续 1 秒的 IMU 统计窗口。

- 使用上一时刻双目深度和当前左图匹配计算 RANSAC PnP，检查内点、图像覆盖、
  重投影误差。浅层旋转预测 LK 和硬 PnP 剔除在时变零偏合成测试中未改善航向，
  因此默认保留 P2.2 的 LK 轨迹和视觉门控，新增几何只用于诊断与零偏约束。
- PnP 只用于统计异常匹配和独立于滤波器姿态的旋转一致性检验，
  不作为重复的 EKF 位姿观测。
- 未获可信独立旋转证据时，视觉对 gyro bias 的修改限制在静止标定附近；
  有持续稳健的旋转证据时按轴放宽；部分增益同时用于状态、协方差更新。
- 只有连续低图像运动、累计几何旋转很小、IMU 安静时才执行软零角速率更新；
  信任区中心来自静止 IMU 窗口而非视觉后验，零速率增益仅作用于陀螺状态并保持协方差一致；
  不对运动中位置强制回零。丢帧或 IMU 饱和时退出静止约束。
- 日志关注 `pnp_valid`、`pnp_inliers`、`bias_anchor`、
  `bias_candidate`、`bias_uncertainty`、`bias_evidence`、`zero_rate_updates`。
  参数可关闭进行消融；全局航向仍无绝对参考。 P2.3 的几何验证会新增计算量，须实测 A7Z 的 CPU 和延迟。

```bash
ros2 run raviro raviro_node --ros-args \
  --params-file "$(ros2 pkg prefix --share raviro)/config/rm_flying_robot_p23.yaml"
```

P2.3 为双目+IMU 台架测试配置，不直接用于飞行控制；必须先复用相同原始图像、IMU
录包核实航向闭合、跟踪率、CPU、延迟和饱和恢复。
