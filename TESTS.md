# 验证记录

## P28-E（2026-12-29）
[P28-E 报告](docs/reviews/P28E_20261229.md)：新增静止/冲击/健康 policy、原生传播噪声/PSD 与 KLT 金字塔一致性回归；隔离 native 数值、纯 C++、旧队列/模型、标定/vendor blob 链通过。完整 ROS/Humble、完整 native CTest、固定原始输入、A7Z/规划共载未运行；新健康停发和候选漂移须同时评估。

## P28-D（2026-12-28）
[P28-C A7Z 延迟复算与 P28-D 测试](docs/reviews/P28D_20261228.md)。纯队列、YAML/vendor 链、隔离 native fast mean/covariance 与时钟及 gap/stale guard 通过。完整 native CTest（含无 active viz 三目融合）、ROS 构建、A7Z 实测/规划共载未运行。新 `tools/analyze_p28_latency.py` 不依赖 ROS/固定运动窗，测相对年龄和实际接收间隔。

## P28-C（2026-12-28）
[P28-B 实包复核与 A7Z 指令](docs/reviews/P28C_20261228.md)：prior 未生效且 ToF off。新增 p28c_tof_mount_audit、bias 拒绝计数测试；合成测试和 vendor/config 审计通过，ROS2 原生构建及实机仍未执行。


## P28-B 验证（2026-12-28）
[实测复盘、A/B 与 ToF 验收](docs/reviews/P28B_20261228.md)。新增 p28b_tof_and_bias_models、p28b_tof_plane_calibration、p28b_native_tof_covariance，覆盖 axial/radial 4/8、鲁棒平面、坏帧、队列去重、JPL Jacobian/gauge、先验证据及多姿态标定。native 测试需完整 OpenVINS 构建；本地缺依赖，未运行。待实测外参/时间、精度、失效与 A7Z。


## P28-A 验证（2026-12-28）
[P28-A 实测父版本基线、启动和验收](docs/reviews/P28A_20261228.md)。纯 C++ p28a_mixed_camera_policy（模拟 30Hz jitter：1500/3000→3000/3000）、p28_async_camera_queue、p28_config_and_vendor_contract 本地通过。新增 native mixed projection / outage 测试尚未运行（环境缺原生依赖）；不得把策略测试当真实精度、ROS 编译或 A7Z 性能。用固定旧包和两组新纹理/运动包交叉比较。


## P28 验收

`python3 tests/p28_config.py` 与 `p28_async_camera_queue` 已通过。
`p28_native_openvins_mixed_camera` 需要 Ceres/Boost/OpenCV 的完整构建；
ROS Humble 与真实原始图像/IMU 输入暂不可用，未执行，不宣称通过。
同包 A/B 测试命令、同窗 yaw/位置对齐和诊断要求见
[P28 复核](docs/reviews/P28_20261227.md)。


## P27-C：静止联合判定、数学和同 Native 输入消融

新 `p27c_stationary_observability` 检查坏几何/缺失相机/运动/冲击/IMU 缺口、相对旋转 Jacobian/gauge、边缘化 PSD 与 bias fixture；扩展 CLI 参数及前后帧一致性。实际 Native 三目同输入静止约束几乎无改善，详见 [P27-C 结果](docs/reviews/P27C_20261227.md)。不把手持静止时间窗当真实真值，不代表 ROS2/ARM 共载或抗震验证。

## P27-B：独立前端、输入审计及真实 P27-A 报告

新 CTest `p27b_independent_feature_tracking`、`p27b_feature_input_audit`。完整结果（含失败的网格检测与保留的全局检测版本）、26s 同图 fixture、实际 P27-A 三目/双目评估、未测范围见 [P27-B 报告](docs/reviews/P27B_20261227.md)。可用 `p26_test --p27b-capture /tmp/p27b.txt tiles` 与 `--p27-capture /tmp/p27a.txt tiles` 比较，`python3 tools/compare_p27_features.py ... --require-same-input` 先审计一致性，再运行同一 `raviro_p27_replay`。x86 手工编译测试非 Humble/ARM64 实测；不评价采集 CPU 为单前端实时性。


## P27-A：独立图优化第一阶段
`p27_fixed_lag_math_and_trajectory`：预积分、bias/重投影数值差分、相对 gauge、SPD/PSD、轨迹闭合、LM 降代价、像素及窗口有界，IMU gap/clip 拒绝。`p27_capture_replay_contract` CLI 三目/双目同源与损坏文件实验、P26-U 默认关闭采集回归见 [P27-A 报告](docs/reviews/P27A_20261226.md)。
`p26_test --p27-capture /tmp/new_features.txt tiles` 可从现有低纹理图像渲染 fixture 提取 KLT+IMU，再用 `raviro_p27_replay` 对比；这是合成测试，非真实录包。禁止用 .partial 文件评价完整轨迹。当前 x86 core 测试可复现，ROS2/Humble 节点、实际 bag 和 A7Z 性能待用户复核。

## P26-U：最新复盘及回归

详见 [P26-U 报告](docs/reviews/P26U_20261226.md)，包含真实两圈同包闭合、低纹理高频模拟、遮挡及单模块消融。
新增 p26u_robust_geometry：非平面/平面/纯旋转匹配验证、弱共识 fail-open、鲁棒逆深度、
几何视差、噪声白化等价性、双眼不兼容/缺一眼、后验 PSD。
p26u_smooth_floor、p26u_sparse_occlusion、p26u_total_occlusion 验证默认候选。
真实同包图像、ROS2 节点与 A7Z 驱动+规划仍须复测，不把合成误差当实测。


## P26-T 回归（2026-12-26）

新增 `p26t_segment_geometry`、`p26t_sparse_three_camera`、`p26t_total_occlusion`、
`p26t_msckf_only`、`p26t_msckf_only_total_occlusion` 及 P26-T 配置合同。
合成对照、结果和 A7Z 验收/原版 OpenVINS 运行说明见 [P26-T 报告](docs/reviews/P26T_20261226.md)。
Core 测试与 x86 回放不是实机精度证据。


## P26-S 候选测试（2026-12-26）

独立分支 `p26s-pipeline-joint-landmarks`。见 [P26-S review](docs/reviews/P26S_20261226.md)。新增 `p26s_prepared_and_joint_landmark`（票据容量、取消、重置、非阻塞 fallback；同像素同步/后台全状态与 P 等价；联合路标相对 yaw、global yaw gauge、order、PSD；双目时序剔除的共识及深度不确定度门控），`p26s_sparse_camera` / `p26s_total_occlusion`（旧 P26 合成输入，启用联合路标；有小幅退化，默认关闭），`p26s_yaw_temporal_geometry` / `p26s_yaw_total_occlusion`（仅时序几何校验），Humble transport 新模式 `stereo_yaml_p26s`（实际消耗预处理结果）。测试结果及未测范围见报告；在 A7Z 未复测之前不能声称已消除 36.6s 缺口或提高真实 yaw。


验证对象为 [33d2e23](https://github.com/Spaaaace-yyj/RAVIRO/commit/33d2e23a26fab67ab4b38f666f2e47615e00dae6) 的算法，仿真固定在 [b1201b2](https://github.com/Spaaaace-yyj/RM_Dron_mujoco_sim/commit/b1201b22187ac33f42a978eaba3714e63b17e3ca)。仿真代码作为测试依赖，正常构建节点不需要链接 MuJoCo。


## P26-P 前端延迟与亲和性回归（DeepSeek，2026-12-26）
候选 `deepseek/p26p-frontend-latency` @ `474d6d8`；完整数据、失败和未达项见 [审查报告](docs/reviews/2026-12-26_474d6d8.md)。新增/扩展：`cpu_affinity_node_selection`、`p26p_config_contract`；`p26p_budget_pixel_equivalence` 增加 hold 15/40 ms 参考模型和 880 ms duty 模型；`p26p_sparse_camera` / `p26p_native_sparse_camera` / `p26p_total_occlusion` 回归继续通过。
本地（x86_64、`-DRAVIRO_ROS=OFF -DBUILD_TESTING=ON`）：`ctest` 21/21 通过（95.84 s）。A7Z（aarch64，6×A55 + 2×A76，Humble，OpenCV 4.5.4）：`ctest` 20/21 通过；唯一失败为 `yaw_consistency_p22`（`corrected.max_yaw=3.62965` 对 `<3.5`，单测可复现；该测试和 core 代码本分支未修改，本地通过）。未放宽阈值。
A7Z 同原始包（1×，无图像输出）最终配置 4 次运行（3 次参数重复 + 1 次默认 overlay）：0 LOST、0 reset/clips、late 106–113、前视 16.29–16.49 Hz、下视 11.07–11.09 Hz、track/factor/map P95 约 28/10/8 ms、节点约 1.27 cores、A76 66–68% busy、温度 ≤55.7 ℃。未达标：高频最大 header 缺口 345–451 ms（目标 <250 ms，36.6 s 低视差 metric 缺口，不是 late 丢帧），yaw 最终闭合差 9.1–10.4°（无外部真值，不能称精度改善）；规划共载/RSS/真实传感器断流/新 VINS 同标定对照未测。
复算工具：`python3 tools/analyze_frontend_run.py <输出袋目录> --cpu <cpu_samples.txt> --baseline <对照目录> --check`（需要 numpy/scipy；不依赖 ROS）。`--check` 以 0 LOST、0 reset/clips、front≥14 Hz、down≥8 Hz、fast 最大缺口≤250 ms 为门槛；当前候选会在 fast 缺口项失败，原因是上述 36.6 s 事件。

## P26-P 性能/公平预算回归（2026-12-25）
新增 `p26p_budget_pixel_equivalence`、`p26p_sparse_camera`、`p26p_total_occlusion`；`p26p_test --bench` 比较640x480反向LK压缩/原生3线程。实际结果及未测试范围见 [P26-P review](docs/reviews/P26P_20261225.md)。ROS 参数 transport 用例扩展，A7Z 待测。

## P26-R 稳定性回归（2026-12-25）
新增 CTest `visual_budget_evidence_p26r`、`sparse_three_camera_p26r` 及 ROS 配置测试。运行 `ctest --test-dir build --output-on-failure -R 'p26|p25r'`。实际测试/限制及同包评估见 [P26-R review](docs/reviews/P26R_20261225.md)；不将模拟调度等同实机性能。ToF 矩阵详见 [TOF_HANDOFF](docs/TOF_HANDOFF.md)。

## P26 三相机回归（2026-12-25）

[完整测试及性能消融](docs/reviews/P26_20261225.md)：新增 CTest `async_three_camera_p26`（独立时间戳、下视真实融合、相机遮挡、PSD、LK像素等价）。最终三组核心回归通过；ROS2 节点/transport、A7Z 共载及真实原始输入待测。合成精度不代表实机精度。

## P25-A 独立复核（2026-12-24）

算法提交 `7fc8b9b34c9c7d16940a77b1cec9c435358cb932`，父版本 P24-D。详见 [P25-A 审查与测试矩阵](docs/reviews/P25A_20261224.md)。x86_64 本地核心编译，8 项独立 C++ 测试（core/calibration/p2/p21/p22/p23/p24/p25）通过；未实际运行 ROS/MuJoCo/A7Z。P25 专项真实相对 yaw 10°带3°估计误差，修正后约10.00°；世界偏移30°保持，最终 HN 数值约 1e-12，landmark 实际 promote/observe、F、augmentation、reset、clip、rank 和 PSD 检查通过。

26 s 相同合成房间：`p23_test --p25`。

| 指标 | P24-D | P25-A 两轮 | P25-A 单轮 |
|---|---:|---:|---:|
| 末段绝对 yaw 差 ° | 1.328 | .250 | .202 |
| 最大绝对 yaw 差 ° | 3.050 | 2.314 | 2.324 |
| 最终位置误差 m | .405 | .275 | .268 |
| 位置 RMSE m | .236 | .255 | .255 |
| LOST / effective fusion frames | 0 / 568 | 0 / 568 | 0 / 568 |

双轮最终误差改善，但全程位置 RMSE 增加约8%。两次合成回归精度逐值一致；第二次无并行编译的视觉 P95 为 27.66/23.88/29.62 ms（非 A7Z 性能验收），速度还未证明提升。保持双轮为候选默认，仅离线/拆桨复测；单轮为消融。ROS 参数测试新增 P25 case，Python 语法检查通过但尚未在 Humble 执行。无原始图像袋，不把合成结果当作实机或 VINS 胜负；A7Z 共载需单独实测。ToF 与下视未启用。

## P2.3 实测记录（2026-12-23，非飞行闭环）

最新算法提交 `b677414ef8d332b47f55cd27ce57b0544bcf63d5`（历史各节验证对象不变）。P2.1、P2.2、P2.2 gain=.25、P2.3 的输出包原始26102条IMU stamp/六轴数值完全相同；没有原始图像、独立姿态真值或 CPU 数据。固定相对第一 IMU header 的 [3,12]/[60,69]/[114,120]/[132,136]s 四窗位置/角度中位数，差值 wrap，不进行终点对齐。回点不一定严格复现物理位置/姿态，因此仅报告闭合差。

|指标|P2.1|P2.2|P2.2 gain=.25|P2.3|
|---|---:|---:|---:|---:|
|第一圈 yaw °|4.98|5.12|5.89|4.83|
|第二圈 yaw °|20.96|19.40|22.59|20.04|
|末段 yaw °|20.83|19.65|22.94|20.62|
|第二圈水平 m|.863|1.099|1.429|1.196|
|第二圈 3D m|1.434|1.510|1.816|1.661|
|末段水平 / 3D m|.890 / 1.431|1.217 / 1.566|1.524 / 1.872|1.343 / 1.761|
|bg_z min rad/s|-.01343|-.01365|-.00696|-.00144|
|在线 bg 独立 gyro 积分第二圈 °|20.54|20.18|14.56|1.87|
|视觉修正世界 Z 累加近似 ° (12–120s)|-.38|-1.77|+6.96|+17.02|
|有效视觉 Hz|16.57|15.59|16.24|15.21|
|track P95 ms|45.09|43.22|41.43|44.05|
|双目跳过比例|33.80%|37.28%|34.29%|38.64%|
|后端/高频 Hz|83.80/188.62|83.24/188.87|84.18/189.35|82.57/187.80|
|后端/高频 IMU 相对年龄 P95 ms|102.80/4.52|104.08/4.51|102.19/4.51|105.72/5.97|
|高频最大间隔 ms|439|539|305|1004|
|LOST / reset / clips|0/0/0|0/0/0|0/0/0|0/0/0|

**结论：P23 没解决整体 yaw 或精度问题，但错误 bg 明显缩小；视觉姿态修正很可能成为主要误差通道，需要精确事件来源再归因。** 约17°视觉修正为用 correction signature 去重、最近后端 R 投影的小旋转近似和，并非严格 SO(3) 事件分解，不能认定某个因子已出错。P23 1s初始化后 first odom 2.275s；有效 PnP 约61.5%（不同 stereo_pairs 状态抽样）；仅21次静止零速率更新。1s高频缺口位于36.50–37.51s，原始 IMU 无对应长间隔；尚无线程 CPU、相机原图和精确事件时间戳，不能断言原因。新外参 VINS 数据仍待复测。

详细结果文件 `RAVIRO_P23_same_bag_metrics_2026-12-23.json` 由用户私下保管（未提交仓库）。评估脚本 [compare_output_bags.py](tools/compare_output_bags.py) 无需 ROS，仅 NumPy/SciPy 支持已知 little-endian CDR/SQLite3；用目录路径参数和 `--json result.json` 输出相同四窗。年龄严格区分最新已记录 IMU header 与减去 IMU 中位 bag-header offset 的相对年龄，均不是独立传感采集端到端真值延迟。状态耗时是快照分布，有重复值；不能将每个快照当独立帧。完整方法、原始袋 SHA、后续开发和实机验收规则见 [交接](docs/DEVELOPMENT_HANDOFF.md)。

### P23 合成回归和状态

上次本地 P23 C++ 测试 `rotation_bias_guard_p23` 通过 SO(3) bias 雅可比数值差分、慢速真 yaw 与静止区分、guard 部分增益及 Joseph 协方差、零速率只校正 gyro 状态、时变 bias+两圈/短时遮挡。P22 对照末端 yaw -0.85°/最大0.86°/闭合0.235m，P23 +1.57°/最大2.32°/闭合0.355m；两者568有效视觉帧、0 LOST。P23不是合成精度胜出。浅层预测LK和PnP硬剔除的其他变体更差，已回退。此前本地 core、calibration、P2/P21/P22 测试通过；本轮只分析实测录包和更新文档/评估工具，没有改估计器、没有重跑 ROS2 Humble CI、没有 A7Z 实测。以下早期仿真及 ROS2 记录为历史证据。后续每个候选必须填写 [审查模板](docs/REVIEW_TEMPLATE.md)，新增结果文件，不覆盖此表。

## 离线重现

先安装 Eigen 3、OpenCV 4 开发包、CMake、EGL 和 Python MuJoCo 3.3.7。在两个仓库的共同父目录运行以下命令，按本地目录修改路径。

```bash
export MUJOCO_GL=egl
cmake -S RAVIRO -B build/raviro-regression \
  -DRAVIRO_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DDRONE_SIM_DIR="$PWD/RM_Dron_mujoco_sim/src/drone_sim"
cmake --build build/raviro-regression -j2
ctest --test-dir build/raviro-regression -V --output-on-failure
```

单元检查包括过程协方差交叉项、事件零条件恢复、陀螺仪单独削顶、速度连续预测、首次未知平面不增加位姿信息、后续测距约束和边缘化维度。

[仿真测试](tests/simulation.cpp) 直接调用原仓库的 SensorRig 和 CameraRenderer，使用 arena.xml、MuJoCo 3.3.7 和 EGL 渲染。每条轨迹 3 秒，物理步 2 ms，三路图像 320×240、30 Hz，ToF 15 Hz。每次从静止开始，0.4 秒后施加外力和力矩。以初始位置为原点，直接对比机体位姿和速度，不拟合尺度、旋转或分段对齐。评分取 0.4–3 秒间 79 个相机采样时刻，图像人为断流时仍按原计划时刻评分。正常输出可能因初始化未完成或 LOST 被节点抑制，以下离线测试统计内部估计。

### 工况

- 0 为正常运动。left、right、mono、tof、imu 分别在 [1.10, 1.28) 秒停用对应传感器。launch 在前 0.9 秒停用全部下视相机和 ToF，使用静止起点和加速运动模拟观测盲区。
- 1 为 1.412 秒时施加 −400 N 的水平力一个物理步，1 kg 机体对应额外速度增量 −0.8 m/s。cam_gap、imu_gap、joint_gap 在 [1.39, 1.49) 秒分别中断全部图像、IMU 或两者，ToF 均在线。gyro_clip 同期把三轴陀螺读数固定在量程外。long 在 0.8 秒后停止 IMU，结束时应处于 DEGRADED。
- 2 为沿 Y 加速至约 2.5 m/s 后撞上场地边界。MuJoCo 实际接触 38 步，三轴比力最大绝对值 267.95 m/s²，三个轴样本被限幅。
- 3 为正常运动中人为将单个加速度样本的 X 轴设为正满量程。两种布局都提出一次候选并拒绝。
- 全部工况将加速度限制在 ±156.96 m/s²。no_jump 关闭事件模型并保留逐轴筛选。该对照只检验事件处理整体效果，不代表与其他 VIO 的比较。

### 本地实测

C++17、Eigen、OpenCV 4.10。下表为同轨迹不同输入组合，按两种布局共 36 组，全部通过。位置单位 m，速度单位 m/s，姿态单位度。峰值指采样时刻的最大位置误差。

|工况|试验|前双目位置 RMSE|下双目位置 RMSE|前/下峰值|前/下速度 RMSE|前/下姿态 RMSE|
|---|---|---:|---:|---|---|---|
| 0 | full | 0.00447 | 0.00581 | 0.00721 / 0.01199 | 0.00709 / 0.01127 | 0.0869 / 0.1202 |
| 0 | left | 0.00392 | 0.00542 | 0.00722 / 0.00808 | 0.00742 / 0.00883 | 0.0794 / 0.0989 |
| 0 | right | 0.00465 | 0.00595 | 0.00750 / 0.01206 | 0.00737 / 0.01154 | 0.0875 / 0.1192 |
| 0 | mono | 0.00472 | 0.00641 | 0.00730 / 0.01337 | 0.00813 / 0.01253 | 0.0927 / 0.1484 |
| 0 | tof | 0.00449 | 0.00584 | 0.00721 / 0.01202 | 0.00713 / 0.01129 | 0.0871 / 0.1203 |
| 0 | imu | 0.00383 | 0.00576 | 0.00700 / 0.01316 | 0.00709 / 0.01076 | 0.0931 / 0.1369 |
| 0 | launch | 0.01224 | 0.01461 | 0.01577 / 0.01823 | 0.01034 / 0.00880 | 0.1415 / 0.1004 |
| 1 | full | 0.01508 | 0.00510 | 0.02419 / 0.00780 | 0.02329 / 0.00869 | 0.1664 / 0.1169 |
| 1 | no_jump | 0.09399 | 0.03441 | 0.15297 / 0.06237 | 0.25116 / 0.21095 | 2.2590 / 2.2006 |
| 1 | cam_gap | 0.00721 | 0.00719 | 0.04726 / 0.04045 | 0.12774 / 0.12521 | 0.0854 / 0.1289 |
| 1 | imu_gap | 0.01256 | 0.00568 | 0.02409 / 0.01047 | 0.07866 / 0.07558 | 0.1403 / 0.1414 |
| 1 | joint_gap | 0.00689 | 0.00800 | 0.04836 / 0.04202 | 0.13144 / 0.12857 | 0.1407 / 0.1427 |
| 1 | gyro_clip | 0.01500 | 0.00509 | 0.02405 / 0.00778 | 0.02327 / 0.00902 | 0.1646 / 0.1178 |
| 1 | long | 0.01551 | 0.00529 | 0.02721 / 0.00855 | 0.09771 / 0.05437 | 0.2093 / 0.1098 |
| 2 | full | 0.00615 | 0.00531 | 0.01052 / 0.00803 | 0.01741 / 0.01249 | 0.1499 / 0.1358 |
| 2 | no_jump | 0.21739 | 0.13308 | 0.28615 / 0.20417 | 0.18550 / 0.15577 | 1.1917 / 1.0094 |
| 3 | full | 0.00446 | 0.00580 | 0.00723 / 0.01198 | 0.00719 / 0.01109 | 0.0869 / 0.1205 |
| 3 | no_jump | 0.00447 | 0.00581 | 0.00721 / 0.01199 | 0.00709 / 0.01127 | 0.0869 / 0.1202 |

盲区内速度变化无法立即从图像观测。联合缺测的整段 RMSE 较小，仍有约 4–5 cm 位置峰值和明显速度误差。没有 IMU 样本时没有削顶证据，候选计数为零。两种安装方向在不同工况下表现不同，单次短轨迹不足以决定硬件布局。

这些数值来自理想清晰图像、理想时间戳和刚性外参。尚未覆盖真实曝光模糊、冲击振铃、非刚性安装、随机光照、不同接触刚度或长期漂移分布。试验用于回归，不能推出任意 100 ms 失效下的精度保证。

### 额外周期运动检查

为检查窗口反复移除旧位姿后的数值稳定性，另用同一测试程序的临时变体，把物理步编号终点从 1500 改为 10000，将普通运动的四个正弦项换成同频余弦，只运行工况 0 的 full。20 s 内评估 589 个图像时刻，两种布局都以 TRACKING 结束。前视双目位置 RMSE 0.00423 m，峰值 0.00899 m；下视双目位置 RMSE 0.00654 m，峰值 0.01041 m。此补充检查不在默认 36 组内。

## ROS 2 联调

[工作流](.github/workflows/verify.yml) 在 Ubuntu 22.04 / Humble 构建 ROS 2 节点，编译仿真原始 ROS 桥和其使用的 8 个 PX4 消息接口。离屏飞行由仿真仓库的集成测试进程驱动。该进程会发布仿真解锁与控制指令，只应在隔离的仿真 ROS 域中运行。[只读观察器](tests/check_ros.py) 独立于估计器，按最近时间配对（容差 11 ms），各减去第一对位置，不做旋转和缩放对齐。

[Humble 运行记录](https://github.com/Spaaaace-yyj/RAVIRO/actions/runs/50228225946) 中，节点构建、核心测试、离线回归与两种布局的实际消息联调均通过。

|双目朝向|配对样本|离首点最大距离 m|相对位置 RMSE m|峰值 m|过晚丢弃|坐标重置|结束状态|
|---|---:|---:|---:|---:|---:|---:|---|
|前方|1073|1.5293|0.00523|0.02448|3|0|TRACKING|
|下方|1244|1.1820|0.03537|0.05235|2|0|TRACKING|

集成测试使用墙钟驱动仿真控制命令和软件渲染，两次实际运动范围与消息调度不同。这里验证节点、时间戳和数据通路，不宜用此表对安装方向排名。控制反馈仍来自仿真真值。撞击与故障注入由上面的离线 C++ 测试覆盖，ROS 2 联调没有另行注入撞击。

## 单眼持续纯色遮挡回归

新增工况 4（静止悬停，640×480）和 5（缓慢运动，320×240）。每次 7 秒，在 [1,6) 秒内持续发送纯白图像而非停止消息：分别遮挡左目、右目、双目两眼，IMU 和 ToF 保持正常。以 1.5–6 秒采样的健康状态检查遮挡持续期（留出旧双目轨迹退出窗口的时间），检查恢复后 TRACKING。单眼遮挡要求没有 LOST，也不虚报 TRACKING；检查右目独立跟踪以及静止时的平面辅助轨迹。

本地最新代码核心单元测试和 48 组离线回归（原有 36 组 + 新增 12 组）均通过。具体新增结果如下，位置 RMSE 是整段 7 秒的误差（m），LOST 为遮挡期间的采样数，非里程计发布次数。静止测试理想无噪声，其极小误差不能推广到实际设备。

|布局|遮挡|静止 RMSE|静止 LOST|运动 RMSE|运动 LOST|
|---|---|---:|---:|---:|---:|
|前双目|左目|0.00000|0|0.02855|0|
|前双目|右目|0.00001|0|0.02696|0|
|前双目|两眼|0.00000|0|0.02901|0|
|下双目|左目|0.00000|0|0.00465|0|
|下双目|右目|0.00011|0|0.00293|0|
|下双目|两眼|0.00000|134|0.00846|0|

静止单眼遮挡四组均有 106 帧满足至少 5 条平面辅助轨迹的条件；遮挡左目两组均有 136 帧检测到至少 5 个独立右目特征。双眼失效且仅剩不共视的前向单目时，静止场景缺少充分几何信息，正确地进入 LOST，内部误差接近零只因理想静止，不能理解成可用定位。运动工况恰好具有足够时间视差，不能保证任意轨迹都如此。所有试验解除遮挡后恢复 TRACKING。

原有前双目正常运动工况 full 的位置 RMSE 从历史 4.47 mm 变为 5.80 mm、峰值从 7.21 mm 变为 25.18 mm；新增平面关联可能引入建模偏差，下双目正常工况仍为 5.81 mm。后续应继续验证动态地面、误关联和真实图像；本次不宣称实物性能。ROS 2 节点的构建与联调仍由 Humble 工作流执行。

## 成熟路标与单相机 VIO 退化

新工况 6 时长 22 s（320×240 / 30 Hz、IMU 500 Hz、ToF 15 Hz），先平移建立尺度与单目路标，3–20 s 持续输入白/黑遮挡图像和超量程 ToF，分别仅保留独立单目、左目或右目 + IMU；3–17 s 速度阻尼悬停，17–19 s 再移动，20 s 恢复传感器。控制使用真值速度仅作为仿真运动激励；估计器从未接收真值。全盲对照只保留 IMU，检验健康判定，非精度验收。LOST、COASTING 和地图点融合计数采样于 3.5–20 s（495 个图像时刻）。

|布局|保留相机|整段 RMSE m|峰值 m|至少5条路标更新的帧|COASTING / LOST|结束状态|
|---|---|---:|---:|---:|---|---|
|前双目|独立单目|0.01581|0.02768|495|0 / 0|TRACKING|
|前双目|左目|0.02164|0.04768|490|0 / 0|TRACKING|
|前双目|右目|0.01647|0.03883|493|0 / 0|TRACKING|
|下双目|独立单目|0.02211|0.06495|473|0 / 0|TRACKING|
|下双目|左目|0.00940|0.01445|495|0 / 0|TRACKING|
|下双目|右目|0.00957|0.01481|495|0 / 0|TRACKING|

全盲对照在两种布局均出现 27 帧 COASTING、465 帧 LOST，内部位置峰值分别约 9.32 m / 2.40 m，重新见到场景后 2 s 内仍未达到全局协方差健康阈值。这表明全盲时输出预测不能当作可信定位，不得通过输出频率推断算法有效性。此测试不宣称可以在任意遮挡下保持定位，也不保证未知深度单目从完全静止初始化。尚未进行 60 s 实机悬停验证。

核心单元测试增加了路标增广保持原状态边际、路标交叉协方差、克隆与路标增删、路标修正和冲击候选增删保持协方差的检查。旧工况正常前双目 full 位置 RMSE 由上版 5.80 mm 变为 10.43 mm（姿态 RMSE 0.85°，原 0.25°），下双目 full 为 5.44 mm；持久化路标引入建模和线性化取舍，需要在实际曝光、纹理及 ARM 平台上检验。ROS 2 实际发布仍需 Humble CI 和用户仿真联调。
