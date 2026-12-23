# P24-F 阶段进展报告（2026-12-23）

分支：`deepseek/p24f-yaw`；基线：P2.3 `b677414ef8d332b47f55cd27ce57b0544bcf63d5`。
本报告只记录本轮新增实验，不改历史文档数字、原始袋或 P2.3 基线。

## 结论先行

- **阶段航向目标仅部分复现、不是正式门槛**：三次预清理 A7Z 回放（`FinalR1/R2/R3`）的第二次回点窗 `[114,120]s` yaw 为 6.512/7.234/6.663°，最终窗 `[132,136]s` 为 6.406/7.476/6.914°；均 ≤7.5°。清理后源码重建的第四次 `FinalR4_clean_robust025` 为第二圈 8.559°/最终 8.106°，**未通过阶段 yaw 7.5° 门槛**。MSCKF 最终批次世界-Z 贡献为 1.652/1.755/1.745/1.680°；同标定 VINS 最终 yaw 为 −2.959°，最终 gap 9.365/10.435/9.873/11.065°。
- **正式目标未达到**：正式要求第二圈与最终 yaw ≤3°（争取 ≤1°），本候选仍为 6–7.5°；第二圈水平/三维位置目标 ≤0.5 m / ≤0.8 m，本候选水平 0.333/0.324/0.575 m，但三维 1.274/1.350/1.257 m，三维未达，且 R3 第二圈水平也超过 0.5 m。**不能宣称正式达标。**
- 阶段候选的配置是 `pixel_sigma=1.3` 加 `vision.msckf_final_robust=true`、`vision.msckf_final_nis_ratio=0.25`。该配置下 MSCKF NIS 中位数仍只有 6.5–7.25（对应约 45 行），**是欠置信而不是校准良好的 NIS**；高 NIS 尾部通过鲁棒缩放被压低（最大约 17.25），不能把低 NIS 当作统计正确的证据。
- 关键物理结论不变：VINS 的视觉残差约 −0.5°，RAVIRO 的视觉 yaw 修正仍为 +4 到 +5°（MSKCF+promote+observe），说明 RAVIRO 的残余视觉/偏置系统误差远大于 VINS 同包视觉残差；鲁棒缩放只是抑制高 NIS 批次，未消除该符号无关的系统误差。

## 阶段候选 3 次 A7Z 回放

统一命令（A7Z 容器 `rm-dev-mipi`）：

```bash
/ws/src/rosbag/odom_test/p24_case.sh FinalR1_h2_robust025 \
  publish_tf:=true pixel_sigma:=1.3 \
  vision.msckf_final_robust:=true vision.msckf_final_nis_ratio:=0.25
```

| 回放 | 第二圈 yaw `[114,120]s` / 最终 `[132,136]s` | 第二圈 水平/三维 | 最终 水平/三维 | MSCKF 世界-Z | VINS 最终 gap |
|---|---:|---:|---:|---:|---:|
| FinalR1 | 6.512 / 6.406° | 0.333 / 1.274 m | 0.411 / 1.291 m | 1.652° | 9.365° |
| FinalR2 | 7.234 / 7.476° | 0.324 / 1.350 m | 0.461 / 1.361 m | 1.755° | 10.435° |
| FinalR3 | 6.663 / 6.914° | 0.575 / 1.257 m | 0.598 / 1.246 m | 1.745° | 9.873° |
| FinalR4（清理源码重建） | 8.559 / 8.106° | 0.670 / 1.523 m | 0.722 / 1.534 m | 1.680° | 11.065° |

补充：

- 全部回放无 LOST、无 reset、无 NaN/Inf；健康状态包含 INITIALIZING/TRACKING/DEGRADED/COASTING。
- 阶段 yaw 门槛 3/4 次通过（R1/R2/R3），清理后重建的 R4 未通过；**不能宣称阶段目标已稳定达到**。MSCKF 世界-Z 四次均通过 ≤2°，但位置三维与 NIS 校准仍未达。
- 姿态视觉每事件 yaw 合计：R1 msckf/promote/observe = 1.652/+0.521/+1.827°；R2 = 1.755/+0.621/+2.653°；R3 = 1.745/+0.632/+2.222°；R4 = 1.680/+0.530/+4.072°。原始在线 gyro-only 最终 yaw 约 1.68/1.74/1.65/1.16°。**R4 的 visually observed landmark-observe yaw 从约 2° 上升到 4.07°，是清理后失败的主要可见差异。**
- R4 是提交 `1eac2a3` 的清理源码在 A7Z 重新 `colcon build` 后回放；此前 R1–R3 是清理前、含仅默认关闭诊断参数的二进制。两者鲁棒主路径相同，但**这已暴露出结果对这些系统视觉残差的敏感性和不可复现性**。
- 同标定 VINS 参考：最终 yaw −2.959°，第二圈 −2.314°；VINS 视觉残差窗约为 +0.215/−0.365/−0.501°。VINS 不是真值，使用时仍需保留 ±3–5° 不确定度。
- 位置口径按 compare_output_bags：窗内位置中位数相对 `[3,12]s` 参考，未做端点对齐。水平/三维结果不能与“闭合误差”混称。

## 本轮代码改动

1. `src/vision.cpp`：在 MSCKF 最终批次两个 pass 提交前，若 `final_nis > ratio*h_rows`，按 `factor=NIS/(ratio*h_rows)` 缩放整个创新协方差 `S`，重新求增益、NIS 和协方差更新；保留观测行，不做硬锁、不丢行。默认关闭，P24-F 原 known-yaw/high-NIS 测试语义不变。
2. `src/raviro.hpp` / `src/motion.cpp` / `src/node.cpp`：新增可选参数 `vision.msckf_final_robust`（默认 false）和 `vision.msckf_final_nis_ratio`（默认 1.0，校验 `(0,5]`）。
3. `tests/p24f.cpp`：新增模型主点偏置敏感性、已知相对 yaw、全局 gauge、高 NIS、路标提升/观测、检测器抗硬锁和最终鲁棒缩放回归；`test_msckf_robust_final_scaling` 验证高 NIS 54.4375→21、行数不丢、已知 10° yaw 保留。
4. `config/rm_flying_robot_p24f_stage.yaml`：阶段候选配置（`pixel_sigma: 1.3`、`msckf_final_robust: true`、`msckf_final_nis_ratio: 0.25`）；显式标注欠置信和不可直接飞行。

本地 `/tmp/raviro_audit` 9/9 CTest 通过；构建为 Release/Eigen/OpenCV，P24-F 测试通过。

## 失败与排除实验（不得当作未尝试的新方案）

| 实验 | 结果 | 结论 |
|---|---|---|
| A7Z `cx_model_offset_px=+0.1` / `-0.1` / `-0.2` | yaw 14.79（LOST）/10.36/13.51° | 主点模型单向调节不修复；P24-F 合成符号也不等价真实误差 |
| 左右 camera yaw 外参诊断（本地，未部署 A7Z） | 未形成改进 | 不是首要修复，未作为候选 |
| 时间偏移 −0.6 ms、stereo tolerance 0.1 ms | final 11.52/11.92°，视觉 skipped 增加 | 不支持 0.5–0.6 ms 相机-IMU 时差是主因 |
| `flow_back_threshold=0.5` | 12.01° | 反阈值不支持；已恢复默认 0.8 |
| `init_duration=5 s` | 11.75° | 更长初始化仍混入起转/微动，不可靠 |
| `gyro_bias_guard_band=0.002` | 12.27°，在线 gyro-only 5.21° | 放宽 guard 放大偏置误差；不收窄/锁死 guard |
| `pixel_sigma=1.5` | 10.23° | 全局膨胀不是在 1.3 之后继续单调改善 |
| `landmarks_per_camera=0` | final 24.53°，msckf +22.1° | 成熟路标是稳定 MSCKF/尺度的必要路径，不能简单关闭 |
| 初始 gyro bias 先验取 `[3,12]s` 原始均值 | final 8.40° | 初值偏置不是唯一根因；variance/frontend/bias 仍在 |
| 早期纯 gauge 投影 reset | P22/P23 退化，已回退 | covariance reset 的期望 gauge transport 保留 |
| guard off (`imu.gyro_bias_guard=false`) / gain 0 | 22.68°/38.55° | 保护机制有效；不作为方案 |
| robust ratio 0.45/0.5 的辅助回放 | 9.49/6.51°，msckf 2.58/2.08° | 采用 0.25 阶段候选；但 ratio 是阈值选择，不是统计校准 |

## 根因证据与未解决项

- 原始 A7Z IMU `[0,1]s` 均值为 `[-0.001492,0.000583,0.000724]`, RAVIRO 初始 bg 约 `[-0.001589,0.000596,0.000634]`，与 `[3,12]s` 均值 `[0.00266,0.000298,0.000133]` 明显不同；`[60,69]s` 又接近 `[-0.002815,0.000007,0.000411]`。初始偏置、温漂/手持微动、guard 锚和 NIS 欠置信共同存在，不能用单一“真实 bias”解释。
- P24-F 合成已知 yaw、全局 gauge、高 NIS、路标误差、模型主点偏置和检测器敏感性均能区分硬锁/错误注入；但合成测试没有复现 A7Z 的 +4–5° 系统视觉 yaw，说明真实误差源仍在 frontend/标定/时变 bias 的边界。
- VINS 原始图像 LK 与 RAVIRO 校正图 LK、VINS 的 fundamental RANSAC、RAVIRO 无对应 fundamental 过滤，是尚未完成对照的候选差异；本轮没有把它们写成结论。

## 后续门槛

1. 正式 yaw ≤3°：必须降低或解释 RAVIRO +4–5° 系统视觉 yaw，而不是继续调 robust 阈值/全局 pixel_sigma；优先做 raw-vs-rectified frontend、fundamental 外点过滤、真实 bias 时变学习的可重复对照。
2. 正式位置：第二圈三维仍 1.25–1.36 m；需要单独处理重力/加速度 bias、Z 位置与视觉尺度，不能由 yaw 鲁棒缩放替代。
3. NIS 校准：阶段候选 NIS 中位 6.5–7.25 对约 45 行仍欠置信；鲁棒缩放后最大 NIS 约 17，不能把“无高 NIS 拒绝”当作校准。
4. 估计完整性：三次阶段回放无 LOST/reset/NaN；但 P24-D 诊断关闭、CPU/内存/调度和短遮挡仍需单独验收。

## 回滚

默认配置中 `vision.msckf_final_robust` 为 false，P24-F 原有高 NIS 测试仍接受 NIS=54.4375；不需要改 P2.2/P2.3 或冻结基线。阶段候选只需在参数文件中关闭两个 `msckf_final_*` 开关并恢复 `pixel_sigma=0.65`。
