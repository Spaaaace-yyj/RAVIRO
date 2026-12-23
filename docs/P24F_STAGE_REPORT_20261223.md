# P24-F 阶段进展报告（2026-12-23，更新）

分支：`deepseek/p24f-yaw`；基线：P2.3 `b677414ef8d332b47f55cd27ce57b0544bcf63d5`。
本报告只记录本轮新增实验，不改历史文档数字、原始袋或 P2.3 基线。

## 结论先行

- **阶段航向目标仍不稳定**：三次预清理 A7Z 回放（`FinalR1/R2/R3`）第二圈 `[114,120]s` yaw 为 6.512/7.234/6.663°，最终 `[132,136]s` 为 6.406/7.476/6.914°，均 ≤7.5°；清理后源码重建的 `FinalR4_clean_robust025` 为第二圈 8.559°/最终 8.106°，未通过阶段 yaw 门槛。新增的前端/确定性实验也只在部分回放通过，**不能宣称阶段目标可复现达到**。
- **新增实验的最好结果仍不构成正式候选**：`FinalV2_raw_robust025`（原始图 LK）最终 yaw 5.351°、第二圈 4.988°，但同配置重复 `FinalV5_raw_robust025_rep` 最终 10.457°/第二圈 10.275°；真正生效的 `FinalV3_min30_rect` 为 6.563°/6.433°，但出现 61 帧 LOST；`FinalV6b_raw_det`/`FinalV7_raw_slow_rep` 的确定性参数重复为 5.509°/6.141° 和 7.638°/7.509°。**阶段通过次数不足以形成可复现结论。**
- **正式目标未达到**：正式要求第二圈与最终 yaw ≤3°（争取 ≤1°）；当前可复现最好仍为 5–8°。第二圈/最终三维位置仍约 1.0–1.5 m（正式 ≤0.8 m），水平位置部分回放约 0.2–0.5 m（正式 ≤0.5 m）。**不能宣称正式达标。**
- **关键根因证据更新**：静态 RAVIRO 前端模型不能解释 +4–5°；R0 ≈ 0.46°、镜头 D 只造成约 0.2–3.6 px 像素差，且原始/校正图 epipolar 检查表明校正方向正确。R4/R1 的 landmark-observe yaw 差异局部集中在“稀疏地图 `map_count≤15` + 同帧 promote + 快速旋转”区间；两者 observe 时间戳 Jaccard 仅 0.446，说明负载相关的丢帧/帧历史是第一层混杂因素。**当前首要问题是验证帧历史可复现，而不是继续调 robust 阈值。**
- 阶段候选仍为 `pixel_sigma=1.3` + `vision.msckf_final_robust=true`、`vision.msckf_final_nis_ratio=0.25`；MSCKF NIS 中位数仍约 4.5–7.4（约 45 行），是欠置信而不是校准良好的 NIS。鲁棒缩放只压低高 NIS 尾部，不消除符号无关的系统视觉 yaw。
- **指标口径警告**：旧报告直接把 RAVIRO 的 msckf+promote+observe 事件 yaw 合计与 VINS 的视觉净残差比较；两者不是严格同一定义。下述 VINS 数字仅作同包参考（不是真值，需保留 ±3–5° 不确定度），不能把差值全部归因于前端。

## 阶段候选与 A7Z 回放

统一运行框架：`/ws/src/rosbag/odom_test/p24_case.sh`，A7Z 容器 `rm-dev-mipi`，同包 VINS 参考 `VINSFUSION_01`。位置口径为窗内位置中位数相对 `[3,12]s` 参考，未做端点闭合对齐。

| 回放 | 第二圈 yaw `[114,120]s` / 最终 `[132,136]s` | 第二圈 水平/三维 | 最终 水平/三维 | MSCKF 世界-Z | 备注 |
|---|---:|---:|---:|---:|---|
| FinalR1 | 6.512 / 6.406° | 0.333 / 1.274 m | 0.411 / 1.291 m | 1.652° | observe 1.827° |
| FinalR2 | 7.234 / 7.476° | 0.324 / 1.350 m | 0.461 / 1.361 m | 1.755° | observe 2.653° |
| FinalR3 | 6.663 / 6.914° | 0.575 / 1.257 m | 0.598 / 1.246 m | 1.745° | observe 2.222° |
| FinalR4（清理源码重建） | 8.559 / 8.106° | 0.670 / 1.523 m | 0.722 / 1.534 m | 1.680° | observe 4.072°，阶段未过 |

R1–R4 的 MSCKF/promote/observe 事件 yaw 合计分别为 1.652/+0.521/+1.827°、1.755/+0.621/+2.653°、1.745/+0.632/+2.222°、1.680/+0.530/+4.072°；原始在线 gyro-only 最终 yaw 约 1.68/1.74/1.65/1.16°。全部回放无 reset、无 NaN/Inf；R1–R3 无 LOST，R4 也无 LOST。

同标定 VINS 参考最终 yaw −2.959°、第二圈 −2.314°，最终 gap 约 9.4–11.1°。VINS 使用同一图像/相机外参，视觉净残差约 −0.5°；RAVIRO 的视觉事件合计仍为 +4–5°。但如上所述，事件合计与净残差口径不同，需单独重算共同定义的净视觉 yaw。

## 前端与帧确定性实验（新增）

这些实验都在阶段候选开关（`pixel_sigma=1.3`、`msckf_final_robust=true`、`ratio=0.25`）之上运行；`vision.raw_tracking` 和 `vision.min_feature_distance` 均默认为关闭/13。

| 实验 | 配置 | 第二圈/最终 yaw | 第二圈/最终 水平·三维 | msckf / promote / observe yaw | 健康/备注 |
|---|---|---:|---:|---:|---|
| FinalV1_min30 | 旧构建 `vision.min_feature_distance=30` | 8.672 / 8.940° | 0.531/0.610 · 1.389/1.397 | 1.864 / 0.794 / 3.918° | **参数未传入前端，实际未生效** |
| FinalV2_raw | `raw_tracking=true`（min=13） | 4.988 / 5.351° | 0.185/0.297 · 1.303/1.296 | 2.053 / 0.510 / 0.722° | 无 LOST；但重复不通过 |
| FinalV3_min30_rect | `min_feature_distance=30`，且 mask 半径同步 | 6.433 / 6.563° | 0.462/0.401 · 1.053/1.007 | 1.376 / 0.078 / 2.755° | LOST 61 帧；三维位置最好 |
| FinalV4_raw_min30 | raw + min30 | 10.935 / 11.171° | 0.803/0.816 · 1.314/1.301 | 1.279 / 0.500 / 6.695° | LOST 151；组合失败 |
| FinalV5_raw_rep | raw（与 V2 同参数重复） | 10.275 / 10.457° | 0.487/0.607 · 1.282/1.306 | 2.009 / 0.522 / 4.951° | LOST 31；V2 结果不可复现 |
| FinalV6b_raw_det | raw + `coalesce_stereo=false`、`max_visual_lag_ms=500`、`reorder_ms=30` | 6.141 / 5.509° | 0.458/0.520 · 1.267/1.278 | 1.771 / 0.268 / 1.193° | 无 LOST；但 `visual_skipped=2293` |
| FinalV7_raw_slow_rep | 与 V6b 完全相同、重复一次 | 7.509 / 7.638° | 0.362/0.484 · 1.235/1.249 | 1.900 / 0.604 / 2.710° | 无 LOST；第二/最终均超 7.5° |
| FinalV10_raw_longtrack | raw + `track_update_sec=0.2`、`max_factor_tracks=150`、`features=150` | 10.312 / 10.199° | 0.772/0.808 · 1.324/1.325 | 1.334 / 0.282 / 5.415° | 无 LOST；长轨迹反而放大 observe |
| FinalV11_raw_stride2 | raw + `compute.frame_stride=2` | −1.582 / −1.860° | 1.255/1.189 · 1.588/1.521 | 1.192 / 0.645 / −4.643° | LOST 1057；帧抽样丢跟踪，**不可用** |

无效/负向控制，不能当作算法候选：

- `FinalV8_raw_slow`（bag 半速 0.5×）：`visual_skipped=0` 但 `late=5630+`、LOST 1107、DEGRADED 5240；时间/到达语义被破坏，结果不用于算法判断。
- `FinalV9_raw_lag5000`（`max_visual_lag_ms=5000`）：队列积压约 5 s，`visual_skipped=2078`，输出在 133.5 s 截断，最终窗口不完整；不能作为“无丢帧”证据。
- NIS 中位：V2 6.98、V3 4.50、V6b 7.24、V7 7.43、V10 8.73；仍都显著低于约 45–50 行的理论中位，强鲁棒缩放后最大值约 13–17。

## R4 landmark-observe yaw 诊断（只读分析）

对 R1–R4 诊断账本逐事件分析（`tools/analyze_p24_events.py` 同类解析）：

- R1 observe 世界-Z +1.827°、R4 +4.072°；R4 不是单一外点或 NIS 尾部故障：两者 NIS 均值/中位约 0.821/0.193，NIS>4 的净贡献约 +1.25°；R4 的正向 gross 活动与 R1 接近，差异主要是负向抵消减少。
- 局部化：`map_count≤15` 且同帧 promote 的子集，R1 贡献 +0.381°，R4 +2.119°；R4 的 16.6% 事件贡献了 52% 的 observe yaw。`map_count=18` 或 `promo & map≥16` 时 R4 与 R1 基本一致；`map≤15` 的 R4 热点温床是快速旋转，旋转方向不决定修正符号。
- R4/R1 的 observe 时间戳仅 1406 个共享（Jaccard 0.446）；R1 有 841、R4 有 907 个独有帧。两运行都启用了 `compute.coalesce_stereo`、`max_visual_lag_ms≈100`、`reorder_ms≈15`，`node.cpp` 的 stale/superseded 分支依赖墙钟积压，**同一袋回放会因负载产生不同的帧历史**。在 1406 个共享时间戳上 R4 observe 仍 +2.748° vs R1 +1.214°，说明帧相位不是全部，但不同帧历史会改变路标/协方差轨迹。
- 路标侧：所有运行 `map(L/R/M)=18/0/0`，正 yaw 载于左目观测；右目样本是小的负向抵消。干净全双目的帧数很少（R4 60 帧），这些帧不携带 R4 异常。稀疏地图+快速旋转+同帧 promote 的“同 NIS、更大 yaw 增益”指向年轻/浅路标几何或协方差交叉耦合，尚不能由当前账本证明（缺 landmark id/depth/camera 字段）。
- 结论：**首要控制是帧历史确定性；其次才是稀疏地图单目 observe 的协方差/门控实验。** 建议增加相机/landmark id、深度和深度 sigma、track age 字段；不要先用“关掉全部视觉”掩盖问题。

## 本轮代码改动

1. `src/vision.cpp`：MSCKF 最终批次高 NIS 鲁棒协方差缩放（commit `1eac2a3`），保留观测行，不做硬锁；默认关闭。
2. `src/raviro.hpp` / `src/motion.cpp` / `src/node.cpp` / `src/pinhole.hpp` / `src/frontend.cpp`（commit `4855e12`）：
   - 新增 `vision.min_feature_distance`（默认 13）并修复真正传入 `Frontend::track` 的接线；显式大于 13 时检测掩膜半径同步，默认 13 保持历史的 12 px mask。V2/V6b 运行于默认 13/mask 13 的当时构建，后续默认复现会有 1 px mask 差异；V3 的显式 30/mask 30 不受此影响。
   - 新增 `vision.raw_tracking`（默认 false）：在原始 `image_rect_raw` 上检测/LK，经 `PixelMap` 在原始与校正像素坐标间转换，估计器仍消费校正坐标；不改变 P2.3 默认行为。
   - `PixelMap::toRect/toRaw` 的 raw→rect→raw 往返回归测试已加入 `tests/p24f.cpp`。
3. `src/node.cpp`（commit `d0ce820`）：新增可选 `compute.frame_stride`（默认 1，1..4），按到达 stereo 对序号确定性抽取。`stride=2` 的 V11 因丢跟踪 LOST 1057，**只作为诊断，不是候选**。
4. `tests/p24f.cpp` 现有 9 项 CTest；本地 `/tmp/raviro_audit` 9/9 通过。
5. A7Z 已部署并重建 6 个源文件（raw/min）及 node 的 stride 参数；所有 A7Z 实验使用同一 `p23` 配置加上表内覆盖。

## 失败与排除实验（不得当作未尝试的新方案）

| 实验 | 结果 | 结论 |
|---|---|---|
| A7Z `cx_model_offset_px=+0.1` / `-0.1` / `-0.2` | yaw 14.79（LOST）/10.36/13.51° | 主点模型单向调节不修复 |
| 左右 camera yaw 外参诊断（本地） | 未形成改进 | 不是首要修复 |
| 时间偏移 −0.6 ms、stereo tolerance 0.1 ms | final 11.52/11.92° | 不支持 0.5–0.6 ms 相机-IMU 时差是主因 |
| `flow_back_threshold=0.5` | 12.01° | 不支持；已恢复 0.8 |
| `init_duration=5 s` | 11.75° | 更长初始化仍混入起转/微动 |
| `gyro_bias_guard_band=0.002` | 12.27°，online gyro-only 5.21° | 放宽 guard 放大偏置误差 |
| `pixel_sigma=1.5` | 10.23° | 全局膨胀不单调改善 |
| `landmarks_per_camera=0` | final 24.53°，msckf +22.1° | 成熟路标是稳定 MSCKF/尺度的必要路径 |
| 初始 gyro bias 取 `[3,12]s` 原始均值 | final 8.40° | 初值不是唯一根因 |
| 早期纯 gauge 投影 reset | P22/P23 退化，已回退 | covariance reset 的 gauge transport 保留 |
| guard off / gain 0 | 22.68°/38.55° | 保护机制有效 |
| robust ratio 0.45/0.5 | 9.49/6.51°，msckf 2.58/2.08° | 0.25 只是阈值选择，不是统计校准 |
| `min_feature_distance=30`（旧构建） | V1 8.94°，实际未生效 | 接线 bug；修正后的 V3 见上 |
| raw tracking | V2 5.35° 但 V5 10.46° | 不能稳定修复；帧历史敏感 |
| raw + min30 | V4 11.17°，LOST 151 | 组合失败 |
| raw longtrack/features150 | V10 10.20°，observe 5.415° | 长轨迹/更多特征反而放大 |
| frame stride=2 | V11 −1.86°，LOST 1057 | 丢跟踪，不能作为确定性方案 |
| 半速 bag | V8 LOST 1107，late 6230 | 破坏到达/重排语义，无效 |
| `max_visual_lag_ms=5000` | V9 队列 5 s、visual_skipped 2078、输出截断 | 不是无丢帧证据 |
| VINS `rejectWithF`/fundamental RANSAC | A7Z 源码中该函数被注释，无调用 | **不是 RAVIRO/VINS 差异；不能再作为候选** |
| RAVIRO R0/镜头 D 静态偏移 | R0 rvec ≈ [0.008,0.450,0.086]°，D 影响中位 0.2/0.55 px | **不能解释 4–5°；静态 offset 假设排除** |
| 原始 vs 校正 epipolar 离线核对 | 校正图 \|dy\| 中位约 0.17–0.25 px，\|dy\|<0.9 接近 100% | 立体校正方向正确；低 stereo 匹配数不是 R0 符号错误 |

补充被推翻/需 caveat 的旧假设：

- VINS `freq=10` 在 `parameters.h` 中未解析；实际估计器每第 2 帧处理，29.3 Hz 输入约 14.6 Hz，与 RAVIRO 约 15 Hz 视觉率接近，频率不是强差异。
- VINS `predictPtsInNextFrame()` 无调用点，预测模式未启用。
- VINS 当前 main 的 `euroc_d435` 配置外参较旧；同外参配置仅在 `origin/vins-raviro-calibration` commit `9248738`。本地/远端复核 VINS 时必须确认使用同一外参。
- RAVIRO 的 stereo y 门限确实比 VINS 更严，但在线校正图 y 误差很小；先记录 pre-gate 数量/分位数，不能直接归因为校正错误。

## 根因证据与未解决项

- 原始 A7Z IMU 偏置随时间明显变化；初始 bg、guard 锚、温漂/手持微动和视觉 yaw 耦合不能用单一“真实 bias”解释。P24-F 合成测试能区分硬锁/错误注入，但没有复现 A7Z 的 +4–5° 系统视觉 yaw。
- R4 最有力的信号是帧历史非确定性与稀疏地图单目 observe 的“同 NIS 更大 yaw 增益”。当前缺少 event 级 camera/landmark/depth/age 字段，无法进一步归因到具体路标。
- raw-vs-rectified 前端、min-distance、长轨迹和 frame stride 都已做过；raw/min 没有稳定改善，frame stride 丢跟踪。**不要把下一步押在继续重复这些参数。**
- NIS 仍欠置信；鲁棒缩放不能当作统计校准。三维位置仍差；yaw 问题未解决前不能用位置阈值掩盖。
- VINS 与 RAVIRO 的“视觉 yaw”需在共同定义下重算净残差（含各自 IMU 先验），才能进一步定量归因。

## 后续门槛（按优先级）

1. **帧历史确定性**：实现不丢跟踪的确定性帧选择（如跟踪每帧但按固定相位/stride 进入视觉因子，或离线全帧处理且无墙钟 stale 丢帧），并用 3–5 次重复验证 observe 时间戳 Jaccard 和 yaw 方差；不得用丢半帧导致 LOST 的方案。
2. **稀疏地图 observe 机制**：在 `landmarks.cpp::observeLandmark` 增加可关闭的诊断/协方差实验：当 `prior.landmarks.size()<16` 或仅有单目观测时，膨胀 sigma 或暂缓单目 observe；先加 camera/landmark/depth/age 账本，验证 R4 的 +2.12° 稀疏区贡献是否来自年轻/浅路标。
3. **正式 yaw ≤3°**：在帧确定性后重做 3 次以上回放；需同时降低 msckf 事件 yaw（当前 1.3–2.0°）与 observe（当前 0.7–5.4°），不能靠 hard lock/伪造观测/闭环。
4. **位置三维 ≤0.8 m**：单独处理重力/加速度 bias、Z 位置和视觉尺度；V3 的 1.0 m 仍不够。
5. **NIS 校准**：用真实残差和协方差一致估计替代鲁棒缩放阈值；阶段候选 NIS 中位 4.5–7.4 对约 45 行仍欠。
6. **估计完整性**：无 LOST/reset/NaN，并验证 CPU、队列、遮挡与短时恢复；V3/V4/V11 的 LOST 已排除。

## 回滚

默认配置 `vision.msckf_final_robust=false`、`vision.raw_tracking=false`、`vision.min_feature_distance=13`、`compute.frame_stride=1`；P2.2/P2.3 基线未改。阶段候选只需在参数文件关闭 `msckf_final_*` 并恢复 `pixel_sigma=0.65`；raw/min/stride 均为默认关闭的可选诊断。
