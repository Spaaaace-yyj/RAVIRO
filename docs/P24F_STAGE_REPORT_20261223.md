# P24-F 阶段进展报告（2026-12-23，更新）

分支：`deepseek/p24f-yaw`；基线：P2.3 `b677414ef8d332b47f55cd27ce57b0544bcf63d5`。
本报告只记录本轮新增实验，不改历史文档数字、原始袋或 P2.3 基线。

## 结论先行

- **V23–V26 阶段进展（全帧确定性）**：新增 landmark age guard 后，V25（`min_age=0.7`、`fusion_stride=2`、`ratio=0.15`）第二圈/最终 yaw 6.278/6.083°，MSCKF 世界-Z 0.948°，第二圈/最终三维 1.156/1.209 m、水平 0.549/0.685 m；V23/V24/V26 的 yaw 也约 6.1–6.4°、MSCKF 1.7–2.39°。**阶段 yaw 与 MSCKF 在全帧单次回放上首次同时进入门槛**，VINS gap 约 9.0°；但三维位置未优于 V14/V24，且 real-time 多次重复尚待补齐，不能宣称全部阶段/正式指标同时满足。
- **（V1–R4 历史）阶段航向目标仍不稳定**：三次预清理 A7Z 回放（`FinalR1/R2/R3`）第二圈 `[114,120]s` yaw 为 6.512/7.234/6.663°，最终 `[132,136]s` 为 6.406/7.476/6.914°，均 ≤7.5°；清理后源码重建的 `FinalR4_clean_robust025` 为第二圈 8.559°/最终 8.106°，未通过阶段 yaw 门槛。新增的前端/确定性实验没有稳定通过，**不能宣称阶段目标可复现达到**。
- **新增实验的最好结果仍不构成正式候选**：`FinalV2_raw_robust025`（原始图 LK）最终 yaw 5.351°、第二圈 4.988°，但同配置重复 `FinalV5_raw_robust025_rep` 最终 10.457°/第二圈 10.275°；真正生效的 `FinalV3_min30_rect` 为 6.563°/6.433°，但出现 61 帧 LOST；`FinalV6b_raw_det`/`FinalV7_raw_slow_rep` 的确定性参数重复为 5.509°/6.141° 和 7.638°/7.509°。**阶段通过次数不足以形成可复现结论。**
- **正式目标未达到**：正式要求第二圈与最终 yaw ≤3°（争取 ≤1°）；当前可复现最好仍为 5–8°。第二圈/最终三维位置仍约 1.0–1.5 m（正式 ≤0.8 m），水平位置部分回放约 0.2–0.5 m（正式 ≤0.5 m）。**不能宣称正式达标。**
- **关键根因证据更新**：静态 RAVIRO 前端模型不能解释 +4–5°；R0 ≈ 0.46°、镜头 D 只造成约 0.2–3.6 px 像素差，且原始/校正图 epipolar 检查表明校正方向正确。R4/R1 的 landmark-observe yaw 差异局部集中在“稀疏地图 `map_count≤15` + 同帧 promote + 快速旋转”区间；两者 observe 时间戳 Jaccard 仅 0.446，说明负载相关的帧历史会改变轨迹。
- **帧历史已经可以确定性复现，但它不是根因**：V13/V14 用 bag 0.5×、`reorder_ms=80` 做到 `late=0`、无丢跟踪（V13 `visual_skipped=0`；V14 仅 34），**全帧**结果反而恶化到 raw 最终 10.710°、rect 最终 9.912°；V12 的 5.99°则被队列溢出丢掉 2216 帧。此前实时率的 6–8°包含随机跳帧带来的“变好”。真实问题是每帧视觉更新/在线陀螺 yaw 的累计偏差，不应再以“帧抖动”解释全部差异。
- **稀疏地图 observe 协方差膨胀无效**：V15 在 rect 全帧上对 `map_count<16` 的 observe sigma 乘 2.0，最终 yaw 从 9.912° 恶化到 12.948°，observe 从 4.557°升到 6.959°。这不是“单目稀疏观测过强”的简单问题，不能继续用 sigma 放大掩盖。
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
| FinalV12_raw_allframes | raw、`coalesce_stereo=false`、`max_visual_lag_ms=0`、`timing.reorder_ms=30`（后者不是节点实际参数） | 6.510 / 5.990° | 0.385/0.519 · 0.999/1.029 | 1.714 / 0.659 / 1.364° | **queue 溢出 2216 帧**，不是全帧证据 |
| FinalV13_raw_slow_r80 | raw + bag 0.5× + `reorder_ms=80`、无丢帧 | 10.705 / 10.710° | 0.531/0.677 · 1.135/1.193 | 2.638 / 0.490 / 4.989° | `late=0`、`visual_skipped=0`、无 LOST；NIS 中位 11.74 |
| FinalV14_rect_slow_r80 | rect + bag 0.5× + `reorder_ms=80`、无丢帧 | 9.991 / 9.912° | 0.427/0.538 · 1.128/1.151 | 2.598 / 0.506 / 4.557° | `late=0`、`visual_skipped=34`、无 LOST；NIS 中位 11.95 |
| FinalV15_rect_slow_sparse2 | V14 + `vision.sparse_observe_sigma_scale=2.0`、`sparse_observe_map_threshold=16` | 12.526 / 12.948° | 0.633/0.814 · 1.173/1.278 | 2.275 / 0.608 / 6.959° | 全帧；无 LOST；稀疏 observe 膨胀反而恶化 |
| FinalV16_rect_slow_stride2 | V14 + `vision.fusion_stride=2`（跟踪每帧、因子隔帧） | 9.144 / 9.514° | 0.371/0.504 · 1.185/1.217 | 2.058 / 0.565 / 3.778° | 全帧跟踪、`visual_skipped=0`；NIS 中位 17.5；仍未达阶段 yaw |

## V17–V26：路标年龄诊断、age guard 与批次实验（新增）

- **v2 诊断账本**（`kDiagnosticVersion=2`，记录 640 B）：追加 `landmark_index/track_id/depth/depth_sigma/track_age/camera`，保留 v1 字段偏移；解析器同时支持 v1/v2。V22 默认配置（`min_age=0`）全帧最终 yaw 9.311°、第二圈 9.715°，observe 事件 yaw +3.890°，与 V14 同量级，确认新增字段不改估计。
- **年龄分解（V22，左目）**：observe 对世界 yaw 的贡献按路标 promotion 后年龄分组：0–0.1 s −0.534°、0.1–0.5 s **+3.379°**、0.5–1.5 s +0.575°、1.5–3 s −0.390°、>3 s +0.838°；更细分 0.1–0.2/0.2–0.3/0.3–0.4/0.4–0.5/0.5–0.7 s 分别为 +0.688/+0.868/+0.689/+1.134/+1.173°。**主要正向偏差集中在 promotion 后 0.1–0.5 s（并延续到 0.7 s），不是静态 R0 或全程均匀增益。**
- **V17/V18 right-map/dual map**：独立右目地图使 A7Z 过半速回放处理不过载；V17 `visual_skipped=1410`、V18 队列积压 8 s/overflow 102，**均判无效，未用于结论**；V19 joint batch landmark update CPU 正常（`late=0`、`visual_skipped=20`）但最终 yaw 13.341°、observe +7.307°、批次 NIS 中位 19.23（52 行），**批次合并假设被否定**。
- **pixel_sigma 再校准方向**：V20 `pixel_sigma=2.0` 最终 15.448°、observe +9.124°；V21 `pixel_sigma=0.65` 最终 13.180°、observe +5.699°；均差于 V14 的 1.3（9.912°）。提高/降低全局 sigma 都不修复，且 observe 的单观测 NIS 中位仅 0.32（2 行），**NIS 校准问题仍独立存在**。

| 实验 | 配置 | 第二圈/最终 yaw | 第二圈/最终 水平·三维 | msckf / promote / observe yaw | 位置/健康 |
|---|---|---:|---:|---:|---|
| V23 `minage05` | 全帧 rect，`vision.landmark_min_age=0.5` | 6.235 / 6.364° | 0.405/0.575 · 1.106/1.158 | 2.359 / 0.455 / 0.520° | `visual_skipped=32`；无 LOST |
| V24 `minage05_stride2` | 再加 `fusion_stride=2` | 6.320 / 6.190° | 0.248/0.388 · 1.023/1.033 | 2.385 / 0.894 / 0.472° | `visual_skipped=0`；位置最好 |
| V25 `minage07_stride2_ratio15` | 再改 `min_age=0.7`、`ratio=0.15` | 6.278 / 6.083° | 0.549/0.685 · 1.156/1.209 | 0.948 / 0.962 / 0.896° | `visual_skipped=0`；MSCKF 达标、位置回退 |
| V26 `minage07_stride2_ratio20` | 同 V25，`ratio=0.20` | 6.442 / 6.391° | 0.503/0.634 · 1.172/1.227 | 1.733 / 0.264 / 1.252° | `visual_skipped=0`；MSCKF 达标 |

- 所有 V23–V26 均无 LOST；V25/V26 无视觉跳过。V25 的在线 gyro-only 最终 yaw 约 2.385°，说明 age guard 已将 **observe** 从约 +3.9° 压到 +0.9°，余下仍主要来自 MSCKF/IMU 耦合；V25 的 MSCKF 增益随 ratio 0.15 显著下降，但位置三维反而从 V24 的 1.03 m 升到 1.21 m，**formal 的 ≤0.8 m 未达到，也不能把 ratio 当作真实 NIS 校准**。
- V23–V26 仍是全帧 0.5×、`reorder_ms=80` 的确定性诊断；V25 的 `vision.landmark_min_age=0.7` 是延迟使用年轻路标的观测，不改状态硬锁、不做假观测。后续 real-time 1× 重复（R5 起）必须单独确认 queue/stale 行为。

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
- 结论：帧历史现在可由 V13/V14 的全帧慢速重放消除，但全帧下 yaw 更差；V15 的稀疏地图 sigma 膨胀也没有改善。**下一步不是继续放大稀疏 observe sigma，也不是继续重复 raw/min/stride；而是分解每帧视觉更新中左/右目、landmark/MSCKF、深度/年龄的贡献，并同步核对在线 gyro-only yaw。** 建议增加相机/landmark id、深度和深度 sigma、track age 字段。

## 本轮代码改动

1. `src/vision.cpp`：MSCKF 最终批次高 NIS 鲁棒协方差缩放（commit `1eac2a3`），保留观测行，不做硬锁；默认关闭。
2. `src/raviro.hpp` / `src/motion.cpp` / `src/node.cpp` / `src/pinhole.hpp` / `src/frontend.cpp`（commit `4855e12`）：
   - 新增 `vision.min_feature_distance`（默认 13）并修复真正传入 `Frontend::track` 的接线；显式大于 13 时检测掩膜半径同步，默认 13 保持历史的 12 px mask。V2/V6b 运行于默认 13/mask 13 的当时构建，后续默认复现会有 1 px mask 差异；V3 的显式 30/mask 30 不受此影响。
   - 新增 `vision.raw_tracking`（默认 false）：在原始 `image_rect_raw` 上检测/LK，经 `PixelMap` 在原始与校正像素坐标间转换，估计器仍消费校正坐标；不改变 P2.3 默认行为。
   - `PixelMap::toRect/toRaw` 的 raw→rect→raw 往返回归测试已加入 `tests/p24f.cpp`。
3. `src/node.cpp`（commit `d0ce820`）：新增可选 `compute.frame_stride`（默认 1，1..4），按到达 stereo 对序号确定性抽取。`stride=2` 的 V11 因丢跟踪 LOST 1057，**只作为诊断，不是候选**。
4. `src/raviro.hpp` / `src/motion.cpp` / `src/node.cpp` / `src/landmarks.cpp`（本轮新增，默认关闭）：`vision.sparse_observe_sigma_scale`（1..5，默认 1.0）与 `vision.sparse_observe_map_threshold`（0..20，默认 0）；当活地图小于阈值时膨胀 observe sigma，不硬拒绝观测。V15 说明该假设无效。
5. `src/raviro.hpp` / `src/motion.cpp` / `src/node.cpp` / `src/frontend.cpp`（本轮新增，默认关闭）：`vision.fusion_stride`（1..4，默认 1）。跟踪每帧、每第 N 帧执行 landmark/MSCKF 因子；未选帧仍推进/克隆、不丢图像，已完成但未融合的 track 存在 `pending_done`。V16 为 stride=2，消除了丢帧但 yaw 仍 9.51°。
6. `tests/p24f.cpp` 现有 9 项 CTest；本地 `/tmp/raviro_audit` 9/9 通过；A7Z 已部署并重建 raw/min/stride/sparse/fusion_stride 相关源码。所有 A7Z 实验使用同一 `p23` 配置加上表内覆盖。

7. `src/raviro.hpp` / `src/node.cpp` / `src/frontend.cpp`：可选 `vision.right_maps`（默认 false，独立右目路标）与 `vision.batch_landmark_updates`（默认 false，单帧联合 landmark observe）。V17/V18 过载无效；V19 batch 变差，均不作候选。
8. `src/diagnostics.hpp` / `src/diagnostics.cpp` / `src/landmarks.cpp` / `tools/analyze_p24_events.py`：v2 账本追加 landmark/camera/depth/depth_sigma/age；V22 用于年龄分解。
9. `src/raviro.hpp` / `src/node.cpp` / `src/landmarks.cpp`：`Landmark.t` 记录 promotion 时间；可选 `vision.landmark_min_age`（默认 0，秒），只延迟年轻路标的 map observe，不锁状态、不伪造观测；V23–V26 使用 0.5/0.7。
10. 新实验均默认关闭；P2.3 基线未改。本地 `/tmp/raviro_audit` 9/9 CTest 通过；A7Z 已重建 v2 账本/age guard/right-map/batch 源码。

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
| 全帧 max lag=0 | V12 最终 5.99°但 queue 溢出丢 2216 帧 | 不是全帧；队列容量限制 |
| 全帧确定性（0.5×+reorder80） | V13 raw 10.71°、V14 rect 9.91° | 全帧更差，说明实时率 6–8°含跳帧掩盖；帧历史非全部根因 |
| 稀疏 observe sigma×2 | V15 最终 12.95°、observe 6.96° | 协方差膨胀假设被否定 |
| fusion stride=2（全帧跟踪） | V16 最终 9.51°、msckf 2.06°、observe 3.78° | 比 V14 略好但仍未达阶段；在线 gyro 与余下视觉偏差仍主导 |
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
- R4 最有力的信号是稀疏地图单目 observe 的“同 NIS 更大 yaw 增益”；帧历史非确定性也被确认，但全帧重放反而更差，且 sigma 膨胀无效。当前缺少 event 级 camera/landmark/depth/age 字段，仍无法把剩余偏差归因到具体路标。
- raw-vs-rectified 前端、min-distance、长轨迹、frame stride、全帧确定性、稀疏 observe sigma 和 track-all fusion stride 都已做过；raw/min 没有稳定改善，frame stride 丢跟踪，全帧反而更差，稀疏 sigma 膨胀恶化。**不要再重复这些参数；问题已定位到每帧视觉更新的符号/幅度偏差（尤其 landmark observe）与在线 gyro yaw 的叠加。**
- 全帧 V14 的视觉事件为 msckf 2.598° + promote 0.506° + observe 4.557°，合计约 +7.66°；V16 stride2 降到 msckf 2.058° + promote 0.565° + observe 3.778°（约 +6.40°），最终 yaw 仍 9.51°；必须同时处理在线 gyro-only 偏差，不能只数视觉事件。
- NIS 仍欠置信；全帧 V13/V14 中位约 11.7–12.0，V16 因子隔帧后中位 17.5；鲁棒缩放不是校准。三维位置仍约 1.0–1.3 m；yaw 问题未解决前不能用位置阈值掩盖。
- VINS 与 RAVIRO 的“视觉 yaw”需在共同定义下重算净残差（含各自 IMU 先验），才能进一步定量归因。

## 后续门槛（按优先级）

1. **每帧视觉偏差归因（当前最高优先）**：给 `DiagnosticEvent` 增加 camera、landmark id、深度/深度 sigma、track age，并对全帧 V14 与 factor-stride V16 做同一时间窗分解；分别统计左/右键、landmark/MSCKF、年轻/深路标。不要继续调 sparse sigma 或 raw/min。
2. **在线 gyro yaw 与视觉耦合**：全帧 V14/V16 的最终 yaw 不等于视觉事件之和；同时记录 gyro-only yaw、最终 bg 轨迹和 IMU-only 残差，确认 RAVIRO 的在线 bias 是否把视觉偏差放大；与同标定 VINS 的 `[-2.96°]` 只在共同口径下比较。
3. **确定性阈值/实时调度**：V13/V14 证明了全帧可复现，但实时 1× 仍有 `stale` 随机跳帧；正式评测必须固定图像时间戳集合（或固定 factor phase），且不能再丢跟踪。V16 证明 track-all/fusion-stride 可行，但还要解决 yaw 而不是只保证不丢帧。
4. **正式 yaw ≤3°**：在帧确定性与视觉归因后重做 ≥3 次回放；需同时降低 msckf 与 observe 事件 yaw，不能靠 hard lock/伪造观测/闭环。
5. **位置三维 ≤0.8 m**：单独处理重力/加速度 bias、Z 位置和视觉尺度；V3 的 1.0 m 仍不够。
6. **NIS 校准**：用真实残差和协方差一致估计替代鲁棒缩放阈值；全帧 V13/V14 中位约 12，V16 约 17.5，仍非校准良好。
7. **估计完整性**：无 LOST/reset/NaN，并验证 CPU、队列、遮挡与短时恢复；V3/V4/V11 的 LOST 已排除。

## 回滚

默认配置 `vision.msckf_final_robust=false`、`vision.raw_tracking=false`、`vision.min_feature_distance=13`、`vision.sparse_observe_sigma_scale=1.0`、`vision.sparse_observe_map_threshold=0`、`vision.fusion_stride=1`、`compute.frame_stride=1`；P2.2/P2.3 基线未改。阶段候选只需在参数文件关闭 `msckf_final_*` 并恢复 `pixel_sigma=0.65`；raw/min/stride 均为默认关闭的可选诊断。
