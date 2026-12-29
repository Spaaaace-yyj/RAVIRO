# 分支/候选索引（2026-12-29）

当前主设计及合并复核：ChatGPT；实物测试及最终仓库决策：杨昱杰。任何候选均以固定 SHA 和同输入证据审查，不根据 AI 名称自动采用。不删除历史分支、不强推、不合并 main。真实录包、特征记录、完整时序不提交公开仓库。

| 分支 | 定位 | 处理 |
|---|---|---|
| `p23-rotation-bias-guard` | 早期冻结基线 `b677414ef8d332b47f55cd27ce57b0544bcf63d5` | 保留 |
| `p26-three-camera-parallel` | 三相机历史实现 | 保留 |
| `p26r-stereo-priority-recovery` | LOST 恢复历史候选 | 保留 |
| `p26p-frontend-balanced` | 性能/公平预算候选 | 保留 |
| `deepseek/p26p-frontend-latency` | DeepSeek 独立历史候选；曾选用经审查 `146cd78901bcde06ed79bf8b141ffaa67f3314db` | 保留；非当前主线 |
| `p26s-pipeline-joint-landmarks` | 图像预处理/双目验证 | 保留 |
| `p26t-openvins-feature-consistency` | OpenVINS 思路的 MSCKF 消融，真实闭合不如预期 | 不默认采用 |
| `p26u-robust-vision` | **当前冻结实测滤波基线** `77f1432d099df9265ecf188269e92aa5d727525f`；U03 真三目第二圈 10.35° | 回退、同包比较 |
| `p27a-fixed-lag` | P27-A 冻结父分支 `e3a99d8d27ec3533ff4ccda439d6943032b35ebd`；P26-U 线上行为保持，另加离线滑窗 | 实测累计 yaw 退化；不用于飞行 |
| `p27b-independent-frontend` | 冻结 `dab249192472a1552afc11753eaeb3248973feaf`，独立 native/rectified 视觉前端 | Native 同包有首圈改善、累计未达标；保留 |
| `p27c-observability` | **当前 ChatGPT 候选**，静止可观性消融与预算等价提速 | 离线实验，不用于飞行 |
| `p28-openvins` | 冻结 `9deea1b0b8ab432484ba4e2253ec6e2cce21a0d6`，P28 双目与原生一致性已实测 | 保留作为对照 |
| `p28a-async-multicamera` | 冻结 `4e9d2126dc8b1f084107305549036eb66052206e`；真实同包三目相对闭合 6.97° / 0.527m | 保留为新基线 |
| `p28b-bias-tof` | 冻结 `aed76c91ec56d89a6857bce1d43a99e1c3d439fc`，实测 prior 未采纳 | 保留 |
| `p28c-hardware-bringup` | 冻结 A7Z 基线 `62847d74bf52c618fe59cc3d957db04272656137` | 保留，实测延迟对照 |
| `p28d-realtime` | 冻结 `ebb5ee423e64c46ef6a9540d27b62960bfbecd86`，独立 fast 实物低延迟、启动/冲击发散 | 保留为 A/B 对照 |
| `p28e-robust-realtime` | **当前候选**：静止 seed、冲击 covariance、健康门控、预处理流水线 | 仅台架，完整 ROS/A7Z 与同包待测；ToF off |
| 将来 `deepseek/p27-<topic>` | 额外候选，父 SHA 必须用户确认 | 审查后按证据选择 |

当前入口：[P28-E](reviews/P28E_20261229.md)、[P28-A](reviews/P28A_20261228.md)、[P28 迁移/测试](reviews/P28_20261227.md)、[P27-C 复核报告](reviews/P27C_20261227.md)、[P27-B 复核报告与启动](reviews/P27B_20261227.md)、[P27-A 历史](reviews/P27A_20261226.md)、[交接](DEVELOPMENT_HANDOFF.md)、[ToF 后续](TOF_HANDOFF.md)。

下一阶段不要按分支名字简单合并；P27-A 与滤波器输出为相互独立的估计；若图优化更优才讨论在线改造。DeepSeek 如需 ToF 并行开发，先做原始量测接口/标定与观测模型，无真实数据不编造标定，不解开现有 filter 的 batch gauge/ToF 互斥。保留可审查 commit 和全部失败记录。
