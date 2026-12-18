# RAVIRO

Resilient Asynchronous Visual–Inertial–Range Odometry。面向无人机的 C++17 局部里程计，包含 ROS 2 Humble 节点和 MuJoCo 可复现测试。

当前是仿真原型。默认前视双目、下视单目和下视 8×8 ToF，也支持下视双目、前视单目。前视和下视不需要公共视场。传感器安装方向由仿真发布的静态标定决定。估计器不读取真值里程计、PX4 位置、完整深度图或碰撞事件。

- [状态估计实现与近似](ALGORITHM.md)
- [测试条件、实测误差和限制](TESTS.md)
- [仿真接口与传感器布局](https://github.com/Spaaaace-yyj/RM_Dron_mujoco_sim/blob/b1201b22187ac33f42a978eaba3714e63b17e3ca/src/drone_sim/docs/SENSOR_RIG.md)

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

另一终端进入同一工作区，保持无人机静止，等初始化完成后再起飞。启动时需有效的 IMU 和满足几何条件的同步双目。估计器单独运行时只需构建 raviro。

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

`INITIALIZING` 时不输出米制里程计。初始化完成后，仿真配置默认 `publish_prediction: true`，即使进入 COASTING/LOST 也继续发布有限的预测位姿、协方差和状态；`pose_valid=0 predicted=1` 表示不能当作可靠定位使用。节点本身默认 `publish_prediction: false`（非仿真配置），只发布 TRACKING/DEGRADED。状态数据中的 stereo、mono、right 统计已结束并融合的轨迹，planes 统计有效平面帧，clips 包含饱和和非有限轴。jumps 是候选计数，confirmed、rejected、uncertain 是判别结果。年龄以秒计，首次观测前使用大于等于 100 的哨兵值。scale 表示本次初始化中曾建立双目尺度，当前可用性还需结合健康状态判断。

`config/sim.yaml` 中默认重排 40 ms，按采集时刻输出，没有外推到系统当前时刻。缓存上限 512 个不同时间，过晚数据计入 late。若所有传感器均停止，消息也会停止，下游必须单独检查时间戳超时。仿真回退或已处理数据间隔大于 1 s 时清空状态并增加 reset_id。配置文件可通过 `ros2 launch raviro raviro.launch.py config:=/absolute/path.yaml` 覆盖。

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
| START / CALIB | 启动参数、收到的静态外参及相机内参、双目基线校验 |
| INIT | WAIT_IMU_TF（缺少 IMU 外参）、WAIT_IMU（未收到 IMU）、WAIT_STATIONARY_IMU（等待静止初始化）、WAIT_STEREO_SCALE（等待有效双目尺度） |
| RX | 五路数据的接收频率、最近接收距当前墙钟的时间、累计拒收数；never 表示尚未收到。收到数据不代表参与融合 |
| INPUT | 图像编码、尺寸、内参、frame_id 或外参不匹配等拒收原因 |
| TRACK | 当前健康状态、最近图像帧特征数、各相机实际参与融合的轨迹数、平面辅助轨迹数、纯色标记及有效视觉/双目轨迹、最近 ToF 有效区/平面内点数和拟合结果、IMU 有效轴与累计削顶 |
| STATE / HEALTH | 健康状态变化及降级时的有效观测年龄、位置方差和碰撞候选状态 |
| IMPACT | 碰撞候选、证据评分、确认/拒绝/不确定累计数 |
| PERF | 实际里程计频率、排序队列、累计晚到/溢出丢包、处理批次平均/最大耗时、最近视觉和 ToF 更新耗时 |
| EST (DEBUG) | IMU 状态原点在 odom 中的位置、世界系速度、位置标准差、历史位姿数量 |

TRACK 中的特征和 ToF 内点数保留最近处理帧的结果，断流时请结合 RX 的年龄判断数据是否仍新鲜。IMU mask 的低 6 位依次是陀螺仪 XYZ、加速度计 XYZ，`0x3f` 表示全部有效。健康状态基于估计器的采集时间，仿真停止时它可能保持最后状态，但 RX 会报告超过 1 秒的断流。PERF 中的耗时不包含排序缓冲等待和 ROS 传输时间。原有 `/raviro/status` 与 `/raviro/odometry` 接口保持不变。


### 遮挡诊断

- `features(L/R/M)` 是检测/跟踪数，不代表成功融合；`used(L/R/M)` 是最近图像时刻实际接受的轨迹数（双目轨迹按左目计，右目独立跟踪按右目计），`plane_visual` 统计使用共视 ToF 平面辅助的视觉轨迹，`blank(L/R/M)` 表示最近收到的对应图像是否近似纯色。
- 遮挡双目任一眼时，健康相机继续跟踪。在存在可观测视觉几何时，预期 DEGRADED 并继续输出里程计，移除遮挡后恢复 TRACKING。`metric` 融合年龄指最近双目尺度约束，`plane_metric` 指最近至少 5 条平面辅助视觉轨迹融合的年龄，两者不混淆。
- 下视相机与下视 ToF 共视且地面近似平面时，低视差视觉可借助软平面关联。仅剩与 ToF 不共视且尚未建立成熟路标的单目时，静止仍不能保证维持跟踪。LOST 的连续预测输出由 `publish_prediction` 控制，不表示定位有效。


### 持久化路标与单目退化

- 每个参考相机最多保留 `landmarks_per_camera`（默认 8）个独立三维路标。已建立可靠尺度、三角化和相对深度不确定度合格的活跃轨迹可升级至持久路标，不随 0.32 s 普通轨迹窗口消失。其位置及与位姿的交叉协方差进入状态，后续只吸收新像素。跟踪丢失或创新门控失败即移除，不进行全局重定位。左目失效时，已有右目像素对应的成熟路标通过上一个右图像交给右目独立跟踪，不复制地图点。
- 当双目尺度约束近期不可用、当前健康相机的路标不足时，可暂时保留一个老锚帧，低基线时淘汰次老帧，仍限制在默认 8 个位姿内，锚帧最多保留 1.2 s。纯静止且没有成熟深度时，并不会伪造平移观测。
- `[TRACK]` 的 `map(L/R/M)` 为三路仍跟踪的成熟地图点数，`map_visual` 为当前图像实际使用的地图点数；status 的 `map_added`、`map_rejected`、`retained_anchors` 分别为累计升级数、门控拒绝数、锚帧保留次数。
- `COASTING` 表示视觉缺少超过 0.6 s、但距最后视觉不超过 1.5 s，且 IMU 全轴有效和位置协方差合格。超出则 LOST。正常单目 VIO 应保持 DEGRADED，而不是 COASTING。真实飞控使用前必须验证状态、协方差和时间戳，并在无效时采取独立安全策略；ROS Odometry 消息本身没有 validity 字段，PX4 不会自动读取此字符串。
