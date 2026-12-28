# TOFSense-M 实物标定和接入（P28-B）

## P28-C 简化旋转验证（ToF 紧邻下视相机）
用户说明 ToF 与 cam2 邻装且光轴接近。+180° 与 -180° 是同一旋转，0° 与 180° 必须实测区分。先在 observe 模式录水平、±roll、±pitch、组合倾斜静态小包（≥6 姿态），建立 CSV bag,start_s,end_s；无需量高度，用 python3 tools/check_tof_mount.py manifest.csv --out /tmp/tof_mount.yaml 自动比较四种光轴自转与重力法线、拟合旋转，若能尺测 ToF 相对 cam2 光心偏移则追加 --offset-imu-mm DX DY DZ（IMU 轴）。输出仍是 observe/unconfirmed。完整实物标定仍推荐下方方法。操作和验收见 [P28-C](reviews/P28C_20261228.md)。


驱动：[RM_flying_robot_control/src/tofsense_m_driver](https://github.com/Spaaaace-yyj/RM_flying_robot_control/tree/main/src/tofsense_m_driver)。订阅其 `/tofsense_m/depth_image`（sensor_msgs/Image，32FC1，米，4×4/8×8，invalid=NaN）；原始 `/tofsense_m/frame` 保留 zone status/strength 及 system_time_ms，便于后续评估。驱动 header 是接收时刻而非已标定曝光时刻。Nooploop 官方 TOFSense-M 手册给出 H/V 45°、对角 65°、4×4/8×8；未明确 dis 是径向还是轴向。参考同类 ST VL53L5CX 的垂直距离定义和用户实测，默认 axial，非厂商确证。务必实物检查。

## 第一步：核对距离和像素几何
在拆桨、整机静置条件将传感器朝向平整漫反射板，板宽覆盖整个 FoV，测窗口至平面垂距（如 0.5/1/1.5m）。各录 3–5 秒。正对平面时 axial 模型各格近相同，而 radial 模型角落比中心显著更远（8×8 名义 FoV 下，1m 时角落约 1.12m）。另取正负俯仰/横滚的倾斜平面，用平面残差比较两模型；检查像素顺序及翻转。光学窗、防护罩、多径、反射率、测距偏差也影响结果，不能只用单帧。

名义 pinhole: f=N/(2 tan(45°/2)), c=(N-1)/2（8×8 f≈9.657,c=3.5；4×4 f≈4.828,c=1.5）。轴向点为 d*[x,y,1]；斜距点为 d*[x,y,1]/norm。实际可覆盖 `tof.K: [fx,fy,cx,cy]`、`tof.K_size: 8`（或 4），及 `tof.flip_u/v`、`tof.transpose`；检查边缘 zone 的有效中心，名义模型并不是已标定内参。必要时多距离拟合统一 `tof.range_scale`、`tof.range_offset_m`，再拟合方向与外参。保守量测噪声不能取单次平面 RMS 除以 sqrt(64)。

## 第二步：粗外参与坐标约定
`T_imu_tof` 是行优先的 4×4 SE(3)，p_I=R_I_T p_T+t_I_T，旋转 SO(3)，平移米，自 ToF 光学坐标（u 向右、v 向下、z 向光轴前方）到实际 IMU 坐标（按现有 Kalibr IMU 轴，若为 FLU 则 x 前、y 左、z 上）。用 CAD 或尺测 IMU 感测原点到 ToF 光学中心，三轴各带正负号；记下阵列朝向（哪条边/行朝机头）。不可用机体 geometric center 替代 IMU 原点。粗外参可作为标定初值，或拆桨低动态验证；不自动当成精标。旋转误差会随高度放大并污染姿态/高度；外参方向、像素行列方向验证通过才可启用融合。不要复制虚构的单位阵。

## 第三步：不需要纹理/标定板的多姿态地面平面标定
固定同一平地，拆桨，保持全部/大部分 ToF zone 看地面；使用支架，至少六个静止姿态，建议 8–12 个，含水平、正负 roll、正负 pitch、组合倾角 20–30°。每姿态静置 3–5 秒，量出实际 IMU 原点到地平面的垂直距离 h_I（推荐尺/CAD+支架）。同一包内可包含所有姿态，也可每姿态单独录。只水平放置无法求全六自由度；未量 h_I 时不能识别完整平移。
用 ToF 拟合朝向地面法线 n_T 及正距 d_T，静止加速度反向归一化得到 IMU 下向 n_I。解 n_I=R_I_T n_T（Wahba/SVD），n_I^T t_I_T=h_I-d_T（最小二乘）。两个独立倾角方向保证可观性；条件数/法线角误差/距离误差与保留姿态交叉验证。只以静止重力的方向进行标定，IMU 加计 bias 未校正会影响角精度；标定与测距模型、像素顺序误差耦合，先完成第一步。

启动 P28-B observe（不融合，原生视觉/IMU 可以不初始化），参见 [启动](reviews/P28B_20261228.md)。启动实际 ToF/IMU 驱动并录：
```bash
ros2 bag record -s sqlite3 -o tof_calibration \
  /px4/imu /tofsense_m/depth_image /tofsense_m/frame /raviro/tof_plane
```
为每段稳定时间写 manifest CSV（示例数字不是你的实测值；时间相对于该 bag 第一条 IMU header 秒，m 是实际测量）：
```csv
bag,start_s,end_s,imu_height_m
tof_calibration,1,4,0.32
tof_calibration,8,11,0.35
```
至少 6 行不同姿态。使用 Python3 + numpy：
```bash
python3 tools/calibrate_tof_planes.py /path/to/manifest.csv
```
支持 SQLite3 ROS2 bags（4/8 模型的 observe 输出及 /px4/imu），不是 MCAP；输出 T_imu_tof、条件数、法线 RMS、距离 RMS。拟合 <3°、<2.5cm 是预筛值而非精度保证；使用保留的姿态实测检查。未通过则查距离模型、行列、轴、测量高度。若没有精确 h_I，先提供量测粗平移并用多姿态法线拟合旋转；不要假造高度。默认工具拒绝欠约束数据。额外独立检查接收时钟、时间戳；动态校准时另测 ToF 固定延迟（timestamp_offset_sec），静态无法识别它。

## 第四步：融合
复制 config/p28b_tof_observe.yaml 为本地配置，填已核实的实际 16 个数，设置 `tof.extrinsic_confirmed: true` 与 `tof.mode: fuse`。初期仅拆桨静态/低动态录包、保留原始 ToF/图像/IMU；off/observe/fuse 同包对照。ToF 平面是局部未知高程，不固定世界 Z、不直接约束全局 XY/yaw。非平地、遮挡、地面跳变、IMU 快速运动或视觉后端缺事件时会拒绝/退役；不是飞控高度计的替代。未完成真实几何、延迟、原生构建和稳定性验收前不开启闭环飞行。
