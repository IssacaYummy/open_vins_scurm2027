# D430 + PX4 IMU 静止初始化

2026-11-10，在本地和 Orange Pi 的 `static_init` 分支修复。目标是在无人机保持静止时完成初始化并持续发布真实估计的里程计，供 PX4 在起飞前建立本地位置。

问题在 `ov_msckf/src/core/VioManager.cpp`：`initialized()` 要求 `is_initialized_vio && timelastupdate != -1`，而原来的 `timelastupdate` 仅在常规视觉更新路径末尾赋值。静止时 ZUPT 成功后直接返回，不积累视觉更新所需的克隆状态，也不设置该时间戳。于是内部初始化成功、ZUPT 正常更新，ROS 发布端仍认为系统未就绪。运动使系统走完常规更新路径后，里程计才出现。

修复让真实相机与模拟特征两条路径在成功完成 ZUPT、清理 IMU 缓冲和失效传播缓存后更新 `timelastupdate`。初始化前仍不发布，失败的 ZUPT 不标记就绪；恢复运动时保留就绪状态，正常切回视觉惯性更新。没有伪造零位姿，也没有绕过初始化与协方差估计。

实机对照还确认了可视化传输造成的阻塞：本地 RViz 以 RELIABLE 方式订阅原始 `trackhist` 图像和持续增长的 `pathimu`，远程里程计一度只有约 16 Hz。仅取消图像传输恢复到约 197 Hz，但轨迹持续增长后仍会降速；同时取消两者后恢复到约 200 Hz，桥接约 28.6 Hz。

`subscribe.launch.py` 新增 `publish_visualization`，默认跟随 `rviz_enable`（默认 `false`）。机载默认启动保留 `odomimu` 和 TF，关闭图像、路径、点云、回环等可视化发布；离线查看或有充足链路带宽时可显式开启。总状态文件保存仍保留。对照中曾观察到一条非有限里程计被桥接拒收，源码同时存在异步更新与快速传播并发访问状态的路径；D430 配置现设为 `multi_threading_subs: false`，且启动程序不再强制覆盖配置，实现串行状态处理。

配置保持静止初始化与启动阶段 ZUPT：

```yaml
try_zupt: true
zupt_chi2_multipler: 0
zupt_max_velocity: 0.1
zupt_noise_multiplier: 10
zupt_max_disparity: 0.5
zupt_only_at_beginning: true
init_window_time: 1.0
init_imu_thresh: 1.5
init_max_disparity: 10.0
init_dyn_use: true
multi_threading_subs: false
```

启用 ZUPT 时，已有初始化代码自动设置 `wait_for_jerk=false`。`init_dyn_use=true` 是运动初始化的后备选项，不会阻止静止初始化。正的 `zupt_chi2_multipler` 会启用 IMU 判定后备分支，源码逻辑并不是“视觉和 IMU 必须同时通过”。远程原配置的这条注释不准确，且三个 ZUPT 参数与本地不同；现已对齐本地配置。

运动期间也需要给 IMU 回调留出计算时间。2026-11-10 的飞行数据 `raw_data_1110_0914` 和 `log_62_UnknownDate.ulg` 显示原始 IMU 约 202 Hz、双目约 30 Hz，但视觉里程计日志仅约 12.65 Hz。香橙派回放复现了串行视觉更新超过默认五帧 IMU 缓冲时长、样本被丢弃和桥接输出降低的问题。

当前 ROS2 IMU 订阅保留 100 帧；D430 配置处理约 15 Hz 的双目更新（`track_frequency: 16.0` 用于选取交替的 30 Hz 图像），并使用 `max_clones: 8`、`max_slam: 30`、`max_msckf_in_update: 25`、`num_pts: 160`。IMU 传播保持输入采样率，桥接仍限频 30 Hz。降低视觉更新频率和状态规模以给机载处理器留出余量，不应把静止输出正常等同于飞行负载正常。

修复后已在本地和香橙派回放完整约 180 秒原始数据：桥接均约 28.91 Hz，香橙派有效运动窗口的五秒统计约 28.6–29.2 Hz，无非有限值、时间倒退和里程计重置。香橙派观测到最长约 185 ms 接收间隔，里程计相对最新 IMU 的滞后 P95 约 30 ms；仍存在调度抖动。此验证覆盖回放数据流，未进行新的实飞验证。临时验证脚本与中间数据已清理。

本地笔记本编译与启动：

```bash
source /opt/ros/humble/setup.bash
cd /home/yummy/UAV_NAV/vio_ws
MAKEFLAGS=-j2 colcon build --packages-select ov_msckf --symlink-install --parallel-workers 1 --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch ov_msckf subscribe.launch.py config:=rs_d430
# 离线回放或调试时按需启用可视化：
# ros2 launch ov_msckf subscribe.launch.py config:=rs_d430 publish_visualization:=true
```

远程 Orange Pi 编译：

```bash
source /opt/ros/humble/setup.bash
cd /home/orangepi/openvins_ws
MAKEFLAGS=-j2 colcon build --packages-select ov_msckf --symlink-install --parallel-workers 1 --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

切换分支后需要重新编译并重启 OpenVINS，单独切换源码不会替换已经运行的程序。本次远程原运行库的编译时间为 11 月 7 日，早于 11 月 10 日切分支后的源码。

相机必须有可跟踪纹理，IMU 与双目时间戳必须匹配。启动后需要采集初始化窗口，ROS2 发布端还保留已有的一秒初始化时间保护，因此不是上电瞬间就有输出。起飞依据应是 PX4 的 `xy_valid/z_valid` 与相关速度有效标志、实际 EV 融合状态和正常预飞检查。Offboard 位置控制还需要控制端按 PX4 要求持续提供控制心跳及目标点。

参考：[OpenVINS 静止初始化](https://docs.openvins.com/classov__init_1_1StaticInitializer.html)、[PX4 v1.16 外部视觉定位](https://docs.px4.io/v1.16/en/ros/external_position_estimation)、[PX4 v1.16 Offboard](https://docs.px4.io/v1.16/en/flight_modes/offboard)。
