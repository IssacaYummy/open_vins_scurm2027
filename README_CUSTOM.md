# OpenVINS Custom Guide (`my-openvins`)

本分支 `my-openvins` 基于官方 `rpng/open_vins` `master`（基线提交 `6948812`），面向 **RealSense D430（双目红外 848×480 @ 30 Hz）+ PX4 200 Hz IMU** 机载实飞（Ubuntu 22.04 + ROS 2 Humble，笔记本与 Orange Pi 双端部署）进行定制与优化。

> 详细的静止初始化排查与回放实测数据见 [config/rs_d430/STATIC_INITIALIZATION.md](config/rs_d430/STATIC_INITIALIZATION.md)。

---

## 1. 自定义修改记录（按时间顺序）

1. **`fix(ov_msckf): enable ZUPT static initialization and optional visualization publishing`**（`2026-11-10`）
   - `ov_msckf/src/core/VioManager.{h,cpp}`：静止 ZUPT 成功更新后同步更新 `timelastupdate`，使无人机地面静止完成初始化后即可持续输出里程计供 PX4 EKF2 融合。
   - `ov_msckf/src/run_subscribe_msckf.cpp`：调整参数读取顺序，允许 YAML 中的 `multi_threading_subs: false` 生效，串行处理状态更新。
   - `ov_msckf/launch/subscribe.launch.py` & `ov_msckf/src/ros/ROS2Visualizer.cpp`：新增 `publish_visualization` 参数（默认跟随 `rviz_enable=false`），机载飞行默认关闭高带宽 `RELIABLE` 图像/点云/路径发布以消除 Wi-Fi 阻塞，同时保持 IMU 频率 `odomimu` 与 TF 正常输出。

2. **`fix(ov_msckf): enlarge ROS 2 IMU subscriber queue to prevent 200 Hz drops`**（`2026-11-10`）
   - `ov_msckf/src/ros/ROS2Visualizer.cpp`：将 IMU 订阅队列深度由默认 5 帧提升至 `keep_last(100)`，解决串行视觉更新期间 200 Hz IMU 样本丢弃与下游桥接降频问题。

3. **`feat(config): add rs_d430 configuration and static initialization guide`**（`2026-11-10`）
   - `config/rs_d430/`：新增 D430 + PX4 IMU 机载轻量化配置（`track_frequency: 16.0`、`max_clones: 8`、`max_slam: 30`、`num_pts: 160`、开启启动期 ZUPT 及抗振动放宽 IMU 噪声参数）。

4. **`chore(config): update rs_d430 camera-IMU extrinsics from recalibration`**（`2026-11-24`）
   - `config/rs_d430/kalibr_imucam_chain.yaml`：更新主力测试机重标定后的 `T_cam_imu` 与 `timeshift_cam_imu`。

---

## 2. 依赖与新电脑编译指南

### 2.1 运行环境与依赖
- **系统与框架**：Ubuntu 22.04（x86_64 笔记本 / arm64 Orange Pi），ROS 2 Humble。
- **核心库**：Eigen3、OpenCV、Boost、Ceres Solver（本机实测版本 **`2.1.0`**；源码基线 `676042f` 亦兼容 Ceres 2.2+ Manifold 接口）。

### 2.2 新电脑克隆与编译

```bash
mkdir -p ~/vio_ws/src
cd ~/vio_ws/src
git clone -b my-openvins <你的open_vins Fork URL> open_vins

source /opt/ros/humble/setup.bash
cd ~/vio_ws
# 首次全量编译（Orange Pi 务必保留 --parallel-workers 1 与 -j2，防止内存溢出）
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1
```

仅修改 `ov_msckf` 后的增量重编：

```bash
source /opt/ros/humble/setup.bash
cd ~/vio_ws
MAKEFLAGS=-j2 colcon build --packages-select ov_msckf --symlink-install --parallel-workers 1
```

### 2.3 启动命令

```bash
source /opt/ros/humble/setup.bash
source ~/vio_ws/install/setup.bash

# 机载实飞默认启动（仅发布里程计与 TF，关闭高带宽可视化话题）
ros2 launch ov_msckf subscribe.launch.py config:=rs_d430

# 本地离线回放或调试时按需开启 RViz 可视化话题
ros2 launch ov_msckf subscribe.launch.py config:=rs_d430 publish_visualization:=true
```

---

## 3. 多机身配置规范与双端 Git 同步

### 3.1 多机身标定配置组织
- 当前主力测试验证机配置位于 `config/rs_d430/`。
- 后续为其他机身（如 132mm 轻量化样机 A、100mm 紧凑样机 B）完成 Kalibr 标定时，**不要覆盖 `config/rs_d430/`**，请复制新建独立目录（例如 `config/rs_d430_proto_a/`、`config/rs_d430_proto_b/`），启动时通过 `config:=rs_d430_proto_a` 切换。
- 禁止提交 `.bak` 备份文件（已在 `.gitignore` 中忽略），每次重标定直接通过独立的 `chore(config): ...` 提交保留历史版本。

### 3.2 Fork 双远程与笔记本 ↔ Orange Pi 同步

```bash
# 1. 绑定个人 Fork（upstream 已指向官方 rpng/open_vins）
git remote add origin <你的open_vins Fork URL>
git push -u origin my-openvins

# 2. Orange Pi 端（/home/orangepi/openvins_ws/src/open_vins）首次对齐个人 Fork：
git remote rename origin upstream
git remote add origin <你的open_vins Fork URL>
git fetch origin
git checkout -B my-openvins origin/my-openvins
```

日常开发节奏：
- 笔记本改代码并验证 → `git commit && git push origin my-openvins` → Orange Pi 执行 `git pull --rebase origin my-openvins` 并重新编译；
- 现场在 Orange Pi 上微调 YAML 参数并实飞验证后 → 直接在 Orange Pi 上 `git commit && git push origin my-openvins` → 回笔记本 `git pull --rebase`。
