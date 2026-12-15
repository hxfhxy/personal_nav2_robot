# personal_nav2_robot

用于学习 Nav2 的差速小车仿真，环境是 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。

当前已打通 **三维雷达 → GICP 里程计 → 在线 SLAM / AMCL 定位 → Nav2（自研 A* / QP+B样条 / Hybrid LTV-MPC & DWA）→ 底盘 + 实时三维点云建图** 全链路。当前配置使用本地 AWS 书店，启用在线 SLAM、3D 点云建图和巡逻行人。没有安装书店资源时，可以在 `config/launch.json` 中切换到仓库自带的直角迷宫或 TurtleBot3 房子。

## 编译与启动

```bash
source /opt/ros/humble/setup.bash
# 进入克隆后的仓库根目录
colcon build --symlink-install
./run.sh
```

依赖安装：

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3-gazebo
```

GICP 的 small_gicp v1.0.0 在第一次编译时由 CMake FetchContent 下载。前端默认采用 Release 优化构建，让配准跟上 10 Hz 雷达。改 C++ 后重新编译。使用 `--symlink-install` 时，编辑已有的 YAML、launch、URDF 或 RViz 配置后重新启动即可生效。

日常只需编辑根目录的 [config/launch.json](config/launch.json)，再运行 `./run.sh`。脚本加载 ROS 2 Humble 和已编译的工作区，每次启动都读取根目录配置；每项可填的值和生效条件已用 `//` 注释直接写在 `config/launch.json` 中。常用组合如下。

- `"mode": "navigation"`、`"slam": true`、`"mapping_3d": true` **默认组合**：无需预建图，由 `slam_toolbox` 边走边建二维 `/map`，同时实时累积三维点云地图 `/mapping/map`，RViz 默认打开 3D Orbit 视角，可直接点未知区域或当前地图外的远距离 **Nav2 Goal**。
- `"mode": "navigation"`、`"slam": false`、`"mapping_3d": true` 使用预制二维地图 + AMCL 定位导航，同时建三维点云地图。
- `"mode": "navigation"`、`"slam": false`、`"mapping_3d": false` 纯预制二维地图导航。
- `"mode": "mapping_3d"` 启动 Gazebo、GICP 和三维建图（适合手动控车建图）。
- `"mode": "simulation"` 单独启动仿真，使用 `simulation_odom_source` 和 `simulation_rviz`。`"mode": "display"` 在 RViz 中查看车体。
- `"mode": "view_map"` 从 `view_map_file` 加载保存的三维地图。

`world`、`map`、`mapping_directory` 和三个 `*_params_file` 字段可留空使用默认值。相对路径以根目录的 `config/` 为基准，也可以填写绝对路径或以 `~` 开头的路径。JSON 中布尔值写作 `true` 或 `false`。Nav2、GICP 和建图节点的算法参数各有对应包内的 YAML，可通过以上文件字段选择自定义 YAML。

同一时间只运行一套 Gazebo。启动后等地图、激光和 Nav2 就绪，在 RViz 顶部使用 **Nav2 Goal** 指定位置和朝向。需要修正定位初值时使用 **2D Pose Estimate**。默认初始位姿按场景出生点设置，只在初始化时使用，导航过程不使用真值纠正 GICP。

仿真默认使用 JSON 中的 `"local_only": true`，只接收本机 ROS 数据，避免局域网其他仿真的 /clock、/map、TF 和模型描述串入。新开终端发送目标或读取话题时也先 source install/setup.bash 并执行 export ROS_LOCALHOST_ONLY=1。需要连接远程 ROS 节点时，把 `local_only` 设为 `false`。同机运行其他 ROS 项目时，可在相关终端统一设置独立的 ROS_DOMAIN_ID。

无窗口且无 GPU / 显示服务时，在 JSON 中关闭 `gui` 和 `rviz`，并把 `lidar_type` 改为 `"ray"`。单独仿真的 RViz 由 `simulation_rviz` 控制。

命令行下发目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -1.0}, orientation: {w: 1.0}}}}"
```

## 当前链路

- Gazebo 的同一颗雷达同时输出三维点云 /points 和中心线二维 /scan。/points 用于 GICP 和代价地图，/scan 用于 AMCL 或 slam_toolbox。
- GICP 从 URDF 的静态 TF 读取雷达到底盘的外参，发布底盘 /odom 和 odom → base_footprint；包含平面位姿和底盘坐标系下的速度。/odom 的原点是第一帧的底盘位置。
- AMCL（已知地图）或 `slam_toolbox`（在线 SLAM，当前默认）结合 `/scan` 与里程计，发布 `map → odom`。正常导航不发布固定的 `map → odom`。
- 行为树依次调用全局规划、路径平滑和路径跟踪，并执行重规划、清图、旋转、等待、后退等恢复行为。
- 控制器输出 `/cmd_vel_nav`，官方 `velocity_smoother` 输出 `/cmd_vel`，Gazebo 差速插件执行。

导航使用的 TF 链是 `map → odom → base_footprint → base_link → laser_link`。`map → odom` 由 `slam_toolbox` 或 AMCL 提供；`odom → base_footprint` 由选定的里程计提供，两者职责不同。

三维雷达为 16 线、水平 720 点、10 Hz、垂直 ±15°、量程 0.30–12 m。Gazebo 的 LaserScan 输出取中心垂直线；16 线均匀采样时中心线接近水平。车体约 0.40 × 0.30 × 0.15 m，轮半径 0.06 m。代价地图通过高度阈值排除地面点。车体中心在轮轴后方 0.08 m，车尾达到 x=-0.28 m；导航足迹向后覆盖到 -0.29 m，并配合自车包围盒清除车尾自身的雷达回波。

## 一次替换一个模块

行为树中的实例名是 GridBased、SmoothPath 和 FollowPath。`launch.json` 选择它们对应的插件类。默认组合是 `astar`、`qp`、`mpc`，可以逐项切换做对照。`"dynamic_obstacles": true` 只在 AWS 书店生成带碰撞体的巡逻行人。

- `planner` 可选 `astar`（含目标导向前沿搜索与同伦路径滞回防抖）或 `navfn`。
- `smoother` 可选 `qp` 或 `simple`。
- `controller` 可选 `mpc`（自写 Frenet LTV-MPC + 主动局部避障，发布 `/mpc/predicted_trajectory`）、`dwa` 或 `dwb`。

自写 `MyMPCController` / `MyDWAController` 每周期把 map 下的路径变换到自研时空体素层 `my_nav2_costmap/TemporalVoxelLayer`（odom 坐标系），基于球面深度图可见性在保留静态悬空桌面的同时实时清除移动行人拖尾残影，再进行曲率前瞻速度规划、主动侧绕避障与整车足迹安全校验。

`my_nav2_costmap/dynamic_point_filter` 在源头把 `/points` 拆成 `/static_points`、`/dynamic_points`、`/static_scan` 和 `/dynamic_clusters`：静态点进入静态体素层，动态点进入衰减更快的动态体素层，并按动态簇速度做 0.65 s 恒速预测；GICP 前端在写关键帧和建图点云时也会剔除动态簇，避免移动行人等动态障碍物进入全局地图。

## 关键帧与局部子地图前端

JSON 的 `frontend_mode` 默认为 `scan_to_submap`，即关键帧局部子地图配准。改为 `scan_to_scan` 可对照帧间里程计。只验证前端和手动控车时，把 `mode` 设为 `simulation`、`simulation_odom_source` 设为 `gicp`，需要观察车体时打开 `simulation_rviz`。

点云在底盘系过滤自车回波并保留地面点（`min_registration_height: -0.10`，利用平面协方差约束 6-DoF 垂向自由度），再按 0.10 m 体素降采样。第一帧建立关键帧；相对最后一个关键帧移动至少 0.4 m，或转动至少 0.25 rad，就增加关键帧。关键帧保留完整三维雷达位姿和该帧点云，统一变换到初始雷达坐标系；每次从当前位置附近挑选关键帧，合并并降采样成局部子地图。当前点云配准到这张子地图，直接得到绝对局部位姿。历史仅由成功接受的点云更新，配准失败、跳变或时间戳异常的帧不进入关键帧。

子地图模式从上一次配准成功的位姿出发，在帧间隔连续且不超过 0.5 s 时使用有界恒速预测。子地图未变化时复用目标点云、KD 树和协方差。默认最多保留 60 个关键帧，选用 8 m 内最近的 10 个组成子地图，子地图体素为 0.12 m。半径内没有关键帧时使用最近的一帧尝试配准，旧关键帧按时间淘汰。

在 `config/launch.json` 设置 `"use_imu": true` 后运行 `./run.sh`，Gazebo 会在 `/imu` 发布 200 Hz 的 IMU 数据。两种 GICP 模式都按点云时间戳积分上次成功配准以来的角速度，利用静态 TF 转到底盘系，补偿雷达安装偏移后给出旋转初值。平地模式只用绕底盘 Z 轴的角速度。最终位姿由 GICP 配准确定，平移预测沿用原有逻辑。启动日志出现 `Using IMU angular velocity for GICP rotation prediction` 表示前端已用上 IMU。

设为 `false` 或使用缺少此字段的旧配置时，前端使用纯雷达预测。开启后，若缺少覆盖当前时间段的有效样本、采样中断超过 20 ms 或预测转角越界，该帧也会回退到纯雷达预测。仿真真值里程计模式只发布传感器数据，不运行 GICP。

前端节点参数位于 `src/my_nav2_frontend/config/frontend_params.yaml`。可以在 JSON 的 `frontend_params_file` 指定自定义 YAML。启动时，JSON 的 `frontend_mode` 决定节点的 `alignment_mode`。

两个调试话题已经加进默认 RViz 配置：

- **Frontend Submap**：`/frontend/local_submap`，PointCloud2，实际参与配准的局部目标点云，已经补偿初始雷达外参，位于 `odom` 系。
- **Frontend Keyframes**：`/frontend/keyframes`，Path，当前保留的关键帧底盘位姿，位于 `odom` 系，带原始时间戳。

两项订阅的 Durability 都是 Transient Local，后开 RViz 也能收到当前数据。单看局部地图时把 RViz 的 Fixed Frame 设为 `odom`。在正常导航的 `map` 固定系中，RViz 会通过 TF 把点云和关键帧变换过来。导航使用平面 `/odom`，关键帧和配准内部保留三维位姿。单独运行前端节点并将其 `publish_navigation_odom` 设为 `false` 时，调试话题使用原始 `lidar_odom` 系和雷达位姿。

这是有界的局部里程计地图。全局点云积累和保存由下面的独立三维建图模块提供。当前 IMU 用于旋转预测，三维前端尚未加入加速度积分、零偏估计和逐点运动去畸变。三维建图尚未加入回环检测和位姿图优化。导航中的全局定位由在线 SLAM 或已知地图下的 AMCL 提供。

## 三维点云建图（第一阶段）

在根目录 `config/launch.json` 中把 `mode` 设为 `mapping_3d`，然后运行 `./run.sh`。RViz 固定在 `odom`，显示 `/mapping/map` 累积点云和 `/mapping/trajectory` 关键帧雷达轨迹。手动控制车运动即可积累地图。

边导航边建图时，把 `mode` 设为 `navigation`，打开 `mapping_3d`。建图节点发布自己的点云和轨迹，二维地图和定位由导航链路提供；启动器会自动把 `/mapping/map`、`/mapping/trajectory`、`/dynamic_points` 和 `/dynamic_markers` 注入导航 RViz，并同步深炭灰蓝背景与 1 px 精细点云风格（默认隐藏原始 `/points`、网格与代价地图叠加层，按需可在 Displays 面板重新勾选）。启用三维建图要求里程计选 `gicp`、`frontend_mode` 选 `scan_to_submap`，冲突组合会在启动前报错。

建图输入 `/frontend/mapping_keyframe` 将点云、完整三维雷达位姿、编号和采集时间放在同一条消息中。建图点云去掉自车、动态簇和非有限点，**保留地面**，按 0.1 m 降采样；前端配准同样保留地面点（`min_registration_height: -0.10`）以维持 6-DoF 配准满秩，并默认开启 `planar_motion_constraint` 投影输出平面里程计。消息位姿为 `T_odom_lidar`，包含外参杆臂和 z / roll / pitch，建图不会使用平面 `/odom` 代替它。

全局地图按 0.1 m 体素累计质心，默认最多 200 万体素，并默认开启 `remove_dynamic_voxels` 基于后续关键帧可见性自动清理移动行人 3D 残影；关键帧点云逐帧落盘，内存保留体素和关键帧位姿 / 文件索引。局部前端仍最多保留 60 帧，早期全局关键帧不会被一起淘汰。收到跳号或前端重启造成的编号冲突时，建图暂停并报错，避免悄悄混入不完整或不同原点的数据；已有地图仍可保存。

`mapping_params.yaml` 的 `min_voxel_points: 2` 只发布累计点数至少为 2 的体素，过滤单点毛刺；关键帧不足 2 帧时仍全量显示，不会出现首帧空白。RViz 的 `Global 3D Map`（`mapping_3d`、`view_map` 与 `navigation + mapping_3d` 模式一致）使用 1 px 点、0.6 透明度和适配室内高度的固定 -0.2~2.6 m Invert Rainbow 色带，估计轨迹为 0.06 m 白色细线，背景为深炭灰蓝，默认保持 3D Orbit 视角。

`launch.json` 的 `mapping_directory` 可指定一个**尚不存在**的长期归档目录，例如 `~/nav2_maps/session_01`。

默认创建独立的 `/tmp/my_nav2_mapping_*` 临时会话，实际路径会打印在日志中。临时会话结束前应将快照保存到长期目录。重新启动建图时使用新目录；已有会话不会被覆盖。

保存快照（新开终端也需要 source 工作区，并设置同样的 ROS_DOMAIN_ID 和 `ROS_LOCALHOST_ONLY=1`）：

```bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile '{}'
```

快照包含 `map.pcd`、`metadata.yaml` 和 `keyframes/<编号>/{cloud.pcd,pose.yaml}`。点云为 binary_compressed PCD；元数据记录坐标系和体素尺寸，每个关键帧保留传感器坐标系、采集时间和完整位姿，供后续回环 / 后端重建地图使用。保存先取得一致快照，再在独立回调组完成压缩和复制，期间继续融合后续关键帧。使用临时目录，写完才发布完整快照；目标已存在则返回失败，不覆盖已有地图。空请求 `{}` 会保存到本次会话的 `snapshots/map_<帧数>`。

结束仿真后，在根目录 `config/launch.json` 把 `mode` 设为 `view_map`，将保存服务返回的快照目录填到 `view_map_file`，再运行 `./run.sh` 离线查看。

也支持把 `view_map_file` 指向单独的 `map.pcd`，此时用 `view_map_frame` 指定坐标系。快照目录会自动读取原坐标系。运行中的节点可用 `/mapping/load_map`（同一 MapFile 服务类型）加载。失败时保留当前地图，成功后进入查看模式，停止接收新关键帧。加载用于查看已有点云。

建图节点参数位于 `src/my_nav2_mapping/config/mapping_params.yaml`，可以在 `launch.json` 的 `mapping_params_file` 指定自定义 YAML。归档目录以 JSON 的 `mapping_directory` 为准。点云跟随 GICP 里程计积累，长路线可能出现漂移和重影，后续可通过回环和后端优化来修正。

## 真值对照模式

/ground_truth 始终保留用于评估，GICP 不从它读取运动初值或纠正估计。/wheel_odom 是差速插件的原始输出，也不直接驱动默认导航。

需要复现已知地图和理想位姿下的导航时，在 JSON 选择 `mode` 为 `navigation`，关闭 `slam` 和 `mapping_3d`，把 `odom_source` 和 `localization` 都设为 `ground_truth`。

这个模式由 ground_truth_tf.py 发布 /odom 和 odom → base_footprint，map → odom 为单位变换。也可以把 `localization` 设为 `amcl`，对照使用真值里程计时的 AMCL 表现。选择真值定位时要求同时选择真值里程计。

## 场景和地图

可在 [config/launch.json](config/launch.json) 中切换场景。AWS 书店使用本地 `~/.gazebo/aws-robomaker-bookstore-world` 下的资源。

| 场景 | `world` | `map`（`slam: false` 时） | 推荐出生点 `(x, y, z)` | 特点 |
| --- | --- | --- | --- | --- |
| **高难度直角迷宫** | `worlds/sharp_maze.world` | `worlds/sharp_maze.yaml` | `(-4.5, -4.5, 0.01)` | 10m×10m 窄通道（0.88m 净宽）多 90° 盲弯，专测规划、防误回环与窄弯 DWA |
| **TurtleBot3 房子** | `""`（留空） | `""`（留空） | `(-2.0, -0.8, 0.01)` | 多房间户型，依赖 `ros-humble-turtlebot3-gazebo` |

启动器会自动探测外部 `.world` 上级目录中的 `models/` 并同时注入 `GAZEBO_MODEL_PATH` 与 `GAZEBO_RESOURCE_PATH`，后续接入自定义外部 Gazebo 场景也无需手配环境变量。自定义地图坐标原点不同时，可在 RViz 使用 **2D Pose Estimate** 修正初始位姿。

地图、BT 和运行参数会复制到独立的 `/tmp/my_nav2_robot_*` 目录，避免 Humble 的参数重写处理中文路径时出错。

## 二维建图与在线 SLAM 导航

在 JSON 选择 `"mode": "navigation"` 并打开 `"slam": true`（当前默认）。启动器会先拉起 `slam_toolbox` 发布初始 `/map` 与 `map → odom`，2 秒后再激活 Nav2；配合 `MyAStarPlanner` 的目标导向前沿搜索与 `slam_toolbox` 的 `HuberLoss` 防误回环配置，可直接向未知区或当前地图外下发 **Nav2 Goal** 边探索边建图。

保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/my_nav2_map
```

退出建图后将 JSON 的 `slam` 设为 `false`，在 `map` 中填写 `/tmp/my_nav2_map.yaml`。重新启动并根据保存地图的坐标系设置初始位姿。

## 包与实现

- `my_nav2_robot`：URDF、默认地图、launch、Nav2 参数、行为树、RViz。外部世界模型路径由启动器自动注入。
- `my_nav2_frontend`：在底盘坐标系过滤自车回波并保留地面点（`min_registration_height: -0.10` 以维持 6-DoF 配准满秩），再做 PCL VoxelGrid（0.10 m）和 small_gicp 帧到局部子地图配准，带时间相关跳变门控与平面运动投影，可显式切回帧间模式。订阅队列只保留最新一帧，避免积压旧位姿。`/lidar_odom` 保留雷达原始三维位姿；`/odom` 是外参补偿和平面投影后的底盘里程计。失败帧不更新位姿和关键帧、不发布新导航位姿。开启三维建图时另行输出保留地面且剔除动态簇的关键帧。
- `my_nav2_costmap`：包含源头动静分离节点 `dynamic_point_filter`（`StaticDynamicFilter`，基于 Dynablox 腐蚀自由空间一致性与多帧速度跟踪拆分 `/static_points`、`/dynamic_points`、`/static_scan`、`/dynamic_clusters`）以及 Nav2 时空体素代价地图层插件 `TemporalVoxelLayer`（静态层 `min_obstacle_height: 0.25 m`，动态层 `min_obstacle_height: 0.05 m` 并做 0.65 s 恒速预测，两层 `obstacle_min_range` 均为 `0.30 m`）。
- `my_nav2_interfaces`：前端与建图之间的 `MappingKeyframe` 消息，以及保存 / 加载地图的 `MapFile` 服务。
- `my_nav2_mapping`：独立全局体素点云、在线可见性动态体素清理、孤立飞点过滤（`min_voxel_points`）、三维关键帧归档、不可变 PCD 快照与离线查看；不接管导航 TF。
- `my_nav2_planner`：八邻域 A*，octile 启发函数，禁止斜穿墙角，支持起点贴墙容差只读脱困（不改写共享代价地图）；在线 SLAM 模式下若目标位于当前地图之外或暂时断开的未知区，自动切换目标导向可达前沿搜索（`searchAstarToFrontier`）并附加防提前到位虚拟尾点。
- `my_nav2_smoother`：以原路径点为变量，固定首尾，对参考偏差和二阶差分建立五对角二次规划，使用 $O(N)$ 带状 Cholesky 求解控制点并以 $O(1)$ 迭代 de Boor 评估三次 B 样条；曲线碰撞或超时时回退，支持任意窄间距重采样。
- `my_nav2_controller`：提供两套自研局部控制器插件。默认的 `MyMPCController` 采用 Frenet LTV-MPC（ADMM 求解，12 步预测时域）+ 曲率前瞻速度规划 + 主动局部侧绕避障，并发布 `/mpc/predicted_trajectory`；可切换对照的 `MyDWAController` 采样 `(vx, wz)`、预测 `0.8 s` 轨迹并逐点检查整车轮廓（含终点及原地转向扫掠），按路径距离、前向弧长剩余距离、前瞻朝向偏差、速度与近障代价加权打分，受阻时触发带碰撞检查的脱困搜索（`escapeTwist`），彻底卡死时交由 Nav2 行为树恢复。

GICP 默认使用关键帧局部子地图。在线建图时由 `slam_toolbox` 负责 `map → odom`（启用 `HuberLoss` 鲁棒核抑制重复走廊误回环），已知地图时由 AMCL 负责 `map → odom`。

## 验证

全量单元测试与节点回归覆盖 6 个包，可在不启动 Gazebo 的情况下运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select my_nav2_planner my_nav2_smoother my_nav2_controller my_nav2_costmap my_nav2_frontend my_nav2_mapping --event-handlers console_direct+
colcon test-result --verbose
```

覆盖 A* 避障/只读脱困/越界前沿搜索、QP 带状求解/细粒度重采样/碰撞回退、MPC 跟踪/侧绕与 DWA 轮廓避障/脱困/限速、时空体素层可见性清理与动静分离、陀螺仪分段积分与缺测回退、GICP 两种前端配准与跳变拒绝回归，以及三维建图体素融合、孤立飞点过滤与快照往返测试。
