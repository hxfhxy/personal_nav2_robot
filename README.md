# personal_nav2_robot

用于学习 Nav2 的差速小车仿真，环境是 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。

当前先打通 **三维雷达 → GICP 里程计 → AMCL 定位 → Nav2 → 底盘**，再逐项替换规划、平滑和控制算法。默认跑自己写的 A*、QP 和 DWA；官方 Navfn、SimpleSmoother、DWB 保留下来做对照，可以单独切回去。

## 编译与启动

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
# 进入克隆后的仓库根目录
colcon build --symlink-install
source install/setup.bash
ros2 launch my_nav2_robot full_navigation.launch.py
```

依赖安装：

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3-gazebo
```

GICP 的 small_gicp v1.0.0 在第一次编译时由 CMake FetchContent 下载。前端默认采用 Release 优化构建，让配准跟上 10 Hz 雷达。改 C++ 后重新编译；通过 symlink 安装的 YAML、launch、URDF 和 RViz 配置修改后重新启动即可。

同一时间只运行一套 Gazebo。启动后等地图、激光和 Nav2 就绪，在 RViz 顶部使用 **Nav2 Goal** 指定位置和朝向。需要修正定位初值时使用 **2D Pose Estimate**。默认初始位姿按场景出生点设置，只在初始化时使用，导航过程不使用真值纠正 GICP。

仿真默认使用 local_only:=true，只接收本机 ROS 数据，避免局域网其他仿真的 /clock、/map、TF 和模型描述串入。新开终端发送目标或读取话题时也先 source install/setup.bash 并执行 export ROS_LOCALHOST_ONLY=1。有意连接远程 ROS 节点时才使用 local_only:=false。同机运行其他 ROS 项目时，可在相关终端统一设置独立的 ROS_DOMAIN_ID。

无窗口且无 GPU / 显示服务时，改用 CPU 光线雷达：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py gui:=false rviz:=false lidar_type:=ray
```

命令行下发目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -1.0}, orientation: {w: 1.0}}}}"
```

## 当前链路

- Gazebo 的同一颗雷达同时输出三维点云 /points 和中心线二维 /scan。/points 用于 GICP 和代价地图，/scan 用于 AMCL 或 slam_toolbox。
- GICP 从 URDF 的静态 TF 读取雷达到底盘的外参，发布底盘 /odom 和 odom → base_footprint；包含平面位姿和底盘坐标系下的速度。/odom 的原点是第一帧的底盘位置。
- AMCL 结合已有地图、/scan 和里程计，发布 map → odom。正常导航不发布固定的 map → odom。
- 行为树依次调用全局规划、路径平滑和路径跟踪，并执行重规划、清图、旋转、等待、后退等恢复行为。
- 控制器输出 /cmd_vel_nav，官方 velocity_smoother 输出 /cmd_vel，Gazebo 差速插件执行。

导航使用的 TF 链是 map → odom → base_footprint → base_link → laser_link。map → odom 由 AMCL 提供；odom → base_footprint 由选定的里程计提供，两者职责不同。

三维雷达为 16 线、水平 720 点、10 Hz、垂直 ±15°、量程 0.30–12 m。Gazebo 的 LaserScan 输出取中心垂直线；16 线均匀采样时中心线接近水平。车体约 0.40 × 0.30 × 0.15 m，轮半径 0.06 m。代价地图通过高度阈值排除地面点。车体中心在轮轴后方 0.08 m，车尾达到 x=-0.28 m；导航足迹向后覆盖到 -0.30 m，以清除车尾自身的雷达回波。

## 一次替换一个模块

行为树中的实例名始终是 GridBased、SmoothPath、FollowPath，启动参数只替换它们背后的插件类。

不加参数时三个模块都是自写的：全局规划 `my_nav2_planner/MyAStarPlanner`、局部控制 `my_nav2_controller/MyDWAController`、路径平滑 `my_nav2_smoother/MyQpSmoother`。

```bash
ros2 launch my_nav2_robot full_navigation.launch.py
```

要拿官方插件做对照，单独换回一个：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py planner:=navfn
ros2 launch my_nav2_robot full_navigation.launch.py smoother:=simple
ros2 launch my_nav2_robot full_navigation.launch.py controller:=dwb
```

三个可以任意组合：planner:=astar|navfn、smoother:=qp|simple、controller:=dwa|dwb。自写 DWA 每周期把 map 下的路径变换到局部代价地图的 odom 坐标系，再进行路径匹配。

## 关键帧与局部子地图前端

默认启动已经使用关键帧 + 局部子地图的帧到地图 GICP：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py
```

需要对照原来的帧间里程计时显式切回：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py frontend_mode:=scan_to_scan
```

只验证前端、手动发速度时：

```bash
ros2 launch my_nav2_robot gazebo_sim.launch.py \
  odom_source:=gicp use_rviz:=true
```

点云仍经过原来的自车 / 地面过滤和 0.15 m 降采样。第一帧建立关键帧；相对最后一个关键帧移动至少 0.4 m，或转动至少 0.25 rad，就增加关键帧。关键帧保留完整三维雷达位姿和该帧点云，统一变换到初始雷达坐标系；每次从当前位置附近挑选关键帧，合并并降采样成局部子地图。当前点云配准到这张子地图，直接得到绝对局部位姿。历史仅由成功接受的点云更新，配准失败、跳变或时间戳异常的帧不进入关键帧。

配准使用最后接受的位姿作为初值；时间间隔连续且不超过 0.5 s 时，使用有界恒速预测。子地图未变化时复用目标点云、KD 树和协方差。默认最多保留 60 个关键帧，选用 8 m 内最近的 10 个组成子地图，子地图体素为 0.2 m。半径内没有关键帧时使用最近的一帧尝试配准；旧关键帧按时间淘汰。

参数放在 `src/my_nav2_frontend/config/frontend_params.yaml`，也可通过 `frontend_params_file:=/绝对路径/参数.yaml` 指定副本。`frontend_mode` 启动参数优先于 YAML 中的 `alignment_mode`；切回原算法用 `frontend_mode:=scan_to_scan`。

两个调试话题已经加进默认 RViz 配置：

- **Frontend Submap**：`/frontend/local_submap`，PointCloud2，实际参与配准的局部目标点云，已经补偿初始雷达外参，位于 `odom` 系。
- **Frontend Keyframes**：`/frontend/keyframes`，Path，当前保留的关键帧底盘位姿，位于 `odom` 系，带原始时间戳。

两项订阅的 Durability 都是 Transient Local，后开 RViz 也能收到当前数据。单看局部地图时把 RViz 的 Fixed Frame 设为 `odom`；正常导航保持 `map` 即可，RViz 会通过 TF 把 `odom` 下的点云和关键帧变换过来。导航依旧使用平面 `/odom`；关键帧和配准内部保留三维位姿。若单独运行节点并设置 `publish_navigation_odom:=false`，调试话题使用原始 `lidar_odom` 系和雷达位姿。

这是有界的局部里程计地图。全局点云积累和保存由下面的独立三维建图模块提供；回环检测、位姿图优化、IMU 融合和点云运动去畸变仍未加入。配准的地面过滤针对当前平地小车仿真；上下坡等三维运动需要重新设计该预处理。AMCL 继续负责导航中的全局定位修正。

## 三维点云建图（第一阶段）

重新编译并 source 工作区后，只启动 Gazebo、GICP 和三维建图：

```bash
colcon build --symlink-install --packages-up-to my_nav2_robot
source install/setup.bash
ros2 launch my_nav2_robot mapping_3d.launch.py
```

该入口不启动 AMCL、二维 SLAM 或 Nav2；RViz 固定在 `odom`，显示 `/mapping/map` 累积点云和 `/mapping/trajectory` 完整关键帧雷达轨迹。手动控制车运动即可积累地图。无窗口测试可追加 `gui:=false rviz:=false`；无 GPU / 显示服务时再追加 `lidar_type:=ray`。

也可以在原来的二维定位导航过程中同步记录三维地图，在原 RViz 中按 By topic 添加 `/mapping/map`：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py mapping_3d:=true
```

此时仍由 AMCL 提供 `map → odom`，Nav2 使用原二维栅格和导航配置；建图节点只发布点云和轨迹，不发布 TF、不修改 `/map`。原启动命令默认关闭三维建图。`mapping_3d:=true` 要求 `odom_source:=gicp frontend_mode:=scan_to_submap`，冲突组合会在启动前报错。

建图输入 `/frontend/mapping_keyframe` 将点云、完整三维雷达位姿、编号和采集时间放在同一条消息中。建图点云去掉自车和非有限点，**保留地面**，按 0.1 m 降采样；配准仍沿用原来的离地结构过滤。消息位姿为 `T_odom_lidar`，包含外参杆臂和 z / roll / pitch，建图不会使用平面 `/odom` 代替它。

全局地图按 0.1 m 体素累计质心，默认最多 200 万体素；关键帧点云逐帧落盘，内存保留体素和关键帧位姿 / 文件索引。局部前端仍最多保留 60 帧，早期全局关键帧不会被一起淘汰。收到跳号或前端重启造成的编号冲突时，建图暂停并报错，避免悄悄混入不完整或不同原点的数据；已有地图仍可保存。

`mapping_directory` 可指定一个**尚不存在**的长期归档目录：

```bash
ros2 launch my_nav2_robot mapping_3d.launch.py \
  mapping_directory:=$HOME/nav2_maps/session_01
```

默认创建独立的 `/tmp/my_nav2_mapping_*` 临时会话，实际路径会打印在日志中。临时会话结束前应将快照保存到长期目录。重新启动建图时使用新目录；已有会话不会被覆盖。

保存一个不可变快照（新开终端也需要 source 工作区，并设置同样的 ROS_DOMAIN_ID 和 `ROS_LOCALHOST_ONLY=1`）：

```bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile \
  "{path: '$HOME/nav2_maps/house_3d_01'}"
```

快照包含 `map.pcd`、`metadata.yaml` 和 `keyframes/<编号>/{cloud.pcd,pose.yaml}`。点云为 binary_compressed PCD；元数据记录坐标系和体素尺寸，每个关键帧保留传感器坐标系、采集时间和完整位姿，供后续回环 / 后端重建地图使用。保存先取得一致快照，再在独立回调组完成压缩和复制，期间继续融合后续关键帧。使用临时目录，写完才发布完整快照；目标已存在则返回失败，不覆盖已有地图。空请求 `{}` 会保存到本次会话的 `snapshots/map_<帧数>`。

结束仿真后，离线加载查看，无需 Gazebo 或 `/clock`：

```bash
ros2 launch my_nav2_mapping view_map.launch.py \
  map_file:=$HOME/nav2_maps/house_3d_01
```

也支持加载单独的 `map.pcd`，此时通过 `map_frame:=odom` 指定其坐标系。快照目录会自动读取原坐标系。运行中的节点可用 `/mapping/load_map`（同一 MapFile 服务类型）加载；失败保留当前地图，成功进入查看模式、停止接收新关键帧。**加载仅用于查看，不提供重定位或续建**，避免新旧里程计原点混图。

参数位于 `src/my_nav2_mapping/config/mapping_params.yaml`，启动时可用 `mapping_params_file:=...` 指定副本。`mapping_directory` 启动参数优先于 YAML 的 `archive_directory`。当前地图跟随 GICP 局部里程计积累，存在累积漂移；AMCL 不会反向优化归档关键帧，绕回起点时的重影留待后续回环和后端处理。这里也尚未实现三维点云转二维占据栅格。

## 真值对照模式

/ground_truth 始终保留用于评估，GICP 不从它读取运动初值或纠正估计。/wheel_odom 是差速插件的原始输出，也不直接驱动默认导航。

需要复现已知地图和理想位姿下的导航时：

```bash
ros2 launch my_nav2_robot full_navigation.launch.py \
  odom_source:=ground_truth localization:=ground_truth
```

这个模式由 ground_truth_tf.py 同时发布 /odom 和 odom → base_footprint，map → odom 为单位变换，AMCL 不启动。GICP 节点也不启动，避免同一 TF 有两个发布者。可以追加 planner、controller、smoother 参数作算法对照。

odom_source:=ground_truth 单独使用时，仍通过 AMCL 定位；localization:=ground_truth 必须与真值里程计配对。

## 场景和地图

只保留 TurtleBot3 房子一个场景（依赖 `ros-humble-turtlebot3-gazebo`）。车出生在 (-2.0, -0.8)，原点贴着墙，不要放回 (0, 0)；AMCL 初始位姿同步使用该值，GICP 的 odom 仍从局部零点起算。

```bash
ros2 launch my_nav2_robot full_navigation.launch.py
```

可以通过 world:=... 和 map:=... 覆盖资源。自定义地图的坐标原点若不同，使用 RViz 的 2D Pose Estimate 设置正确初始位置。

地图、BT 和运行参数会复制到独立的 /tmp/my_nav2_robot_* 目录，避免 Humble 的参数重写处理中文路径时出错。

## 建图和单独仿真

```bash
ros2 launch my_nav2_robot full_navigation.launch.py slam:=True
```

建图时 map → odom 由 slam_toolbox 发布，不启动 AMCL 或静态 map_server；里程计仍由 GICP 提供。/scan 已由雷达输出。这里接通建图入口，建图质量和覆盖率还需要单独验证。

保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/my_nav2_map
```

退出建图后，用 map:=/tmp/my_nav2_map.yaml 启动定位导航，再根据保存地图的坐标系设置初始位姿。

只看模型：ros2 launch my_nav2_robot display.launch.py。

只开仿真：ros2 launch my_nav2_robot gazebo_sim.launch.py use_rviz:=true。单独仿真默认使用真值里程计，也可追加 odom_source:=gicp。

## 包与实现

- my_nav2_robot：URDF、地图、launch、Nav2 参数、行为树、RViz。Gazebo 世界直接用 `turtlebot3_gazebo` 提供的 `turtlebot3_house.world`，本仓库不再自带世界文件。
- my_nav2_frontend：先在底盘坐标系中过滤自车回波和低于 0.05 m 的地面点，再做 PCL VoxelGrid（0.15 m）和 small_gicp 帧到局部子地图配准，可显式切回帧间模式。这是平地仿真的预处理，相关参数为 min_registration_height、self_filter_min、self_filter_max。订阅队列只保留最新一帧，避免积压旧位姿。/lidar_odom 保留雷达原始三维位姿；/odom 是外参补偿和平面投影后的底盘里程计。失败帧不更新位姿和关键帧、不发布新导航位姿。开启三维建图时另行输出保留地面的关键帧。
- my_nav2_interfaces：前端与建图之间的 MappingKeyframe 消息，以及保存 / 加载地图的 MapFile 服务。
- my_nav2_mapping：独立全局体素点云、三维关键帧归档、不可变 PCD 快照、离线查看；不接管导航 TF。
- my_nav2_planner：八邻域 A*，octile 启发函数，禁止斜穿墙角；代价 ≥253 的已知格子不可走，未知区暂时允许通过。
- my_nav2_smoother：以原路径点为变量，固定首尾，对参考偏差和二阶差分建立二次代价；x、y 分别用高斯消元求解，然后作为三次 B 样条控制点。曲线碰撞时回退，输出间距 0.1 m。
- my_nav2_controller：基础 DWA。采样 (vx, wz)、预测 0.8 s 轨迹、撞到致命格的丢掉，剩下的按「离路径多远、沿路径剩余长度、朝向差多少、速度大小」四项加权打分，权重在 `FollowPath` 下面。剩余长度按路径弧长算，不用到终点的直线距离——房子里的路径要绕墙，拐角处直着走反而离终点更远，用直线距离会让车停在拐角。位置进入 `goal_tolerance` 之后停止平移、只原地转到目标朝向，避免在终点附近来回蹭。碰撞检查从轨迹第 1 个点开始（第 0 点是当前位置，算进去会死锁）；车心已在致命格或所有候选都被判撞时进入脱困模式，允许以 `escape_reverse_speed` 倒车并按末端代价下降选方向。碰撞检查中心点用 253、车体轮廓用 254：253 是膨胀带，轮廓点落进去只说明离得近；254 才是真压到障碍。轮廓按 5 cm 在边上插点，避免细桌腿从两个角之间漏过去，`check_footprint: false` 可退回只查中心。代价地图的 `min_obstacle_height` 取 0.25 m（高于车壳顶 0.19 m，滤掉自车回波，桌腿和墙仍在），`obstacle_min_range` 取 0.10 m（否则贴到 0.3 m 内的桌腿会被丢掉）。

GICP 默认使用关键帧局部子地图，可用 `frontend_mode:=scan_to_scan` 切回帧间里程计。两种模式均无回环或 IMU 融合；AMCL 的全局修正作用于 map → odom，不会反向优化关键帧。里程计中的固定协方差只是仿真初值，不是完整的不确定度估计。

## 验证

合成点云回归检查（不需要 Gazebo）：

```bash
python3 src/my_nav2_frontend/test/test_gicp_odometry.py

# 单元检查 + 两种前端的实际节点回归
colcon test --packages-select my_nav2_frontend my_nav2_mapping --event-handlers console_direct+
colcon test-result --verbose
```

节点回归分别运行两种配准模式，不发布 /ground_truth。检查已知运动下的外参补偿、位姿、速度、TF，以及失败恢复、重复 / 逆序时间戳；子地图模式加入 `A → A+B → B → A` 的可见结构变化，最后一步需要历史关键帧才能配准，并检查往返运动、历史淘汰、调试点云坐标和关键帧位姿。单元检查覆盖关键帧阈值、纯旋转、固定系拼接、近邻选择、缓存和容量上限。

建图回归验证完整三维变换、地面保留、自车过滤、超过 60 帧的全局归档、空间体素容量、PCD / 位姿快照往返、迟加入订阅，以及保存 / 加载失败后原地图保持完整。无需 Gazebo。
