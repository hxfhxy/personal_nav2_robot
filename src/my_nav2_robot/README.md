# my_nav2_robot

车体、仿真世界、地图、launch 和 Nav2 参数。默认使用 GICP、在线 SLAM（`slam_toolbox`，可切换 AMCL）和自写的 A*、QP、MPC（可切换 DWA / DWB）。编辑仓库根目录的 [config/launch.json](../../config/launch.json) 切换运行模式和插件，再在根目录执行 `./run.sh`。

工作区说明、启动方式和当前算法见仓库根目录 [README.md](../../README.md)。
