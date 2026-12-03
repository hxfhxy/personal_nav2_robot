#!/usr/bin/env bash
set -e

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ros_setup=/opt/ros/humble/setup.bash
workspace_setup="$workspace/install/setup.bash"
config_file="$workspace/config/launch.json"

if [[ ! -r "$ros_setup" ]]; then
    printf '找不到 ROS 2 Humble 环境：%s\n' "$ros_setup" >&2
    exit 1
fi
if [[ ! -r "$workspace_setup" ]]; then
    printf '请先在 %s 编译工作区：\nsource %s\ncolcon build --symlink-install\n' \
        "$workspace" "$ros_setup" >&2
    exit 1
fi
if [[ ! -r "$config_file" ]]; then
    printf '找不到启动配置：%s\n' "$config_file" >&2
    exit 1
fi

source "$ros_setup"
source "$workspace_setup"
export MY_NAV2_LAUNCH_CONFIG="$config_file"
cd -- "$workspace"
exec ros2 launch my_nav2_robot full_navigation.launch.py "$@"
