#!/usr/bin/env python3
"""Spawn physics-backed moving obstacles in Gazebo and patrol them along verified lanes."""

import math
import os
from pathlib import Path
import sys
import time

from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _build_pedestrian_sdf(name: str, radius: float, rgb: tuple[float, float, float]) -> str:
    r, g, b = rgb
    head_r = min(0.14, radius * 0.72)
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="base_link">
      <inertial>
        <mass>40.0</mass>
        <inertia>
          <ixx>100.0</ixx><ixy>0.0</ixy><ixz>0.0</ixz>
          <iyy>100.0</iyy><iyz>0.0</iyz><izz>2.0</izz>
        </inertia>
      </inertial>
      <collision name="body_collision">
        <pose>0 0 0.68 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>{radius:.3f}</radius>
            <length>1.36</length>
          </cylinder>
        </geometry>
        <surface>
          <friction>
            <ode><mu>0.0</mu><mu2>0.0</mu2></ode>
          </friction>
        </surface>
      </collision>
      <visual name="base_ring">
        <pose>0 0 0.08 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>{radius:.3f}</radius>
            <length>0.16</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.18 0.20 0.24 1</ambient>
          <diffuse>0.22 0.25 0.30 1</diffuse>
        </material>
      </visual>
      <visual name="torso">
        <pose>0 0 0.64 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>{radius * 0.88:.3f}</radius>
            <length>0.96</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>
          <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>
        </material>
      </visual>
      <visual name="head">
        <pose>0 0 1.28 0 0 0</pose>
        <geometry>
          <sphere><radius>{head_r:.3f}</radius></sphere>
        </geometry>
        <material>
          <ambient>0.92 0.78 0.66 1</ambient>
          <diffuse>0.92 0.78 0.66 1</diffuse>
        </material>
      </visual>
    </link>
    <plugin name="planar_move_{name}" filename="libgazebo_ros_planar_move.so">
      <ros>
        <namespace>/dynamic_obstacles/{name}</namespace>
        <remapping>cmd_vel:=cmd_vel</remapping>
        <remapping>odom:=odom</remapping>
      </ros>
      <update_rate>50</update_rate>
      <publish_rate>20</publish_rate>
      <publish_odom>true</publish_odom>
      <publish_odom_tf>false</publish_odom_tf>
      <odometry_frame>world</odometry_frame>
      <robot_base_frame>base_link</robot_base_frame>
    </plugin>
  </model>
</sdf>
"""


def _routes_for_world(world_file: str):
    name = Path(world_file).name.lower()
    if 'bookstore' in name:
        return [
            # 中央南北主干道：直接横穿出生点 (-1, 0) 前方主路口
            ('dyn_ped_central', 0.20, 0.38, (0.95, 0.45, 0.12), [(0.0, 1.3), (0.0, -3.2)]),
            # 北区东西长廊
            ('dyn_ped_north', 0.20, 0.40, (0.12, 0.68, 0.88), [(-3.5, 2.0), (1.5, 2.0)]),
            # 北侧咖啡阅读区
            ('dyn_ped_cafe', 0.20, 0.34, (0.92, 0.72, 0.14), [(-4.3, 4.25), (-0.7, 4.25)]),
            # 西南书架通道
            ('dyn_ped_south', 0.20, 0.36, (0.86, 0.26, 0.36), [(-5.0, -3.0), (-2.1, -3.0)]),
        ]
    if 'sharp_maze' in name:
        return [
            # 迷宫底廊（0.88m 净宽，障碍半径 0.16m 方便让行/倒车）
            ('dyn_ped_maze_s', 0.16, 0.28, (0.95, 0.45, 0.12), [(1.8, -4.5), (-1.5, -4.5)]),
            ('dyn_ped_maze_n', 0.16, 0.28, (0.12, 0.68, 0.88), [(-4.5, 4.5), (-2.5, 4.5)]),
        ]
    # TurtleBot3 房子及其他默认场景
    return [
        ('dyn_ped_living', 0.20, 0.35, (0.95, 0.45, 0.12), [(-4.3, 1.5), (-1.0, 1.5)]),
        ('dyn_ped_east', 0.20, 0.35, (0.12, 0.68, 0.88), [(3.0, 2.5), (6.2, 2.5)]),
    ]


class DynamicObstaclePatrol(Node):
    def __init__(self):
        super().__init__('dynamic_obstacles')
        self.declare_parameter('world_file', '')
        world_file = self.get_parameter('world_file').get_parameter_value().string_value
        self._specs = _routes_for_world(world_file)
        self._states = {}
        self._pubs = {}
        self._spawn_client = self.create_client(SpawnEntity, '/spawn_entity')

        for obs_name, radius, speed, color, waypoints in self._specs:
            self._states[obs_name] = {
                'radius': radius,
                'speed': speed,
                'color': color,
                'waypoints': waypoints,
                'target_idx': 1 % len(waypoints),
                'pose': (waypoints[0][0], waypoints[0][1], 0.0),
                'spawned': False,
                'has_odom': False,
            }
            self._pubs[obs_name] = self.create_publisher(
                Twist, f'/dynamic_obstacles/{obs_name}/cmd_vel', 10)
            self.create_subscription(
                Odometry,
                f'/dynamic_obstacles/{obs_name}/odom',
                lambda msg, n=obs_name: self._on_odom(n, msg),
                10,
            )

        self._spawn_pending = [spec[0] for spec in self._specs]
        self._spawn_future = None
        self._spawning_name = None
        self._timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'DynamicObstaclePatrol ready ({len(self._specs)} obstacles for "{Path(world_file).name}")')

    def _on_odom(self, name: str, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        st = self._states[name]
        st['pose'] = (p.x, p.y, yaw)
        st['has_odom'] = True

    def _drive_spawning(self):
        if self._spawn_future is not None:
            if not self._spawn_future.done():
                return
            try:
                res = self._spawn_future.result()
                ok = bool(res and res.success)
                self._states[self._spawning_name]['spawned'] = True
                if ok:
                    self.get_logger().info(f'Spawned dynamic obstacle: {self._spawning_name}')
                else:
                    msg = res.status_message if res else 'no response'
                    self.get_logger().warn(f'Spawn {self._spawning_name}: {msg}')
            except Exception as exc:
                self.get_logger().warn(f'Spawn {self._spawning_name} failed: {exc}')
            self._spawn_future = None
            self._spawning_name = None
            return

        if not self._spawn_pending:
            return
        if not self._spawn_client.service_is_ready():
            return

        obs_name = self._spawn_pending.pop(0)
        st = self._states[obs_name]
        x0, y0 = st['waypoints'][0]
        req = SpawnEntity.Request()
        req.name = obs_name
        req.xml = _build_pedestrian_sdf(obs_name, st['radius'], st['color'])
        req.robot_namespace = f'/dynamic_obstacles/{obs_name}'
        req.initial_pose.position.x = float(x0)
        req.initial_pose.position.y = float(y0)
        req.initial_pose.position.z = 0.01
        req.initial_pose.orientation.w = 1.0
        self._spawning_name = obs_name
        self._spawn_future = self._spawn_client.call_async(req)

    def _tick(self):
        self._drive_spawning()
        for name, st in self._states.items():
            if not st['spawned'] or not st['has_odom']:
                continue
            x, y, yaw = st['pose']
            wps = st['waypoints']
            tx, ty = wps[st['target_idx']]
            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.15:
                st['target_idx'] = (st['target_idx'] + 1) % len(wps)
                tx, ty = wps[st['target_idx']]
                dx = tx - x
                dy = ty - y
                dist = math.hypot(dx, dy)

            speed = min(st['speed'], max(0.12, 1.5 * dist))
            vx_w = (dx / max(dist, 1e-6)) * speed
            vy_w = (dy / max(dist, 1e-6)) * speed
            c = math.cos(yaw)
            s = math.sin(yaw)

            # planar_move 接收机体坐标系速度，将世界期望速度旋回机体系消除偏航漂移
            cmd = Twist()
            cmd.linear.x = c * vx_w + s * vy_w
            cmd.linear.y = -s * vx_w + c * vy_w
            desired_yaw = math.atan2(dy, dx)
            yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
            cmd.angular.z = max(-1.5, min(1.5, 2.0 * yaw_err))
            self._pubs[name].publish(cmd)

    def stop_all(self):
        zero = Twist()
        for pub in self._pubs.values():
            pub.publish(zero)


def main():
    rclpy.init()
    node = DynamicObstaclePatrol()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
