// MyDWAController：Nav2 局部控制插件（对应 yaml 里的 FollowPath）。
// 基础 DWA：动态窗口采样 (vx, wz)，预测 sim_time_ 长的轨迹，撞墙的丢掉，
// 剩下的按「离路径多远、离终点多远、朝向差多少、速度大小」四项打分。

#ifndef MY_NAV2_CONTROLLER__DWA_CONTROLLER_HPP_
#define MY_NAV2_CONTROLLER__DWA_CONTROLLER_HPP_

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace my_nav2_controller
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

class MyDWAController : public nav2_core::Controller
{
public:
  MyDWAController() = default;
  ~MyDWAController() override = default;

  // 插件加载时调用：保存局部 costmap，读速度和采样参数。
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;     // 卸载 / 销毁前
  void activate() override;    // 生命周期进入 active
  void deactivate() override;  // 生命周期退出 active
  void setPlan(const nav_msgs::msg::Path & path) override;  // FollowPath 把全局路径交过来
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;  // 外部限速

  // BT 的 FollowPath 每个控制周期调这里：当前位姿 + 当前速度 → Twist。
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

protected:
  // 路径上离给定点最近的位置：横向距离、那里的路径朝向、以及沿路径到终点的剩余长度。
  struct PathMatch
  {
    double distance{0.0};
    double yaw{0.0};
    double remaining{0.0};
    double progress{0.0};
  };

  geometry_msgs::msg::TwistStamped makeCmd(const geometry_msgs::msg::PoseStamped & pose) const;  // 零速度壳子
  static double getYaw(const geometry_msgs::msg::Pose & pose);  // 四元数转航向角
  static double normAngle(double angle);  // 收到 (-pi, pi]

  // 在给定弧长窗口内逐段投影，避免窄迷宫发卡弯处跨墙误匹配到折返段。
  PathMatch matchPath(
    double x, double y, double min_s = -std::numeric_limits<double>::infinity(),
    double max_s = std::numeric_limits<double>::infinity()) const;
  // 按累计弧长插值取出 local_plan_ 上指定前瞻距离处的坐标，用于拐角提前转向。
  std::pair<double, double> pointAtArcLength(double target_s) const;
  // 统一处理未知格 (NO_INFORMATION=255) 的代价语义。
  bool isCenterBlocked(unsigned char cost, bool allow_inscribed) const;
  bool isFootprintCellBlocked(unsigned char cost) const;
  double normalizedCost(unsigned char cost) const;
  // 点是否不可走：越界、代价 >= lethal_cost_ 都算撞上；未知格按 allow_unknown_ 处理。
  bool inCollision(double wx, double wy) const;
  // 车体轮廓是否撞上：把 footprint_ 的每个点按 yaw 旋转后逐个查，比只查中心可靠。
  bool footprintCollides(double x, double y, double yaw) const;
  // 统计车体轮廓落入致命格的点数（用于起步已擦边时的安全脱困判断）。
  int footprintCollisionCount(double x, double y, double yaw) const;
  // 检查整条轨迹沿途（含末端点）的中心点与车体轮廓碰撞。
  bool trajectoryCollides(const std::vector<Pose2D> & traj, bool allow_inscribed_center) const;
  // 直接读某点的代价，给"车心已经在致命格"的脱困判断用。
  unsigned char costAt(double wx, double wy) const;
  // 从实测速度开始，按加减速限制推进到指令速度。
  std::vector<Pose2D> projectTrajectory(
    const Pose2D & start, const geometry_msgs::msg::Twist & velocity,
    double vx, double wz, double duration) const;

  // 车心已经在膨胀带或正常采样全灭时的脱困：允许倒车，但仍全程检查车体轮廓防穿墙；
  // 无安全脱困解时抛出 PlannerException 交给 Nav2 行为树恢复。
  geometry_msgs::msg::Twist escapeTwist(
    const Pose2D & start, const geometry_msgs::msg::Twist & velocity);

  // 采样、仿真、打分。一条都走不了就返回全零。
  geometry_msgs::msg::Twist computeBestTwist(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};  // 局部代价地图（栅格）
  std::string name_;                               // 插件实例名，对应 yaml 里 FollowPath
  nav_msgs::msg::Path global_plan_;                // 当前要跟的全局路径
  nav_msgs::msg::Path local_plan_;                 // 每周期转换到局部 costmap 坐标系
  std::vector<double> plan_s_;                     // 沿 local_plan_ 的累计弧长，给剩余路径长度用
  rclcpp::Logger logger_{rclcpp::get_logger("MyDWAController")};
  rclcpp::Clock::SharedPtr clock_;

  double max_vel_x_{0.5};          // 前进速度上限，m/s
  double min_vel_x_{0.0};          // 不后退
  double max_vel_theta_{1.0};      // 角速度上限，rad/s
  double acc_lim_x_{2.5};          // 线加速度，收动态窗口用
  double decel_lim_x_{-2.5};       // 线减速度
  double acc_lim_theta_{3.2};      // 角加速度
  double decel_lim_theta_{-3.2};   // 角减速度
  double window_dt_{0.1};          // 动态窗口时间步长，秒
  double sim_time_{0.8};           // 每条轨迹向前看多久
  double sim_granularity_{0.05};   // 轨迹点的时间间隔，秒
  int vx_samples_{20};             // 线速度采样数
  int vtheta_samples_{20};         // 角速度采样数
  unsigned int lethal_cost_{253};  // >=253 当墙
  double speed_limit_{0.5};        // 外部限速，和 max_vel_x_ 一起卡上沿
  // 收尾用。goal_tolerance_ 要和 goal_checker 的 xy_goal_tolerance 一致：
  // 进到这个半径只原地转到 goal_yaw_tolerance_ 以内，平移交给 goal_checker 判完成。
  double goal_tolerance_{0.25};
  double goal_yaw_tolerance_{0.10};

  // 打分权重，都在 yaml 的 FollowPath 下面
  double path_weight_{1.0};        // 轨迹末端离路径多远，米
  double goal_weight_{1.0};        // 轨迹末端离终点多远，米
  double heading_weight_{0.5};     // 轨迹末端朝向和前瞻路径方向差多少，弧度
  double heading_lookahead_{0.35}; // 计算目标朝向时沿路径向前看多远（米），避免 90° 拐角原地卡死
  double velocity_weight_{0.2};    // 跑得多快。只用来在差不多的轨迹里挑顺的，不宜大
  double obstacle_weight_{0.05};   // 极轻的膨胀代价微调项（不可过大，否则窄走廊会因怕高代价而停住）
  // 车心已经进膨胀带时允许小幅倒车脱困（仍全程检查车身轮廓防穿墙）
  double escape_reverse_speed_{0.25};
  // 车体轮廓（base_footprint 下的多边形顶点），configure 时从代价地图读
  std::vector<std::pair<double, double>> footprint_;
  bool check_footprint_{true};     // 关掉就退回只查中心点
  bool allow_unknown_{true};       // 未知格 (255) 是否视为可通行（中心与轮廓统一规则）
};

}  // namespace my_nav2_controller

#endif  // MY_NAV2_CONTROLLER__DWA_CONTROLLER_HPP_
