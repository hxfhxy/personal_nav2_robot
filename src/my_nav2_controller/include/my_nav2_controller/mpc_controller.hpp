// MyMPCController：Nav2 局部控制插件（对应 yaml 里的 FollowPath，可与 DWA/DWB 一键切换对照）。
// 算法链路：曲率前瞻前后向速度规划 → Frenet 加权 LTV 误差状态模型 → 带速度/加速度约束的
// ADMM 二次规划求解 → 非线性轨迹整车足迹碰撞校验与安全脱困。

#ifndef MY_NAV2_CONTROLLER__MPC_CONTROLLER_HPP_
#define MY_NAV2_CONTROLLER__MPC_CONTROLLER_HPP_

#include <Eigen/Dense>

#include <limits>
#include <memory>
#include <string>
#include <utility>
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
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"

#include "my_nav2_controller/dwa_controller.hpp"

namespace my_nav2_controller
{

struct MpcReferencePoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double v{0.0};
  double w{0.0};
  double curvature{0.0};
};

class MyMPCController : public nav2_core::Controller
{
public:
  MyMPCController() = default;
  ~MyMPCController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  // 求解 min 0.5 u^T H u + f^T u  s.t.  l <= A u <= u_bound（OSQP 风格超松弛 ADMM）。
  static Eigen::VectorXd solveBoxQpAdmm(
    const Eigen::MatrixXd & H,
    const Eigen::VectorXd & f,
    const Eigen::MatrixXd & A,
    const Eigen::VectorXd & lower,
    const Eigen::VectorXd & upper,
    const Eigen::VectorXd & warm_start,
    int max_iters = 80,
    double tol = 1e-4);

protected:
  struct PathMatch
  {
    double distance{0.0};
    double yaw{0.0};
    double remaining{0.0};
    double progress{0.0};
  };

  geometry_msgs::msg::TwistStamped makeCmd(const geometry_msgs::msg::PoseStamped & pose) const;
  static double getYaw(const geometry_msgs::msg::Pose & pose);
  static double normAngle(double angle);

  // 计算 local_plan_ 的累计弧长、曲率与前后向速度曲线。
  void buildSpeedProfile(double current_speed, double start_progress);
  PathMatch matchPath(
    double x, double y,
    double min_s = -std::numeric_limits<double>::infinity(),
    double max_s = std::numeric_limits<double>::infinity()) const;
  MpcReferencePoint samplePathAt(double target_s) const;
  std::vector<MpcReferencePoint> buildReferenceHorizon(
    const Pose2D & start, double start_s) const;

  // 构造并求解 N 步 LTV-MPC QP，输出优化后的控制序列 [(v_0, w_0), ..., (v_{N-1}, w_{N-1})]。
  bool solveMpcHorizon(
    const Pose2D & start,
    const geometry_msgs::msg::Twist & velocity,
    const std::vector<MpcReferencePoint> & ref,
    std::vector<std::pair<double, double>> & controls);

  // 碰撞与足迹检查（与 MyDWAController 保持完全一致的安全语义）。
  unsigned char costAt(double wx, double wy) const;
  unsigned char bodyCenterCost(const Pose2D & pose) const;
  bool isCenterBlocked(unsigned char cost, bool allow_inscribed) const;
  bool isFootprintCellBlocked(unsigned char cost) const;
  int footprintCollisionCount(double x, double y, double yaw) const;
  bool footprintCollides(double x, double y, double yaw) const;
  bool trajectoryCollides(const std::vector<Pose2D> & traj, bool allow_inscribed_center) const;
  unsigned char trajectoryMaxCenterCost(const std::vector<Pose2D> & traj) const;
  double normalizedCost(unsigned char cost) const;
  double forwardClearance(const Pose2D & pose, double max_dist, double & max_cost_out) const;
  bool isPathBlockedAhead(double current_progress, double lookahead_dist) const;

  std::vector<Pose2D> rolloutControlSequence(
    const Pose2D & start,
    const std::vector<std::pair<double, double>> & controls) const;
  std::vector<Pose2D> projectConstantTwist(
    const Pose2D & start, const geometry_msgs::msg::Twist & velocity,
    double vx, double wz, double duration) const;

  // 主动局部避障：当 MPC 标称轨迹碰障或进入动态障碍高膨胀区时，主动搜索远离障碍且推进路径的侧绕弧线。
  bool computeActiveAvoidanceTwist(
    const Pose2D & start, const geometry_msgs::msg::Twist & velocity,
    double current_progress, bool allow_reverse,
    geometry_msgs::msg::Twist & out_twist,
    std::vector<Pose2D> & out_traj,
    double & out_probe_cost) const;

  geometry_msgs::msg::Twist escapeTwist(
    const Pose2D & start, const geometry_msgs::msg::Twist & velocity);
  geometry_msgs::msg::Twist computeBestTwist(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);
  void publishPredictedPath(
    const std::vector<Pose2D> & traj, const std::string & frame_id) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  nav_msgs::msg::Path global_plan_;
  nav_msgs::msg::Path local_plan_;
  std::vector<double> plan_s_;
  std::vector<double> plan_yaw_;
  std::vector<double> plan_curvature_;
  std::vector<double> plan_v_ref_;
  Eigen::VectorXd last_solution_;
  bool aligning_heading_{false};
  bool yielding_{false};
  rclcpp::Time yield_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time yield_cooldown_until_{0, 0, RCL_ROS_TIME};
  rclcpp::Logger logger_{rclcpp::get_logger("MyMPCController")};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr predicted_path_pub_;

  // 共享运动学与安全参数（与 nav2_params.yaml FollowPath 一致）
  double max_vel_x_{0.4};
  double min_vel_x_{0.0};
  double max_vel_theta_{1.2};
  double acc_lim_x_{2.5};
  double decel_lim_x_{-2.5};
  double acc_lim_theta_{3.2};
  double decel_lim_theta_{-3.2};
  double sim_granularity_{0.05};
  unsigned int lethal_cost_{253};
  double speed_limit_{0.4};
  double goal_tolerance_{0.25};
  double goal_yaw_tolerance_{0.10};
  double escape_reverse_speed_{0.25};
  std::vector<std::pair<double, double>> footprint_;
  double body_center_x_{0.0};
  bool check_footprint_{true};
  bool allow_unknown_{true};

  // MPC 专属参数
  int horizon_{12};
  double dt_{0.1};
  double max_lat_accel_{0.45};
  double min_corner_vel_{0.12};
  double weight_lat_{28.0};
  double weight_lon_{6.0};
  double weight_yaw_{8.0};
  double weight_v_{1.0};
  double weight_w_{0.5};
  double weight_dv_{4.0};
  double weight_dw_{2.5};
  double terminal_weight_scale_{2.0};
  double rotate_to_heading_angle_{1.0};
  double yield_timeout_{1.5};
  unsigned int avoidance_trigger_cost_{130};
  int admm_max_iters_{80};
};

}  // namespace my_nav2_controller

#endif  // MY_NAV2_CONTROLLER__MPC_CONTROLLER_HPP_
