// 局部控制：基础 DWA。
// 一个控制周期里：按当前速度开动态窗口 → 采样 (vx, wz) → 各自向前滚一条 sim_time_ 长的轨迹
// → 撞到致命格的丢掉 → 剩下的打分：离路径多远、离终点多远、朝向差多少、速度大小。
// 只有这四项，权重都在 yaml 的 FollowPath 下面。
#include "my_nav2_controller/dwa_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_core/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace my_nav2_controller
{

void MyDWAController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();  // 真正的二维栅格，碰撞检查用这块
  // 车体轮廓多边形顶点，按 5 cm 在边上插点：只查四个角的话，细桌腿可能从两个角之间穿过去
  footprint_.clear();
  const auto vertices = costmap_ros->getRobotFootprint();
  for (size_t i = 0; i < vertices.size(); ++i) {
    const auto & a = vertices[i];
    const auto & b = vertices[(i + 1) % vertices.size()];
    const double edge = std::hypot(b.x - a.x, b.y - a.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(edge / 0.05)));
    for (int k = 0; k < steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(steps);
      footprint_.emplace_back(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    }
  }

  auto node = parent.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  // 参数名带插件实例前缀，对应 yaml 里 FollowPath 下面的键
  auto declare = [&](const std::string & key, auto value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(value));
    };
  declare("max_vel_x", 0.5);
  declare("min_vel_x", 0.0);
  declare("max_vel_theta", 1.0);
  declare("acc_lim_x", 2.5);
  declare("decel_lim_x", -2.5);
  declare("acc_lim_theta", 3.2);
  declare("decel_lim_theta", -3.2);
  declare("window_dt", 0.1);
  declare("sim_time", 0.8);
  declare("sim_granularity", 0.05);
  declare("vx_samples", 20);
  declare("vtheta_samples", 20);
  declare("lethal_cost", 253);
  declare("goal_tolerance", 0.25);
  declare("goal_yaw_tolerance", 0.10);
  declare("escape_reverse_speed", 0.25);
  declare("check_footprint", true);
  declare("allow_unknown", true);
  declare("path_weight", 1.0);
  declare("goal_weight", 1.0);
  declare("heading_weight", 0.5);
  declare("heading_lookahead", 0.35);
  declare("velocity_weight", 0.2);
  declare("obstacle_weight", 0.05);

  node->get_parameter(name + ".max_vel_x", max_vel_x_);
  node->get_parameter(name + ".min_vel_x", min_vel_x_);
  node->get_parameter(name + ".max_vel_theta", max_vel_theta_);
  node->get_parameter(name + ".acc_lim_x", acc_lim_x_);
  node->get_parameter(name + ".decel_lim_x", decel_lim_x_);
  node->get_parameter(name + ".acc_lim_theta", acc_lim_theta_);
  node->get_parameter(name + ".decel_lim_theta", decel_lim_theta_);
  node->get_parameter(name + ".window_dt", window_dt_);
  node->get_parameter(name + ".sim_time", sim_time_);
  node->get_parameter(name + ".sim_granularity", sim_granularity_);
  node->get_parameter(name + ".vx_samples", vx_samples_);
  node->get_parameter(name + ".vtheta_samples", vtheta_samples_);
  int lethal_cost = 253;
  node->get_parameter(name + ".lethal_cost", lethal_cost);
  lethal_cost_ = static_cast<unsigned int>(std::max(0, std::min(lethal_cost, 254)));
  node->get_parameter(name + ".goal_tolerance", goal_tolerance_);
  node->get_parameter(name + ".goal_yaw_tolerance", goal_yaw_tolerance_);
  node->get_parameter(name + ".escape_reverse_speed", escape_reverse_speed_);
  node->get_parameter(name + ".check_footprint", check_footprint_);
  node->get_parameter(name + ".allow_unknown", allow_unknown_);
  node->get_parameter(name + ".path_weight", path_weight_);
  node->get_parameter(name + ".goal_weight", goal_weight_);
  node->get_parameter(name + ".heading_weight", heading_weight_);
  node->get_parameter(name + ".heading_lookahead", heading_lookahead_);
  node->get_parameter(name + ".velocity_weight", velocity_weight_);
  node->get_parameter(name + ".obstacle_weight", obstacle_weight_);
  heading_lookahead_ = std::max(0.0, heading_lookahead_);
  window_dt_ = std::max(window_dt_, 1e-3);
  sim_time_ = std::max(sim_time_, 1e-3);
  sim_granularity_ = std::max(sim_granularity_, 1e-3);
  speed_limit_ = max_vel_x_;  // 没收到外部限速前，上沿就是最大线速度

  RCLCPP_INFO(logger_, "Configuring plugin %s of type MyDWAController", name_.c_str());
}

void MyDWAController::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up plugin %s of type MyDWAController", name_.c_str());
  costmap_ = nullptr;
}

void MyDWAController::activate()
{
  RCLCPP_INFO(logger_, "Activating plugin %s of type MyDWAController", name_.c_str());
}

void MyDWAController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating plugin %s of type MyDWAController", name_.c_str());
}

void MyDWAController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;  // 整段换掉，控制器自己不改这条路径
}

void MyDWAController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit == 0.0) {
    // Nav2 NO_SPEED_LIMIT 约定：传入 0 表示解除外部限速，恢复默认上限。
    speed_limit_ = max_vel_x_;
  } else if (percentage) {
    speed_limit_ = std::clamp(max_vel_x_ * speed_limit / 100.0, 0.0, max_vel_x_);
  } else {
    speed_limit_ = std::clamp(speed_limit, 0.0, max_vel_x_);
  }
}

geometry_msgs::msg::TwistStamped MyDWAController::makeCmd(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();            // 仿真时钟
  cmd.header.frame_id = pose.header.frame_id;  // 跟当前位姿同一个坐标系
  return cmd;                                  // twist 还是 0
}

double MyDWAController::getYaw(const geometry_msgs::msg::Pose & pose)
{
  return tf2::getYaw(pose.orientation);
}

double MyDWAController::normAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

// 在 [min_s, max_s] 弧长窗口内逐段投影，避免窄迷宫折返处跨墙误匹配到后续路段。
MyDWAController::PathMatch MyDWAController::matchPath(
  double x, double y, double min_s, double max_s) const
{
  PathMatch match;
  match.distance = std::numeric_limits<double>::infinity();

  const auto & poses = local_plan_.poses;
  if (poses.empty()) {
    return match;
  }
  if (poses.size() == 1) {
    match.distance = std::hypot(poses[0].pose.position.x - x, poses[0].pose.position.y - y);
    match.yaw = getYaw(poses[0].pose);
    return match;
  }

  const bool has_s = plan_s_.size() == poses.size();
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    if (has_s && (plan_s_[i + 1] < min_s || plan_s_[i] > max_s)) {
      continue;
    }
    const double ax = poses[i].pose.position.x;
    const double ay = poses[i].pose.position.y;
    const double bx = poses[i + 1].pose.position.x;
    const double by = poses[i + 1].pose.position.y;
    const double dx = bx - ax;
    const double dy = by - ay;
    const double len2 = dx * dx + dy * dy;

    double t = 0.0;
    if (len2 > 1e-8) {
      t = std::clamp(((x - ax) * dx + (y - ay) * dy) / len2, 0.0, 1.0);  // 垂足落在线段上
    }
    const double distance = std::hypot(x - (ax + t * dx), y - (ay + t * dy));
    if (distance >= match.distance) {
      continue;
    }

    match.distance = distance;
    if (i + 2 == poses.size() && t > 0.5) {
      match.yaw = getYaw(poses.back().pose);  // 已经贴到最后一段的前半，按目标朝向要求车头
    } else if (len2 > 1e-8) {
      match.yaw = std::atan2(dy, dx);  // 这段路径往哪指
    } else {
      match.yaw = getYaw(poses[i].pose);  // 重合点
    }
    if (has_s) {
      // 沿路径到终点的剩余长度，绕弯时它会一直减小，而直线距离会先变大
      const double segment = plan_s_[i + 1] - plan_s_[i];
      match.progress = plan_s_[i] + t * segment;
      match.remaining = plan_s_.back() - match.progress;
    }
  }
  return match;
}

std::pair<double, double> MyDWAController::pointAtArcLength(double target_s) const
{
  const auto & poses = local_plan_.poses;
  if (poses.empty()) {
    return {0.0, 0.0};
  }
  if (poses.size() == 1 || plan_s_.size() != poses.size() || target_s <= plan_s_.front()) {
    return {poses.front().pose.position.x, poses.front().pose.position.y};
  }
  if (target_s >= plan_s_.back()) {
    return {poses.back().pose.position.x, poses.back().pose.position.y};
  }
  const auto it = std::upper_bound(plan_s_.begin(), plan_s_.end(), target_s);
  const size_t idx = static_cast<size_t>(std::distance(plan_s_.begin(), it));
  const size_t prev = idx - 1;
  const double seg = plan_s_[idx] - plan_s_[prev];
  const double ratio = (seg > 1e-8) ? std::clamp((target_s - plan_s_[prev]) / seg, 0.0, 1.0) : 0.0;
  const auto & a = poses[prev].pose.position;
  const auto & b = poses[idx].pose.position;
  return {a.x + (b.x - a.x) * ratio, a.y + (b.y - a.y) * ratio};
}

// 直接读代价；地图外面当成致命，未知格子返回 NO_INFORMATION 由调用处按统一规则决定。
unsigned char MyDWAController::costAt(double wx, double wy) const
{
  unsigned int mx = 0, my = 0;
  if (!costmap_ || !costmap_->worldToMap(wx, wy, mx, my)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return costmap_->getCost(mx, my);
}

bool MyDWAController::isCenterBlocked(unsigned char cost, bool allow_inscribed) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }
  if (allow_inscribed) {
    return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return cost >= lethal_cost_;
}

bool MyDWAController::isFootprintCellBlocked(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }
  return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
}

double MyDWAController::normalizedCost(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_ ? 0.0 : 1.0;
  }
  return static_cast<double>(cost) / 254.0;
}

// 统计车体轮廓落入真实障碍格 (254) 的点数。
int MyDWAController::footprintCollisionCount(double x, double y, double yaw) const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  int hits = 0;
  for (const auto & point : footprint_) {
    const unsigned char cost = costAt(
      x + c * point.first - s * point.second,
      y + s * point.first + c * point.second);
    if (isFootprintCellBlocked(cost)) {
      ++hits;
    }
  }
  return hits;
}

// 车体轮廓是否撞上：footprint_ 是 base_footprint 下的点，按 yaw 旋转后再查代价。
// 轮廓点只看 254（真实障碍格），未知格按 allow_unknown_ 统一处理。
bool MyDWAController::footprintCollides(double x, double y, double yaw) const
{
  return footprintCollisionCount(x, y, yaw) > 0;
}

// 返回 true = 这个点不能走。
bool MyDWAController::inCollision(double wx, double wy) const
{
  return isCenterBlocked(costAt(wx, wy), /*allow_inscribed=*/false);
}

// 全程检查轨迹（从第 1 步到末端每一步）的中心点与车体轮廓。
bool MyDWAController::trajectoryCollides(
  const std::vector<Pose2D> & traj, bool allow_inscribed_center) const
{
  const bool use_footprint = check_footprint_ && footprint_.size() >= 3;
  for (size_t k = 1; k < traj.size(); ++k) {
    if (isCenterBlocked(costAt(traj[k].x, traj[k].y), allow_inscribed_center)) {
      return true;
    }
    if (use_footprint && footprintCollides(traj[k].x, traj[k].y, traj[k].yaw)) {
      return true;
    }
  }
  return false;
}

// 按底盘加减速限制预测。急停或掉头指令生效前，车身仍会向原方向移动。
std::vector<Pose2D> MyDWAController::projectTrajectory(
  const Pose2D & start, const geometry_msgs::msg::Twist & velocity,
  double vx, double wz, double duration) const
{
  std::vector<Pose2D> traj;
  const double clamped_duration = std::max(duration, sim_granularity_);
  const int steps = std::max(1, static_cast<int>(std::ceil(clamped_duration / sim_granularity_)));
  const double dt = clamped_duration / static_cast<double>(steps);
  const auto next_speed = [dt](double current, double target, double accel, double decel) {
      const bool speeding_up = current * target >= 0.0 && std::abs(target) > std::abs(current);
      const double limit = dt * (speeding_up ? std::abs(accel) : std::abs(decel));
      return current + std::clamp(target - current, -limit, limit);
    };
  Pose2D p = start;
  double linear = velocity.linear.x;
  double angular = velocity.angular.z;
  traj.reserve(static_cast<size_t>(steps) + 1);
  traj.push_back(p);  // 起点也放进去
  for (int i = 0; i < steps; ++i) {
    const double next_linear = next_speed(linear, vx, acc_lim_x_, decel_lim_x_);
    const double next_angular = next_speed(angular, wz, acc_lim_theta_, decel_lim_theta_);
    const double distance = 0.5 * (linear + next_linear) * dt;
    const double turn = 0.5 * (angular + next_angular) * dt;
    p.x += distance * std::cos(p.yaw + 0.5 * turn);
    p.y += distance * std::sin(p.yaw + 0.5 * turn);
    p.yaw += turn;
    traj.push_back(p);
    linear = next_linear;
    angular = next_angular;
  }
  return traj;
}

geometry_msgs::msg::TwistStamped MyDWAController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto cmd = makeCmd(pose);  // 先是零速度，后面只改 twist

  if (global_plan_.poses.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Empty global plan, commanding zero velocity");
    return cmd;  // 没有路径，停车
  }

  // AMCL 的 map -> odom 会变化，每周期重新变换整条路径，不能直接比较 map 和 odom 数值。
  local_plan_ = global_plan_;
  const auto target_frame = costmap_ros_->getGlobalFrameID();
  if (pose.header.frame_id != target_frame) {
    throw nav2_core::PlannerException("DWA robot pose is not in the local costmap frame");
  }
  if (global_plan_.header.frame_id != target_frame) {
    try {
      const auto transform = tf_->lookupTransform(
        target_frame, global_plan_.header.frame_id, tf2::TimePointZero);
      for (auto & point : local_plan_.poses) {
        geometry_msgs::msg::PoseStamped transformed;
        tf2::doTransform(point, transformed, transform);
        point = transformed;
      }
      local_plan_.header.frame_id = target_frame;
    } catch (const tf2::TransformException & ex) {
      throw nav2_core::PlannerException(std::string("DWA path transform failed: ") + ex.what());
    }
  }
  // 到点判断交给 goal_checker，这里不再自己算距离
  const auto & goal_pose = local_plan_.poses.back().pose;
  if (goal_checker != nullptr &&
    goal_checker->isGoalReached(pose.pose, goal_pose, velocity))
  {
    return cmd;  // 已经到了，停车
  }

  cmd.twist = computeBestTwist(pose, velocity);
  return cmd;
}

// 脱困模式：允许小幅倒车，允许中心点暂时停留在膨胀带 (253) 内脱离，
// 但全程仍严格禁止中心压入真实障碍 (254) 或穿墙。若当前位置轮廓尚未擦边，
// 沿途轮廓也必须完全无撞；若当前位置轮廓已略微擦边（如贴近墙角），则要求沿途撞点数不增
// 且脱困末端完全脱离障碍。若没有任何有效脱困轨迹，则抛出 PlannerException 交由 Nav2 恢复。
geometry_msgs::msg::Twist MyDWAController::escapeTwist(
  const Pose2D & start, const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::Twist best;
  // 脱困允许采样倒车和全范围转向，预测时仍会先减速再倒车。
  const double vx_hi = std::min(max_vel_x_, speed_limit_);
  const double vx_lo = std::min(vx_hi, -escape_reverse_speed_);
  const double wz_hi = max_vel_theta_;
  const double wz_lo = -max_vel_theta_;
  const int nvx = std::max(1, vx_samples_);
  const int nwz = std::max(1, vtheta_samples_);
  const double vx_step = (nvx > 1) ? (vx_hi - vx_lo) / static_cast<double>(nvx - 1) : 0.0;
  const double wz_step = (nwz > 1) ? (wz_hi - wz_lo) / static_cast<double>(nwz - 1) : 0.0;

  const bool use_footprint = check_footprint_ && footprint_.size() >= 3;
  const int start_fp_hits = use_footprint ? footprintCollisionCount(start.x, start.y, start.yaw) : 0;
  // 脱困用较短的预测时域（0.45 s），防止窄走廊倒车时过早碰到后墙
  const double escape_duration = std::min(sim_time_, 0.45);

  double best_score = -std::numeric_limits<double>::infinity();
  bool found = false;
  for (int i = 0; i < nvx; ++i) {
    const double vx = vx_lo + vx_step * static_cast<double>(i);
    for (int j = 0; j < nwz; ++j) {
      const double wz = wz_lo + wz_step * static_cast<double>(j);
      // 脱困必须有实际脱出动作，不能选近零速度原地僵死
      if (std::abs(vx) < 0.03 && std::abs(wz) < 0.15) {
        continue;
      }
      const auto traj = projectTrajectory(start, velocity, vx, wz, escape_duration);
      bool hit = false;
      double max_norm_cost = 0.0;
      for (size_t k = 1; k < traj.size(); ++k) {
        const unsigned char center_cost = costAt(traj[k].x, traj[k].y);
        if (isCenterBlocked(center_cost, /*allow_inscribed=*/true)) {
          hit = true;
          break;
        }
        max_norm_cost = std::max(max_norm_cost, normalizedCost(center_cost));
        if (use_footprint) {
          const int fp_hits = footprintCollisionCount(traj[k].x, traj[k].y, traj[k].yaw);
          if (start_fp_hits == 0) {
            if (fp_hits > 0) {
              hit = true;
              break;
            }
          } else {
            // 起点已擦边时：不允许撞点数增加，且轨迹末端必须完全脱离障碍
            if (fp_hits > start_fp_hits || (k + 1 == traj.size() && fp_hits > 0)) {
              hit = true;
              break;
            }
          }
        }
      }
      if (hit) {
        continue;
      }
      const auto & end = traj.back();
      const double end_norm_cost = normalizedCost(costAt(end.x, end.y));
      // 优先选择末端代价低、沿途远离障碍的安全轨迹；代价接近时偏向倒车脱开
      const double score = -end_norm_cost - 0.5 * max_norm_cost - 0.05 * vx;
      if (!found || score > best_score) {
        best_score = score;
        found = true;
        best.linear.x = vx;
        best.angular.z = wz;
      }
    }
  }
  if (!found) {
    throw nav2_core::PlannerException("DWA found no collision-free escape trajectory");
  }
  return best;
}

geometry_msgs::msg::Twist MyDWAController::computeBestTwist(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::Twist best;  // 默认全 0
  if (!costmap_) {
    throw nav2_core::PlannerException("DWA local costmap is null");
  }
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap_->getMutex()));

  Pose2D start;
  start.x = pose.pose.position.x;
  start.y = pose.pose.position.y;
  start.yaw = getYaw(pose.pose);

  // 车心已经在膨胀带或致命格：先尝试带轮廓碰撞检查的安全脱困
  const unsigned char start_cost = costAt(start.x, start.y);
  if (isCenterBlocked(start_cost, /*allow_inscribed=*/false)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "Robot center is in blocked cost (%u), escaping", start_cost);
    return escapeTwist(start, velocity);
  }

  // 位置已经进到点容差：只原地转到目标朝向，不再平移，但仍须检查非对称车体扫过区域。
  const auto & goal_pose = local_plan_.poses.back().pose;
  const double goal_distance =
    std::hypot(goal_pose.position.x - start.x, goal_pose.position.y - start.y);
  if (goal_distance <= goal_tolerance_) {
    const double yaw_error = normAngle(getYaw(goal_pose) - start.yaw);
    if (std::abs(yaw_error) <= goal_yaw_tolerance_) {
      return best;  // 位置和朝向都够了，交给 goal_checker 收尾
    }
    const double decel_theta = std::abs(decel_lim_theta_);
    const double wz_hi = std::min(max_vel_theta_, velocity.angular.z + acc_lim_theta_ * window_dt_);
    const double wz_lo = std::max(-max_vel_theta_, velocity.angular.z - decel_theta * window_dt_);
    const double candidate_wz = std::clamp(2.0 * yaw_error, wz_lo, wz_hi);
    const double rot_duration = std::min(
      sim_time_, std::abs(yaw_error) / std::max(std::abs(candidate_wz), 1e-3));
    const auto rot_traj = projectTrajectory(start, velocity, 0.0, candidate_wz, rot_duration);
    if (trajectoryCollides(rot_traj, /*allow_inscribed_center=*/true)) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "In-place goal rotation collides with footprint, attempting safe escape");
      return escapeTwist(start, velocity);
    }
    best.angular.z = candidate_wz;
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000, "At goal, turning %.2f rad in place", yaw_error);
    return best;
  }

  // 沿路径的累计弧长。打分用"剩余路径长度"而不是到终点的直线距离：
  // 房子里的路径要绕墙，拐角处直着走反而离终点更远，用直线距离会让车停在拐角不动。
  plan_s_.assign(local_plan_.poses.size(), 0.0);
  for (size_t idx = 1; idx < local_plan_.poses.size(); ++idx) {
    const auto & a = local_plan_.poses[idx - 1].pose.position;
    const auto & b = local_plan_.poses[idx].pose.position;
    plan_s_[idx] = plan_s_[idx - 1] + std::hypot(b.x - a.x, b.y - a.y);
  }
  const auto robot_match = matchPath(start.x, start.y);
  const double match_min_s = std::max(0.0, robot_match.progress - 0.5);
  const double match_max_s = robot_match.progress + std::max(max_vel_x_, 0.5) * sim_time_ + 1.5;

  // 动态窗口：当前速度 ± 加/减速度 * window_dt_，再卡在速度边界里
  const double dt = window_dt_;
  const double decel_x = std::abs(decel_lim_x_);
  const double decel_theta = std::abs(decel_lim_theta_);
  const double vx_hi = std::min({max_vel_x_, speed_limit_,
                               velocity.linear.x + acc_lim_x_ * dt});  // 线速度上边界
  const double vx_lo = std::max(min_vel_x_,
                                velocity.linear.x - decel_x * dt);     // 线速度下边界
  const double wz_hi = std::min(max_vel_theta_,
                                velocity.angular.z + acc_lim_theta_ * dt);  // 角速度上边界
  const double wz_lo = std::max(-max_vel_theta_,
                                velocity.angular.z - decel_theta * dt);     // 角速度下边界
  if (vx_lo > vx_hi || wz_lo > wz_hi) {
    return escapeTwist(start, velocity);
  }

  const auto & goal = local_plan_.poses.back().pose.position;
  const int nvx = std::max(1, vx_samples_);
  const int nwz = std::max(1, vtheta_samples_);
  const double vx_step = (nvx > 1) ? (vx_hi - vx_lo) / static_cast<double>(nvx - 1) : 0.0;  // 相邻采样间隔
  const double wz_step = (nwz > 1) ? (wz_hi - wz_lo) / static_cast<double>(nwz - 1) : 0.0;

  double best_score = -std::numeric_limits<double>::infinity();
  bool found = false;
  int valid_count = 0;
  double best_path = 0.0;
  double best_goal = 0.0;
  double best_head = 0.0;

  for (int i = 0; i < nvx; ++i) {
    const double vx = vx_lo + vx_step * static_cast<double>(i);
    for (int j = 0; j < nwz; ++j) {
      const double wz = wz_lo + wz_step * static_cast<double>(j);

      const auto traj = projectTrajectory(start, velocity, vx, wz, sim_time_);
      if (trajectoryCollides(traj, /*allow_inscribed_center=*/false)) {
        continue;
      }
      ++valid_count;

      double max_norm_cost = 0.0;
      for (size_t k = 1; k < traj.size(); ++k) {
        max_norm_cost = std::max(max_norm_cost, normalizedCost(costAt(traj[k].x, traj[k].y)));
      }

      // 在前向弧长窗口内匹配轨迹末端：离路径、剩余弧长、前瞻朝向误差、速度及障碍物余量
      const auto & end = traj.back();
      auto match = matchPath(end.x, end.y, match_min_s, match_max_s);
      if (!std::isfinite(match.distance)) {
        match = matchPath(end.x, end.y);
      }
      double target_yaw = match.yaw;
      if (heading_lookahead_ > 0.0 && match.remaining > goal_tolerance_ && !plan_s_.empty()) {
        // 沿路径前瞻 heading_lookahead_ 米取朝向：在 90° 拐角前就提前对准新通道，避免原地停死。
        const double lookahead_s = std::min(plan_s_.back(), match.progress + heading_lookahead_);
        const auto lookahead_pt = pointAtArcLength(lookahead_s);
        const double ldx = lookahead_pt.first - end.x;
        const double ldy = lookahead_pt.second - end.y;
        if (std::hypot(ldx, ldy) > 0.05) {
          target_yaw = std::atan2(ldy, ldx);
        }
      }
      const double heading_error = std::abs(normAngle(end.yaw - target_yaw));
      const double score =
        -path_weight_ * match.distance -
        goal_weight_ * match.remaining -
        heading_weight_ * heading_error * heading_error +
        velocity_weight_ * vx -
        obstacle_weight_ * max_norm_cost;

      if (!found || score > best_score) {
        best_score = score;
        found = true;
        best_path = match.distance;
        best_goal = match.remaining;
        best_head = heading_error;
        best.linear.x = vx;   // 留下这一对速度
        best.angular.z = wz;
      }
    }
  }

  // 车还在走时，允许先刹停。车和指令都接近零速时才尝试脱困。
  const bool trapped_at_zero = found &&
    std::abs(best.linear.x) < 0.01 && std::abs(best.angular.z) < 0.05 &&
    std::abs(velocity.linear.x) < 0.01 && std::abs(velocity.angular.z) < 0.05;
  if (!found || trapped_at_zero) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "DWA %s, attempting collision-checked escape",
      found ? "trapped at zero velocity" : "found no valid trajectory");
    return escapeTwist(start, velocity);
  }
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000,
    "DWA pose=(%.2f,%.2f) goal=(%.2f,%.2f) vx=%.2f wz=%.2f "
    "path=%.2f remain=%.2f head=%.2f valid=%d",
    start.x, start.y, goal.x, goal.y,
    best.linear.x, best.angular.z,
    best_path, best_goal, best_head, valid_count);
  return best;
}

}  // namespace my_nav2_controller

PLUGINLIB_EXPORT_CLASS(my_nav2_controller::MyDWAController, nav2_core::Controller)
