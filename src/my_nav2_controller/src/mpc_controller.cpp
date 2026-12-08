// 局部控制：LTV-MPC + 曲率前瞻速度规划。
// 每周期流程：
//   1. 将全局路径变换到局部代价地图坐标系，计算曲率与前后向速度曲线（进弯提前减速）
//   2. 在预测时域 N 步上构造 Frenet 误差加权 LTV 状态方程与带速度/加速度约束的凸 QP
//   3. 用超松弛 ADMM 求解最优控制序列并热启动下一周期
//   4. 沿非线性运动学滚动预测轨迹并逐点校验整车足迹，遇局部障碍先降速/转向回退，必要时安全脱困

#include "my_nav2_controller/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace my_nav2_controller
{

void MyMPCController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();

  footprint_.clear();
  body_center_x_ = 0.0;
  const auto vertices = costmap_ros->getRobotFootprint();
  if (!vertices.empty()) {
    double min_fx = vertices.front().x;
    double max_fx = vertices.front().x;
    for (const auto & v : vertices) {
      min_fx = std::min(min_fx, v.x);
      max_fx = std::max(max_fx, v.x);
    }
    body_center_x_ = 0.5 * (min_fx + max_fx);
  }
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
  predicted_path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
    "/mpc/predicted_trajectory", rclcpp::QoS(1));

  auto declare = [&](const std::string & key, auto value) {
      nav2_util::declare_parameter_if_not_declared(
        node, name + "." + key, rclcpp::ParameterValue(value));
    };
  declare("max_vel_x", 0.4);
  declare("min_vel_x", 0.0);
  declare("max_vel_theta", 1.2);
  declare("acc_lim_x", 2.5);
  declare("decel_lim_x", -2.5);
  declare("acc_lim_theta", 3.2);
  declare("decel_lim_theta", -3.2);
  declare("sim_granularity", 0.05);
  declare("lethal_cost", 253);
  declare("goal_tolerance", 0.25);
  declare("goal_yaw_tolerance", 0.10);
  declare("escape_reverse_speed", 0.25);
  declare("check_footprint", true);
  declare("allow_unknown", true);

  declare("mpc_horizon", 12);
  declare("mpc_dt", 0.1);
  declare("mpc_max_lat_accel", 0.45);
  declare("mpc_min_corner_vel", 0.12);
  declare("mpc_weight_lat", 28.0);
  declare("mpc_weight_lon", 6.0);
  declare("mpc_weight_yaw", 8.0);
  declare("mpc_weight_v", 1.0);
  declare("mpc_weight_w", 0.5);
  declare("mpc_weight_dv", 4.0);
  declare("mpc_weight_dw", 2.5);
  declare("mpc_terminal_weight_scale", 2.0);
  declare("mpc_rotate_to_heading_angle", 1.0);
  declare("mpc_yield_timeout", 1.5);
  declare("mpc_avoidance_trigger_cost", 130);
  declare("mpc_admm_max_iters", 80);

  node->get_parameter(name + ".max_vel_x", max_vel_x_);
  node->get_parameter(name + ".min_vel_x", min_vel_x_);
  node->get_parameter(name + ".max_vel_theta", max_vel_theta_);
  node->get_parameter(name + ".acc_lim_x", acc_lim_x_);
  node->get_parameter(name + ".decel_lim_x", decel_lim_x_);
  node->get_parameter(name + ".acc_lim_theta", acc_lim_theta_);
  node->get_parameter(name + ".decel_lim_theta", decel_lim_theta_);
  node->get_parameter(name + ".sim_granularity", sim_granularity_);
  int lethal_cost = 253;
  node->get_parameter(name + ".lethal_cost", lethal_cost);
  lethal_cost_ = static_cast<unsigned int>(std::clamp(lethal_cost, 0, 254));
  node->get_parameter(name + ".goal_tolerance", goal_tolerance_);
  node->get_parameter(name + ".goal_yaw_tolerance", goal_yaw_tolerance_);
  node->get_parameter(name + ".escape_reverse_speed", escape_reverse_speed_);
  node->get_parameter(name + ".check_footprint", check_footprint_);
  node->get_parameter(name + ".allow_unknown", allow_unknown_);

  node->get_parameter(name + ".mpc_horizon", horizon_);
  node->get_parameter(name + ".mpc_dt", dt_);
  node->get_parameter(name + ".mpc_max_lat_accel", max_lat_accel_);
  node->get_parameter(name + ".mpc_min_corner_vel", min_corner_vel_);
  node->get_parameter(name + ".mpc_weight_lat", weight_lat_);
  node->get_parameter(name + ".mpc_weight_lon", weight_lon_);
  node->get_parameter(name + ".mpc_weight_yaw", weight_yaw_);
  node->get_parameter(name + ".mpc_weight_v", weight_v_);
  node->get_parameter(name + ".mpc_weight_w", weight_w_);
  node->get_parameter(name + ".mpc_weight_dv", weight_dv_);
  node->get_parameter(name + ".mpc_weight_dw", weight_dw_);
  node->get_parameter(name + ".mpc_terminal_weight_scale", terminal_weight_scale_);
  node->get_parameter(name + ".mpc_rotate_to_heading_angle", rotate_to_heading_angle_);
  node->get_parameter(name + ".mpc_yield_timeout", yield_timeout_);
  int avoid_cost = 180;
  node->get_parameter(name + ".mpc_avoidance_trigger_cost", avoid_cost);
  avoidance_trigger_cost_ = static_cast<unsigned int>(std::clamp(avoid_cost, 1, 253));
  node->get_parameter(name + ".mpc_admm_max_iters", admm_max_iters_);

  horizon_ = std::clamp(horizon_, 3, 30);
  dt_ = std::max(dt_, 0.02);
  sim_granularity_ = std::max(sim_granularity_, 0.01);
  max_lat_accel_ = std::max(max_lat_accel_, 0.05);
  min_corner_vel_ = std::clamp(min_corner_vel_, 0.05, std::max(max_vel_x_, 0.05));
  yield_timeout_ = std::max(yield_timeout_, 0.0);
  admm_max_iters_ = std::clamp(admm_max_iters_, 10, 300);
  speed_limit_ = max_vel_x_;
  last_solution_.resize(0);
  aligning_heading_ = false;
  yielding_ = false;

  RCLCPP_INFO(
    logger_,
    "Configuring plugin %s of type MyMPCController (N=%d, dt=%.2fs)",
    name_.c_str(), horizon_, dt_);
}

void MyMPCController::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up plugin %s of type MyMPCController", name_.c_str());
  predicted_path_pub_.reset();
  costmap_ = nullptr;
}

void MyMPCController::activate()
{
  RCLCPP_INFO(logger_, "Activating plugin %s of type MyMPCController", name_.c_str());
  if (predicted_path_pub_) {
    predicted_path_pub_->on_activate();
  }
}

void MyMPCController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating plugin %s of type MyMPCController", name_.c_str());
  if (predicted_path_pub_) {
    predicted_path_pub_->on_deactivate();
  }
}

void MyMPCController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  last_solution_.resize(0);
  aligning_heading_ = false;
}

void MyMPCController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit == 0.0) {
    speed_limit_ = max_vel_x_;
  } else if (percentage) {
    speed_limit_ = std::clamp(max_vel_x_ * speed_limit / 100.0, 0.0, max_vel_x_);
  } else {
    speed_limit_ = std::clamp(speed_limit, 0.0, max_vel_x_);
  }
}

geometry_msgs::msg::TwistStamped MyMPCController::makeCmd(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = pose.header.frame_id;
  return cmd;
}

double MyMPCController::getYaw(const geometry_msgs::msg::Pose & pose)
{
  return tf2::getYaw(pose.orientation);
}

double MyMPCController::normAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

Eigen::VectorXd MyMPCController::solveBoxQpAdmm(
  const Eigen::MatrixXd & H,
  const Eigen::VectorXd & f,
  const Eigen::MatrixXd & A,
  const Eigen::VectorXd & lower,
  const Eigen::VectorXd & upper,
  const Eigen::VectorXd & warm_start,
  int max_iters,
  double tol)
{
  const Eigen::Index n = f.size();
  const Eigen::Index m = A.rows();
  if (n == 0) {
    return Eigen::VectorXd();
  }
  if (m == 0) {
    return H.ldlt().solve(-f);
  }

  const double mean_diag = std::max(H.diagonal().mean(), 1e-3);
  const double rho = std::clamp(0.2 * mean_diag, 1.0, 50.0);
  constexpr double kAlpha = 1.6;  // OSQP 超松弛系数

  const Eigen::MatrixXd At = A.transpose();
  Eigen::MatrixXd M = H + rho * (At * A);
  M.diagonal().array() += 1e-8;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(M);

  Eigen::VectorXd u = (warm_start.size() == n) ? warm_start : Eigen::VectorXd::Zero(n);
  Eigen::VectorXd z = (A * u).cwiseMax(lower).cwiseMin(upper);
  Eigen::VectorXd y = Eigen::VectorXd::Zero(m);

  for (int iter = 0; iter < max_iters; ++iter) {
    const Eigen::VectorXd rhs = -f + rho * (At * (z - y));
    u = ldlt.solve(rhs);

    const Eigen::VectorXd Au = A * u;
    const Eigen::VectorXd z_prev = z;
    const Eigen::VectorXd Au_hat = kAlpha * Au + (1.0 - kAlpha) * z_prev;
    z = (Au_hat + y).cwiseMax(lower).cwiseMin(upper);
    y += Au_hat - z;

    if ((iter & 3) == 3) {
      const double r_primal = (Au - z).lpNorm<Eigen::Infinity>();
      const double r_dual = rho * (At * (z - z_prev)).lpNorm<Eigen::Infinity>();
      if (r_primal <= tol && r_dual <= tol) {
        break;
      }
    }
  }
  return u;
}

MyMPCController::PathMatch MyMPCController::matchPath(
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
      t = std::clamp(((x - ax) * dx + (y - ay) * dy) / len2, 0.0, 1.0);
    }
    const double distance = std::hypot(x - (ax + t * dx), y - (ay + t * dy));
    if (distance >= match.distance) {
      continue;
    }

    match.distance = distance;
    if (i + 2 == poses.size() && t > 0.5) {
      match.yaw = getYaw(poses.back().pose);
    } else if (len2 > 1e-8) {
      match.yaw = std::atan2(dy, dx);
    } else {
      match.yaw = getYaw(poses[i].pose);
    }
    if (has_s) {
      const double segment = plan_s_[i + 1] - plan_s_[i];
      match.progress = plan_s_[i] + t * segment;
      match.remaining = plan_s_.back() - match.progress;
    }
  }
  return match;
}

void MyMPCController::buildSpeedProfile(double current_speed, double start_progress)
{
  const size_t n = local_plan_.poses.size();
  plan_s_.assign(n, 0.0);
  plan_yaw_.assign(n, 0.0);
  plan_curvature_.assign(n, 0.0);
  plan_v_ref_.assign(n, 0.0);
  if (n == 0) {
    return;
  }
  if (n == 1) {
    plan_yaw_[0] = getYaw(local_plan_.poses[0].pose);
    return;
  }

  for (size_t i = 1; i < n; ++i) {
    const auto & a = local_plan_.poses[i - 1].pose.position;
    const auto & b = local_plan_.poses[i].pose.position;
    plan_s_[i] = plan_s_[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
  }

  for (size_t i = 0; i < n; ++i) {
    const size_t prev = (i > 0) ? (i - 1) : 0;
    const size_t next = (i + 1 < n) ? (i + 1) : (n - 1);
    const double dx =
      local_plan_.poses[next].pose.position.x - local_plan_.poses[prev].pose.position.x;
    const double dy =
      local_plan_.poses[next].pose.position.y - local_plan_.poses[prev].pose.position.y;
    if (std::hypot(dx, dy) > 1e-6) {
      plan_yaw_[i] = std::atan2(dy, dx);
    } else {
      plan_yaw_[i] = getYaw(local_plan_.poses[i].pose);
    }
  }
  // 末端点保留目标朝向（仅当倒数段很短时平滑衔接）
  if (n >= 2 && (plan_s_[n - 1] - plan_s_[n - 2]) < 1e-4) {
    plan_yaw_[n - 1] = getYaw(local_plan_.poses.back().pose);
  }

  // 用约 ±0.15 m 窗口估计有符号曲率，抑制离散栅格和样条采样噪声
  const double v_cap = std::max(0.0, std::min(max_vel_x_, speed_limit_));
  const double v_floor = std::min(min_corner_vel_, v_cap);
  for (size_t i = 0; i < n; ++i) {
    size_t i_prev = i;
    while (i_prev > 0 && (plan_s_[i] - plan_s_[i_prev]) < 0.15) {
      --i_prev;
    }
    size_t i_next = i;
    while (i_next + 1 < n && (plan_s_[i_next] - plan_s_[i]) < 0.15) {
      ++i_next;
    }
    const double ds = plan_s_[i_next] - plan_s_[i_prev];
    const double dtheta = normAngle(plan_yaw_[i_next] - plan_yaw_[i_prev]);
    const double kappa = (ds > 1e-3) ? (dtheta / ds) : 0.0;
    plan_curvature_[i] = kappa;

    const double abs_k = std::abs(kappa);
    double v_k = v_cap;
    if (abs_k > 1e-3) {
      const double v_lat = std::sqrt(max_lat_accel_ / abs_k);
      const double v_w = 0.85 * max_vel_theta_ / abs_k;
      v_k = std::min({v_cap, v_lat, v_w});
    }
    plan_v_ref_[i] = std::max(v_k, v_floor);
  }
  plan_v_ref_.back() = 0.0;

  // 反向刹车扫描：弯前与终点前按减速度提前减速
  const double brake_acc = std::max(0.2, 0.55 * std::abs(decel_lim_x_));
  for (size_t i = n - 1; i > 0; --i) {
    const double ds = std::max(0.0, plan_s_[i] - plan_s_[i - 1]);
    const double v_allow = std::sqrt(plan_v_ref_[i] * plan_v_ref_[i] + 2.0 * brake_acc * ds);
    plan_v_ref_[i - 1] = std::min(plan_v_ref_[i - 1], v_allow);
  }

  // 正向加速扫描：从当前位置和当前速度平滑加速，不产生阶跃参考速度
  const double accel_acc = std::max(0.2, 0.70 * std::abs(acc_lim_x_));
  size_t start_idx = 0;
  while (start_idx + 1 < n && plan_s_[start_idx] < start_progress) {
    ++start_idx;
  }
  const double v0 = std::clamp(current_speed, v_floor, v_cap);
  plan_v_ref_[start_idx] = std::min(plan_v_ref_[start_idx], std::max(v0, v_floor));
  for (size_t i = start_idx; i + 1 < n; ++i) {
    const double ds = std::max(0.0, plan_s_[i + 1] - plan_s_[i]);
    const double v_allow = std::sqrt(plan_v_ref_[i] * plan_v_ref_[i] + 2.0 * accel_acc * ds);
    plan_v_ref_[i + 1] = std::min(plan_v_ref_[i + 1], v_allow);
  }
}

MpcReferencePoint MyMPCController::samplePathAt(double target_s) const
{
  MpcReferencePoint pt;
  const size_t n = local_plan_.poses.size();
  if (n == 0) {
    return pt;
  }
  if (n == 1 || target_s <= plan_s_.front()) {
    pt.x = local_plan_.poses.front().pose.position.x;
    pt.y = local_plan_.poses.front().pose.position.y;
    pt.yaw = plan_yaw_.front();
    pt.v = plan_v_ref_.front();
    pt.curvature = plan_curvature_.front();
    pt.w = std::clamp(pt.v * pt.curvature, -max_vel_theta_, max_vel_theta_);
    return pt;
  }
  if (target_s >= plan_s_.back()) {
    pt.x = local_plan_.poses.back().pose.position.x;
    pt.y = local_plan_.poses.back().pose.position.y;
    pt.yaw = plan_yaw_.back();
    pt.v = 0.0;
    pt.curvature = 0.0;
    pt.w = 0.0;
    return pt;
  }

  const auto it = std::upper_bound(plan_s_.begin(), plan_s_.end(), target_s);
  const size_t idx = static_cast<size_t>(std::distance(plan_s_.begin(), it));
  const size_t prev = idx - 1;
  const double seg = plan_s_[idx] - plan_s_[prev];
  const double ratio = (seg > 1e-8) ? std::clamp((target_s - plan_s_[prev]) / seg, 0.0, 1.0) : 0.0;

  const auto & a = local_plan_.poses[prev].pose.position;
  const auto & b = local_plan_.poses[idx].pose.position;
  pt.x = a.x + (b.x - a.x) * ratio;
  pt.y = a.y + (b.y - a.y) * ratio;
  pt.yaw = normAngle(plan_yaw_[prev] + normAngle(plan_yaw_[idx] - plan_yaw_[prev]) * ratio);
  pt.v = plan_v_ref_[prev] + (plan_v_ref_[idx] - plan_v_ref_[prev]) * ratio;
  pt.curvature = plan_curvature_[prev] + (plan_curvature_[idx] - plan_curvature_[prev]) * ratio;
  pt.w = std::clamp(pt.v * pt.curvature, -max_vel_theta_, max_vel_theta_);
  return pt;
}

std::vector<MpcReferencePoint> MyMPCController::buildReferenceHorizon(
  const Pose2D & start, double start_s) const
{
  std::vector<MpcReferencePoint> ref(static_cast<size_t>(horizon_) + 1);
  const double s_end = plan_s_.empty() ? 0.0 : plan_s_.back();
  double s = std::clamp(start_s, 0.0, s_end);

  for (int k = 0; k <= horizon_; ++k) {
    ref[static_cast<size_t>(k)] = samplePathAt(s);
    const double step_v = std::max(ref[static_cast<size_t>(k)].v, 0.08);
    s = std::min(s_end, s + step_v * dt_);
  }

  // 连续展开参考航向角（相对于车体当前 yaw），彻底消除 ±pi 跳变
  ref[0].yaw = start.yaw + normAngle(ref[0].yaw - start.yaw);
  for (int k = 1; k <= horizon_; ++k) {
    ref[static_cast<size_t>(k)].yaw =
      ref[static_cast<size_t>(k - 1)].yaw +
      normAngle(ref[static_cast<size_t>(k)].yaw - ref[static_cast<size_t>(k - 1)].yaw);
  }

  // 用离散前后点反推一致的参考 (v_r, w_r)，使 LTV 线性化在拐角与终点更精准
  const double v_cap = std::max(0.0, std::min(max_vel_x_, speed_limit_));
  for (int k = 0; k < horizon_; ++k) {
    const auto & cur = ref[static_cast<size_t>(k)];
    const auto & nxt = ref[static_cast<size_t>(k + 1)];
    const double chord_v = std::hypot(nxt.x - cur.x, nxt.y - cur.y) / dt_;
    ref[static_cast<size_t>(k)].v = std::clamp(std::min(cur.v, chord_v), min_vel_x_, v_cap);
    const double dyaw = nxt.yaw - cur.yaw;
    ref[static_cast<size_t>(k)].w = std::clamp(dyaw / dt_, -max_vel_theta_, max_vel_theta_);
  }
  return ref;
}

bool MyMPCController::solveMpcHorizon(
  const Pose2D & start,
  const geometry_msgs::msg::Twist & velocity,
  const std::vector<MpcReferencePoint> & ref,
  std::vector<std::pair<double, double>> & controls)
{
  const int N = horizon_;
  if (static_cast<int>(ref.size()) != N + 1) {
    return false;
  }

  const int nx = 3;
  const int nu = 2;
  const int dim_x = nx * N;
  const int dim_u = nu * N;

  std::vector<Eigen::Matrix3d> A_list(static_cast<size_t>(N));
  std::vector<Eigen::Matrix<double, 3, 2>> B_list(static_cast<size_t>(N));
  std::vector<Eigen::Vector3d> c_list(static_cast<size_t>(N));
  Eigen::VectorXd u_ref(dim_u);

  for (int k = 0; k < N; ++k) {
    const auto & rk = ref[static_cast<size_t>(k)];
    const auto & rnext = ref[static_cast<size_t>(k + 1)];
    const double cth = std::cos(rk.yaw);
    const double sth = std::sin(rk.yaw);

    Eigen::Matrix3d Ak = Eigen::Matrix3d::Identity();
    Ak(0, 2) = -rk.v * sth * dt_;
    Ak(1, 2) = rk.v * cth * dt_;
    A_list[static_cast<size_t>(k)] = Ak;

    Eigen::Matrix<double, 3, 2> Bk = Eigen::Matrix<double, 3, 2>::Zero();
    Bk(0, 0) = cth * dt_;
    Bk(1, 0) = sth * dt_;
    Bk(2, 1) = dt_;
    B_list[static_cast<size_t>(k)] = Bk;

    // 离散线性化残差：保证 u = u_ref 时严格对齐参考点列
    c_list[static_cast<size_t>(k)] = Eigen::Vector3d(
      rk.x + rk.v * cth * dt_ - rnext.x,
      rk.y + rk.v * sth * dt_ - rnext.y,
      rk.yaw + rk.w * dt_ - rnext.yaw);

    u_ref(2 * k) = rk.v;
    u_ref(2 * k + 1) = rk.w;
  }

  // 构造堆叠预测矩阵：X_err = S_u * (U - U_ref) + e_free = S_u * U + e_c
  Eigen::MatrixXd Su = Eigen::MatrixXd::Zero(dim_x, dim_u);
  Eigen::VectorXd e_free = Eigen::VectorXd::Zero(dim_x);

  Eigen::Vector3d e_cur(start.x - ref[0].x, start.y - ref[0].y, start.yaw - ref[0].yaw);
  for (int k = 0; k < N; ++k) {
    e_cur = A_list[static_cast<size_t>(k)] * e_cur + c_list[static_cast<size_t>(k)];
    e_free.segment<3>(3 * k) = e_cur;

    Eigen::Matrix3d phi = Eigen::Matrix3d::Identity();
    for (int j = k; j >= 0; --j) {
      Su.block<3, 2>(3 * k, 2 * j) = phi * B_list[static_cast<size_t>(j)];
      if (j > 0) {
        phi = phi * A_list[static_cast<size_t>(j)];
      }
    }
  }
  const Eigen::VectorXd e_c = e_free - Su * u_ref;

  // Frenet 坐标系旋转权重：横向误差 weight_lat_ > 纵向滞后 weight_lon_
  Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(dim_x, dim_x);
  Eigen::MatrixXd R_bar = Eigen::MatrixXd::Zero(dim_u, dim_u);
  Eigen::MatrixXd Rd_bar = Eigen::MatrixXd::Zero(dim_u, dim_u);
  Eigen::MatrixXd D = Eigen::MatrixXd::Zero(dim_u, dim_u);

  for (int k = 0; k < N; ++k) {
    const double scale = (k + 1 == N) ? terminal_weight_scale_ : 1.0;
    const double th = ref[static_cast<size_t>(k + 1)].yaw;
    const double cth = std::cos(th);
    const double sth = std::sin(th);
    Eigen::Matrix2d rot;
    rot << cth, -sth, sth, cth;
    Eigen::Matrix2d q_xy;
    q_xy << weight_lon_, 0.0, 0.0, weight_lat_;

    Eigen::Matrix3d Qk = Eigen::Matrix3d::Zero();
    Qk.topLeftCorner<2, 2>() = scale * (rot * q_xy * rot.transpose());
    Qk(2, 2) = scale * weight_yaw_;
    Q_bar.block<3, 3>(3 * k, 3 * k) = Qk;

    R_bar(2 * k, 2 * k) = weight_v_;
    R_bar(2 * k + 1, 2 * k + 1) = weight_w_;
    Rd_bar(2 * k, 2 * k) = weight_dv_;
    Rd_bar(2 * k + 1, 2 * k + 1) = weight_dw_;

    D.block<2, 2>(2 * k, 2 * k) = Eigen::Matrix2d::Identity();
    if (k > 0) {
      D.block<2, 2>(2 * k, 2 * (k - 1)) = -Eigen::Matrix2d::Identity();
    }
  }

  const double v_max = std::max(min_vel_x_, std::min(max_vel_x_, speed_limit_));
  const double v_prev = std::clamp(velocity.linear.x, min_vel_x_, v_max);
  const double w_prev = std::clamp(velocity.angular.z, -max_vel_theta_, max_vel_theta_);
  Eigen::VectorXd u_prev = Eigen::VectorXd::Zero(dim_u);
  u_prev(0) = v_prev;
  u_prev(1) = w_prev;

  Eigen::MatrixXd H =
    2.0 * (Su.transpose() * Q_bar * Su + R_bar + D.transpose() * Rd_bar * D);
  H = 0.5 * (H + H.transpose());
  const Eigen::VectorXd f =
    2.0 * (Su.transpose() * Q_bar * e_c - R_bar * u_ref - D.transpose() * Rd_bar * u_prev);

  // 约束矩阵：前 2N 行为速度盒约束，后 2N 行为加减速度变化率约束
  Eigen::MatrixXd Ac(2 * dim_u, dim_u);
  Ac.topRows(dim_u) = Eigen::MatrixXd::Identity(dim_u, dim_u);
  Ac.bottomRows(dim_u) = D;

  Eigen::VectorXd lower(2 * dim_u);
  Eigen::VectorXd upper(2 * dim_u);
  const double dv_up = std::abs(acc_lim_x_) * dt_;
  const double dv_dn = std::abs(decel_lim_x_) * dt_;
  const double dw_up = std::abs(acc_lim_theta_) * dt_;
  const double dw_dn = std::abs(decel_lim_theta_) * dt_;

  for (int k = 0; k < N; ++k) {
    lower(2 * k) = min_vel_x_;
    upper(2 * k) = v_max;
    lower(2 * k + 1) = -max_vel_theta_;
    upper(2 * k + 1) = max_vel_theta_;

    if (k == 0) {
      lower(dim_u + 0) = v_prev - dv_dn;
      upper(dim_u + 0) = v_prev + dv_up;
      lower(dim_u + 1) = w_prev - dw_dn;
      upper(dim_u + 1) = w_prev + dw_up;
    } else {
      lower(dim_u + 2 * k) = -dv_dn;
      upper(dim_u + 2 * k) = dv_up;
      lower(dim_u + 2 * k + 1) = -dw_dn;
      upper(dim_u + 2 * k + 1) = dw_up;
    }
  }

  // 用上一周期左移一格的解做热启动
  Eigen::VectorXd warm = u_ref;
  if (last_solution_.size() == dim_u) {
    warm.head(dim_u - 2) = last_solution_.tail(dim_u - 2);
    warm.tail(2) = last_solution_.tail(2);
  }

  Eigen::VectorXd u_opt = solveBoxQpAdmm(H, f, Ac, lower, upper, warm, admm_max_iters_, 1e-4);
  if (u_opt.size() != dim_u || !u_opt.allFinite()) {
    return false;
  }

  // 对首步及各步输出做精确边界投影，确保满足硬约束
  controls.resize(static_cast<size_t>(N));
  double cur_v = v_prev;
  double cur_w = w_prev;
  for (int k = 0; k < N; ++k) {
    const double vk = std::clamp(
      u_opt(2 * k),
      std::max(min_vel_x_, cur_v - dv_dn),
      std::min(v_max, cur_v + dv_up));
    const double wk = std::clamp(
      u_opt(2 * k + 1),
      std::max(-max_vel_theta_, cur_w - dw_dn),
      std::min(max_vel_theta_, cur_w + dw_up));
    u_opt(2 * k) = vk;
    u_opt(2 * k + 1) = wk;
    controls[static_cast<size_t>(k)] = {vk, wk};
    cur_v = vk;
    cur_w = wk;
  }
  last_solution_ = u_opt;
  return true;
}

unsigned char MyMPCController::costAt(double wx, double wy) const
{
  unsigned int mx = 0, my = 0;
  if (!costmap_ || !costmap_->worldToMap(wx, wy, mx, my)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return costmap_->getCost(mx, my);
}

bool MyMPCController::isCenterBlocked(unsigned char cost, bool allow_inscribed) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }
  if (allow_inscribed) {
    return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return cost >= lethal_cost_;
}

bool MyMPCController::isFootprintCellBlocked(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }
  return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
}

int MyMPCController::footprintCollisionCount(double x, double y, double yaw) const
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

bool MyMPCController::footprintCollides(double x, double y, double yaw) const
{
  return footprintCollisionCount(x, y, yaw) > 0;
}

bool MyMPCController::trajectoryCollides(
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

unsigned char MyMPCController::bodyCenterCost(const Pose2D & pose) const
{
  const unsigned char c0 = costAt(pose.x, pose.y);
  if (std::abs(body_center_x_) < 1e-3) {
    return c0;
  }
  const unsigned char c1 = costAt(
    pose.x + body_center_x_ * std::cos(pose.yaw),
    pose.y + body_center_x_ * std::sin(pose.yaw));
  if (c0 == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_ ? c1 : nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  if (c1 == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_ ? c0 : nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return std::max(c0, c1);
}

unsigned char MyMPCController::trajectoryMaxCenterCost(const std::vector<Pose2D> & traj) const
{
  unsigned char max_cost = 0;
  for (size_t k = 1; k < traj.size(); ++k) {
    const unsigned char c = bodyCenterCost(traj[k]);
    if (c == nav2_costmap_2d::NO_INFORMATION) {
      if (!allow_unknown_) {
        return nav2_costmap_2d::LETHAL_OBSTACLE;
      }
      continue;
    }
    max_cost = std::max(max_cost, c);
  }
  return max_cost;
}

double MyMPCController::normalizedCost(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_ ? 0.0 : 1.0;
  }
  return static_cast<double>(cost) / 254.0;
}

double MyMPCController::forwardClearance(
  const Pose2D & pose, double max_dist, double & max_cost_out) const
{
  const bool use_footprint = check_footprint_ && footprint_.size() >= 3;
  const double step = std::max(0.05, sim_granularity_);
  const int steps = std::max(1, static_cast<int>(std::ceil(max_dist / step)));
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  double cleared = 0.0;
  max_cost_out = 0.0;
  for (int i = 1; i <= steps; ++i) {
    const double d = std::min(max_dist, step * static_cast<double>(i));
    const double x = pose.x + d * c;
    const double y = pose.y + d * s;
    const unsigned char cost = costAt(x, y);
    if (isCenterBlocked(cost, /*allow_inscribed=*/false) ||
      (use_footprint && footprintCollides(x, y, pose.yaw)))
    {
      max_cost_out = 1.0;
      return cleared;
    }
    max_cost_out = std::max(max_cost_out, normalizedCost(cost));
    cleared = d;
  }
  return cleared;
}

bool MyMPCController::isPathBlockedAhead(double current_progress, double lookahead_dist) const
{
  if (plan_s_.empty() || local_plan_.poses.empty()) {
    return false;
  }
  const double s_end = std::min(plan_s_.back(), current_progress + lookahead_dist);
  const double step = std::max(0.08, sim_granularity_);
  for (double s = current_progress + 0.15; s <= s_end; s += step) {
    const auto pt = samplePathAt(s);
    if (isCenterBlocked(costAt(pt.x, pt.y), /*allow_inscribed=*/false)) {
      return true;
    }
  }
  return false;
}

bool MyMPCController::computeActiveAvoidanceTwist(
  const Pose2D & start, const geometry_msgs::msg::Twist & velocity,
  double current_progress, bool allow_reverse,
  geometry_msgs::msg::Twist & out_twist,
  std::vector<Pose2D> & out_traj,
  double & out_probe_cost) const
{
  // 全速度域采样目标 (vx, wz)，由 projectConstantTwist 按真实加减速约束积分；
  // 输出指令再限幅到单步动态窗口，既能快速拉出大曲率绕行弧线又保证底盘平滑。
  const double v_cap = std::max(min_vel_x_, std::min(max_vel_x_, speed_limit_));
  const double vx_lo = allow_reverse ? -std::max(0.0, escape_reverse_speed_) : 0.0;
  const double vx_hi = v_cap;
  const double wz_lo = -max_vel_theta_;
  const double wz_hi = max_vel_theta_;
  if (vx_lo > vx_hi || wz_lo > wz_hi) {
    return false;
  }

  const int nvx = allow_reverse ? 11 : 8;
  const int nwz = 21;
  const double vx_step = (vx_hi - vx_lo) / static_cast<double>(nvx - 1);
  const double wz_step = (wz_hi - wz_lo) / static_cast<double>(nwz - 1);
  const double avoid_horizon = std::max(1.3, static_cast<double>(horizon_) * dt_ + 0.1);
  const double probe_dist = 0.70;
  const double remaining_to_goal =
    plan_s_.empty() ? 1.0 : std::max(0.0, plan_s_.back() - current_progress);
  const double min_forward_clear = std::min(0.30, std::max(0.0, remaining_to_goal - goal_tolerance_));
  const double min_s = std::max(0.0, current_progress - 0.5);
  const double max_s = current_progress + 2.5;
  const double lookahead_s = plan_s_.empty() ? 0.0 : std::min(plan_s_.back(), current_progress + 0.80);
  const auto lookahead_pt = samplePathAt(lookahead_s);

  double best_score = -std::numeric_limits<double>::infinity();
  double best_vx = 0.0;
  double best_wz = 0.0;
  out_probe_cost = 1.0;
  bool found = false;

  for (int i = 0; i < nvx; ++i) {
    const double vx = vx_lo + vx_step * static_cast<double>(i);
    for (int j = 0; j < nwz; ++j) {
      const double wz = wz_lo + wz_step * static_cast<double>(j);
      // 主动避障不选原地静止（原地停交给后面的安全礼让逻辑判定）
      if (std::abs(vx) < 0.04 && std::abs(wz) < 0.15) {
        continue;
      }

      const auto traj = projectConstantTwist(start, velocity, vx, wz, avoid_horizon);
      if (trajectoryCollides(traj, /*allow_inscribed_center=*/false)) {
        continue;
      }

      const auto & end = traj.back();
      double probe_cost = 0.0;
      const double cleared = forwardClearance(end, probe_dist, probe_cost);
      // 拒绝“低速直冲障碍前几厘米急停”或“转向贴墙死胡同”的短视解
      if (vx >= -0.02 && cleared < min_forward_clear) {
        continue;
      }

      // 同时衡量全轨迹最大障碍代价、末端障碍代价与末端前方开阔度，把车拉向无障碍空侧通道
      double max_obs = 0.0;
      for (size_t k = 1; k < traj.size(); ++k) {
        max_obs = std::max(max_obs, normalizedCost(bodyCenterCost(traj[k])));
      }
      const double end_obs = normalizedCost(bodyCenterCost(end));

      auto match = matchPath(end.x, end.y, min_s, max_s);
      if (!std::isfinite(match.distance)) {
        match = matchPath(end.x, end.y);
      }
      const double heading_to_goal = std::atan2(lookahead_pt.y - end.y, lookahead_pt.x - end.x);
      const double head_err = std::abs(normAngle(end.yaw - heading_to_goal));

      const double reverse_penalty = (vx < 0.0) ? (0.45 + 0.6 * std::abs(vx)) : 0.0;
      // 原地纯转动不会脱离当前位置，避免“原地左右摆头蹭低代价格”替代真正的前进绕行
      const double in_place_penalty = (std::abs(vx) < 0.05) ? 0.55 : 0.0;
      const double smooth_penalty =
        0.15 * std::abs(vx - velocity.linear.x) + 0.06 * std::abs(wz - velocity.angular.z);
      // 对称迎面相遇时微弱偏好向右避让（靠右通行），防止左右抖动
      const double right_hand_bias = -0.02 * wz;
      const double score =
        -2.6 * max_obs -
        1.6 * end_obs +
        1.8 * (cleared / probe_dist) -
        1.4 * probe_cost -
        1.1 * match.remaining -
        0.45 * match.distance -
        0.25 * head_err +
        0.35 * vx -
        reverse_penalty -
        in_place_penalty -
        smooth_penalty +
        right_hand_bias;

      if (!found || score > best_score) {
        best_score = score;
        found = true;
        best_vx = vx;
        best_wz = wz;
        out_traj = traj;
        out_probe_cost = probe_cost;
      }
    }
  }
  if (!found) {
    return false;
  }

  // 输出指令按平滑执行窗口限幅，下一控制周期会沿所选避障弧线继续加速/转向
  const double dt_cmd = 0.20;
  out_twist.linear.x = std::clamp(
    best_vx,
    std::max(vx_lo, velocity.linear.x - std::abs(decel_lim_x_) * dt_cmd),
    std::min(vx_hi, velocity.linear.x + std::abs(acc_lim_x_) * dt_cmd));
  out_twist.angular.z = std::clamp(
    best_wz,
    std::max(wz_lo, velocity.angular.z - std::abs(decel_lim_theta_) * dt_cmd),
    std::min(wz_hi, velocity.angular.z + std::abs(acc_lim_theta_) * dt_cmd));
  return true;
}

std::vector<Pose2D> MyMPCController::rolloutControlSequence(
  const Pose2D & start,
  const std::vector<std::pair<double, double>> & controls) const
{
  std::vector<Pose2D> traj;
  const int substeps = std::max(1, static_cast<int>(std::ceil(dt_ / sim_granularity_)));
  const double sub_dt = dt_ / static_cast<double>(substeps);
  traj.reserve(controls.size() * static_cast<size_t>(substeps) + 1);
  Pose2D p = start;
  traj.push_back(p);
  for (const auto & u : controls) {
    for (int s = 0; s < substeps; ++s) {
      const double turn = u.second * sub_dt;
      const double dist = u.first * sub_dt;
      p.x += dist * std::cos(p.yaw + 0.5 * turn);
      p.y += dist * std::sin(p.yaw + 0.5 * turn);
      p.yaw += turn;
      traj.push_back(p);
    }
  }
  return traj;
}

std::vector<Pose2D> MyMPCController::projectConstantTwist(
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
  traj.push_back(p);
  for (int i = 0; i < steps; ++i) {
    const double next_linear = next_speed(linear, vx, acc_lim_x_, decel_lim_x_);
    const double next_angular = next_speed(angular, wz, acc_lim_theta_, decel_lim_theta_);
    const double dist = 0.5 * (linear + next_linear) * dt;
    const double turn = 0.5 * (angular + next_angular) * dt;
    p.x += dist * std::cos(p.yaw + 0.5 * turn);
    p.y += dist * std::sin(p.yaw + 0.5 * turn);
    p.yaw += turn;
    traj.push_back(p);
    linear = next_linear;
    angular = next_angular;
  }
  return traj;
}

geometry_msgs::msg::Twist MyMPCController::escapeTwist(
  const Pose2D & start, const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::Twist best;
  const double vx_hi = std::min(max_vel_x_, speed_limit_);
  const double vx_lo = -std::max(0.0, escape_reverse_speed_);
  const double wz_hi = max_vel_theta_;
  const double wz_lo = -max_vel_theta_;
  const int nvx = 9;
  const int nwz = 15;
  const double vx_step = (vx_hi - vx_lo) / static_cast<double>(nvx - 1);
  const double wz_step = (wz_hi - wz_lo) / static_cast<double>(nwz - 1);
  const bool use_footprint = check_footprint_ && footprint_.size() >= 3;
  const int start_hits = use_footprint ? footprintCollisionCount(start.x, start.y, start.yaw) : 0;

  double best_score = -std::numeric_limits<double>::infinity();
  bool found = false;
  // 先用短时域 0.45s 敏捷脱困；若从静止起步被动态障碍贴近车尾，则扩大至 0.70s 保证能彻底拉出安全距
  for (const double escape_time : {0.45, 0.70}) {
    for (int i = 0; i < nvx; ++i) {
      const double vx = vx_lo + vx_step * static_cast<double>(i);
      for (int j = 0; j < nwz; ++j) {
        const double wz = wz_lo + wz_step * static_cast<double>(j);
        if (std::abs(vx) < 0.03 && std::abs(wz) < 0.1) {
          continue;
        }
        const auto traj = projectConstantTwist(start, velocity, vx, wz, escape_time);
        bool safe = true;
        for (size_t k = 1; k < traj.size(); ++k) {
          if (isCenterBlocked(costAt(traj[k].x, traj[k].y), /*allow_inscribed=*/true)) {
            safe = false;
            break;
          }
          if (use_footprint) {
            const int hits = footprintCollisionCount(traj[k].x, traj[k].y, traj[k].yaw);
            if (hits > start_hits) {
              safe = false;
              break;
            }
          }
        }
        if (!safe) {
          continue;
        }
        const auto & end = traj.back();
        if (use_footprint && footprintCollisionCount(end.x, end.y, end.yaw) > 0) {
          continue;
        }
        const unsigned char end_cost = bodyCenterCost(end);
        const double end_penalty = (end_cost == nav2_costmap_2d::NO_INFORMATION)
          ? (allow_unknown_ ? 128.0 : 254.0)
          : static_cast<double>(end_cost);
        const auto match = matchPath(end.x, end.y);
        const double score = -end_penalty - 40.0 * match.distance - 20.0 * match.remaining;
        if (!found || score > best_score) {
          best_score = score;
          found = true;
          best.linear.x = vx;
          best.angular.z = wz;
        }
      }
    }
    if (found) {
      break;
    }
  }
  if (!found) {
    throw nav2_core::PlannerException("MPC found no collision-free escape trajectory");
  }
  return best;
}

void MyMPCController::publishPredictedPath(
  const std::vector<Pose2D> & traj, const std::string & frame_id) const
{
  if (!predicted_path_pub_ || !predicted_path_pub_->is_activated()) {
    return;
  }
  nav_msgs::msg::Path msg;
  msg.header.stamp = clock_->now();
  msg.header.frame_id = frame_id;
  msg.poses.reserve(traj.size());
  for (const auto & p : traj) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg.header;
    ps.pose.position.x = p.x;
    ps.pose.position.y = p.y;
    ps.pose.position.z = 0.0;
    ps.pose.orientation.z = std::sin(0.5 * p.yaw);
    ps.pose.orientation.w = std::cos(0.5 * p.yaw);
    msg.poses.push_back(ps);
  }
  predicted_path_pub_->publish(msg);
}

geometry_msgs::msg::TwistStamped MyMPCController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto cmd = makeCmd(pose);
  if (global_plan_.poses.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Empty global plan, commanding zero velocity");
    return cmd;
  }

  local_plan_.poses.clear();
  local_plan_.header.frame_id = costmap_ros_->getGlobalFrameID();
  local_plan_.header.stamp = pose.header.stamp;
  try {
    const auto transform = tf_->lookupTransform(
      local_plan_.header.frame_id, global_plan_.header.frame_id, tf2::TimePointZero);
    local_plan_.poses.reserve(global_plan_.poses.size());
    for (const auto & plan_pose : global_plan_.poses) {
      geometry_msgs::msg::PoseStamped transformed;
      tf2::doTransform(plan_pose, transformed, transform);
      local_plan_.poses.push_back(transformed);
    }
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "Failed to transform global plan from %s to %s: %s",
      global_plan_.header.frame_id.c_str(), local_plan_.header.frame_id.c_str(), ex.what());
    throw nav2_core::PlannerException(ex.what());
  }

  if (goal_checker &&
    goal_checker->isGoalReached(pose.pose, local_plan_.poses.back().pose, velocity))
  {
    return cmd;
  }

  cmd.twist = computeBestTwist(pose, velocity);
  return cmd;
}

geometry_msgs::msg::Twist MyMPCController::computeBestTwist(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::Twist best;
  if (!costmap_) {
    throw nav2_core::PlannerException("MPC local costmap is null");
  }
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap_->getMutex()));

  Pose2D start{pose.pose.position.x, pose.pose.position.y, getYaw(pose.pose)};

  // 1. 车体几何中心已在膨胀带或致命格：先安全脱困
  const unsigned char start_cost = bodyCenterCost(start);
  if (isCenterBlocked(start_cost, /*allow_inscribed=*/false)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000, "MPC robot center in blocked cost (%u), escaping", start_cost);
    last_solution_.resize(0);
    return escapeTwist(start, velocity);
  }

  // 2. 已进入终点位置容差：原地安全对准目标朝向
  const auto & goal_pose = local_plan_.poses.back().pose;
  const double goal_distance =
    std::hypot(goal_pose.position.x - start.x, goal_pose.position.y - start.y);
  if (goal_distance <= goal_tolerance_) {
    const double yaw_error = normAngle(getYaw(goal_pose) - start.yaw);
    if (std::abs(yaw_error) <= goal_yaw_tolerance_) {
      return best;
    }
    const double wz_hi = std::min(max_vel_theta_, velocity.angular.z + acc_lim_theta_ * dt_);
    const double wz_lo =
      std::max(-max_vel_theta_, velocity.angular.z - std::abs(decel_lim_theta_) * dt_);
    const double candidate_wz = std::clamp(2.0 * yaw_error, wz_lo, wz_hi);
    const double rot_duration = std::min(
      0.8, std::abs(yaw_error) / std::max(std::abs(candidate_wz), 1e-3));
    const auto rot_traj = projectConstantTwist(start, velocity, 0.0, candidate_wz, rot_duration);
    if (trajectoryCollides(rot_traj, /*allow_inscribed_center=*/true)) {
      return escapeTwist(start, velocity);
    }
    best.angular.z = candidate_wz;
    return best;
  }

  // 3. 计算路径弧长、曲率与前后向速度曲线
  plan_s_.assign(local_plan_.poses.size(), 0.0);
  for (size_t i = 1; i < local_plan_.poses.size(); ++i) {
    const auto & a = local_plan_.poses[i - 1].pose.position;
    const auto & b = local_plan_.poses[i].pose.position;
    plan_s_[i] = plan_s_[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
  }
  const auto robot_match = matchPath(start.x, start.y);
  buildSpeedProfile(velocity.linear.x, robot_match.progress);

  // 4. 若初始航向偏差过大（如反方向发目标），先原地安全掉头再交由 LTV-MPC 跟踪
  const double lookahead_s = std::min(plan_s_.back(), robot_match.progress + 0.35);
  const auto lookahead_pt = samplePathAt(lookahead_s);
  const double ldx = lookahead_pt.x - start.x;
  const double ldy = lookahead_pt.y - start.y;
  const double desired_yaw =
    (std::hypot(ldx, ldy) > 0.08) ? std::atan2(ldy, ldx) : robot_match.yaw;
  const double heading_err = normAngle(desired_yaw - start.yaw);
  const double exit_align_angle = 0.45 * rotate_to_heading_angle_;
  if (std::abs(heading_err) > rotate_to_heading_angle_ ||
    (aligning_heading_ && std::abs(heading_err) > exit_align_angle))
  {
    aligning_heading_ = true;
    last_solution_.resize(0);
    const double wz_hi = std::min(max_vel_theta_, velocity.angular.z + acc_lim_theta_ * dt_);
    const double wz_lo =
      std::max(-max_vel_theta_, velocity.angular.z - std::abs(decel_lim_theta_) * dt_);
    const double candidate_wz = std::clamp(2.2 * heading_err, wz_lo, wz_hi);
    const double rot_duration = std::min(
      0.5, std::abs(heading_err) / std::max(std::abs(candidate_wz), 1e-3));
    const auto rot_traj = projectConstantTwist(start, velocity, 0.0, candidate_wz, rot_duration);
    if (!trajectoryCollides(rot_traj, /*allow_inscribed_center=*/false)) {
      best.angular.z = candidate_wz;
      publishPredictedPath(rot_traj, local_plan_.header.frame_id);
      return best;
    }
    return escapeTwist(start, velocity);
  }
  aligning_heading_ = false;

  // 5. 构造前瞻参考轨迹并求解 LTV-MPC QP
  const auto ref = buildReferenceHorizon(start, robot_match.progress);
  std::vector<std::pair<double, double>> controls;
  if (solveMpcHorizon(start, velocity, ref, controls) && !controls.empty()) {
    const auto traj = rolloutControlSequence(start, controls);
    const bool nominal_collides = trajectoryCollides(traj, /*allow_inscribed_center=*/false);
    const unsigned char nominal_max_cost =
      nominal_collides ? nav2_costmap_2d::LETHAL_OBSTACLE : trajectoryMaxCenterCost(traj);
    const bool path_blocked_ahead = isPathBlockedAhead(robot_match.progress, 1.15);

    // 标称 MPC 既无碰撞、未逼近障碍高膨胀区、且前方 1.15m 路径畅通 -> 输出丝滑 MPC 最优控制
    if (!nominal_collides && nominal_max_cost < avoidance_trigger_cost_ && !path_blocked_ahead) {
      yielding_ = false;
      best.linear.x = controls.front().first;
      best.angular.z = controls.front().second;
      publishPredictedPath(traj, local_plan_.header.frame_id);
      RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 2000,
        "MPC pose=(%.2f,%.2f) vx=%.2f wz=%.2f lat_err=%.2f remain=%.2f v_ref=%.2f",
        start.x, start.y, best.linear.x, best.angular.z,
        robot_match.distance, robot_match.remaining, ref.front().v);
      return best;
    }

    // 6. 主动局部避障层：标称轨迹碰障、进入高膨胀区或前方 1.15m 路径被动态障碍截断时，提前主动侧绕
    const auto brake_traj = projectConstantTwist(start, velocity, 0.0, 0.0, 0.50);
    const bool brake_safe =
      !trajectoryCollides(brake_traj, /*allow_inscribed_center=*/false) &&
      trajectoryMaxCenterCost(brake_traj) < avoidance_trigger_cost_;
    const bool allow_reverse = (start_cost >= avoidance_trigger_cost_) || !brake_safe;

    geometry_msgs::msg::Twist avoid_twist;
    std::vector<Pose2D> avoid_traj;
    double avoid_probe_cost = 1.0;
    if (computeActiveAvoidanceTwist(
        start, velocity, robot_match.progress, allow_reverse,
        avoid_twist, avoid_traj, avoid_probe_cost))
    {
      const unsigned char avoid_max_cost = trajectoryMaxCenterCost(avoid_traj);
      const bool avoid_moves = std::abs(avoid_twist.linear.x) >= 0.06;
      const bool early_clear_bypass =
        path_blocked_ahead && avoid_moves &&
        avoid_probe_cost < 0.50 && avoid_max_cost < avoidance_trigger_cost_;
      const bool safer_moving_detour = avoid_moves && (avoid_max_cost + 20 < nominal_max_cost);
      if (nominal_collides || early_clear_bypass || safer_moving_detour) {
        yielding_ = false;
        last_solution_.resize(0);
        publishPredictedPath(avoid_traj, local_plan_.header.frame_id);
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 1000,
          "MPC active obstacle avoidance (nominal_cost=%u path_blocked=%d -> avoid_cost=%u, vx=%.2f, wz=%.2f)",
          nominal_max_cost, static_cast<int>(path_blocked_ahead), avoid_max_cost,
          avoid_twist.linear.x, avoid_twist.angular.z);
        return avoid_twist;
      }
    }

    // 标称只是轻擦膨胀边界或前方 1.15m 被挡但暂无更优侧绕 -> 允许按标称 MPC 谨慎接近或等待全局重规划
    if (!nominal_collides) {
      yielding_ = false;
      best.linear.x = controls.front().first;
      best.angular.z = controls.front().second;
      publishPredictedPath(traj, local_plan_.header.frame_id);
      return best;
    }

    // 7. 若无主动侧绕空间：仅当原地刹停处于低代价安全区（非迎面撞来）时短时礼让，否则立刻安全退让
    if (yield_timeout_ > 0.0) {
      const auto now = clock_->now();
      if (now >= yield_cooldown_until_ && brake_safe) {
        if (!yielding_) {
          yielding_ = true;
          yield_start_time_ = now;
        }
        const double waited = (now - yield_start_time_).seconds();
        if (waited <= yield_timeout_) {
          publishPredictedPath(brake_traj, local_plan_.header.frame_id);
          RCLCPP_INFO_THROTTLE(
            logger_, *clock_, 1000,
            "MPC yielding for obstacle ahead (waited %.1fs / %.1fs)", waited, yield_timeout_);
          return best;
        }
        yield_cooldown_until_ = now + rclcpp::Duration::from_seconds(1.0);
      }
    }
  }

  yielding_ = false;
  RCLCPP_WARN_THROTTLE(
    logger_, *clock_, 2000, "MPC rollout blocked, attempting collision-checked escape");
  last_solution_.resize(0);
  return escapeTwist(start, velocity);
}

}  // namespace my_nav2_controller

PLUGINLIB_EXPORT_CLASS(my_nav2_controller::MyMPCController, nav2_core::Controller)
