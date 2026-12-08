#include "my_nav2_controller/mpc_controller.hpp"

#include <cmath>
#include <memory>
#include <vector>

#include <gtest/gtest.h>
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace
{

geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  return pose;
}

class TestableMPCController : public my_nav2_controller::MyMPCController
{
public:
  void setup(nav2_costmap_2d::Costmap2D * costmap, bool allow_unknown = true)
  {
    costmap_ = costmap;
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    allow_unknown_ = allow_unknown;
    check_footprint_ = true;
    max_vel_x_ = 0.4;
    min_vel_x_ = 0.0;
    max_vel_theta_ = 1.2;
    acc_lim_x_ = 2.5;
    decel_lim_x_ = -2.5;
    acc_lim_theta_ = 3.2;
    decel_lim_theta_ = -3.2;
    sim_granularity_ = 0.05;
    lethal_cost_ = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    speed_limit_ = max_vel_x_;
    goal_tolerance_ = 0.25;
    goal_yaw_tolerance_ = 0.10;
    escape_reverse_speed_ = 0.25;

    horizon_ = 12;
    dt_ = 0.1;
    max_lat_accel_ = 0.45;
    min_corner_vel_ = 0.12;
    weight_lat_ = 28.0;
    weight_lon_ = 6.0;
    weight_yaw_ = 8.0;
    weight_v_ = 1.0;
    weight_w_ = 0.5;
    weight_dv_ = 4.0;
    weight_dw_ = 2.5;
    terminal_weight_scale_ = 2.0;
    rotate_to_heading_angle_ = 1.0;
    yield_timeout_ = 1.5;
    avoidance_trigger_cost_ = 180;
    admm_max_iters_ = 80;
    last_solution_.resize(0);
    aligning_heading_ = false;
    yielding_ = false;

    footprint_.clear();
    const std::vector<std::pair<double, double>> vertices{
      {0.15, 0.205}, {0.15, -0.205}, {-0.29, -0.205}, {-0.29, 0.205}};
    for (size_t i = 0; i < vertices.size(); ++i) {
      const auto & a = vertices[i];
      const auto & b = vertices[(i + 1) % vertices.size()];
      const double edge = std::hypot(b.first - a.first, b.second - a.second);
      const int steps = std::max(1, static_cast<int>(std::ceil(edge / 0.05)));
      for (int k = 0; k < steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        footprint_.emplace_back(
          a.first + (b.first - a.first) * t, a.second + (b.second - a.second) * t);
      }
    }
  }

  void setLocalPlan(const std::vector<geometry_msgs::msg::PoseStamped> & poses)
  {
    local_plan_.header.frame_id = "odom";
    local_plan_.poses = poses;
  }

  double currentSpeedLimit() const {return speed_limit_;}
  const std::vector<double> & speedProfile() const {return plan_v_ref_;}

  using my_nav2_controller::MyMPCController::buildSpeedProfile;
  using my_nav2_controller::MyMPCController::computeBestTwist;
};

}  // namespace

TEST(MPCControllerTest, AdmmBoxQpMatchesOptimumAndRespectsBounds)
{
  // Minimize 0.5 * ((u0 - 2.0)^2 * 4 + (u1 + 3.0)^2 * 2) subject to:
  //   0.0 <= u0 <= 1.0,  -1.5 <= u1 <= 1.5,  -1.0 <= u1 - u0 <= 1.0
  // Unconstrained optimum is (2.0, -3.0); clamped active solution lies on u0=1.0, u1=0.0?
  // Wait: at u0=0.5, u1=-0.5 -> u1 - u0 = -1.0! Check exact KKT:
  //   grad_0 = 4*(u0 - 2) - lam = 0, grad_1 = 2*(u1 + 3) + lam = 0, u1 - u0 = -1
  //   => 4(u0 - 2) + 2(u0 - 1 + 3) = 0 => 6 u0 - 4 = 0 => u0 = 2/3, u1 = -1/3!
  // Both lie strictly inside [0, 1] x [-1.5, 1.5] with u1 - u0 = -1.0 active!
  Eigen::Matrix2d H;
  H << 4.0, 0.0, 0.0, 2.0;
  Eigen::Vector2d f(-8.0, 6.0);

  Eigen::Matrix<double, 3, 2> A;
  A << 1.0, 0.0,
    0.0, 1.0,
    -1.0, 1.0;
  Eigen::Vector3d lower(0.0, -1.5, -1.0);
  Eigen::Vector3d upper(1.0, 1.5, 1.0);

  const Eigen::VectorXd sol = my_nav2_controller::MyMPCController::solveBoxQpAdmm(
    H, f, A, lower, upper, Eigen::Vector2d::Zero(), 200, 1e-6);
  ASSERT_EQ(sol.size(), 2);
  EXPECT_NEAR(sol(0), 2.0 / 3.0, 1e-3);
  EXPECT_NEAR(sol(1), -1.0 / 3.0, 1e-3);
  EXPECT_GE(sol(1) - sol(0), -1.0 - 1e-3);
}

TEST(MPCControllerTest, CurvatureSpeedProfilePreBrakesBeforeSharpCorner)
{
  nav2_costmap_2d::Costmap2D costmap(160, 160, 0.05, -2.0, -2.0, nav2_costmap_2d::FREE_SPACE);
  TestableMPCController mpc;
  mpc.setup(&costmap);

  // Smooth L-corner: straight along x in [0, 2.0], quarter-circle radius 0.25m, then straight up y.
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for (int i = 0; i <= 35; ++i) {
    poses.push_back(makePose(0.05 * i, 0.0, 0.0));
  }
  for (int i = 1; i <= 10; ++i) {
    const double ang = -0.5 * M_PI + (0.5 * M_PI) * (static_cast<double>(i) / 10.0);
    poses.push_back(makePose(1.75 + 0.25 * std::cos(ang), 0.25 + 0.25 * std::sin(ang), ang + 0.5 * M_PI));
  }
  for (int i = 1; i <= 35; ++i) {
    poses.push_back(makePose(2.0, 0.25 + 0.05 * i, 0.5 * M_PI));
  }
  mpc.setLocalPlan(poses);
  mpc.buildSpeedProfile(0.4, 0.0);

  const auto & v_ref = mpc.speedProfile();
  ASSERT_EQ(v_ref.size(), poses.size());
  // Straight section cruises near max_vel_x (0.4), corner slows down noticeably (< 0.30), goal is 0.
  EXPECT_GT(v_ref[15], 0.36);
  EXPECT_LT(v_ref[40], 0.30);
  EXPECT_NEAR(v_ref.back(), 0.0, 1e-6);
}

TEST(MPCControllerTest, ClosedLoopMpcTracksCurvedPathWithLowLateralError)
{
  nav2_costmap_2d::Costmap2D costmap(200, 120, 0.05, -1.0, -3.0, nav2_costmap_2d::FREE_SPACE);
  TestableMPCController mpc;
  mpc.setup(&costmap);

  // Smooth sinusoidal S-curve from x = 0 to x = 4.5 m.
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for (int i = 0; i <= 90; ++i) {
    const double x = 0.05 * i;
    const double y = 0.35 * std::sin(0.8 * x);
    const double dy_dx = 0.35 * 0.8 * std::cos(0.8 * x);
    poses.push_back(makePose(x, y, std::atan2(dy_dx, 1.0)));
  }
  mpc.setLocalPlan(poses);

  // Start with noticeable lateral offset (+0.18 m) and yaw error (-0.25 rad).
  double x = 0.0, y = 0.18, yaw = -0.25;
  geometry_msgs::msg::Twist vel;
  vel.linear.x = 0.1;
  vel.angular.z = 0.0;
  const double sim_dt = 0.05;

  for (int step = 0; step < 100; ++step) {
    const auto cmd = mpc.computeBestTwist(makePose(x, y, yaw), vel);
    // Strict kinematic bounds check on every tick.
    EXPECT_GE(cmd.linear.x, -1e-6);
    EXPECT_LE(cmd.linear.x, 0.4 + 1e-6);
    EXPECT_LE(std::abs(cmd.angular.z), 1.2 + 1e-6);
    EXPECT_LE(std::abs(cmd.linear.x - vel.linear.x), 2.5 * 0.1 + 1e-5);
    EXPECT_LE(std::abs(cmd.angular.z - vel.angular.z), 3.2 * 0.1 + 1e-5);

    // Advance ideal unicycle kinematics.
    const double turn = cmd.angular.z * sim_dt;
    x += cmd.linear.x * sim_dt * std::cos(yaw + 0.5 * turn);
    y += cmd.linear.x * sim_dt * std::sin(yaw + 0.5 * turn);
    yaw += turn;
    vel = cmd;
  }

  // After 5 seconds of closed-loop tracking, robot should have advanced > 1.5 m
  // and converged tightly onto y = 0.35 * sin(0.8 * x).
  EXPECT_GT(x, 1.5);
  const double expected_y = 0.35 * std::sin(0.8 * x);
  EXPECT_LT(std::abs(y - expected_y), 0.06);
}

TEST(MPCControllerTest, RotatesInPlaceWhenFacingOppositeToPath)
{
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, -2.0, -2.0, nav2_costmap_2d::FREE_SPACE);
  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setLocalPlan({makePose(0.0, 0.0, 0.0), makePose(1.0, 0.0, 0.0), makePose(2.0, 0.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  const auto cmd = mpc.computeBestTwist(makePose(0.0, 0.0, M_PI - 0.1), vel);
  EXPECT_NEAR(cmd.linear.x, 0.0, 1e-6);
  EXPECT_GT(std::abs(cmd.angular.z), 0.1);
}

TEST(MPCControllerTest, ThrowsPlannerExceptionWhenCompletelyBoxedIn)
{
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int x = 34; x <= 45; ++x) {
    costmap.setCost(x, 36, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(x, 44, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  for (unsigned int y = 36; y <= 44; ++y) {
    costmap.setCost(34, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(44, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  costmap.setCost(40, 40, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  EXPECT_THROW(mpc.computeBestTwist(makePose(2.0, 2.0, 0.0), vel), nav2_core::PlannerException);
}

TEST(MPCControllerTest, SpeedLimitZeroRestoresDefaultMaxSpeed)
{
  nav2_costmap_2d::Costmap2D costmap(40, 40, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setSpeedLimit(50.0, /*percentage=*/true);
  EXPECT_NEAR(mpc.currentSpeedLimit(), 0.2, 1e-6);
  mpc.setSpeedLimit(0.0, /*percentage=*/false);
  EXPECT_NEAR(mpc.currentSpeedLimit(), 0.4, 1e-6);
}

TEST(MPCControllerTest, ActivelyDodgesAroundDynamicObstacleIntoOpenSideLane)
{
  nav2_costmap_2d::Costmap2D costmap(100, 100, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Put an oncoming pedestrian directly ahead at x in [2.40, 2.75], y in [1.80, 2.20],
  // AND wall off the upper side (y >= 2.35) so only the lower open lane (y < 1.80) is clear!
  for (unsigned int x = 48; x <= 55; ++x) {
    for (unsigned int y = 36; y <= 44; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  for (unsigned int x = 0; x < 100; ++x) {
    for (unsigned int y = 48; y < 56; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0), makePose(4.0, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  vel.linear.x = 0.25;
  const auto cmd = mpc.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
  // Must actively steer right (negative wz) into the open lower lane instead of sitting still!
  EXPECT_LT(cmd.angular.z, -0.2);
}

TEST(MPCControllerTest, YieldsSmoothlyInNarrowCorridorWhenNoSidePassageExists)
{
  nav2_costmap_2d::Costmap2D costmap(100, 100, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Tight 0.65m corridor walled on both sides (y <= 1.65 and y >= 2.35), blocked ahead at x = 2.25
  // and blocked behind at x = 1.60 so no active forward/reverse avoidance arc fits, while stopping
  // right here is completely collision-free and safe!
  for (unsigned int x = 0; x < 100; ++x) {
    for (unsigned int y = 0; y <= 33; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    for (unsigned int y = 47; y < 100; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  for (unsigned int y = 34; y <= 46; ++y) {
    for (unsigned int x = 44; x <= 48; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    for (unsigned int x = 31; x <= 33; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0), makePose(4.0, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  vel.linear.x = 0.05;
  const auto yield_cmd = mpc.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
  EXPECT_NEAR(yield_cmd.linear.x, 0.0, 1e-6);
  EXPECT_NEAR(yield_cmd.angular.z, 0.0, 1e-6);
}

TEST(MPCControllerTest, ProactivelySteersAroundOncomingObstacleOneMeterAhead)
{
  nav2_costmap_2d::Costmap2D costmap(100, 100, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Pedestrian 1.0m ahead on the path at x in [2.95, 3.25], y in [1.80, 2.20], upper lane walled.
  // Even before the short 0.48m MPC rollout collides, active avoidance must proactively initiate
  // a smooth detour into the open lower lane (negative wz) while maintaining forward progress!
  for (unsigned int x = 59; x <= 65; ++x) {
    for (unsigned int y = 36; y <= 44; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  for (unsigned int x = 0; x < 100; ++x) {
    for (unsigned int y = 48; y < 56; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  TestableMPCController mpc;
  mpc.setup(&costmap);
  mpc.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0), makePose(4.5, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  vel.linear.x = 0.35;
  const auto cmd = mpc.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
  EXPECT_GT(cmd.linear.x, 0.10);
  EXPECT_LT(cmd.angular.z, -0.2);
}
