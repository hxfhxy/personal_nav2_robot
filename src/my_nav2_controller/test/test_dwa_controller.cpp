#include "my_nav2_controller/dwa_controller.hpp"

#include <cmath>
#include <memory>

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

class TestableDWAController : public my_nav2_controller::MyDWAController
{
public:
  void setup(nav2_costmap_2d::Costmap2D * costmap, bool allow_unknown = true)
  {
    costmap_ = costmap;
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    allow_unknown_ = allow_unknown;
    check_footprint_ = true;
    max_vel_x_ = 0.5;
    min_vel_x_ = 0.0;
    max_vel_theta_ = 1.0;
    acc_lim_x_ = 1.0;
    decel_lim_x_ = -1.0;
    acc_lim_theta_ = 3.2;
    decel_lim_theta_ = -3.2;
    window_dt_ = 0.1;
    sim_time_ = 0.8;
    sim_granularity_ = 0.05;
    vx_samples_ = 11;
    vtheta_samples_ = 11;
    lethal_cost_ = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    speed_limit_ = max_vel_x_;
    goal_tolerance_ = 0.25;
    goal_yaw_tolerance_ = 0.10;
    escape_reverse_speed_ = 0.25;
    obstacle_weight_ = 0.05;

    // Asymmetric robot footprint matching nav2_params.yaml: front +0.22, rear -0.30, half-width 0.21.
    footprint_.clear();
    const std::vector<std::pair<double, double>> vertices{
      {0.22, 0.21}, {0.22, -0.21}, {-0.30, -0.21}, {-0.30, 0.21}};
    for (size_t i = 0; i < vertices.size(); ++i) {
      const auto & a = vertices[i];
      const auto & b = vertices[(i + 1) % vertices.size()];
      const double edge = std::hypot(b.first - a.first, b.second - a.second);
      const int steps = std::max(1, static_cast<int>(std::ceil(edge / 0.05)));
      for (int k = 0; k < steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        footprint_.emplace_back(a.first + (b.first - a.first) * t, a.second + (b.second - a.second) * t);
      }
    }
  }

  void setLocalPlan(const std::vector<geometry_msgs::msg::PoseStamped> & poses)
  {
    local_plan_.header.frame_id = "odom";
    local_plan_.poses = poses;
  }

  double currentSpeedLimit() const {return speed_limit_;}

  using my_nav2_controller::MyDWAController::inCollision;
  using my_nav2_controller::MyDWAController::footprintCollides;
  using my_nav2_controller::MyDWAController::computeBestTwist;
  using my_nav2_controller::MyDWAController::escapeTwist;
};

}  // namespace

TEST(DWAControllerTest, UnknownSpaceRuleConsistentBetweenCenterAndFootprint)
{
  nav2_costmap_2d::Costmap2D costmap(40, 40, 0.05, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);

  TestableDWAController dwa;
  dwa.setup(&costmap, /*allow_unknown=*/true);
  EXPECT_FALSE(dwa.inCollision(1.0, 1.0));
  EXPECT_FALSE(dwa.footprintCollides(1.0, 1.0, 0.0));

  dwa.setup(&costmap, /*allow_unknown=*/false);
  EXPECT_TRUE(dwa.inCollision(1.0, 1.0));
  EXPECT_TRUE(dwa.footprintCollides(1.0, 1.0, 0.0));
}

TEST(DWAControllerTest, EscapeDoesNotTunnelThroughThinWallAndThrowsWhenBoxedIn)
{
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Thin 15 cm wall (3 cells thick) right in front of the robot at x in [2.25, 2.40].
  // Free space exists beyond x > 2.40; old escapeTwist would drive forward through the wall!
  for (unsigned int y = 0; y < 80; ++y) {
    for (unsigned int x = 45; x <= 47; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    // Inflated zone around robot center at x=40 (2.0 m) to trigger escape mode.
    for (unsigned int x = 39; x <= 44; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    }
  }

  TestableDWAController dwa;
  dwa.setup(&costmap, true);
  dwa.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  // At 0.5 m/s the 0.125 m braking distance exceeds the 0.03 m front clearance.
  // A reverse command cannot move the footprint out of danger immediately.
  vel.linear.x = 0.5;
  EXPECT_THROW(dwa.computeBestTwist(makePose(2.0, 2.0, 0.0), vel), nav2_core::PlannerException);

  // At 0.15 m/s there is room to brake and then reverse along a collision-free trajectory.
  vel.linear.x = 0.15;
  const auto cmd = dwa.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
  EXPECT_LT(cmd.linear.x, 0.0);

  // Now box the robot in completely with lethal walls front and back -> must throw PlannerException!
  for (unsigned int y = 0; y < 80; ++y) {
    for (unsigned int x = 32; x <= 34; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  // Place lethal cells touching the robot perimeter on both sides so every escape motion collides.
  for (unsigned int x = 34; x <= 45; ++x) {
    costmap.setCost(x, 36, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(x, 44, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  for (unsigned int y = 36; y <= 44; ++y) {
    costmap.setCost(34, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(44, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  EXPECT_THROW(dwa.computeBestTwist(makePose(2.0, 2.0, 0.0), vel), nav2_core::PlannerException);
}

TEST(DWAControllerTest, InPlaceGoalRotationChecksAsymmetricTailFootprint)
{
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Robot is at (2.0, 2.0, yaw=0), within goal_tolerance of goal (2.0, 2.0, yaw=+pi/2).
  // Put a wall at y = 1.75 (0.25 m to the right). While yaw=0 is safe (half-width=0.21 m),
  // turning CCW toward +pi/2 swings the -0.30 m rear tail into y = 1.70..1.75!
  for (unsigned int x = 30; x <= 50; ++x) {
    costmap.setCost(x, 34, nav2_costmap_2d::LETHAL_OBSTACLE);  // y = 1.725 m
    costmap.setCost(x, 35, nav2_costmap_2d::LETHAL_OBSTACLE);  // y = 1.775 m
  }
  // Also block rear so escape cannot simply reverse through a wall, or verify it does NOT blindly
  // command pure in-place positive angular velocity at vx=0 into the wall.
  TestableDWAController dwa;
  dwa.setup(&costmap, true);
  dwa.setLocalPlan({makePose(1.5, 2.0, 0.0), makePose(2.0, 2.0, M_PI / 2.0)});

  geometry_msgs::msg::Twist vel;
  try {
    const auto cmd = dwa.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
    // If it found a safe escape trajectory, it must not be the naive vx=0 in-place spin into the wall.
    EXPECT_FALSE(std::abs(cmd.linear.x) < 1e-6 && cmd.angular.z > 0.1);
  } catch (const nav2_core::PlannerException &) {
    // Throwing PlannerException to hand off to BT recovery is also valid when rotation is blocked.
    SUCCEED();
  }
}

TEST(DWAControllerTest, ZeroSpeedLimitRestoresMaxVelocity)
{
  nav2_costmap_2d::Costmap2D costmap(20, 20, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TestableDWAController dwa;
  dwa.setup(&costmap, true);

  dwa.setSpeedLimit(50.0, true);
  EXPECT_NEAR(dwa.currentSpeedLimit(), 0.25, 1e-9);
  dwa.setSpeedLimit(0.0, true);
  EXPECT_NEAR(dwa.currentSpeedLimit(), 0.5, 1e-9);

  dwa.setSpeedLimit(0.2, false);
  EXPECT_NEAR(dwa.currentSpeedLimit(), 0.2, 1e-9);
  dwa.setSpeedLimit(0.0, false);
  EXPECT_NEAR(dwa.currentSpeedLimit(), 0.5, 1e-9);
}

TEST(DWAControllerTest, NinetyDegreeCornerTurnsInsteadOfStallingAtZeroVelocity)
{
  // Simulate a 0.88 m wide 90-degree left-turn corridor:
  // incoming along y=2.0 from x=1.0 to x=2.0, then turning +90 deg along x=2.0 to y=3.5.
  // Outer wall ahead at x >= 2.45 (cell 49), right wall at y <= 1.55 (cell 31).
  nav2_costmap_2d::Costmap2D costmap(100, 100, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 100; ++y) {
    for (unsigned int x = 49; x <= 51; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  for (unsigned int x = 0; x < 100; ++x) {
    for (unsigned int y = 29; y <= 31; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  TestableDWAController dwa;
  dwa.setup(&costmap, true);

  std::vector<geometry_msgs::msg::PoseStamped> plan;
  for (int i = 0; i <= 10; ++i) {
    plan.push_back(makePose(1.0 + 0.1 * i, 2.0, 0.0));
  }
  for (int i = 1; i <= 15; ++i) {
    plan.push_back(makePose(2.0, 2.0 + 0.1 * i, M_PI / 2.0));
  }
  dwa.setLocalPlan(plan);

  // Robot stopped 0.10 m before the corner, still facing old corridor (yaw = 0).
  // Without heading lookahead, DWA would score (0, 0) highest and stall!
  geometry_msgs::msg::Twist vel;
  const auto cmd = dwa.computeBestTwist(makePose(1.90, 2.0, 0.0), vel);
  EXPECT_GT(cmd.angular.z, 0.3);
}

TEST(DWAControllerTest, GrazingFrontCornerReversesOutInsteadOfFreezing)
{
  // Reproduces the maze corner stall: robot nose slightly grazes a wall cell at x = 2.20,
  // while free corridor lies behind (x < 1.9). DWA must reverse out cleanly rather than
  // commanding near-zero velocity or failing escape.
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 80; ++y) {
    for (unsigned int x = 44; x <= 46; ++x) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);  // x in [2.20, 2.35]
    }
  }

  TestableDWAController dwa;
  dwa.setup(&costmap, true);
  dwa.setLocalPlan({makePose(2.0, 2.0, 0.0), makePose(3.0, 2.0, 0.0)});

  geometry_msgs::msg::Twist vel;
  // Front footprint reaches x = 2.0 + 0.22 = 2.22 (grazing x=44 cell by 2 cm).
  const auto cmd = dwa.computeBestTwist(makePose(2.0, 2.0, 0.0), vel);
  EXPECT_LT(cmd.linear.x, -0.05);
}
