#include "my_nav2_planner/astar_planner.hpp"

#include <cmath>
#include <memory>

#include <gtest/gtest.h>
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace
{

class TestableAStarPlanner : public my_nav2_planner::MyAStarPlanner
{
public:
  void setup(nav2_costmap_2d::Costmap2D * costmap, bool allow_unknown = true, double tolerance = 0.5)
  {
    costmap_ = costmap;
    global_frame_ = "map";
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    allow_unknown_ = allow_unknown;
    lethal_cost_ = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    tolerance_ = tolerance;
  }
};

geometry_msgs::msg::PoseStamped makePose(double x, double y, const std::string & frame = "map")
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

}  // namespace

TEST(AStarPlannerTest, PlansAroundWallWithoutMutatingStartCell)
{
  nav2_costmap_2d::Costmap2D costmap(40, 40, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Put a vertical wall at x=20 from y=0..29 leaving a gap at y=30..39.
  for (unsigned int y = 0; y < 30; ++y) {
    costmap.setCost(20, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  // Mark start cell (5, 5) as inflated (253) to verify read-only escape without mutating costmap.
  costmap.setCost(5, 5, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  TestableAStarPlanner planner;
  planner.setup(&costmap);

  double sx, sy, gx, gy;
  costmap.mapToWorld(5, 5, sx, sy);
  costmap.mapToWorld(35, 5, gx, gy);
  const auto path = planner.createPlan(makePose(sx, sy), makePose(gx, gy));

  ASSERT_GT(path.poses.size(), 10u);
  // Global costmap must remain untouched!
  EXPECT_EQ(costmap.getCost(5, 5), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  // Every interior point after start must avoid blocked cells.
  for (size_t i = 1; i < path.poses.size(); ++i) {
    unsigned int mx = 0, my = 0;
    ASSERT_TRUE(costmap.worldToMap(path.poses[i].pose.position.x, path.poses[i].pose.position.y, mx, my));
    EXPECT_LT(costmap.getCost(mx, my), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  }
}

TEST(AStarPlannerTest, GoalToleranceFindsNearestFreeCell)
{
  nav2_costmap_2d::Costmap2D costmap(30, 30, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(20, 20, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  TestableAStarPlanner planner;
  planner.setup(&costmap, true, 0.3);

  double sx, sy, gx, gy;
  costmap.mapToWorld(5, 5, sx, sy);
  costmap.mapToWorld(20, 20, gx, gy);
  const auto path = planner.createPlan(makePose(sx, sy), makePose(gx, gy));
  ASSERT_FALSE(path.poses.empty());

  const auto & end = path.poses.back().pose.position;
  EXPECT_LE(std::hypot(end.x - gx, end.y - gy), 0.3 + 1e-6);

  // With zero tolerance, planning directly into a blocked goal must fail.
  planner.setup(&costmap, true, 0.0);
  EXPECT_TRUE(planner.createPlan(makePose(sx, sy), makePose(gx, gy)).poses.empty());
}

TEST(AStarPlannerTest, RespectsAllowUnknownParameter)
{
  nav2_costmap_2d::Costmap2D costmap(20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 20; ++y) {
    costmap.setCost(10, y, nav2_costmap_2d::NO_INFORMATION);
  }
  double sx, sy, gx, gy;
  costmap.mapToWorld(2, 10, sx, sy);
  costmap.mapToWorld(18, 10, gx, gy);

  TestableAStarPlanner planner;
  planner.setup(&costmap, /*allow_unknown=*/true, 0.0);
  EXPECT_FALSE(planner.createPlan(makePose(sx, sy), makePose(gx, gy)).poses.empty());

  planner.setup(&costmap, /*allow_unknown=*/false, 0.0);
  EXPECT_TRUE(planner.createPlan(makePose(sx, sy), makePose(gx, gy)).poses.empty());
}

TEST(AStarPlannerTest, ClampsOutOfBoundsGoalWhenAllowUnknownEnabled)
{
  // Small initial SLAM map covering [0, 2.0] x [0, 2.0]; user clicks far away at (10.0, 1.0).
  nav2_costmap_2d::Costmap2D costmap(20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  double sx, sy;
  costmap.mapToWorld(5, 10, sx, sy);

  TestableAStarPlanner planner;
  planner.setup(&costmap, /*allow_unknown=*/true, 0.3);
  const auto path = planner.createPlan(makePose(sx, sy), makePose(10.0, sy));
  ASSERT_GT(path.poses.size(), 5u);
  // Frontier + virtual extension must advance past the right boundary (x ~ 1.95 + 0.60).
  EXPECT_GT(path.poses.back().pose.position.x, 2.3);
  EXPECT_NEAR(path.poses.back().pose.position.y, sy, 0.15);

  // When allow_unknown is disabled, out-of-bounds goal must still be rejected.
  planner.setup(&costmap, /*allow_unknown=*/false, 0.3);
  EXPECT_TRUE(planner.createPlan(makePose(sx, sy), makePose(10.0, sy)).poses.empty());
}

TEST(AStarPlannerTest, PlansDownCorridorToOpeningForDiagonalOutOfBoundsGoal)
{
  // Reproduce SLAM corridor map [0, 7.5] x [0, 0.9] walled on north/south/west, open at east.
  nav2_costmap_2d::Costmap2D costmap(75, 9, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int x = 0; x < 75; ++x) {
    costmap.setCost(x, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(x, 8, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  for (unsigned int y = 0; y < 9; ++y) {
    costmap.setCost(0, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  double sx, sy;
  costmap.mapToWorld(5, 4, sx, sy);

  TestableAStarPlanner planner;
  planner.setup(&costmap, /*allow_unknown=*/true, 0.5);
  const auto path = planner.createPlan(makePose(sx, sy), makePose(9.0, 3.0));
  ASSERT_GT(path.poses.size(), 60u);
  // Second-to-last pose (the actual frontier cell) must reach the east opening near x = 7.45.
  EXPECT_GT(path.poses[path.poses.size() - 2].pose.position.x, 7.0);
  // Virtual tail must be > 0.25m beyond the frontier so FollowPath never reports false goal-reached.
  const auto & frontier = path.poses[path.poses.size() - 2].pose.position;
  const auto & tail = path.poses.back().pose.position;
  EXPECT_GT(std::hypot(tail.x - frontier.x, tail.y - frontier.y), 0.5);
}

TEST(AStarPlannerTest, KeepsCommittedRouteWithHomotopyHysteresis)
{
  // Central obstacle island creating two competing routes:
  // Initially upper shortcut is blocked so planner commits to lower route;
  // then upper shortcut opens slightly shorter -> planner must keep valid lower route
  // instead of oscillating 180 deg back and forth!
  nav2_costmap_2d::Costmap2D costmap(60, 60, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Central island wall from x=20..40, y=20..40
  for (unsigned int x = 20; x <= 40; ++x) {
    for (unsigned int y = 20; y <= 40; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  // Temporarily block upper passage y=41..59 at x=30
  for (unsigned int y = 41; y < 60; ++y) {
    costmap.setCost(30, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  double sx, sy, gx, gy;
  costmap.mapToWorld(15, 34, sx, sy);  // closer to upper passage once it opens!
  costmap.mapToWorld(45, 34, gx, gy);

  TestableAStarPlanner planner;
  planner.setup(&costmap, /*allow_unknown=*/true, 0.3);
  const auto first = planner.createPlan(makePose(sx, sy), makePose(gx, gy));
  ASSERT_GT(first.poses.size(), 10u);
  // Committed to lower passage (min y < 2.0 m)
  double first_min_y = 100.0;
  for (const auto & p : first.poses) {
    first_min_y = std::min(first_min_y, p.pose.position.y);
  }
  EXPECT_LT(first_min_y, 2.0);

  // Now open the upper passage (which would be a ~180 deg U-turn and slightly shorter).
  for (unsigned int y = 41; y < 60; ++y) {
    costmap.setCost(30, y, nav2_costmap_2d::FREE_SPACE);
  }
  const auto second = planner.createPlan(makePose(sx, sy), makePose(gx, gy));
  ASSERT_GT(second.poses.size(), 10u);
  double second_min_y = 100.0;
  for (const auto & p : second.poses) {
    second_min_y = std::min(second_min_y, p.pose.position.y);
  }
  // Hysteresis must preserve the committed valid lower route!
  EXPECT_LT(second_min_y, 2.0);

  // If the lower passage ACTUALLY becomes blocked, planner must switch immediately to upper!
  for (unsigned int y = 0; y < 20; ++y) {
    costmap.setCost(30, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const auto third = planner.createPlan(makePose(sx, sy), makePose(gx, gy));
  ASSERT_GT(third.poses.size(), 10u);
  double third_max_y = 0.0;
  for (const auto & p : third.poses) {
    third_max_y = std::max(third_max_y, p.pose.position.y);
  }
  EXPECT_GT(third_max_y, 4.0);
}
