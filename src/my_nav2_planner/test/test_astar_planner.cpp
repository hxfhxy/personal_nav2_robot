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
