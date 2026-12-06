#include "my_nav2_smoother/qp_smoother.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include <gtest/gtest.h>
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace
{

class TestableQpSmoother : public my_nav2_smoother::MyQpSmoother
{
public:
  TestableQpSmoother()
  {
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    smooth_weight_ = 10.0;
    reference_weight_ = 1.0;
    sample_distance_ = 0.1;
    lethal_cost_ = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  }

  using my_nav2_smoother::MyQpSmoother::solveAxis;
  using my_nav2_smoother::MyQpSmoother::blend;
  using my_nav2_smoother::MyQpSmoother::sampleCurve;
  using my_nav2_smoother::MyQpSmoother::polylineBlocked;
};

}  // namespace

TEST(QpSmootherTest, BandedSolverMatchesNormalEquationsAndRunsFastOnLongPath)
{
  TestableQpSmoother smoother;
  const size_t n = 400;
  std::vector<double> ref_x(n), ref_y(n);
  for (size_t i = 0; i < n; ++i) {
    // 90-degree staircase corner at midpoint.
    if (i < n / 2) {
      ref_x[i] = 0.05 * static_cast<double>(i);
      ref_y[i] = 0.0;
    } else {
      ref_x[i] = 0.05 * static_cast<double>(n / 2);
      ref_y[i] = 0.05 * static_cast<double>(i - n / 2);
    }
  }

  std::vector<double> out_x, out_y;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(smoother.solveAxis(ref_x, out_x));
  ASSERT_TRUE(smoother.solveAxis(ref_y, out_y));
  const auto elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t0).count();

  EXPECT_LT(elapsed_ms, 50.0);
  ASSERT_EQ(out_x.size(), n);
  EXPECT_DOUBLE_EQ(out_x.front(), ref_x.front());
  EXPECT_DOUBLE_EQ(out_x.back(), ref_x.back());
  EXPECT_DOUBLE_EQ(out_y.front(), ref_y.front());
  EXPECT_DOUBLE_EQ(out_y.back(), ref_y.back());

  // Verify stationarity (first-order optimality condition H*y + g = 0) at interior points.
  const double w_ref = 1.0;
  const double w_sm = 10.0;
  for (size_t i = 1; i + 1 < n; ++i) {
    double grad = 2.0 * w_ref * (out_x[i] - ref_x[i]);
    // Contribution from d2(i-1) = x_{i-2} - 2 x_{i-1} + x_i
    if (i >= 2) {
      grad += 2.0 * w_sm * (out_x[i - 2] - 2.0 * out_x[i - 1] + out_x[i]);
    }
    // Contribution from d2(i) = x_{i-1} - 2 x_i + x_{i+1}
    grad += -4.0 * w_sm * (out_x[i - 1] - 2.0 * out_x[i] + out_x[i + 1]);
    // Contribution from d2(i+1) = x_i - 2 x_{i+1} + x_{i+2}
    if (i + 2 < n) {
      grad += 2.0 * w_sm * (out_x[i] - 2.0 * out_x[i + 1] + out_x[i + 2]);
    }
    EXPECT_NEAR(grad, 0.0, 1e-8);
  }
}

TEST(QpSmootherTest, BlendAvoidsCornerObstacleAndPreservesEndpoints)
{
  nav2_costmap_2d::Costmap2D costmap(60, 60, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Put a wall block right inside the inner corner so an aggressively cut curve hits it.
  for (unsigned int x = 10; x <= 26; ++x) {
    for (unsigned int y = 14; y <= 30; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  // Reference L-shaped path going cleanly around the corner at (1.5, 0.5).
  std::vector<my_nav2_smoother::Point2D> ref;
  for (int i = 0; i <= 20; ++i) {
    ref.push_back({0.5 + 0.05 * i, 0.5});
  }
  for (int i = 1; i <= 20; ++i) {
    ref.push_back({1.5, 0.5 + 0.05 * i});
  }

  TestableQpSmoother smoother;
  std::vector<double> rx, ry, sx, sy;
  for (const auto & p : ref) {
    rx.push_back(p.x);
    ry.push_back(p.y);
  }
  ASSERT_TRUE(smoother.solveAxis(rx, sx));
  ASSERT_TRUE(smoother.solveAxis(ry, sy));
  std::vector<my_nav2_smoother::Point2D> smoothed;
  for (size_t i = 0; i < ref.size(); ++i) {
    smoothed.push_back({sx[i], sy[i]});
  }

  const auto controls = smoother.blend(&costmap, smoothed, ref, []() {return false;});
  const auto curve = smoother.sampleCurve(controls);
  ASSERT_FALSE(smoother.polylineBlocked(&costmap, ref));
  ASSERT_FALSE(smoother.polylineBlocked(&costmap, smoother.sampleCurve(ref)));
  EXPECT_FALSE(smoother.polylineBlocked(&costmap, curve));
  EXPECT_GT(curve.size(), 15u);
  EXPECT_NEAR(curve.front().x, ref.front().x, 1e-6);
  EXPECT_NEAR(curve.front().y, ref.front().y, 1e-6);
  EXPECT_NEAR(curve.back().x, ref.back().x, 1e-6);
  EXPECT_NEAR(curve.back().y, ref.back().y, 1e-6);
}

TEST(QpSmootherTest, ResampleAccumulatesShortSegmentsWithoutDroppingPoints)
{
  TestableQpSmoother smoother;
  // 0.04 m spacing (matching sharp_maze resolution), strictly below 0.5 * sample_distance_ (0.05 m).
  std::vector<my_nav2_smoother::Point2D> dense;
  for (int i = 0; i <= 50; ++i) {
    dense.push_back({0.04 * i, 0.0});
  }
  const auto out = smoother.sampleCurve(dense);
  // Total length 2.0 m sampled every 0.1 m -> ~21 points.
  ASSERT_GE(out.size(), 20u);
  ASSERT_LE(out.size(), 22u);
  for (size_t i = 1; i + 1 < out.size(); ++i) {
    const double seg = std::hypot(out[i].x - out[i - 1].x, out[i].y - out[i - 1].y);
    EXPECT_NEAR(seg, 0.1, 1e-3);
  }
}
