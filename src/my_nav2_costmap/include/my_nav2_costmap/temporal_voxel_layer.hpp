#ifndef MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_
#define MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "my_nav2_costmap/temporal_voxel_grid.hpp"

namespace my_nav2_costmap
{

class TemporalVoxelLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TemporalVoxelLayer() = default;
  ~TemporalVoxelLayer() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return true;}

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void clearArea(int start_x, int start_y, int end_x, int end_y, bool invert) override;

private:
  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void publishMarkedCloud(const rclcpp::Time & stamp);

  std::string topic_{"/points"};
  std::string global_frame_;
  std::string robot_base_frame_;
  bool rolling_window_{false};
  bool publish_marked_cloud_{false};
  double transform_tolerance_{0.5};
  double last_scan_stamp_s_{-1.0};

  std::unique_ptr<TemporalVoxelGrid> grid_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr pending_cloud_;
  bool has_pending_cloud_{false};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr marked_cloud_pub_;
};

}  // namespace my_nav2_costmap

#endif  // MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_
