#include "my_nav2_mapping/mapping_session.hpp"
#include <cstdlib>
#include <fstream>
#include <limits>
#include <gtest/gtest.h>

namespace fs = std::filesystem;
using namespace my_nav2_mapping;

class MappingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char pattern[] = "/tmp/nav2_mapping_unit_XXXXXX";
    directory = ::mkdtemp(pattern);
  }
  void TearDown() override {fs::remove_all(directory);}
  Keyframe frame(uint64_t id, double x = 0)
  {
    Keyframe result;
    result.id = id;
    result.stamp_ns = static_cast<int64_t>(id + 1) * 100000000;
    result.sensor_frame = "laser";
    result.pose.translation().x() = x;
    auto cloud = std::make_shared<Cloud>();
    cloud->push_back(pcl::PointXYZ(0.01f, 0.02f, 0.03f));
    cloud->push_back(pcl::PointXYZ(0.03f, 0.02f, 0.03f));
    result.cloud = cloud;
    return result;
  }
  fs::path directory;
};

TEST_F(MappingTest, KeepsFullThreeDimensionalPoseAndVoxelCentroids)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  auto first = frame(0);
  first.pose.translation() = Eigen::Vector3d(1, 2, 3);
  first.pose.linear() = Eigen::AngleAxisd(M_PI/2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  session.add(first);
  const auto data = session.data();
  ASSERT_EQ(data.cloud->size(), 1u);
  EXPECT_NEAR(data.cloud->front().x, 1.02, 1e-5);
  EXPECT_NEAR(data.cloud->front().y, 1.97, 1e-5);
  EXPECT_NEAR(data.cloud->front().z, 3.02, 1e-5);
  EXPECT_TRUE(fs::exists(session.keyframes()[0].directory / "pose.yaml"));
  EXPECT_TRUE(fs::exists(session.keyframes()[0].directory / "cloud.pcd"));
}

TEST_F(MappingTest, RepeatedObservationsAreSpatiallyBoundedAndOldFramesStayOnDisk)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  for (int i = 0; i < 70; ++i) {session.add(frame(i));}
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 70u);
  EXPECT_TRUE(fs::exists(session.keyframes().front().directory / "cloud.pcd"));
  EXPECT_FALSE(session.keyframes().front().directory.empty());
}

TEST_F(MappingTest, InvalidFramesAndCapacityDoNotPartiallyUpdateMapOrArchive)
{
  MappingSession session("odom", .1, 1, directory / "live");
  session.add(frame(0));
  EXPECT_THROW(session.add(frame(0)), std::invalid_argument);
  EXPECT_THROW(session.add(frame(2)), std::invalid_argument);
  auto next = frame(1);
  next.pose.translation().z() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(session.add(next), std::invalid_argument);
  EXPECT_THROW(session.add(frame(1, 1.0)), std::runtime_error);
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 1u);
  EXPECT_FALSE(fs::exists(directory / "live/keyframes/000000000001"));
  EXPECT_NO_THROW(session.add(frame(1)));
}

TEST_F(MappingTest, SnapshotRoundTripKeepsFramePoseCloudsAndDoesNotOverwrite)
{
  MappingSession session("continuous_odom", .1, 1000, directory / "live");
  session.add(frame(0, -.1));
  session.add(frame(1, 1));
  const auto snapshot = saveSnapshot(session.data(), directory / "saved");
  auto loaded = loadMap(snapshot, "ignored", 1000);
  EXPECT_EQ(loaded.frame, "continuous_odom");
  EXPECT_EQ(loaded.cloud->size(), session.pointCount());
  ASSERT_EQ(loaded.keyframes.size(), 2u);
  EXPECT_NEAR(loaded.keyframes[1].pose.translation().x(), 1, 1e-12);
  EXPECT_THROW(saveSnapshot(session.data(), snapshot), std::runtime_error);
  // A user may choose a directory inside an archive; never recursively copy that directory.
  const auto nested = session.keyframes()[0].directory / "snapshot";
  EXPECT_NO_THROW(saveSnapshot(session.data(), nested));
  EXPECT_FALSE(fs::exists(nested / "keyframes/000000000000/snapshot"));
  session.add(frame(2, 2));
  EXPECT_EQ(loadMap(snapshot, "ignored", 1000).keyframes.size(), 2u);
  const auto raw = loadMap(snapshot / "map.pcd", "raw_odom", 1000);
  EXPECT_EQ(raw.frame, "raw_odom");
  EXPECT_EQ(raw.cloud->size(), loaded.cloud->size());
  EXPECT_TRUE(raw.keyframes.empty());
  EXPECT_THROW(loadMap(snapshot, "odom", 1), std::runtime_error);
  fs::remove(snapshot / "keyframes/000000000000/cloud.pcd");
  EXPECT_THROW(loadMap(snapshot, "odom", 1000), std::runtime_error);
}

TEST_F(MappingTest, ArchiveWriteFailureLeavesMapAndHistoryUnchanged)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  session.add(frame(0));
  fs::remove_all(directory / "live/keyframes");
  std::ofstream(directory / "live/keyframes") << "not a directory";
  EXPECT_THROW(session.add(frame(1, 1)), fs::filesystem_error);
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 1u);
}
