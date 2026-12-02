#include "my_nav2_mapping/mapping_session.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

namespace my_nav2_mapping
{
namespace fs = std::filesystem;
namespace
{
fs::path temporaryDirectory(const fs::path & parent, const std::string & prefix)
{
  fs::create_directories(parent);
  std::string pattern = (parent / (prefix + "XXXXXX")).string();
  std::vector<char> buffer(pattern.begin(), pattern.end());
  buffer.push_back('\0');
  if (!::mkdtemp(buffer.data())) {throw std::runtime_error("Cannot create directory in " + parent.string());}
  return fs::path(buffer.data());
}

std::string name(uint64_t id)
{
  std::ostringstream stream;
  stream << std::setfill('0') << std::setw(12) << id;
  return stream.str();
}

void writeYaml(const fs::path & file, const YAML::Node & value)
{
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(file);
  stream << value << '\n';
  stream.close();
}

YAML::Node recordYaml(const ArchivedKeyframe & record, const std::string & frame)
{
  YAML::Node value;
  value["id"] = record.id;
  value["stamp_ns"] = record.stamp_ns;
  value["frame_id"] = frame;
  value["sensor_frame"] = record.sensor_frame;
  const Eigen::Quaterniond q(record.pose.rotation());
  value["translation"] = std::vector<double>{record.pose.translation().x(),
    record.pose.translation().y(), record.pose.translation().z()};
  value["quaternion_xyzw"] = std::vector<double>{q.x(), q.y(), q.z(), q.w()};
  return value;
}

ArchivedKeyframe readRecord(const fs::path & directory, const std::string & frame, uint64_t id)
{
  const auto value = YAML::LoadFile((directory / "pose.yaml").string());
  ArchivedKeyframe record;
  record.id = value["id"].as<uint64_t>();
  record.stamp_ns = value["stamp_ns"].as<int64_t>();
  record.sensor_frame = value["sensor_frame"].as<std::string>();
  const auto t = value["translation"].as<std::vector<double>>();
  const auto q = value["quaternion_xyzw"].as<std::vector<double>>();
  if (record.id != id || value["frame_id"].as<std::string>() != frame ||
    t.size() != 3 || q.size() != 4 || record.stamp_ns < 0 || record.sensor_frame.empty() ||
    !fs::is_regular_file(directory / "cloud.pcd"))
  {throw std::runtime_error("Invalid archived keyframe " + directory.string());}
  Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
  if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1) > 0.01) {
    throw std::runtime_error("Invalid archived rotation");
  }
  record.pose = Eigen::Isometry3d::Identity();
  record.pose.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
  record.pose.linear() = rotation.normalized().toRotationMatrix();
  if (!record.pose.matrix().allFinite()) {throw std::runtime_error("Invalid archived pose");}
  record.directory = directory;
  return record;
}
}  // namespace

size_t MappingSession::Hash::operator()(const Index & index) const
{
  size_t result = std::hash<int64_t>{}(index.x);
  for (const auto value : {index.y, index.z}) {
    result ^= std::hash<int64_t>{}(value) + 0x9e3779b9 + (result << 6) + (result >> 2);
  }
  return result;
}

MappingSession::MappingSession(std::string frame, double leaf, size_t max_voxels,
  const fs::path & archive_directory)
: frame_(std::move(frame)), voxel_leaf_(leaf), max_voxels_(max_voxels)
{
  if (frame_.empty() || !std::isfinite(leaf) || leaf <= 0 || max_voxels == 0) {
    throw std::invalid_argument("Invalid map frame, voxel size or capacity");
  }
  if (archive_directory.empty()) {
    directory_ = temporaryDirectory(fs::temp_directory_path(), "my_nav2_mapping_");
  } else {
    directory_ = fs::absolute(archive_directory).lexically_normal();
    fs::create_directories(directory_.parent_path());
    if (!fs::create_directory(directory_)) {
      throw std::runtime_error("Archive directory already exists; use a new session directory");
    }
  }
  fs::create_directory(directory_ / "keyframes");
  YAML::Node session;
  session["format_version"] = 1;
  session["frame_id"] = frame_;
  session["voxel_leaf"] = leaf;
  writeYaml(directory_ / "session.yaml", session);
}

void MappingSession::add(const Keyframe & frame)
{
  if (frame.id != keyframes_.size() || frame.stamp_ns < 0 || frame.sensor_frame.empty() ||
    !frame.pose.matrix().allFinite() ||
    (frame.pose.rotation().transpose() * frame.pose.rotation() - Eigen::Matrix3d::Identity()).norm() > 0.01 ||
    std::abs(frame.pose.rotation().determinant() - 1) > 0.01 || !frame.cloud || frame.cloud->empty() ||
    (!keyframes_.empty() && (frame.stamp_ns <= keyframes_.back().stamp_ns ||
    frame.sensor_frame != keyframes_.back().sensor_frame)))
  {throw std::invalid_argument("Keyframes must start at id 0, be consecutive, finite and time ordered");}

  Voxels incoming;
  for (const auto & point : *frame.cloud) {
    const Eigen::Vector3d world = frame.pose * Eigen::Vector3d(point.x, point.y, point.z);
    const Eigen::Vector3d index = (world / voxel_leaf_).array().floor();
    if (!world.allFinite() || !index.allFinite() || (index.array().abs() > 1e12).any()) {
      throw std::invalid_argument("Non-finite or out-of-range map point");
    }
    auto & cell = incoming[Index{static_cast<int64_t>(index.x()),
      static_cast<int64_t>(index.y()), static_cast<int64_t>(index.z())}];
    cell.sum += world;
    ++cell.count;
  }
  size_t new_voxels = 0;
  for (const auto & entry : incoming) {new_voxels += voxels_.count(entry.first) == 0;}
  if (new_voxels > max_voxels_ - voxels_.size()) {
    throw std::runtime_error("Global voxel capacity reached; save map and start a new session");
  }

  const auto final = directory_ / "keyframes" / name(frame.id);
  const auto staging = temporaryDirectory(directory_ / "keyframes", ".frame_");
  ArchivedKeyframe record{frame.id, frame.stamp_ns, frame.sensor_frame, frame.pose, final};
  try {
    if (pcl::io::savePCDFileBinaryCompressed((staging / "cloud.pcd").string(), *frame.cloud) != 0) {
      throw std::runtime_error("Cannot archive keyframe cloud");
    }
    writeYaml(staging / "pose.yaml", recordYaml(record, frame_));
    fs::rename(staging, final);
  } catch (...) {fs::remove_all(staging); throw;}
  for (const auto & entry : incoming) {
    auto & cell = voxels_[entry.first];
    cell.sum += entry.second.sum;
    cell.count += entry.second.count;
  }
  keyframes_.push_back(std::move(record));
}

MapData MappingSession::data() const
{
  MapData result;
  result.frame = frame_;
  result.voxel_leaf = voxel_leaf_;
  result.keyframes = keyframes_;
  result.cloud = std::make_shared<Cloud>();
  result.cloud->reserve(voxels_.size());
  for (const auto & entry : voxels_) {
    const Eigen::Vector3d point = entry.second.sum / entry.second.count;
    result.cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
  }
  return result;
}

fs::path saveSnapshot(const MapData & data, const fs::path & destination)
{
  if (!data.cloud || data.cloud->empty() || destination.empty()) {
    throw std::invalid_argument("Cannot save an empty map or empty destination");
  }
  const auto final = fs::absolute(destination).lexically_normal();
  if (fs::exists(final)) {throw std::runtime_error("Snapshot destination already exists");}
  const auto staging = temporaryDirectory(final.parent_path(), ".snapshot_");
  try {
    fs::create_directory(staging / "keyframes");
    if (pcl::io::savePCDFileBinaryCompressed((staging / "map.pcd").string(), *data.cloud) != 0) {
      throw std::runtime_error("Cannot save map.pcd");
    }
    YAML::Node metadata;
    metadata["format_version"] = 1;
    metadata["frame_id"] = data.frame;
    metadata["voxel_leaf"] = data.voxel_leaf;
    metadata["points"] = data.cloud->size();
    metadata["keyframe_ids"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto & frame : data.keyframes) {
      metadata["keyframe_ids"].push_back(frame.id);
      const auto output = staging / "keyframes" / name(frame.id);
      fs::create_directory(output);
      // 只复制明确的点云文件；不递归复制归档中的其他文件或嵌套快照。
      fs::copy_file(frame.directory / "cloud.pcd", output / "cloud.pcd");
      writeYaml(output / "pose.yaml", recordYaml(frame, data.frame));
    }
    writeYaml(staging / "metadata.yaml", metadata);
    fs::rename(staging, final);
  } catch (...) {fs::remove_all(staging); throw;}
  return final;
}

MapData loadMap(const fs::path & input, const std::string & fallback_frame, size_t max_points)
{
  MapData result;
  result.frame = fallback_frame;
  result.cloud = std::make_shared<Cloud>();
  const auto path = fs::absolute(input).lexically_normal();
  const bool bundle = fs::is_directory(path);
  YAML::Node metadata;
  if (bundle) {
    metadata = YAML::LoadFile((path / "metadata.yaml").string());
    if (metadata["format_version"].as<int>() != 1) {throw std::runtime_error("Unknown map format");}
    result.frame = metadata["frame_id"].as<std::string>();
    result.voxel_leaf = metadata["voxel_leaf"].as<double>();
    if (metadata["points"].as<size_t>() > max_points) {throw std::runtime_error("Map exceeds point capacity");}
    for (const auto id : metadata["keyframe_ids"].as<std::vector<uint64_t>>()) {
      auto record = readRecord(path / "keyframes" / name(id), result.frame, id);
      if (id != result.keyframes.size() || (!result.keyframes.empty() &&
        record.stamp_ns <= result.keyframes.back().stamp_ns))
      {throw std::runtime_error("Invalid snapshot keyframe ordering");}
      result.keyframes.push_back(std::move(record));
    }
  }
  if (result.frame.empty() || !std::isfinite(result.voxel_leaf) || result.voxel_leaf <= 0 ||
    pcl::io::loadPCDFile((bundle ? path / "map.pcd" : path).string(), *result.cloud) != 0 ||
    result.cloud->empty() || result.cloud->size() > max_points)
  {throw std::runtime_error("Invalid or empty PCD map");}
  for (const auto & point : *result.cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      throw std::runtime_error("PCD map contains non-finite points");
    }
  }
  if (bundle && metadata["points"].as<size_t>() != result.cloud->size()) {
    throw std::runtime_error("PCD and metadata point counts differ");
  }
  return result;
}
}  // namespace my_nav2_mapping
