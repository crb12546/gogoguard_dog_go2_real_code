#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <octomap/OcTree.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>

namespace fs = std::filesystem;

namespace
{

constexpr const char * kScanTopic = "/mapping/livox/lidar";
constexpr const char * kPassTopic = "/mapping/acquisition_pass";
const std::regex kSafePassId("^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$");

struct Config
{
  fs::path bag;
  fs::path trajectory;
  fs::path output;
  fs::path comparison_cloud_root;
  fs::path registered_scan_root;
  std::string bag_hash;
  std::string trajectory_hash;
  double resolution_m = 0.25;
  double maximum_range_m = 30.0;
  double minimum_range_m = 0.60;
  double scan_period_s = 0.50;
  double maximum_pose_gap_s = 0.15;
  double maximum_marker_gap_s = 0.25;
  std::size_t maximum_points_per_scan = 12000;
  std::size_t maximum_comparison_points_per_scan = 3000;
  std::size_t minimum_hit_scans = 2;
  std::size_t minimum_observable_scans = 2;
  std::size_t minimum_pass_scans = 20;
  std::size_t maximum_voxels = 10000000;
};

struct Pose
{
  double timestamp;
  Eigen::Vector3d translation;
  Eigen::Quaterniond rotation;
};

struct Marker
{
  std::int64_t bag_timestamp_ns;
  std::string pass_id;
};

struct GridKey
{
  std::int64_t x;
  std::int64_t y;
  std::int64_t z;

  bool operator==(const GridKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }

  bool operator<(const GridKey & other) const
  {
    return std::tie(x, y, z) < std::tie(other.x, other.y, other.z);
  }
};

struct GridKeyHash
{
  std::size_t operator()(const GridKey & value) const noexcept
  {
    std::size_t seed = std::hash<std::int64_t>{}(value.x);
    seed ^= std::hash<std::int64_t>{}(value.y) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<std::int64_t>{}(value.z) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

struct PassEvidence
{
  std::size_t scan_count = 0;
  double last_scan_timestamp = -std::numeric_limits<double>::infinity();
  std::unordered_map<GridKey, std::uint32_t, GridKeyHash> hit_scan_count;
  std::unordered_map<GridKey, std::uint32_t, GridKeyHash> observable_scan_count;
};

std::string require_value(int argc, char ** argv, int & index)
{
  if (index + 1 >= argc) {
    throw std::runtime_error(std::string("missing value for ") + argv[index]);
  }
  ++index;
  return argv[index];
}

double parse_double(const std::string & value, const std::string & label)
{
  std::size_t consumed = 0;
  const double result = std::stod(value, &consumed);
  if (consumed != value.size() || !std::isfinite(result)) {
    throw std::runtime_error(label + " must be a finite number");
  }
  return result;
}

std::size_t parse_size(const std::string & value, const std::string & label)
{
  std::size_t consumed = 0;
  const unsigned long long result = std::stoull(value, &consumed);
  if (consumed != value.size() || result > std::numeric_limits<std::size_t>::max()) {
    throw std::runtime_error(label + " is out of range");
  }
  return static_cast<std::size_t>(result);
}

Config parse_arguments(int argc, char ** argv)
{
  Config config;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--bag") {
      config.bag = require_value(argc, argv, index);
    } else if (argument == "--trajectory") {
      config.trajectory = require_value(argc, argv, index);
    } else if (argument == "--output") {
      config.output = require_value(argc, argv, index);
    } else if (argument == "--comparison-cloud-root") {
      config.comparison_cloud_root = require_value(argc, argv, index);
    } else if (argument == "--registered-scan-root") {
      config.registered_scan_root = require_value(argc, argv, index);
    } else if (argument == "--bag-hash") {
      config.bag_hash = require_value(argc, argv, index);
    } else if (argument == "--trajectory-hash") {
      config.trajectory_hash = require_value(argc, argv, index);
    } else if (argument == "--resolution-m") {
      config.resolution_m = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-range-m") {
      config.maximum_range_m = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--minimum-range-m") {
      config.minimum_range_m = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--scan-period-s") {
      config.scan_period_s = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-pose-gap-s") {
      config.maximum_pose_gap_s = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-marker-gap-s") {
      config.maximum_marker_gap_s = parse_double(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-points-per-scan") {
      config.maximum_points_per_scan = parse_size(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-comparison-points-per-scan") {
      config.maximum_comparison_points_per_scan = parse_size(
        require_value(argc, argv, index), argument);
    } else if (argument == "--minimum-hit-scans") {
      config.minimum_hit_scans = parse_size(require_value(argc, argv, index), argument);
    } else if (argument == "--minimum-observable-scans") {
      config.minimum_observable_scans = parse_size(require_value(argc, argv, index), argument);
    } else if (argument == "--minimum-pass-scans") {
      config.minimum_pass_scans = parse_size(require_value(argc, argv, index), argument);
    } else if (argument == "--maximum-voxels") {
      config.maximum_voxels = parse_size(require_value(argc, argv, index), argument);
    } else {
      throw std::runtime_error("unsupported argument: " + argument);
    }
  }
  if (config.bag.empty() || config.trajectory.empty() || config.output.empty() ||
    config.comparison_cloud_root.empty() || config.registered_scan_root.empty())
  {
    throw std::runtime_error(
            "--bag, --trajectory, --output, --comparison-cloud-root, and "
            "--registered-scan-root are required");
  }
  const std::regex sha256("^[0-9a-f]{64}$");
  if (!std::regex_match(config.bag_hash, sha256) ||
    !std::regex_match(config.trajectory_hash, sha256))
  {
    throw std::runtime_error("bag and trajectory SHA-256 identities are required");
  }
  if (config.resolution_m < 0.10 || config.resolution_m > 1.0 ||
    config.minimum_range_m < 0.0 || config.maximum_range_m <= config.minimum_range_m ||
    config.scan_period_s <= 0.0 || config.maximum_pose_gap_s <= 0.0 ||
    config.maximum_marker_gap_s <= 0.0 || config.maximum_points_per_scan < 100 ||
    config.maximum_comparison_points_per_scan < 100 ||
    config.maximum_comparison_points_per_scan > config.maximum_points_per_scan ||
    config.minimum_hit_scans < 1 || config.minimum_observable_scans < 1 ||
    config.minimum_pass_scans < 2 || config.maximum_voxels < 1000)
  {
    throw std::runtime_error("invalid extraction limits");
  }
  if (!fs::is_directory(config.bag) || !fs::is_regular_file(config.trajectory)) {
    throw std::runtime_error("bag directory or trajectory file is unavailable");
  }
  if (fs::exists(config.output) || fs::exists(config.comparison_cloud_root) ||
    fs::exists(config.registered_scan_root))
  {
    throw std::runtime_error("output, comparison cloud root, or registered scan root already exists");
  }
  return config;
}

class ComparisonCloudSpool
{
public:
  ComparisonCloudSpool(fs::path output_root, std::size_t maximum_points_per_scan)
  : output_root_(std::move(output_root)),
    temporary_root_(output_root_.string() + ".partial"),
    maximum_points_per_scan_(maximum_points_per_scan)
  {
    if (fs::exists(output_root_) || fs::exists(temporary_root_)) {
      throw std::runtime_error("comparison cloud output already exists");
    }
    if (!temporary_root_.parent_path().empty()) {
      fs::create_directories(temporary_root_.parent_path());
    }
    fs::create_directory(temporary_root_);
  }

  void append(const std::string & pass_id, const octomap::Pointcloud & cloud)
  {
    if (!std::regex_match(pass_id, kSafePassId)) {
      throw std::runtime_error("cannot spool an unsafe acquisition pass id");
    }
    Spool & spool = spools_[pass_id];
    if (!spool.stream) {
      spool.raw_path = temporary_root_ / (pass_id + ".xyz.partial");
      spool.stream = std::make_unique<std::ofstream>(
        spool.raw_path, std::ios::binary | std::ios::out | std::ios::trunc);
      if (!*spool.stream) {
        throw std::runtime_error("cannot create acquisition comparison spool");
      }
    }
    const std::size_t stride = std::max<std::size_t>(
      1,
      (cloud.size() + maximum_points_per_scan_ - 1) / maximum_points_per_scan_);
    std::size_t index = 0;
    for (const auto & point : cloud) {
      if (index++ % stride != 0) {
        continue;
      }
      write_float_little_endian(*spool.stream, point.x());
      write_float_little_endian(*spool.stream, point.y());
      write_float_little_endian(*spool.stream, point.z());
      ++spool.point_count;
    }
    if (!*spool.stream) {
      throw std::runtime_error("cannot append acquisition comparison points");
    }
  }

  nlohmann::json finalize(const std::set<std::string> & eligible_pass_ids)
  {
    nlohmann::json records = nlohmann::json::array();
    for (auto & item : spools_) {
      const std::string & pass_id = item.first;
      Spool & spool = item.second;
      spool.stream->flush();
      if (!*spool.stream) {
        throw std::runtime_error("cannot finish acquisition comparison spool");
      }
      spool.stream.reset();
      if (eligible_pass_ids.count(pass_id) == 0) {
        fs::remove(spool.raw_path);
        continue;
      }
      if (spool.point_count == 0) {
        throw std::runtime_error("eligible acquisition comparison cloud is empty");
      }
      const fs::path ply_path = temporary_root_ / (pass_id + ".ply");
      std::ofstream output(ply_path, std::ios::binary | std::ios::out | std::ios::trunc);
      if (!output) {
        throw std::runtime_error("cannot create acquisition comparison PLY");
      }
      output << "ply\n"
             << "format binary_little_endian 1.0\n"
             << "comment frame map\n"
             << "comment source registered_livox_acquisition_pass\n"
             << "element vertex " << spool.point_count << "\n"
             << "property float x\n"
             << "property float y\n"
             << "property float z\n"
             << "end_header\n";
      std::ifstream raw(spool.raw_path, std::ios::binary);
      if (!raw) {
        throw std::runtime_error("cannot reopen acquisition comparison spool");
      }
      output << raw.rdbuf();
      output.flush();
      if (!output) {
        throw std::runtime_error("cannot finish acquisition comparison PLY");
      }
      output.close();
      raw.close();
      fs::remove(spool.raw_path);
      records.push_back({
        {"acquisitionId", pass_id},
        {"path", pass_id + ".ply"},
        {"frame", "map"},
        {"pointCount", spool.point_count}
      });
    }
    if (records.size() != eligible_pass_ids.size()) {
      throw std::runtime_error("not every eligible acquisition has a comparison cloud");
    }
    fs::rename(temporary_root_, output_root_);
    return records;
  }

private:
  struct Spool
  {
    fs::path raw_path;
    std::unique_ptr<std::ofstream> stream;
    std::size_t point_count = 0;
  };

  static void write_float_little_endian(std::ostream & stream, float value)
  {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "float must be 32-bit");
    std::memcpy(&bits, &value, sizeof(value));
    const char bytes[4] = {
      static_cast<char>(bits & 0xffU),
      static_cast<char>((bits >> 8U) & 0xffU),
      static_cast<char>((bits >> 16U) & 0xffU),
      static_cast<char>((bits >> 24U) & 0xffU)
    };
    stream.write(bytes, sizeof(bytes));
  }

  fs::path output_root_;
  fs::path temporary_root_;
  std::size_t maximum_points_per_scan_;
  std::map<std::string, Spool> spools_;
};

class RegisteredScanSpool
{
public:
  explicit RegisteredScanSpool(fs::path output_root)
  : output_root_(std::move(output_root)),
    temporary_root_(output_root_.string() + ".partial")
  {
    if (fs::exists(output_root_) || fs::exists(temporary_root_)) {
      throw std::runtime_error("registered scan output already exists");
    }
    if (!temporary_root_.parent_path().empty()) {
      fs::create_directories(temporary_root_.parent_path());
    }
    fs::create_directory(temporary_root_);
  }

  void append(
    const std::string & pass_id,
    double timestamp,
    const Pose & pose,
    const octomap::Pointcloud & cloud)
  {
    if (!std::regex_match(pass_id, kSafePassId) || cloud.size() == 0) {
      throw std::runtime_error("cannot spool an invalid registered scan");
    }
    std::ostringstream name;
    name << std::setfill('0') << std::setw(8) << records_.size() << ".pcd";
    const fs::path path = temporary_root_ / name.str();
    std::ofstream output(path, std::ios::binary | std::ios::out | std::ios::trunc);
    if (!output) {
      throw std::runtime_error("cannot create registered scan PCD");
    }
    output << "# .PCD v0.7 - Point Cloud Data file format\n"
           << "VERSION 0.7\n"
           << "FIELDS x y z\n"
           << "SIZE 4 4 4\n"
           << "TYPE F F F\n"
           << "COUNT 1 1 1\n"
           << "WIDTH " << cloud.size() << "\n"
           << "HEIGHT 1\n"
           << std::setprecision(17)
           << "VIEWPOINT " << pose.translation.x() << " " << pose.translation.y() << " "
           << pose.translation.z() << " " << pose.rotation.w() << " " << pose.rotation.x() << " "
           << pose.rotation.y() << " " << pose.rotation.z() << "\n"
           << "POINTS " << cloud.size() << "\n"
           << "DATA binary\n";
    for (const auto & point : cloud) {
      write_float_little_endian(output, point.x());
      write_float_little_endian(output, point.y());
      write_float_little_endian(output, point.z());
    }
    output.flush();
    if (!output) {
      throw std::runtime_error("cannot finish registered scan PCD");
    }
    records_.push_back({pass_id, name.str(), timestamp, cloud.size()});
  }

  nlohmann::json finalize(const std::set<std::string> & eligible_pass_ids)
  {
    nlohmann::json result = nlohmann::json::array();
    std::set<std::string> represented;
    for (const auto & record : records_) {
      const fs::path path = temporary_root_ / record.path;
      if (eligible_pass_ids.count(record.pass_id) == 0) {
        fs::remove(path);
        continue;
      }
      represented.insert(record.pass_id);
      result.push_back({
        {"acquisitionId", record.pass_id},
        {"path", record.path},
        {"frame", "map"},
        {"timestamp", record.timestamp},
        {"pointCount", record.point_count}
      });
    }
    if (represented != eligible_pass_ids || result.empty()) {
      throw std::runtime_error("not every eligible acquisition has registered scan frames");
    }
    fs::rename(temporary_root_, output_root_);
    return result;
  }

private:
  struct Record
  {
    std::string pass_id;
    std::string path;
    double timestamp;
    std::size_t point_count;
  };

  static void write_float_little_endian(std::ostream & stream, float value)
  {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "float must be 32-bit");
    std::memcpy(&bits, &value, sizeof(value));
    const char bytes[4] = {
      static_cast<char>(bits & 0xffU),
      static_cast<char>((bits >> 8U) & 0xffU),
      static_cast<char>((bits >> 16U) & 0xffU),
      static_cast<char>((bits >> 24U) & 0xffU)
    };
    stream.write(bytes, sizeof(bytes));
  }

  fs::path output_root_;
  fs::path temporary_root_;
  std::vector<Record> records_;
};

std::vector<Pose> load_trajectory(const fs::path & path)
{
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot open GLIM trajectory");
  }
  std::vector<Pose> poses;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }
    std::istringstream values(line);
    double timestamp, x, y, z, qx, qy, qz, qw;
    if (!(values >> timestamp >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      throw std::runtime_error("invalid TUM trajectory line " + std::to_string(line_number));
    }
    std::string extra;
    if (values >> extra) {
      throw std::runtime_error("extra data in TUM trajectory line " + std::to_string(line_number));
    }
    Eigen::Quaterniond rotation(qw, qx, qy, qz);
    if (!std::isfinite(timestamp) || !Eigen::Vector3d(x, y, z).allFinite() ||
      !rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1.0) > 0.02)
    {
      throw std::runtime_error("non-finite or invalid TUM pose");
    }
    rotation.normalize();
    poses.push_back({timestamp, Eigen::Vector3d(x, y, z), rotation});
  }
  if (poses.size() < 2 || !std::is_sorted(
      poses.begin(), poses.end(), [](const Pose & left, const Pose & right) {
        return left.timestamp < right.timestamp;
      }))
  {
    throw std::runtime_error("GLIM trajectory must contain increasing poses");
  }
  for (std::size_t index = 1; index < poses.size(); ++index) {
    if (poses[index].timestamp <= poses[index - 1].timestamp) {
      throw std::runtime_error("GLIM trajectory timestamps are not unique");
    }
  }
  return poses;
}

Pose interpolate_pose(const std::vector<Pose> & poses, double timestamp, double maximum_gap_s)
{
  const auto right = std::lower_bound(
    poses.begin(), poses.end(), timestamp,
    [](const Pose & pose, double value) {return pose.timestamp < value;});
  if (right == poses.begin()) {
    if (std::abs(right->timestamp - timestamp) > maximum_gap_s) {
      throw std::runtime_error("LiDAR scan precedes the GLIM trajectory");
    }
    return *right;
  }
  if (right == poses.end()) {
    const Pose & last = poses.back();
    if (std::abs(last.timestamp - timestamp) > maximum_gap_s) {
      throw std::runtime_error("LiDAR scan follows the GLIM trajectory");
    }
    return last;
  }
  const Pose & after = *right;
  const Pose & before = *(right - 1);
  if (timestamp - before.timestamp > maximum_gap_s || after.timestamp - timestamp > maximum_gap_s) {
    throw std::runtime_error("GLIM trajectory has no sufficiently close pose for a LiDAR scan");
  }
  const double alpha = (timestamp - before.timestamp) / (after.timestamp - before.timestamp);
  return {
    timestamp,
    before.translation + alpha * (after.translation - before.translation),
    before.rotation.slerp(alpha, after.rotation).normalized()
  };
}

template<typename MessageT>
MessageT deserialize(const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & bag_message)
{
  rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
  rclcpp::Serialization<MessageT> serialization;
  MessageT message;
  serialization.deserialize_message(&serialized, &message);
  return message;
}

void require_topics(rosbag2_cpp::Reader & reader)
{
  std::map<std::string, std::string> topics;
  for (const auto & topic : reader.get_all_topics_and_types()) {
    topics[topic.name] = topic.type;
  }
  if (topics[kScanTopic] != "sensor_msgs/msg/PointCloud2" ||
    topics[kPassTopic] != "std_msgs/msg/String")
  {
    throw std::runtime_error("bag does not satisfy the stability topic contract");
  }
}

std::vector<Marker> load_markers(const fs::path & bag)
{
  rosbag2_cpp::Reader reader;
  reader.open(bag.string());
  require_topics(reader);
  std::vector<Marker> markers;
  while (reader.has_next()) {
    const auto record = reader.read_next();
    if (record->topic_name != kPassTopic) {
      continue;
    }
    const auto message = deserialize<std_msgs::msg::String>(record);
    if (!std::regex_match(message.data, kSafePassId)) {
      throw std::runtime_error("bag contains an invalid acquisition pass id");
    }
    markers.push_back({record->time_stamp, message.data});
  }
  if (markers.empty()) {
    throw std::runtime_error("bag contains no acquisition pass markers");
  }
  return markers;
}

std::string nearest_pass(
  const std::vector<Marker> & markers,
  std::int64_t timestamp_ns,
  double maximum_gap_s)
{
  const auto right = std::lower_bound(
    markers.begin(), markers.end(), timestamp_ns,
    [](const Marker & marker, std::int64_t value) {
      return marker.bag_timestamp_ns < value;
    });
  const Marker * selected = nullptr;
  if (right != markers.end()) {
    selected = &*right;
  }
  if (right != markers.begin()) {
    const Marker * before = &*(right - 1);
    if (selected == nullptr ||
      std::llabs(before->bag_timestamp_ns - timestamp_ns) <=
      std::llabs(selected->bag_timestamp_ns - timestamp_ns))
    {
      selected = before;
    }
  }
  if (selected == nullptr ||
    std::llabs(selected->bag_timestamp_ns - timestamp_ns) >
    static_cast<std::int64_t>(maximum_gap_s * 1.0e9))
  {
    throw std::runtime_error("LiDAR scan has no nearby acquisition pass marker");
  }
  return selected->pass_id;
}

GridKey grid_key(const octomap::OcTree & tree, const octomap::OcTreeKey & key, double resolution)
{
  const octomap::point3d center = tree.keyToCoord(key);
  return {
    static_cast<std::int64_t>(std::floor(center.x() / resolution)),
    static_cast<std::int64_t>(std::floor(center.y() / resolution)),
    static_cast<std::int64_t>(std::floor(center.z() / resolution))
  };
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1.0e-9;
}

octomap::Pointcloud transform_scan(
  const sensor_msgs::msg::PointCloud2 & message,
  const Pose & pose,
  const Config & config)
{
  if (message.header.frame_id != "lidar_link") {
    throw std::runtime_error("mapping LiDAR scan is not in lidar_link");
  }
  const std::size_t total_points = static_cast<std::size_t>(message.width) * message.height;
  const std::size_t stride = std::max<std::size_t>(
    1,
    (total_points + config.maximum_points_per_scan - 1) / config.maximum_points_per_scan);
  sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
  octomap::Pointcloud cloud;
  cloud.reserve(std::min(total_points, config.maximum_points_per_scan));
  const double minimum_range_sq = config.minimum_range_m * config.minimum_range_m;
  const double maximum_range_sq = config.maximum_range_m * config.maximum_range_m;
  std::size_t index = 0;
  for (; x != x.end(); ++x, ++y, ++z, ++index) {
    if (index % stride != 0) {
      continue;
    }
    const Eigen::Vector3d local(*x, *y, *z);
    const double range_sq = local.squaredNorm();
    if (!local.allFinite() || range_sq < minimum_range_sq || range_sq > maximum_range_sq) {
      continue;
    }
    const Eigen::Vector3d world = pose.rotation * local + pose.translation;
    cloud.push_back(
      static_cast<float>(world.x()),
      static_cast<float>(world.y()),
      static_cast<float>(world.z()));
  }
  return cloud;
}

std::size_t voxel_count(const std::map<std::string, PassEvidence> & passes)
{
  std::size_t count = 0;
  for (const auto & item : passes) {
    count += item.second.observable_scan_count.size();
  }
  return count;
}

std::map<std::string, PassEvidence> extract(
  const Config & config,
  const std::vector<Pose> & trajectory,
  const std::vector<Marker> & markers,
  ComparisonCloudSpool & comparison_clouds,
  RegisteredScanSpool & registered_scans)
{
  rosbag2_cpp::Reader reader;
  reader.open(config.bag.string());
  require_topics(reader);
  octomap::OcTree raycaster(config.resolution_m);
  std::map<std::string, PassEvidence> passes;
  std::size_t processed_scans = 0;
  while (reader.has_next()) {
    const auto record = reader.read_next();
    if (record->topic_name != kScanTopic) {
      continue;
    }
    const auto message = deserialize<sensor_msgs::msg::PointCloud2>(record);
    const double scan_timestamp = stamp_seconds(message.header.stamp);
    const std::string pass_id = nearest_pass(
      markers, record->time_stamp, config.maximum_marker_gap_s);
    PassEvidence & pass = passes[pass_id];
    if (scan_timestamp - pass.last_scan_timestamp < config.scan_period_s) {
      continue;
    }
    const Pose pose = interpolate_pose(
      trajectory, scan_timestamp, config.maximum_pose_gap_s);
    const octomap::Pointcloud scan = transform_scan(message, pose, config);
    if (scan.size() < 100) {
      continue;
    }
    // The same GLIM pose and filtered scan that support the OctoMap evidence
    // also feed the operator-facing, per-pass cloud.  This prevents the UI
    // from comparing unregistered raw scans or a merged map that hides when
    // an object was actually present.
    comparison_clouds.append(pass_id, scan);
    registered_scans.append(pass_id, scan_timestamp, pose, scan);
    octomap::KeySet free_cells;
    octomap::KeySet occupied_cells;
    const octomap::point3d origin(
      static_cast<float>(pose.translation.x()),
      static_cast<float>(pose.translation.y()),
      static_cast<float>(pose.translation.z()));
    // OctoMap's discrete batch update performs its established key-ray
    // traversal and gives endpoint voxels precedence over free-space rays.
    raycaster.computeDiscreteUpdate(
      scan, origin, free_cells, occupied_cells, config.maximum_range_m);
    for (const auto & key : free_cells) {
      ++pass.observable_scan_count[grid_key(raycaster, key, config.resolution_m)];
    }
    for (const auto & key : occupied_cells) {
      const GridKey voxel = grid_key(raycaster, key, config.resolution_m);
      ++pass.observable_scan_count[voxel];
      ++pass.hit_scan_count[voxel];
    }
    ++pass.scan_count;
    pass.last_scan_timestamp = scan_timestamp;
    ++processed_scans;
    if (processed_scans % 50 == 0 && voxel_count(passes) > config.maximum_voxels) {
      throw std::runtime_error("stability observation exceeded the configured voxel limit");
    }
  }
  return passes;
}

nlohmann::json voxel_array(std::vector<GridKey> keys)
{
  std::sort(keys.begin(), keys.end());
  nlohmann::json result = nlohmann::json::array();
  for (const GridKey & key : keys) {
    result.push_back({key.x, key.y, key.z});
  }
  return result;
}

nlohmann::json build_output(
  const Config & config,
  const std::map<std::string, PassEvidence> & passes)
{
  nlohmann::json sessions = nlohmann::json::array();
  for (const auto & item : passes) {
    const std::string & pass_id = item.first;
    const PassEvidence & evidence = item.second;
    if (evidence.scan_count < config.minimum_pass_scans) {
      continue;
    }
    std::vector<GridKey> observable;
    std::vector<GridKey> hits;
    observable.reserve(evidence.observable_scan_count.size());
    hits.reserve(evidence.hit_scan_count.size());
    for (const auto & observation : evidence.observable_scan_count) {
      if (observation.second >= config.minimum_observable_scans) {
        observable.push_back(observation.first);
      }
    }
    for (const auto & hit : evidence.hit_scan_count) {
      const auto observed = evidence.observable_scan_count.find(hit.first);
      if (hit.second >= config.minimum_hit_scans &&
        observed != evidence.observable_scan_count.end() &&
        observed->second >= config.minimum_observable_scans)
      {
        hits.push_back(hit.first);
      }
    }
    sessions.push_back({
      {"acquisitionId", pass_id},
      {"scanCount", evidence.scan_count},
      {"hitVoxels", voxel_array(std::move(hits))},
      {"observableVoxels", voxel_array(std::move(observable))}
    });
  }
  if (sessions.size() < 2) {
    throw std::runtime_error(
            "stability extraction needs at least two sufficiently long acquisition passes");
  }
  return {
    {"schema", "go2.stability_observations.v1"},
    {"resolutionM", config.resolution_m},
    {"policy", {
      {"minimumStableHits", 2},
      {"minimumStablePersistence", 0.70},
      {"minimumTransientObservations", 2},
      {"maximumTransientPersistence", 0.40},
      {"minimumReviewComponentVoxels", 2}
    }},
    {"source", {
      {"algorithm", "OctoMap computeDiscreteUpdate key-ray traversal"},
      {"bagFileSetHash", config.bag_hash},
      {"trajectorySha256", config.trajectory_hash},
      {"scanTopic", kScanTopic},
      {"passTopic", kPassTopic},
      {"trajectoryFrame", "map_to_lidar_link"},
      {"maximumRangeM", config.maximum_range_m},
      {"minimumRangeM", config.minimum_range_m},
      {"scanPeriodS", config.scan_period_s},
      {"maximumPointsPerScan", config.maximum_points_per_scan},
      {"maximumComparisonPointsPerScan", config.maximum_comparison_points_per_scan},
      {"minimumHitScans", config.minimum_hit_scans},
      {"minimumObservableScans", config.minimum_observable_scans},
      {"minimumPassScans", config.minimum_pass_scans}
    }},
    {"sessions", std::move(sessions)}
  };
}

void write_atomic(const fs::path & output, const nlohmann::json & value)
{
  if (!output.parent_path().empty()) {
    fs::create_directories(output.parent_path());
  }
  const fs::path temporary = output.string() + ".tmp";
  if (fs::exists(temporary)) {
    fs::remove(temporary);
  }
  {
    std::ofstream stream(temporary, std::ios::out | std::ios::trunc);
    if (!stream) {
      throw std::runtime_error("cannot create stability observation output");
    }
    stream << value.dump(2) << '\n';
    stream.flush();
    if (!stream) {
      throw std::runtime_error("cannot finish stability observation output");
    }
  }
  fs::rename(temporary, output);
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const Config config = parse_arguments(argc, argv);
    const std::vector<Pose> trajectory = load_trajectory(config.trajectory);
    const std::vector<Marker> markers = load_markers(config.bag);
    ComparisonCloudSpool comparison_clouds(
      config.comparison_cloud_root,
      config.maximum_comparison_points_per_scan);
    RegisteredScanSpool registered_scans(config.registered_scan_root);
    const auto passes = extract(
      config, trajectory, markers, comparison_clouds, registered_scans);
    nlohmann::json output = build_output(config, passes);
    std::set<std::string> eligible_pass_ids;
    for (const auto & session : output["sessions"]) {
      eligible_pass_ids.insert(session["acquisitionId"].get<std::string>());
    }
    output["comparisonClouds"] = comparison_clouds.finalize(eligible_pass_ids);
    output["registeredScanFrames"] = registered_scans.finalize(eligible_pass_ids);
    write_atomic(config.output, output);
    std::cout << "wrote " << output["sessions"].size()
              << " acquisition passes to " << config.output << std::endl;
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "stability extraction failed: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 2;
  }
}
