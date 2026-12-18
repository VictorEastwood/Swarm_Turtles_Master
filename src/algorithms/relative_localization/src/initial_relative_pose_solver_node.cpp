#include "online_se/localization_runtime.hpp"
#include <data_logger/storage.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <robot_interfaces/msg/current_relative_pose_array.hpp>
#include <robot_interfaces/msg/initial_relative_transform_array.hpp>
#include <robot_interfaces/msg/turtle_observation.hpp>

#include <cstring>
#include <filesystem>
#include <future>
#include <set>

namespace
{
using namespace online_localization;
using namespace std::chrono_literals;
using Packet = robot_interfaces::msg::TurtleObservation;
using Fixed = robot_interfaces::msg::InitialRelativeTransformArray;
using Current = robot_interfaces::msg::CurrentRelativePoseArray;

template<class Position, class Rotation>
void planar_pose(Position & p, Rotation & q, const Pose & pose)
{
  p.x = pose.position.x();
  p.y = pose.position.y();
  q.z = pose.orientation.z();
  q.w = pose.orientation.w();
}

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : Node("initial_relative_pose_solver"),
    path_(declare_parameter<std::string>("db_path", "")),
    reference_(declare_parameter<int>("reference_robot_id", 1)),
    config_(configuration()),
    runtime_(declare_parameter<std::string>("algorithm", "huber_tree_v2"), config_),
    tracker_(config_.max_gap_ms, 3000, declare_parameter<int>("odom_timeout_ms", 1000),
      config_.reset_ms)
  {
    const auto ids = declare_parameter("robot_ids", std::vector<int64_t>{});
    robots_.insert(ids.begin(), ids.end());
    if (path_.empty() || !robots_.count(reference_)) {
      throw std::invalid_argument("Check db_path, robot_ids and reference_robot_id");
    }
    fixed_ = create_publisher<Fixed>(
      "/initial_relative_transforms", rclcpp::QoS(1).reliable().transient_local());
    current_ = create_publisher<Current>("/current_relative_poses", 10);
    display_ = create_publisher<Packet>("/master/observation", rclcpp::QoS(50).best_effort());
    reset();
    timer_ = create_wall_timer(50ms, [this]() {tick();});
    RCLCPP_INFO(get_logger(), "Reading %s, reference UWB %d", path_.c_str(), reference_);
  }

private:
  Config configuration()
  {
    Config c;
    c.max_gap_ms = declare_parameter<int>("odom_max_gap_ms", 200);
    c.wait_ms = declare_parameter<int>("alignment_wait_ms", 250);
    c.reset_ms = declare_parameter<int>("clock_reset_threshold_ms", 10000);
    c.sample_count = declare_parameter<int>("sample_count_per_pair", 300);
    c.minimum_samples = declare_parameter<int>("min_samples_per_pair", 20);
    c.first_delay_ms = declare_parameter<int>("first_solve_delay_ms", 5000);
    c.period_ms = declare_parameter<int>("solve_period_ms", 2000);
    c.history_ms = declare_parameter<int>("history_ms", 120000);
    return c;
  }

  void reset()
  {
    ++generation_;
    runtime_.reset(path_, reference_);
    tracker_.reset(reference_);
    source_times_.clear();
    solution_.clear();
    Fixed empty;
    empty.id = reference_;
    fixed_->publish(empty);
  }

  bool open_reader()
  {
    if (!std::filesystem::exists(path_)) {return false;}
    auto db = std::make_unique<storage::Database>(path_, SQLITE_OPEN_READONLY);
    storage::Statement version(*db, "PRAGMA user_version");
    if (!version.next() || !sqlite3_column_int(version.get(), 0)) {return false;}
    if (sqlite3_column_int(version.get(), 0) != 1) {
      throw std::runtime_error("Unsupported logger.db schema");
    }
    db_ = std::move(db);
    rows_ = std::make_unique<storage::Statement>(*db_,
      "SELECT seq, receive_steady_ns, packet_cdr FROM observations "
      "WHERE seq > ? ORDER BY seq LIMIT 512");
    return true;
  }

  void ingest(const Packet & p, int64_t arrival)
  {
    // Keep distances even when RTK has no fix. Never use a default zero odometry pose.
    if (!p.has_odom) {return;}
    const auto previous = source_times_.find(p.id);
    if (previous != source_times_.end()) {
      const int32_t delta = static_cast<int32_t>(p.system_time - previous->second);
      if (delta < -config_.reset_ms) {
        RCLCPP_WARN(get_logger(), "UWB %u clock reset, clearing alignment", p.id);
        reset();
      } else if (delta <= 0) {
        return;
      }
    }
    // A missing reference or an unsynchronized peer must not grow the alignment buffer.
    if (p.id != reference_) {
      auto anchor = source_times_.find(reference_);
      if (anchor == source_times_.end()) {return;}
      const int64_t offset = static_cast<int32_t>(p.system_time - anchor->second);
      if (std::abs(offset) > config_.reset_ms) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "UWB %u out of sync with reference or reference offline", p.id);
        return;
      }
    }
    source_times_[p.id] = p.system_time;
    const auto & pose = p.odom.pose.pose;
    Observation observation{p.id, p.system_time, sequence_, arrival,
      {pose.position.x, pose.position.y, 0.0},
      {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}, {}};
    for (const auto & d : p.distances) {
      if (robots_.count(d.id)) {
        observation.ranges.push_back({d.id, d.dis, d.fp_rssi, d.rx_rssi});
      }
    }
    if (!runtime_.ingest(observation)) {reset(); return;}
    tracker_.ingest(observation, arrival);
    auto job = runtime_.advance(arrival, !pending_.valid());
    if (job) {
      pending_generation_ = generation_;
      pending_ = std::async(std::launch::async,
        [work = std::move(*job)]() mutable {return work.solve();});
    }
  }

  void complete(const Attempt & attempt)
  {
    const auto & estimate = attempt.estimate;
    RCLCPP_INFO(get_logger(), "2D %s: %zu peer(s), %.2f ms",
      estimate.status.c_str(), estimate.transforms.size(), attempt.solve_ms);
    if (estimate.transforms.empty()) {return;}
    tracker_.set_solution(estimate.transforms);
    Fixed fixed;
    fixed.id = reference_;
    solution_ = std::filesystem::path(path_).parent_path().filename().string() +
      "-" + std::to_string(attempt.sequence);
    fixed.solution_id = solution_;
    for (const auto & [id, pose] : estimate.transforms) {
      auto & item = fixed.transforms.emplace_back();
      item.id = id;
      item.status = item.VALID;
      planar_pose(item.transform.translation, item.transform.rotation, pose);
    }
    fixed_->publish(fixed);
  }

  void tick()
  {
    if (!rows_ && !open_reader()) {return;}
    rows_->integer(1, sequence_);
    while (rows_->next()) {
      auto * row = rows_->get();
      sequence_ = sqlite3_column_int64(row, 0);
      const auto arrival = sqlite3_column_int64(row, 1);
      const auto bytes = sqlite3_column_bytes(row, 2);
      rclcpp::SerializedMessage buffer(bytes);
      auto & raw = buffer.get_rcl_serialized_message();
      std::memcpy(raw.buffer, sqlite3_column_blob(row, 2), bytes);
      raw.buffer_length = bytes;
      Packet packet;
      serializer_.deserialize_message(&buffer, &packet);
      ingest(packet, arrival);
      if (storage::steady_ns() - arrival < 1000000000LL && display_->get_subscription_count()) {
        display_->publish(packet);
      }
    }
    if (pending_.valid() && pending_.wait_for(0s) == std::future_status::ready) {
      auto result = pending_.get();
      if (generation_ == pending_generation_) {complete(result);}
    }
    Current message;
    message.id = reference_;
    message.solution_id = solution_;
    for (const auto & pose : tracker_.current(storage::steady_ns())) {
      auto & item = message.poses.emplace_back();
      item.id = pose.robot;
      item.status = pose.status == PoseStatus::valid ? item.VALID :
        (pose.status == PoseStatus::stale ? item.STALE : item.WAITING);
      if (item.status == item.VALID) {
        item.system_time = uint32_t(pose.time);
        planar_pose(item.pose.position, item.pose.orientation, pose.pose);
      }
    }
    current_->publish(message);
  }

  std::string path_, solution_;
  int reference_;
  Config config_;
  Runtime runtime_;
  PoseTracker tracker_;
  std::set<int> robots_;
  std::map<int, uint32_t> source_times_;
  std::unique_ptr<storage::Database> db_;
  std::unique_ptr<storage::Statement> rows_;
  int64_t sequence_{0}, generation_{0}, pending_generation_{0};
  std::future<Attempt> pending_;
  rclcpp::Serialization<Packet> serializer_;
  rclcpp::Publisher<Fixed>::SharedPtr fixed_;
  rclcpp::Publisher<Current>::SharedPtr current_;
  rclcpp::Publisher<Packet>::SharedPtr display_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<LocalizationNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("initial_relative_pose_solver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
