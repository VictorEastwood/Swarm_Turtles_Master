#include <data_logger/storage.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <robot_interfaces/msg/turtle_observation.hpp>

#include <algorithm>
#include <filesystem>
#include <set>
#include <vector>

namespace
{
using Packet = robot_interfaces::msg::TurtleObservation;
using storage::Statement;
namespace fs = std::filesystem;

class Recorder
{
public:
  explicit Recorder(const std::string & path)
  : db_(new_database(path), SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE)
  {
    db_.exec(R"sql(
      PRAGMA journal_mode=WAL;
      PRAGMA synchronous=NORMAL;
      PRAGMA foreign_keys=ON;
      BEGIN IMMEDIATE;
      CREATE TABLE observations (
        seq INTEGER PRIMARY KEY, receive_steady_ns INTEGER NOT NULL,
        domain_id INTEGER NOT NULL, robot_id INTEGER NOT NULL, system_time INTEGER NOT NULL,
        has_odom INTEGER, odom_age_ms INTEGER, x REAL, y REAL, z REAL,
        qx REAL, qy REAL, qz REAL, qw REAL,
        has_rtk INTEGER, rtk_age_ms INTEGER, rtk_fixed INTEGER, fix_type INTEGER,
        satellites_used INTEGER, time_utc_usec INTEGER, latitude_deg REAL, longitude_deg REAL,
        altitude_msl_m REAL, altitude_ellipsoid_m REAL, heading REAL, eph REAL, epv REAL,
        packet_cdr BLOB NOT NULL);
      CREATE INDEX by_domain_time ON observations(domain_id, system_time);
      CREATE TABLE ranges (
        seq INTEGER NOT NULL REFERENCES observations(seq), target_id INTEGER NOT NULL,
        distance_m REAL, fp_rssi REAL, rx_rssi REAL);
      CREATE INDEX by_sequence ON ranges(seq);
      PRAGMA user_version=1;
      COMMIT;
    )sql");
    packet_ = std::make_unique<Statement>(db_, R"sql(
      INSERT INTO observations VALUES(NULL,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)
    )sql");
    range_ = std::make_unique<Statement>(db_, "INSERT INTO ranges VALUES(?,?,?,?,?)");
  }

  void append(int domain, const Packet & p)
  {
    const auto arrival = storage::steady_ns();
    if (!active_) {
      db_.exec("BEGIN IMMEDIATE");
      active_ = true;
    }
    auto & row = *packet_;
    row.integer(1, arrival);
    row.integer(2, domain);
    row.integer(3, p.id);
    row.integer(4, p.system_time);
    row.integer(5, p.has_odom);
    row.integer(6, p.odom_age_ms);
    if (p.has_odom) {
      const auto & pose = p.odom.pose.pose;
      row.real(7, pose.position.x);
      row.real(8, pose.position.y);
      row.real(9, pose.position.z);
      row.real(10, pose.orientation.x);
      row.real(11, pose.orientation.y);
      row.real(12, pose.orientation.z);
      row.real(13, pose.orientation.w);
    }
    row.integer(14, p.has_rtk);
    row.integer(15, p.rtk_age_ms);
    row.integer(16, p.rtk_fixed);
    if (p.has_rtk) {
      row.integer(17, p.fix_type);
      row.integer(18, p.satellites_used);
      row.integer(19, p.time_utc_usec);
      row.real(20, p.latitude_deg);
      row.real(21, p.longitude_deg);
      row.real(22, p.altitude_msl_m);
      row.real(23, p.altitude_ellipsoid_m);
      row.real(24, p.heading);
      row.real(25, p.eph);
      row.real(26, p.epv);
    }
    serializer_.serialize_message(&p, &buffer_);
    row.blob(27, buffer_.get_rcl_serialized_message().buffer, buffer_.size());
    row.next();
    const int64_t seq = sqlite3_last_insert_rowid(db_.get());
    for (const auto & range : p.distances) {
      range_->integer(1, seq);
      range_->integer(2, range.id);
      range_->real(3, range.dis);
      range_->real(4, range.fp_rssi);
      range_->real(5, range.rx_rssi);
      range_->next();
    }
  }

  void commit()
  {
    if (active_) {
      db_.exec("COMMIT");
      active_ = false;
    }
  }

  void finish(const rclcpp::Logger & logger)
  {
    commit();
    // The read-only solver may outlive the writer. Make the main .db portable
    // even when SQLite cannot perform its usual last-connection checkpoint.
    const auto rc = sqlite3_wal_checkpoint_v2(
      db_.get(), "main", SQLITE_CHECKPOINT_TRUNCATE, nullptr, nullptr);
    if (rc == SQLITE_BUSY) {
      RCLCPP_WARN(logger, "Database still in use. Keep the WAL with logger.db or use SQLite backup");
    } else {
      db_.check(rc);
    }
  }

private:
  static std::string new_database(const std::string & path)
  {
    if (path.empty() || fs::exists(path)) {
      throw std::invalid_argument("db_path must name a new file: " + path);
    }
    fs::create_directories(fs::absolute(path).parent_path());
    return path;
  }

  storage::Database db_;
  bool active_{false};
  std::unique_ptr<Statement> packet_, range_;
  rclcpp::Serialization<Packet> serializer_;
  rclcpp::SerializedMessage buffer_;
};

// All subscriptions and the commit timer run in the same executor. Each
// subscription gets the source domain from its DDS context, never from the payload.
void run()
{
  auto master = std::make_shared<rclcpp::Node>("continuous_logger");
  const auto logger = master->get_logger();
  const auto domains = master->declare_parameter("source_domains", std::vector<int64_t>{});
  const auto ids = master->declare_parameter("robot_ids", std::vector<int64_t>{});
  const auto reference = master->declare_parameter<int>("reference_robot_id", 1);
  const int period = master->declare_parameter<int>("commit_period_ms", 40);
  const auto path = master->declare_parameter<std::string>("db_path", "");
  const auto master_domain = master->get_node_base_interface()->get_context()->get_domain_id();
  if (domains.empty() || domains.size() != ids.size() || period < 1 ||
    std::find(ids.begin(), ids.end(), reference) == ids.end())
  {
    throw std::invalid_argument("Check source_domains, robot_ids, reference and commit period");
  }

  std::set<int64_t> used_domains, used_ids;
  std::vector<rclcpp::Context::SharedPtr> contexts;
  std::vector<rclcpp::Node::SharedPtr> receivers;
  std::vector<rclcpp::Subscription<Packet>::SharedPtr> subscriptions;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(master);
  for (size_t i = 0; i < domains.size(); ++i) {
    const auto domain = domains[i], id = ids[i];
    if (domain < 0 || domain > 232 || size_t(domain) == master_domain || id < 0 || id > 255 ||
      !used_domains.insert(domain).second || !used_ids.insert(id).second)
    {
      throw std::invalid_argument("Invalid or duplicate source domain / UWB ID");
    }
    auto context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init;
    init.set_domain_id(domain);
    init.auto_initialize_logging(false);
    context->init(0, nullptr, init);
    contexts.push_back(context);
    auto receiver = std::make_shared<rclcpp::Node>(
      "turtle_receiver_" + std::to_string(domain),
      rclcpp::NodeOptions().context(context).start_parameter_services(false)
      .start_parameter_event_publisher(false));
    receivers.push_back(receiver);
    executor.add_node(receiver);
  }

  Recorder recorder(path);
  RCLCPP_INFO(logger, "Master domain %zu recording %s", master_domain, path.c_str());
  for (size_t i = 0; i < domains.size(); ++i) {
    const int domain = domains[i], id = ids[i];
    RCLCPP_INFO(logger, "Domain %d -> UWB %d", domain, id);
    subscriptions.push_back(receivers[i]->create_subscription<Packet>(
      "/turtle/observation", rclcpp::QoS(100),
      [&, domain, id](const Packet & p) {
        if (p.domain_id != domain || p.id != id) {
          RCLCPP_ERROR_THROTTLE(logger, *master->get_clock(), 3000,
            "Rejected packet in domain %d: expected UWB %d, received domain %u UWB %u",
            domain, id, p.domain_id, p.id);
          return;
        }
        recorder.append(domain, p);
      }));
  }
  auto timer = master->create_wall_timer(
    std::chrono::milliseconds(period), [&recorder]() {recorder.commit();});
  executor.spin();
  recorder.finish(logger);
  for (auto & context : contexts) {context->shutdown("recording complete");}
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    run();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("continuous_logger"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
