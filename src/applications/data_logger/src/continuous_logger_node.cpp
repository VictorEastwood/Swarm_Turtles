#include "nav_msgs/msg/odometry.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe2.hpp"
#include "px4_msgs/msg/sensor_gps.hpp"
#include "rclcpp/rclcpp.hpp"
#include "data_logger/recording_storage.hpp"

#include <sqlite3.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace data_logger
{
namespace
{

struct CallbackTime
{
  int64_t unix_ns;
  int64_t steady_ns;
};

CallbackTime callback_time()
{
  return {
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count(),
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count()};
}

void check_sqlite(int result, sqlite3 * database, const std::string & operation)
{
  if (result != SQLITE_OK) {
    throw std::runtime_error(operation + ": " + sqlite3_errmsg(database));
  }
}

}  // namespace

class ContinuousLoggerNode : public rclcpp::Node
{
public:
  ContinuousLoggerNode()
  : Node("continuous_logger")
  {
    const auto domain_id = get_node_base_interface()->get_context()->get_domain_id();
    output_root_ = declare_parameter<std::string>(
      "output_root", recording::default_log_root(domain_id, "local_data_logger"));
    odometry_topic_ = declare_parameter<std::string>("odometry_topic", "/Odometry");
    node_frame2_topic_ = declare_parameter<std::string>(
      "node_frame2_topic", "nlink_linktrack_nodeframe2");
    rtk_topic_ = declare_parameter<std::string>(
      "rtk_topic", "/fmu/out/vehicle_gps_position");
    commit_interval_ = declare_parameter<int>("commit_interval", 50);
    commit_period_ms_ = declare_parameter<int>("commit_period_ms", 1000);
    if (output_root_.empty() || odometry_topic_.empty() || node_frame2_topic_.empty() ||
      rtk_topic_.empty() || commit_interval_ <= 0 || commit_period_ms_ <= 0)
    {
      throw std::invalid_argument("invalid continuous logger parameter");
    }

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {handle_odometry(*message);});
    rtk_subscription_ = create_subscription<px4_msgs::msg::SensorGps>(
      rtk_topic_, rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::SensorGps::ConstSharedPtr message) {cache_rtk(*message);});
    node_frame2_subscription_ =
      create_subscription<nlink_interfaces::msg::LinktrackNodeframe2>(
      node_frame2_topic_, rclcpp::SensorDataQoS(),
      [this](nlink_interfaces::msg::LinktrackNodeframe2::ConstSharedPtr message) {
        handle_node_frame2(*message);
      });

    commit_timer_ = create_wall_timer(
      std::chrono::milliseconds(commit_period_ms_), [this]() {commit_and_begin();});

    RCLCPP_INFO(get_logger(), "Waiting for local NodeFrame2 ID before opening database");
    RCLCPP_INFO(
      get_logger(),
      "Sampling follows node_frame2; playback time base is its system_time");
  }

  ~ContinuousLoggerNode() override
  {
    std::lock_guard<std::mutex> lock(database_mutex_);
    if (database_ == nullptr) {
      return;
    }
    commit_transaction();
    sqlite3_finalize(insert_uwb_);
    sqlite3_finalize(insert_distance_);
    sqlite3_finalize(insert_rtk_);
    sqlite3_close(database_);
    database_ = nullptr;
    try {write_run_metadata("closed");}
    catch (const std::exception & error) {RCLCPP_ERROR(get_logger(), "%s", error.what());}
  }

private:
  void write_run_metadata(const QString & status)
  {
    auto metadata = run_->metadata("local_data", robot_id_);
    metadata["robot_id"] = robot_id_;
    metadata["status"] = status;
    metadata["database"] = QString::fromStdString(
      std::filesystem::path(database_path_).filename().string());
    recording::write_json(run_->path / "run.json", metadata);
  }

  void open_database(int id)
  {
    robot_id_ = id;
    run_ = recording::allocate_run(
      std::filesystem::path(output_root_) / ("local_" + recording::id_text(id)));
    database_path_ = (run_->path / ("local_data_id_" + recording::id_text(id) + ".db")).string();

    if (sqlite3_open_v2(
        database_path_.c_str(), &database_,
        SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX, nullptr) != SQLITE_OK)
    {
      const std::string detail = database_ ? sqlite3_errmsg(database_) : "unknown SQLite error";
      throw std::runtime_error("cannot open logger database: " + detail);
    }
    sqlite3_busy_timeout(database_, 2000);

    const char * schema =
      R"sql(
      PRAGMA journal_mode=WAL;
      PRAGMA synchronous=NORMAL;
      PRAGMA foreign_keys=ON;

      CREATE TABLE metadata (
        key TEXT PRIMARY KEY,
        value TEXT NOT NULL
      );
      INSERT OR REPLACE INTO metadata(key, value) VALUES
        ('time_base', 'node_frame2_system_time'),
        ('uwb_local_time_storage', 'raw_uint32'),
        ('schema_version', '4'),
        ('system_time_source', 'device_frame'),
        ('system_time_units', 'milliseconds'),
        ('local_time_role', 'raw diagnostic only; not playback time base'),
        ('host_time_units', 'nanoseconds'),
        ('host_unix_clock', 'system_clock Unix epoch; host synchronization required'),
        ('host_steady_clock', 'steady_clock; same host/process comparisons only'),
        ('callback_time_semantics', 'callback entry before database mutex; not serial receive time'),
        ('gps_time_units', 'microseconds; UTC zero retained when unavailable'),
        ('uwb_quality_source', 'nodeframe2; raw decoded values; no quality filtering');

      CREATE TABLE uwb_frames (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        local_time INTEGER NOT NULL,
        robot_id INTEGER NOT NULL,
        position_x REAL, position_y REAL, position_z REAL,
        orientation_x REAL, orientation_y REAL, orientation_z REAL, orientation_w REAL,
        velocity_x REAL, velocity_y REAL, velocity_z REAL,
        system_time INTEGER NOT NULL,
        callback_unix_ns INTEGER, callback_steady_ns INTEGER,
        odom_stamp_sec INTEGER, odom_stamp_nanosec INTEGER,
        odom_callback_unix_ns INTEGER, odom_callback_steady_ns INTEGER,
        role INTEGER NOT NULL, voltage_v REAL, node_count INTEGER NOT NULL
      );
      CREATE INDEX idx_uwb_system_time ON uwb_frames(system_time);
      CREATE INDEX idx_uwb_robot_time ON uwb_frames(robot_id, system_time);

      CREATE TABLE uwb_distances (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        uwb_frame_id INTEGER NOT NULL,
        target_id INTEGER NOT NULL,
        distance_m REAL NOT NULL,
        target_role INTEGER NOT NULL, fp_rssi REAL, rx_rssi REAL,
        FOREIGN KEY(uwb_frame_id) REFERENCES uwb_frames(id) ON DELETE CASCADE
      );
      CREATE INDEX idx_distance_frame ON uwb_distances(uwb_frame_id);

      CREATE TABLE rtk_samples (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        uwb_local_time INTEGER NOT NULL,
        uwb_system_time INTEGER NOT NULL,
        latitude_deg REAL,
        longitude_deg REAL,
        fix_type INTEGER,
        gps_timestamp_us INTEGER, gps_timestamp_sample_us INTEGER,
        gps_time_utc_us INTEGER, gps_timestamp_time_relative_us INTEGER,
        gps_callback_unix_ns INTEGER, gps_callback_steady_ns INTEGER
      );
      CREATE INDEX idx_rtk_uwb_system_time ON rtk_samples(uwb_system_time);
    )sql";
    check_sqlite(sqlite3_exec(database_, schema, nullptr, nullptr, nullptr), database_, "schema");

    constexpr const char * uwb_sql =
      R"sql(
      INSERT INTO uwb_frames(
        local_time, robot_id, position_x, position_y, position_z,
        orientation_x, orientation_y, orientation_z, orientation_w,
        velocity_x, velocity_y, velocity_z,
        system_time, callback_unix_ns, callback_steady_ns,
        odom_stamp_sec, odom_stamp_nanosec,
        odom_callback_unix_ns, odom_callback_steady_ns,
        role, voltage_v, node_count)
      VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
    )sql";
    constexpr const char * distance_sql =
      "INSERT INTO uwb_distances(uwb_frame_id, target_id, distance_m, target_role, fp_rssi, rx_rssi) "
      "VALUES(?, ?, ?, ?, ?, ?)";
    constexpr const char * rtk_sql =
      "INSERT INTO rtk_samples(uwb_local_time, latitude_deg, longitude_deg, fix_type, "
      "gps_timestamp_us, gps_timestamp_sample_us, gps_time_utc_us, "
      "gps_timestamp_time_relative_us, gps_callback_unix_ns, gps_callback_steady_ns, uwb_system_time) "
      "VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)";
    check_sqlite(
      sqlite3_prepare_v2(
        database_, uwb_sql, -1, &insert_uwb_,
        nullptr), database_, "prepare UWB");
    check_sqlite(
      sqlite3_prepare_v2(database_, distance_sql, -1, &insert_distance_, nullptr),
      database_, "prepare distance");
    check_sqlite(
      sqlite3_prepare_v2(
        database_, rtk_sql, -1, &insert_rtk_,
        nullptr), database_, "prepare RTK");
    begin_transaction();
    write_run_metadata("recording");
    RCLCPP_INFO(get_logger(), "Local data database: %s", database_path_.c_str());
  }

  void handle_odometry(const nav_msgs::msg::Odometry & message)
  {
    const auto entry_time = callback_time();
    std::lock_guard<std::mutex> lock(database_mutex_);
    odom_callback_time_ = entry_time;
    latest_odometry_ = message;
    have_odometry_ = true;
  }

  void cache_rtk(const px4_msgs::msg::SensorGps & message)
  {
    const auto entry_time = callback_time();
    std::lock_guard<std::mutex> lock(database_mutex_);
    rtk_callback_time_ = entry_time;
    latest_rtk_ = message;
    have_rtk_ = true;
  }

  void handle_node_frame2(const nlink_interfaces::msg::LinktrackNodeframe2 & message)
  {
    const auto entry_time = callback_time();
    std::lock_guard<std::mutex> lock(database_mutex_);
    if (database_ == nullptr) {open_database(message.id);}
    if (message.id != robot_id_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Local ID changed from %d to %u; rejecting frame. Restart logger to change ID.",
        robot_id_, static_cast<unsigned>(message.id));
      return;
    }
    int column = 1;
    sqlite3_bind_int64(insert_uwb_, column++, message.local_time);
    sqlite3_bind_int(insert_uwb_, column++, message.id);
    if (have_odometry_) {
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.position.x);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.position.y);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.position.z);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.orientation.x);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.orientation.y);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.orientation.z);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.pose.pose.orientation.w);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.twist.twist.linear.x);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.twist.twist.linear.y);
      sqlite3_bind_double(insert_uwb_, column++, latest_odometry_.twist.twist.linear.z);
    } else {
      for (int empty_column = column; empty_column < column + 10; ++empty_column) {
        sqlite3_bind_null(insert_uwb_, empty_column);
      }
    }
    sqlite3_bind_int64(insert_uwb_, 13, message.system_time);
    sqlite3_bind_int64(insert_uwb_, 14, entry_time.unix_ns);
    sqlite3_bind_int64(insert_uwb_, 15, entry_time.steady_ns);
    if (have_odometry_) {
      sqlite3_bind_int64(insert_uwb_, 16, latest_odometry_.header.stamp.sec);
      sqlite3_bind_int64(insert_uwb_, 17, latest_odometry_.header.stamp.nanosec);
      sqlite3_bind_int64(insert_uwb_, 18, odom_callback_time_.unix_ns);
      sqlite3_bind_int64(insert_uwb_, 19, odom_callback_time_.steady_ns);
    }
    sqlite3_bind_int(insert_uwb_, 20, message.role);
    sqlite3_bind_double(insert_uwb_, 21, message.voltage);
    sqlite3_bind_int64(insert_uwb_, 22, static_cast<sqlite3_int64>(message.nodes.size()));
    if (!step_and_reset(insert_uwb_, "node_frame2 sample")) {
      return;
    }

    const sqlite3_int64 frame_id = sqlite3_last_insert_rowid(database_);
    for (const auto & distance : message.nodes) {
      sqlite3_bind_int64(insert_distance_, 1, frame_id);
      sqlite3_bind_int(insert_distance_, 2, distance.id);
      sqlite3_bind_double(insert_distance_, 3, distance.dis);
      sqlite3_bind_int(insert_distance_, 4, distance.role);
      sqlite3_bind_double(insert_distance_, 5, distance.fp_rssi);
      sqlite3_bind_double(insert_distance_, 6, distance.rx_rssi);
      step_and_reset(insert_distance_, "UWB distance");
    }

    sqlite3_bind_int64(insert_rtk_, 1, message.local_time);
    sqlite3_bind_int64(insert_rtk_, 11, message.system_time);
    if (have_rtk_) {
      sqlite3_bind_double(insert_rtk_, 2, latest_rtk_.latitude_deg);
      sqlite3_bind_double(insert_rtk_, 3, latest_rtk_.longitude_deg);
      sqlite3_bind_int(insert_rtk_, 4, latest_rtk_.fix_type);
      sqlite3_bind_int64(insert_rtk_, 5, latest_rtk_.timestamp);
      sqlite3_bind_int64(insert_rtk_, 6, latest_rtk_.timestamp_sample);
      sqlite3_bind_int64(insert_rtk_, 7, latest_rtk_.time_utc_usec);
      sqlite3_bind_int64(insert_rtk_, 8, latest_rtk_.timestamp_time_relative);
      sqlite3_bind_int64(insert_rtk_, 9, rtk_callback_time_.unix_ns);
      sqlite3_bind_int64(insert_rtk_, 10, rtk_callback_time_.steady_ns);
    } else {
      sqlite3_bind_null(insert_rtk_, 2);
      sqlite3_bind_null(insert_rtk_, 3);
      sqlite3_bind_null(insert_rtk_, 4);
    }
    step_and_reset(insert_rtk_, "RTK sample");
    mark_pending_write();
  }

  bool step_and_reset(sqlite3_stmt * statement, const char * description)
  {
    const int result = sqlite3_step(statement);
    if (result != SQLITE_DONE) {
      RCLCPP_ERROR(get_logger(), "Cannot write %s: %s", description, sqlite3_errmsg(database_));
      sqlite3_reset(statement);
      sqlite3_clear_bindings(statement);
      return false;
    }
    sqlite3_reset(statement);
    sqlite3_clear_bindings(statement);
    return true;
  }

  void mark_pending_write()
  {
    ++pending_writes_;
    if (pending_writes_ >= static_cast<std::size_t>(commit_interval_)) {
      commit_and_begin_locked();
    }
  }

  void begin_transaction()
  {
    check_sqlite(
      sqlite3_exec(database_, "BEGIN IMMEDIATE TRANSACTION", nullptr, nullptr, nullptr),
      database_, "begin transaction");
    transaction_active_ = true;
  }

  void commit_transaction()
  {
    if (!transaction_active_) {
      return;
    }
    if (sqlite3_exec(database_, "COMMIT", nullptr, nullptr, nullptr) != SQLITE_OK) {
      RCLCPP_ERROR(get_logger(), "Cannot commit logger database: %s", sqlite3_errmsg(database_));
      sqlite3_exec(database_, "ROLLBACK", nullptr, nullptr, nullptr);
    }
    transaction_active_ = false;
    pending_writes_ = 0;
  }

  void commit_and_begin()
  {
    std::lock_guard<std::mutex> lock(database_mutex_);
    commit_and_begin_locked();
  }

  void commit_and_begin_locked()
  {
    if (database_ == nullptr) {return;}
    commit_transaction();
    begin_transaction();
  }

  std::string output_root_;
  std::string database_path_;
  std::optional<recording::Run> run_;
  int robot_id_{-1};
  std::string odometry_topic_;
  std::string node_frame2_topic_;
  std::string rtk_topic_;
  int commit_interval_{50};
  int commit_period_ms_{1000};
  sqlite3 * database_{nullptr};
  sqlite3_stmt * insert_uwb_{nullptr};
  sqlite3_stmt * insert_distance_{nullptr};
  sqlite3_stmt * insert_rtk_{nullptr};
  std::mutex database_mutex_;
  bool transaction_active_{false};
  std::size_t pending_writes_{0};
  nav_msgs::msg::Odometry latest_odometry_;
  px4_msgs::msg::SensorGps latest_rtk_;
  CallbackTime odom_callback_time_{};
  CallbackTime rtk_callback_time_{};
  bool have_odometry_{false};
  bool have_rtk_{false};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<nlink_interfaces::msg::LinktrackNodeframe2>::SharedPtr
    node_frame2_subscription_;
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr rtk_subscription_;
  rclcpp::TimerBase::SharedPtr commit_timer_;
};

}  // namespace data_logger

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<data_logger::ContinuousLoggerNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("continuous_logger"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
