#include <algorithm>
#include <cctype>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <sqlite3.h>

#include "px4_msgs/msg/sensor_gps.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
constexpr std::size_t kBufferSize = 100;
constexpr std::size_t kFramesPerSession = 20;

bool parse_non_negative_integer(const std::string & text, int & value)
{
  if (text.empty() ||
    !std::all_of(text.begin(), text.end(), [](unsigned char c) {return std::isdigit(c);}))
  {
    return false;
  }

  try {
    std::size_t parsed = 0;
    const long long result = std::stoll(text, &parsed);
    if (parsed != text.size() || result > std::numeric_limits<int>::max()) {
      return false;
    }
    value = static_cast<int>(result);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}
}  // namespace

class GnssLoggerNode : public rclcpp::Node
{
public:
  explicit GnssLoggerNode(int robot_id)
  : Node("gnss_logger_node"), robot_id_(robot_id)
  {
    subscription_ = create_subscription<px4_msgs::msg::SensorGps>(
      "/fmu/out/vehicle_gps_position", rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::SensorGps::UniquePtr msg) {
        auto shared_msg = std::shared_ptr<px4_msgs::msg::SensorGps>(std::move(msg));
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        buffer_.push_back(std::move(shared_msg));
        if (buffer_.size() > kBufferSize) {
          buffer_.pop_front();
        }
      });
  }

  ~GnssLoggerNode() override
  {
    if (db_ != nullptr) {
      sqlite3_close(db_);
    }
  }

  bool open_database(const std::filesystem::path & path)
  {
    if (sqlite3_open(path.string().c_str(), &db_) != SQLITE_OK) {
      RCLCPP_ERROR(get_logger(), "Cannot open database: %s", sqlite3_errmsg(db_));
      return false;
    }

    constexpr const char * sql = R"(
      CREATE TABLE IF NOT EXISTS gnss_data (
        id                      INTEGER PRIMARY KEY AUTOINCREMENT,
        session_id              INTEGER NOT NULL,
        robot_id                INTEGER NOT NULL,
        timestamp               INTEGER NOT NULL,
        timestamp_sample        INTEGER NOT NULL,
        device_id               INTEGER NOT NULL,
        latitude_deg            REAL,
        longitude_deg           REAL,
        altitude_msl_m          REAL,
        altitude_ellipsoid_m    REAL,
        s_variance_m_s          REAL,
        c_variance_rad          REAL,
        fix_type                INTEGER NOT NULL,
        eph                     REAL,
        epv                     REAL,
        hdop                    REAL,
        vdop                    REAL,
        noise_per_ms            INTEGER NOT NULL,
        automatic_gain_control  INTEGER NOT NULL,
        jamming_state           INTEGER NOT NULL,
        jamming_indicator       INTEGER NOT NULL,
        spoofing_state          INTEGER NOT NULL,
        authentication_state    INTEGER NOT NULL,
        vel_m_s                 REAL,
        vel_n_m_s               REAL,
        vel_e_m_s               REAL,
        vel_d_m_s               REAL,
        cog_rad                 REAL,
        vel_ned_valid           INTEGER NOT NULL,
        timestamp_time_relative INTEGER NOT NULL,
        time_utc_usec           INTEGER NOT NULL,
        satellites_used         INTEGER NOT NULL,
        system_error            INTEGER NOT NULL,
        heading                 REAL,
        heading_offset          REAL,
        heading_accuracy        REAL,
        rtcm_injection_rate     REAL,
        selected_rtcm_instance  INTEGER NOT NULL,
        rtcm_crc_failed         INTEGER NOT NULL,
        rtcm_msg_used           INTEGER NOT NULL,
        created_at              TEXT DEFAULT (datetime('now', 'localtime'))
      );
      CREATE INDEX IF NOT EXISTS idx_gnss_session ON gnss_data(session_id);
      CREATE INDEX IF NOT EXISTS idx_gnss_timestamp ON gnss_data(timestamp);
    )";

    char * error = nullptr;
    if (sqlite3_exec(db_, sql, nullptr, nullptr, &error) != SQLITE_OK) {
      RCLCPP_ERROR(get_logger(), "Cannot initialize database: %s", error);
      sqlite3_free(error);
      return false;
    }
    return true;
  }

  std::size_t save_session(int session_id)
  {
    std::vector<std::shared_ptr<const px4_msgs::msg::SensorGps>> frames;
    {
      std::lock_guard<std::mutex> lock(buffer_mutex_);
      const std::size_t count = std::min(kFramesPerSession, buffer_.size());
      frames.assign(buffer_.end() - static_cast<std::ptrdiff_t>(count), buffer_.end());
    }

    if (frames.empty()) {
      RCLCPP_WARN(get_logger(), "No GNSS messages in buffer; session was not saved");
      return 0;
    }

    constexpr const char * insert_sql = R"(
      INSERT INTO gnss_data (
        session_id, robot_id, timestamp, timestamp_sample, device_id,
        latitude_deg, longitude_deg, altitude_msl_m, altitude_ellipsoid_m,
        s_variance_m_s, c_variance_rad, fix_type, eph, epv, hdop, vdop,
        noise_per_ms, automatic_gain_control, jamming_state, jamming_indicator,
        spoofing_state, authentication_state, vel_m_s, vel_n_m_s, vel_e_m_s,
        vel_d_m_s, cog_rad, vel_ned_valid, timestamp_time_relative, time_utc_usec,
        satellites_used, system_error, heading, heading_offset, heading_accuracy,
        rtcm_injection_rate, selected_rtcm_instance, rtcm_crc_failed, rtcm_msg_used
      ) VALUES (
        ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?,
        ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?
      )
    )";

    if (sqlite3_exec(db_, "BEGIN IMMEDIATE TRANSACTION", nullptr, nullptr, nullptr) != SQLITE_OK) {
      RCLCPP_ERROR(get_logger(), "Cannot begin transaction: %s", sqlite3_errmsg(db_));
      return 0;
    }

    sqlite3_stmt * statement = nullptr;
    if (sqlite3_prepare_v2(db_, insert_sql, -1, &statement, nullptr) != SQLITE_OK) {
      RCLCPP_ERROR(get_logger(), "Cannot prepare INSERT: %s", sqlite3_errmsg(db_));
      sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
      return 0;
    }

    std::size_t saved = 0;
    for (const auto & msg : frames) {
      int column = 1;
      sqlite3_bind_int(statement, column++, session_id);
      sqlite3_bind_int(statement, column++, robot_id_);
      sqlite3_bind_int64(statement, column++, static_cast<sqlite3_int64>(msg->timestamp));
      sqlite3_bind_int64(statement, column++, static_cast<sqlite3_int64>(msg->timestamp_sample));
      sqlite3_bind_int64(statement, column++, static_cast<sqlite3_int64>(msg->device_id));
      sqlite3_bind_double(statement, column++, msg->latitude_deg);
      sqlite3_bind_double(statement, column++, msg->longitude_deg);
      sqlite3_bind_double(statement, column++, msg->altitude_msl_m);
      sqlite3_bind_double(statement, column++, msg->altitude_ellipsoid_m);
      sqlite3_bind_double(statement, column++, msg->s_variance_m_s);
      sqlite3_bind_double(statement, column++, msg->c_variance_rad);
      sqlite3_bind_int(statement, column++, msg->fix_type);
      sqlite3_bind_double(statement, column++, msg->eph);
      sqlite3_bind_double(statement, column++, msg->epv);
      sqlite3_bind_double(statement, column++, msg->hdop);
      sqlite3_bind_double(statement, column++, msg->vdop);
      sqlite3_bind_int(statement, column++, msg->noise_per_ms);
      sqlite3_bind_int(statement, column++, msg->automatic_gain_control);
      sqlite3_bind_int(statement, column++, msg->jamming_state);
      sqlite3_bind_int(statement, column++, msg->jamming_indicator);
      sqlite3_bind_int(statement, column++, msg->spoofing_state);
      sqlite3_bind_int(statement, column++, msg->authentication_state);
      sqlite3_bind_double(statement, column++, msg->vel_m_s);
      sqlite3_bind_double(statement, column++, msg->vel_n_m_s);
      sqlite3_bind_double(statement, column++, msg->vel_e_m_s);
      sqlite3_bind_double(statement, column++, msg->vel_d_m_s);
      sqlite3_bind_double(statement, column++, msg->cog_rad);
      sqlite3_bind_int(statement, column++, msg->vel_ned_valid ? 1 : 0);
      sqlite3_bind_int(statement, column++, msg->timestamp_time_relative);
      sqlite3_bind_int64(statement, column++, static_cast<sqlite3_int64>(msg->time_utc_usec));
      sqlite3_bind_int(statement, column++, msg->satellites_used);
      sqlite3_bind_int64(statement, column++, static_cast<sqlite3_int64>(msg->system_error));
      sqlite3_bind_double(statement, column++, msg->heading);
      sqlite3_bind_double(statement, column++, msg->heading_offset);
      sqlite3_bind_double(statement, column++, msg->heading_accuracy);
      sqlite3_bind_double(statement, column++, msg->rtcm_injection_rate);
      sqlite3_bind_int(statement, column++, msg->selected_rtcm_instance);
      sqlite3_bind_int(statement, column++, msg->rtcm_crc_failed ? 1 : 0);
      sqlite3_bind_int(statement, column++, msg->rtcm_msg_used);

      if (sqlite3_step(statement) != SQLITE_DONE) {
        RCLCPP_ERROR(get_logger(), "Cannot save GNSS frame: %s", sqlite3_errmsg(db_));
        break;
      }
      ++saved;
      sqlite3_reset(statement);
      sqlite3_clear_bindings(statement);
    }

    sqlite3_finalize(statement);
    if (saved != frames.size() || sqlite3_exec(db_, "COMMIT", nullptr, nullptr, nullptr) != SQLITE_OK) {
      sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
      return 0;
    }
    return saved;
  }

  std::size_t buffer_size() const
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    return buffer_.size();
  }

private:
  int robot_id_;
  sqlite3 * db_{nullptr};
  mutable std::mutex buffer_mutex_;
  std::deque<std::shared_ptr<const px4_msgs::msg::SensorGps>> buffer_;
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  int robot_id = 0;
  std::string input;
  while (rclcpp::ok()) {
    std::cout << "Please enter robot ID: " << std::flush;
    if (!std::getline(std::cin, input)) {
      rclcpp::shutdown();
      return 0;
    }
    if (parse_non_negative_integer(input, robot_id)) {
      break;
    }
    std::cout << "Robot ID must be a non-negative integer.\n";
  }

  const std::filesystem::path log_dir = std::filesystem::current_path() / "log" / "GNSS";
  std::error_code error;
  std::filesystem::create_directories(log_dir, error);
  if (error) {
    std::cerr << "Cannot create " << log_dir << ": " << error.message() << '\n';
    rclcpp::shutdown();
    return 1;
  }

  const auto db_path = log_dir / ("ID_" + std::to_string(robot_id) + "_GNSS.db");
  auto node = std::make_shared<GnssLoggerNode>(robot_id);
  if (!node->open_database(db_path)) {
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  std::cout << "GNSS logger started.\nDatabase: " << db_path
            << "\nEnter a number as the session ID to save the latest " << kFramesPerSession
            << " frames; enter q to quit.\n";

  while (rclcpp::ok()) {
    std::cout << "Session ID [buffer: " << node->buffer_size() << " frames]: " << std::flush;
    if (!std::getline(std::cin, input) || input == "q" || input == "Q") {
      break;
    }

    int session_id = 0;
    if (!parse_non_negative_integer(input, session_id)) {
      std::cout << "Session ID must be a non-negative integer (or q to quit).\n";
      continue;
    }

    const std::size_t saved = node->save_session(session_id);
    std::cout << "Session " << session_id << ": saved " << saved << " frames to " << db_path << '\n';
  }

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return 0;
}
