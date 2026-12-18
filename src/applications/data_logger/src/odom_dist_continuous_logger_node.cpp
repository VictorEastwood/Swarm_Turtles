#include "data_logger/recording_storage.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe2.hpp"
#include "robot_interfaces/msg/robot_odom_dist.hpp"
#include "robot_interfaces/msg/localization_input.hpp"
#include "std_msgs/msg/string.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"

#include <QJsonArray>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

namespace
{
using Message = robot_interfaces::msg::RobotOdomDist;
using Input = robot_interfaces::msg::LocalizationInput;
using Clock = std::chrono::steady_clock;

int64_t steady_ns()
{return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}

int64_t unix_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

struct Item
{
  Message::ConstSharedPtr message;
  int64_t sequence, receive_unix_ns, receive_steady_ns;
};

class RobotDatabase
{
public:
  recording::Database database;
  std::unique_ptr<recording::Statement> insert_message, insert_distance, progress;
  int64_t last_sequence{0}, committed_sequence{0};
  bool pending{false};
  rclcpp::Serialization<Message> serialization;

  RobotDatabase(const recording::fs::path & path, int source, int receiver, const QString & uuid)
  : database(path, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE)
  {
    auto * db = database.handle;
    recording::sql(db, R"sql(
      PRAGMA journal_mode=WAL;
      PRAGMA synchronous=NORMAL;
      PRAGMA foreign_keys=ON;
      CREATE TABLE metadata(key TEXT PRIMARY KEY,value TEXT NOT NULL);
      INSERT INTO metadata VALUES
        ('schema_version','1'),('recording_type','odom_dist'),
        ('time_base','sender_uwb_system_time_ms'),
        ('payload_encoding','ros2_cdr'),('payload_type','robot_interfaces/msg/RobotOdomDist'),
        ('receive_time_semantics','logger callback entry; not serial or radio receive time'),
        ('last_committed_receive_seq','0');
      CREATE TABLE messages(
        id INTEGER PRIMARY KEY,source_id INTEGER NOT NULL,system_time INTEGER NOT NULL,
        local_time_sec INTEGER NOT NULL,local_time_nanosec INTEGER NOT NULL,
        receive_seq INTEGER NOT NULL UNIQUE,receive_unix_ns INTEGER NOT NULL,
        receive_steady_ns INTEGER NOT NULL,
        position_x REAL,position_y REAL,position_z REAL,
        orientation_x REAL,orientation_y REAL,orientation_z REAL,orientation_w REAL,
        payload BLOB NOT NULL);
      CREATE INDEX idx_message_system_time ON messages(system_time,id);
      CREATE TABLE distances(
        message_id INTEGER NOT NULL,target_id INTEGER NOT NULL,distance_m REAL,
        fp_rssi REAL,rx_rssi REAL,
        FOREIGN KEY(message_id) REFERENCES messages(id));
      CREATE INDEX idx_distance_message_target ON distances(message_id,target_id);
    )sql");
    recording::Statement metadata(db, "INSERT INTO metadata(key,value) VALUES(?,?)");
    for (const auto & pair : std::map<std::string, std::string>{
        {"source_id", std::to_string(source)}, {"receiver_id", std::to_string(receiver)},
        {"run_uuid", uuid.toStdString()}})
    {
      sqlite3_bind_text(metadata.handle, 1, pair.first.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(metadata.handle, 2, pair.second.c_str(), -1, SQLITE_TRANSIENT);
      metadata.execute();
    }
    insert_message = std::make_unique<recording::Statement>(db,
      "INSERT INTO messages(source_id,system_time,local_time_sec,local_time_nanosec,receive_seq,"
      "receive_unix_ns,receive_steady_ns,position_x,position_y,position_z,orientation_x,"
      "orientation_y,orientation_z,orientation_w,payload) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)");
    insert_distance = std::make_unique<recording::Statement>(db,
      "INSERT INTO distances(message_id,target_id,distance_m,fp_rssi,rx_rssi) VALUES(?,?,?,?,?)");
    progress = std::make_unique<recording::Statement>(db,
      "UPDATE metadata SET value=? WHERE key='last_committed_receive_seq'");
    recording::sql(db, "BEGIN TRANSACTION");
  }

  void append(const Item & item)
  {
    const auto & message = *item.message;
    const auto & pose = message.odom.pose.pose;
    rclcpp::SerializedMessage bytes;
    serialization.serialize_message(&message, &bytes);
    const auto & buffer = bytes.get_rcl_serialized_message();
    auto * statement = insert_message->handle;
    sqlite3_bind_int(statement, 1, message.id);
    sqlite3_bind_int64(statement, 2, message.system_time);
    sqlite3_bind_int(statement, 3, message.local_time.sec);
    sqlite3_bind_int64(statement, 4, message.local_time.nanosec);
    sqlite3_bind_int64(statement, 5, item.sequence);
    sqlite3_bind_int64(statement, 6, item.receive_unix_ns);
    sqlite3_bind_int64(statement, 7, item.receive_steady_ns);
    const double values[] = {pose.position.x, pose.position.y, pose.position.z,
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
    for (int k = 0; k < 7; ++k) {sqlite3_bind_double(statement, 8 + k, values[k]);}
    recording::check(sqlite3_bind_blob64(statement, 15, buffer.buffer, buffer.buffer_length,
      SQLITE_TRANSIENT), database.handle, "bind serialized message");
    insert_message->execute();
    const auto row = sqlite3_last_insert_rowid(database.handle);
    for (const auto & distance : message.distances) {
      statement = insert_distance->handle;
      sqlite3_bind_int64(statement, 1, row);
      sqlite3_bind_int(statement, 2, distance.id);
      sqlite3_bind_double(statement, 3, distance.dis);
      sqlite3_bind_double(statement, 4, distance.fp_rssi);
      sqlite3_bind_double(statement, 5, distance.rx_rssi);
      insert_distance->execute();
    }
    last_sequence = item.sequence;
    pending = true;
  }

  void commit()
  {
    if (!pending) {return;}
    const auto text = std::to_string(last_sequence);
    sqlite3_bind_text(progress->handle, 1, text.c_str(), -1, SQLITE_TRANSIENT);
    progress->execute();
    recording::sql(database.handle, "COMMIT");
    committed_sequence = last_sequence;
    pending = false;
    recording::sql(database.handle, "BEGIN TRANSACTION");
  }
};

class OdomDistLogger : public rclcpp::Node
{
public:
  OdomDistLogger() : Node("odom_dist_continuous_logger")
  {
    const auto domain_id = get_node_base_interface()->get_context()->get_domain_id();
    const auto storage_root = declare_parameter<std::string>(
      "storage_root", recording::default_log_root(domain_id, "relative_localization"));
    root_ = declare_parameter<std::string>("output_root", storage_root);
    receiver_id_ = declare_parameter<int>("receiver_id", -1);
    const auto topic = declare_parameter<std::string>("odom_dist_topic", "robot_odom_dist");
    const auto local_topic = declare_parameter<std::string>(
      "node_frame2_topic", "nlink_linktrack_nodeframe2");
    queue_capacity_ = declare_parameter<int>("queue_capacity", 1000);
    commit_period_ms_ = declare_parameter<int>("commit_period_ms", 50);
    commit_interval_ = declare_parameter<int>("commit_interval", 100);
    if (root_.empty() || topic.empty() || local_topic.empty() || receiver_id_ < -1 ||
      receiver_id_ > 255 || queue_capacity_ <= 0 || commit_period_ms_ <= 0 || commit_interval_ <= 0)
    {throw std::invalid_argument("invalid odom_dist logger parameter");}
    local_sub_ = create_subscription<nlink_interfaces::msg::LinktrackNodeframe2>(
      local_topic, rclcpp::SensorDataQoS(),
      [this](nlink_interfaces::msg::LinktrackNodeframe2::ConstSharedPtr frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (receiver_id_ == -1) {
          receiver_id_ = frame->id;
          condition_.notify_one();
          RCLCPP_INFO(get_logger(), "Detected receiver ID: %d", receiver_id_);
        } else if (receiver_id_ != frame->id) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
            "Receiver ID differs from local NodeFrame2; restart logger with correct ID");
        }
      });
    input_ = create_publisher<Input>(
      declare_parameter<std::string>("localization_input_topic", "localization_input"),
      rclcpp::QoS(100).reliable());
    results_ = create_subscription<std_msgs::msg::String>(
      declare_parameter<std::string>("localization_diagnostics_topic", "localization_diagnostics"),
      rclcpp::QoS(10), [this](const std_msgs::msg::String & message) {
        const auto data = QJsonDocument::fromJson(QByteArray::fromStdString(message.data));
        std::lock_guard<std::mutex> lock(mutex_);
        if (live_uuid_.empty() ||
          data.object().value("run_uuid").toString().toStdString() != live_uuid_)
        {
          return;
        }
        std::ofstream output(live_path_ / "localization_attempts.jsonl", std::ios::app);
        output << data.toJson(QJsonDocument::Compact).constData() << '\n';
        if (!output) {RCLCPP_ERROR(get_logger(), "Could not save localization diagnostics");}
      });
    subscription_ = create_subscription<Message>(topic, rclcpp::QoS(100),
      [this](Message::ConstSharedPtr message) {
        const auto received_unix = unix_ns();
        const auto received_steady = steady_ns();
        std::lock_guard<std::mutex> lock(mutex_);
        if (failed_) {return;}
        if (queue_.size() >= static_cast<std::size_t>(queue_capacity_)) {
          queue_.pop_front();
          if (++dropped_ == 1) {
            RCLCPP_WARN(get_logger(),
              "OdomDist queue overflow: dropping oldest pending messages");
          }
        }
        queue_.push_back({std::move(message), ++sequence_, received_unix, received_steady});
        if (!live_uuid_.empty()) {publish_input(Input::OBSERVATION, &queue_.back());}
        condition_.notify_one();
      });
    worker_ = std::thread([this]() {write_loop();});
  }

  ~OdomDistLogger() override
  {stop();}

  void stop()
  {
    {std::lock_guard<std::mutex> lock(mutex_); stopping_ = true;}
    condition_.notify_one();
    if (worker_.joinable()) {worker_.join();}
  }

  bool failed() const {return failed_.load();}

private:
  // The caller holds mutex_: sequence assignment and publication have the same order.
  void publish_input(uint8_t kind, const Item * item = nullptr)
  {
    if (!rclcpp::ok()) {return;}
    Input message;
    message.kind = kind;
    message.run_uuid = live_uuid_;
    message.receiver_id = static_cast<uint8_t>(receiver_id_);
    if (item) {
      message.receive_seq = item->sequence;
      message.receive_steady_ns = item->receive_steady_ns;
      message.observation = *item->message;
    }
    input_->publish(message);
  }

  void end_input()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!live_uuid_.empty()) {
      publish_input(Input::END);
      live_uuid_.clear();
    }
  }

  void manifest(const QString & status, int receiver)
  {
    if (!run_) {return;}
    auto object = run_->metadata("odom_dist", receiver);
    object["receiver_id"] = receiver;
    object["status"] = status;
    object["queue_overflow_drops"] = QString::fromStdString(std::to_string(dropped_.load()));
    QJsonArray files;
    for (const auto & entry : databases_) {
      files.append(QJsonObject{{"source_id", entry.first},
        {"file", QString::fromStdString("odom_dist_id_" + recording::id_text(entry.first) + ".db")},
        {"last_committed_receive_seq", QString::fromStdString(
            std::to_string(entry.second->committed_sequence))}});
    }
    object["databases"] = files;
    recording::write_json(run_->path / "run.json", object);
  }

  void write_loop()
  {
    int receiver = -1;
    std::unique_ptr<recording::FileLock> receiver_lock, active_run_lock;
    try {
      auto last_commit = Clock::now();
      auto last_heartbeat = last_commit;
      int pending = 0;
      for (;;) {
        std::optional<Item> item;
        bool finish = false;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait_for(lock, std::chrono::milliseconds(commit_period_ms_), [this]() {
              return stopping_ || (!queue_.empty() && receiver_id_ >= 0);
            });
          receiver = receiver_id_;
          if (stopping_ && receiver < 0) {
            RCLCPP_WARN(get_logger(), "No receiver ID; discarding %zu queued messages", queue_.size());
            queue_.clear();
          }
          if (!queue_.empty() && receiver >= 0) {
            item = std::move(queue_.front());
            queue_.pop_front();
          }
          finish = stopping_ && queue_.empty();
        }
        if (item) {
          if (!run_) {
            const auto receiver_path = recording::fs::path(root_) /
              ("receiver_" + recording::id_text(receiver));
            recording::fs::create_directories(receiver_path);
            receiver_lock = recording::FileLock::try_exclusive(receiver_path / ".recorder.lock");
            if (!receiver_lock) {throw std::runtime_error("receiver already has an OdomDist recorder");}
            run_ = recording::allocate_run(receiver_path);
            active_run_lock = recording::FileLock::try_exclusive(run_->path / ".active.lock");
            if (!active_run_lock) {throw std::runtime_error("cannot claim newly allocated run");}
            RCLCPP_INFO(get_logger(), "OdomDist run: %s", run_->path.c_str());
            std::lock_guard<std::mutex> lock(mutex_);
            live_path_ = run_->path;
            live_uuid_ = run_->uuid.toStdString();
            publish_input(Input::BEGIN);
            publish_input(Input::OBSERVATION, &*item);
            for (const auto & queued : queue_) {publish_input(Input::OBSERVATION, &queued);}
          }
          const int source = item->message->id;
          if (databases_.find(source) == databases_.end()) {
            auto db = std::make_unique<RobotDatabase>(
              run_->path / ("odom_dist_id_" + recording::id_text(source) + ".db"),
              source, receiver, run_->uuid);
            databases_.emplace(source, std::move(db));
          }
          databases_.at(source)->append(*item);
          ++pending;
        }
        if (finish || pending >= commit_interval_ ||
          Clock::now() - last_commit >= std::chrono::milliseconds(commit_period_ms_))
        {
          for (auto & entry : databases_) {entry.second->commit();}
          if (pending > 0 || finish) {manifest(finish ? "closed" : "recording", receiver);}
          if (pending > 0 && !current_published_) {
            const auto receiver_path = run_->path.parent_path();
            const auto temporary = receiver_path / (".current-" + run_->uuid.toStdString());
            recording::fs::create_directory_symlink(run_->path.filename(), temporary);
            recording::fs::rename(temporary, receiver_path / "current");
            current_published_ = true;
          }
          last_commit = Clock::now();
          pending = 0;
        }
        if (finish) {end_input(); break;}
        if (run_ && Clock::now() - last_heartbeat >= std::chrono::seconds(1)) {
          std::lock_guard<std::mutex> lock(mutex_);
          publish_input(Input::BEGIN);
          last_heartbeat = Clock::now();
        }
      }
    } catch (const std::exception & error) {
      failed_ = true;
      end_input();
      RCLCPP_FATAL(get_logger(), "OdomDist recording stopped: %s", error.what());
      try {manifest("failed", receiver);} catch (...) {}
      rclcpp::shutdown();
    }
    // Finalize statements before connections. Any uncommitted transaction is rolled back.
    databases_.clear();
  }

  std::string root_, live_uuid_;
  recording::fs::path live_path_;
  int receiver_id_, queue_capacity_, commit_period_ms_, commit_interval_;
  std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<Item> queue_;
  bool stopping_{false};
  bool current_published_{false};
  int64_t sequence_{0};
  std::atomic<uint64_t> dropped_{0};
  std::atomic<bool> failed_{false};
  std::optional<recording::Run> run_;
  std::map<int, std::unique_ptr<RobotDatabase>> databases_;
  std::thread worker_;
  rclcpp::Publisher<Input>::SharedPtr input_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr results_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
  rclcpp::Subscription<nlink_interfaces::msg::LinktrackNodeframe2>::SharedPtr local_sub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  bool failed = false;
  try {
    auto node = std::make_shared<OdomDistLogger>();
    rclcpp::spin(node);
    node->stop();
    failed = node->failed();
  }
  catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("odom_dist_continuous_logger"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
