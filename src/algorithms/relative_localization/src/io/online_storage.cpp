#include "online_storage.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QUrl>
#include <QUuid>
#include <sqlite3.h>

#include <algorithm>
#include <iomanip>
#include <limits>
#include <set>
#include <stdexcept>

namespace online_localization
{
namespace
{
struct Database
{
  sqlite3 * handle{nullptr};
  explicit Database(const std::filesystem::path & path)
  {
    auto wal = path;
    wal += "-wal";
    if (std::filesystem::exists(wal) && std::filesystem::file_size(wal) != 0) {
      throw std::runtime_error("replay requires a checkpointed archive: " + path.string());
    }
    auto uri =
      QUrl::fromLocalFile(QString::fromStdString(std::filesystem::absolute(path).string()));
    uri.setQuery("immutable=1");
    const auto encoded = uri.toEncoded();
    const int flags = SQLITE_OPEN_READONLY | SQLITE_OPEN_URI;
    if (sqlite3_open_v2(encoded.constData(), &handle, flags, nullptr) != SQLITE_OK) {
      const std::string error = handle ? sqlite3_errmsg(handle) : "SQLite open failed";
      sqlite3_close(handle);
      throw std::runtime_error(path.string() + ": " + error);
    }
  }
  ~Database() {sqlite3_close(handle);}
  Database(const Database &) = delete;
  Database & operator=(const Database &) = delete;
};

struct Query
{
  sqlite3_stmt * handle{nullptr};
  sqlite3 * db;
  Query(sqlite3 * database, const char * sql)
  : db(database)
  {
    if (sqlite3_prepare_v2(db, sql, -1, &handle, nullptr) != SQLITE_OK) {
      throw std::runtime_error(sqlite3_errmsg(db));
    }
  }
  ~Query() {sqlite3_finalize(handle);}
  Query(const Query &) = delete;
  Query & operator=(const Query &) = delete;

  bool next()
  {
    const int result = sqlite3_step(handle);
    if (result == SQLITE_ROW) {return true;}
    if (result == SQLITE_DONE) {return false;}
    throw std::runtime_error(sqlite3_errmsg(db));
  }
  int64_t integer(int column) const {return sqlite3_column_int64(handle, column);}
  double real(int column) const
  {
    return sqlite3_column_type(handle, column) == SQLITE_NULL ?
           std::numeric_limits<double>::quiet_NaN() : sqlite3_column_double(handle, column);
  }
  std::string text(int column) const
  {
    const auto * value = sqlite3_column_text(handle, column);
    return value ? reinterpret_cast<const char *>(value) : "";
  }
};

QString number(int64_t value) {return QString::number(static_cast<qlonglong>(value));}

void add_pose(QJsonObject & row, const Pose & pose, PoseMode mode)
{
  row["x"] = pose.position.x();
  row["y"] = pose.position.y();
  row["yaw"] = yaw_from_quaternion(pose.orientation);
  if (mode == PoseMode::spatial) {
    row["z"] = pose.position.z();
    row["qx"] = pose.orientation.x();
    row["qy"] = pose.orientation.y();
    row["qz"] = pose.orientation.z();
    row["qw"] = pose.orientation.w();
  }
}
}  // namespace

ArchivedRun read_archived_run(const std::filesystem::path & run_dir)
{
  QFile manifest(QString::fromStdString((run_dir / "run.json").string()));
  if (!manifest.open(QIODevice::ReadOnly)) {
    throw std::runtime_error("cannot open OdomDist run manifest: " + run_dir.string());
  }
  const auto object = QJsonDocument::fromJson(manifest.readAll()).object();
  ArchivedRun result{object.value("run_uuid").toString().toStdString(),
    object.value("receiver_id").toInt(-1), {}};
  if (object.value("recording_type") != "odom_dist" ||
    object.value("schema_version").toInt() != 1 ||
    object.value("status") != "closed" ||
    QUuid(QString::fromStdString(result.uuid)).isNull() ||
    result.receiver < 0 || result.receiver > 255 || !object.value("databases").isArray())
  {
    throw std::runtime_error("replay requires a closed schema-v1 OdomDist run");
  }
  std::set<int> sources;
  for (const auto & entry : object.value("databases").toArray()) {
    const auto source = entry.toObject();
    const int id = source.value("source_id").toInt(-1);
    const auto name = QString("odom_dist_id_%1.db").arg(id, 3, 10, QChar('0')).toStdString();
    bool valid_sequence;
    const auto last = source.value("last_committed_receive_seq").toString().toLongLong(
      &valid_sequence);
    if (id < 0 || id > 255 || source.value("file").toString().toStdString() != name ||
      !valid_sequence || last <= 0 || !sources.insert(id).second)
    {
      throw std::runtime_error("invalid OdomDist source in run manifest");
    }
    Database db(run_dir / name);
    Query info(db.handle, "SELECT key,value FROM metadata");
    std::map<std::string, std::string> metadata;
    while (info.next()) {metadata.emplace(info.text(0), info.text(1));}
    if (metadata["run_uuid"] != result.uuid ||
      metadata["receiver_id"] != std::to_string(result.receiver) ||
      metadata["source_id"] != std::to_string(id) ||
      metadata["schema_version"] != "1" || metadata["recording_type"] != "odom_dist" ||
      metadata["time_base"] != "sender_uwb_system_time_ms")
    {
      throw std::runtime_error("OdomDist metadata does not match manifest: " + name);
    }
    Query messages(db.handle,
      "SELECT id,source_id,system_time,receive_seq,receive_steady_ns,position_x,position_y,"
      "position_z,orientation_x,orientation_y,orientation_z,orientation_w FROM messages "
      "WHERE receive_seq<=? ORDER BY receive_seq");
    Query ranges(db.handle,
      "SELECT target_id,distance_m,fp_rssi,rx_rssi FROM distances WHERE message_id=? ORDER BY rowid");
    sqlite3_bind_int64(messages.handle, 1, last);
    int64_t last_seen = 0;
    while (messages.next()) {
      const auto time = messages.integer(2);
      last_seen = messages.integer(3);
      if (messages.integer(1) != id || time < 0 || time > UINT32_MAX ||
        last_seen <= 0 || messages.integer(4) < 0)
      {
        throw std::runtime_error("invalid OdomDist message: " + name);
      }
      Observation observation{id, static_cast<uint32_t>(time), last_seen, messages.integer(4),
        {messages.real(5), messages.real(6), messages.real(7)},
        {messages.real(8), messages.real(9), messages.real(10), messages.real(11)}, {}};
      sqlite3_bind_int64(ranges.handle, 1, messages.integer(0));
      while (ranges.next()) {
        if (ranges.integer(0) >= 0 && ranges.integer(0) <= 255) {
          observation.ranges.push_back(
            {static_cast<int>(ranges.integer(0)),
              ranges.real(1), ranges.real(2), ranges.real(3)});
        }
      }
      sqlite3_reset(ranges.handle);
      result.observations.push_back(std::move(observation));
    }
    if (last_seen != last) {throw std::runtime_error("incomplete OdomDist source: " + name);}
  }

  if (!sources.count(result.receiver)) {throw std::runtime_error("missing receiver observations");}
  std::sort(
    result.observations.begin(), result.observations.end(), [](const auto & a, const auto & b) {
      return a.sequence < b.sequence;
    });
  for (std::size_t i = 1; i < result.observations.size(); ++i) {
    const auto & previous = result.observations[i - 1];
    auto & current = result.observations[i];
    if (current.sequence == previous.sequence) {throw std::runtime_error("duplicate receive_seq");}
    current.arrival_ns = std::max(current.arrival_ns, previous.arrival_ns);
  }
  return result;
}

QJsonObject diagnostics(
  const std::string & uuid, const std::string & solution_id, const std::string & algorithm,
  const Config & config, const Attempt & attempt, PoseMode mode)
{
  QJsonArray transforms, pairs, sources;
  for (const auto & [id, pose] : attempt.estimate.transforms) {
    QJsonObject row{{"robot_id", id}};
    add_pose(row, pose, mode);
    transforms.append(row);
  }
  for (const auto & pair : attempt.estimate.pairs) {
    QJsonObject row{{"a", pair.robots.first}, {"b", pair.robots.second},
      {"available", static_cast<double>(pair.available)},
      {"selected", static_cast<double>(pair.selected)},
      {"status", QString::fromStdString(pair.status)}};
    if (pair.fit) {
      row["rmse_m"] = pair.fit->rmse_m;
      row["observability_ratio"] = pair.fit->observability_ratio;
      add_pose(row, pair.fit->b_to_a, mode);
    }
    pairs.append(row);
  }
  for (const auto & [id, source] : attempt.sources) {
    sources.append(
      QJsonObject{{"robot_id", id}, {"receive_seq", number(source.sequence)},
        {"latest_system_time_ms", number(source.time)}});
  }
  QJsonObject report{{"run_uuid", QString::fromStdString(uuid)},
    {"solution_id", QString::fromStdString(solution_id)},
    {"algorithm", QString::fromStdString(algorithm)},
    {"cutoff_system_time_ms", number(attempt.cutoff)}, {"receive_seq", number(attempt.sequence)},
    {"solve_ms", attempt.solve_ms}, {"initial_transforms", transforms},
    {"pair_statistics", pairs}, {"solve_inputs", sources},
    {"status", transforms.isEmpty() ? "no_observable_connection" : "accepted"},
    {"parameters", QJsonObject{{"odom_max_gap_ms", config.max_gap_ms},
        {"alignment_wait_ms", config.wait_ms}, {"clock_reset_threshold_ms", config.reset_ms},
        {"first_solve_delay_ms", number(config.first_delay_ms)},
        {"solve_period_ms", number(config.period_ms)}, {"history_duration_ms", number(
            config.history_ms)},
        {"sample_count_per_pair", config.sample_count},
        {"min_samples_per_pair", config.minimum_samples},
        {"min_observability_ratio", config.min_observability},
        {"gnc_iterations", config.gnc_iterations}}}};
  if (!attempt.estimate.status.empty()) {
    report["status"] = QString::fromStdString(attempt.estimate.status);
  }
  if (algorithm == "huber_bias_v3" || algorithm == "v3_huber_bias_2d" ||
    algorithm == "v2_huber_graph_3d")
  {
    report["link_bias_refinement_applied"] = attempt.estimate.link_bias_refinement_applied;
  }
  return report;
}

ReplayOutput::ReplayOutput(
  const std::filesystem::path & run_dir, const std::filesystem::path & result_dir, PoseMode mode)
: directory_(std::filesystem::weakly_canonical(result_dir)), mode_(mode)
{
  const auto source = std::filesystem::canonical(run_dir);
  const auto relative = directory_.lexically_relative(source);
  if (!relative.empty() && *relative.begin() != "..") {
    throw std::runtime_error("replay result directory must be outside the input run");
  }
  std::filesystem::create_directories(directory_.parent_path());
  if (!std::filesystem::create_directory(directory_)) {
    throw std::runtime_error("replay result directory already exists: " + directory_.string());
  }
  attempts_.open(directory_ / "localization_attempts.jsonl");
  poses_.open(directory_ / "current_relative_poses.csv");
  poses_ << "arrival_ns,solution_id,receiver_id,peer_id,status,system_time_ms,x,y,yaw";
  if (mode_ == PoseMode::spatial) {poses_ << ",z,qx,qy,qz,qw";}
  poses_ << '\n' << std::setprecision(17);
  if (!attempts_ || !poses_) {throw std::runtime_error("cannot create replay results");}
}

void ReplayOutput::write_attempt(const std::string & report)
{
  attempts_ << report << '\n';
}

void ReplayOutput::write_pose(
  int64_t elapsed_ns, const std::string & solution_id, int receiver, int status,
  const CurrentPose & result)
{
  const auto & pose = result.pose;
  poses_ << elapsed_ns << ',' << solution_id << ',' << receiver << ',' << result.robot << ',' <<
    status << ',' << result.time << ',' << pose.position.x() << ',' << pose.position.y() << ',' <<
    yaw_from_quaternion(pose.orientation);
  if (mode_ == PoseMode::spatial) {
    poses_ << ',' << pose.position.z() << ',' << pose.orientation.x() << ',' <<
      pose.orientation.y() << ',' << pose.orientation.z() << ',' << pose.orientation.w();
  }
  poses_ << '\n';
}

void ReplayOutput::finish()
{
  attempts_.flush();
  poses_.flush();
  if (!attempts_ || !poses_) {throw std::runtime_error("failed writing replay results");}
}
}  // namespace online_localization
