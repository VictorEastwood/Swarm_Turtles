#include "data_logger/recording_storage.hpp"

#include <QCoreApplication>
#include <QCommandLineParser>
#include <QJsonArray>

#include <chrono>
#include <iostream>
#include <optional>
#include <set>
#include <thread>
#include <vector>

namespace
{
void require_columns(sqlite3 * db, const char * table, const std::vector<std::string> & required)
{
  const std::string query = std::string("PRAGMA table_info(") + table + ")";
  recording::Statement statement(db, query.c_str());
  std::set<std::string> columns;
  while (sqlite3_step(statement.handle) == SQLITE_ROW) {
    columns.insert(reinterpret_cast<const char *>(sqlite3_column_text(statement.handle, 1)));
  }
  for (const auto & column : required) {
    if (!columns.count(column)) {
      throw std::runtime_error(std::string("missing local recording column: ") + table + "." + column);
    }
  }
}

void backup(sqlite3 * source, sqlite3 * destination)
{
  auto * operation = sqlite3_backup_init(destination, "main", source, "main");
  if (!operation) {throw std::runtime_error(sqlite3_errmsg(destination));}
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  int rc;
  do {
    rc = sqlite3_backup_step(operation, 256);
    if (rc == SQLITE_BUSY || rc == SQLITE_LOCKED) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  } while ((rc == SQLITE_OK || rc == SQLITE_BUSY || rc == SQLITE_LOCKED) &&
    std::chrono::steady_clock::now() < deadline);
  const int finish = sqlite3_backup_finish(operation);
  if (rc != SQLITE_DONE || finish != SQLITE_OK) {
    throw std::runtime_error("SQLite backup failed or timed out");
  }
}

recording::fs::path source_database(const QString & argument)
{
  auto path = recording::fs::absolute(argument.toStdString());
  if (recording::fs::is_regular_file(path)) {return path;}
  if (!recording::fs::is_directory(path)) {throw std::runtime_error("source does not exist");}
  std::vector<recording::fs::path> files;
  for (const auto & entry : recording::fs::directory_iterator(path)) {
    const auto name = entry.path().filename().string();
    if (entry.is_regular_file() && (name == "logger.db" ||
      std::regex_match(name, std::regex("local_data_id_[0-9]{3}\\.db"))))
    {files.push_back(entry.path());}
  }
  if (files.size() != 1) {
    throw std::runtime_error("select a specific run directory or database: " + path.string());
  }
  return files.front();
}
}  // namespace

int main(int argc, char ** argv)
{
  QCoreApplication application(argc, argv);
  QCommandLineParser parser;
  parser.setApplicationDescription("Export selected local recordings as a playback dataset");
  parser.addHelpOption();
  parser.addOption({"output-root", "Dataset output root", "directory", "log/local_data_datasets"});
  parser.addOption({"note", "Experiment note (inputs must belong to the same experiment)", "text"});
  parser.addPositionalArgument("sources", "Two or more selected local database files or run directories", "sources...");
  parser.process(application);
  std::optional<recording::Run> run;
  QJsonObject manifest;
  try {
    const auto arguments = parser.positionalArguments();
    if (arguments.size() < 2) {throw std::runtime_error("at least two source recordings are required");}
    run = recording::allocate_run(parser.value("output-root").toStdString(), "dataset_");
    manifest = {{"schema_version", 1}, {"recording_type", "local_data_dataset"},
      {"status", "building"}, {"dataset_uuid", run->uuid}, {"note", parser.value("note")}};
    recording::write_json(run->path / "dataset.json", manifest);
    QJsonArray robots;
    std::set<int> ids;
    int64_t common_start = 0, common_end = std::numeric_limits<int64_t>::max();
    for (const auto & argument : arguments) {
      const auto source_path = source_database(argument);
      recording::Database source(source_path, SQLITE_OPEN_READONLY);
      // Pin a read snapshot so identity checks and backup see the same committed source state.
      recording::sql(source.handle, "BEGIN TRANSACTION");
      require_columns(source.handle, "uwb_frames", {"id", "robot_id", "local_time", "system_time",
        "position_x", "position_y", "orientation_x", "orientation_y", "orientation_z", "orientation_w"});
      require_columns(source.handle, "uwb_distances", {"uwb_frame_id", "target_id", "distance_m"});
      require_columns(source.handle, "rtk_samples", {"id", "latitude_deg", "longitude_deg", "fix_type"});
      try {require_columns(source.handle, "rtk_samples", {"uwb_system_time"});}
      catch (const std::runtime_error &) {
        require_columns(source.handle, "rtk_samples", {"uwb_local_time"});
      }
      recording::Statement identity(source.handle,
        "SELECT DISTINCT robot_id FROM uwb_frames ORDER BY robot_id");
      if (sqlite3_step(identity.handle) != SQLITE_ROW ||
        sqlite3_column_type(identity.handle, 0) == SQLITE_NULL)
      {throw std::runtime_error("missing robot ID");}
      const int id = sqlite3_column_int(identity.handle, 0);
      const auto id_name = recording::id_text(id);
      if (sqlite3_step(identity.handle) != SQLITE_DONE) {throw std::runtime_error("mixed source robot IDs");}
      if (!ids.insert(id).second) {throw std::runtime_error("duplicate source robot ID " + std::to_string(id));}
      const std::string name = "local_data_id_" + id_name + ".db";
      const auto source_name = source_path.filename().string();
      if (source_name.rfind("local_data_id_", 0) == 0 && source_name != name) {
        throw std::runtime_error("filename and stored robot ID differ: " + source_path.string());
      }
      recording::Statement bounds(source.handle,
        "SELECT MIN(system_time),MAX(system_time),COUNT(*),"
        "COUNT(CASE WHEN position_x IS NOT NULL AND position_y IS NOT NULL THEN 1 END) FROM uwb_frames");
      if (sqlite3_step(bounds.handle) != SQLITE_ROW ||
        sqlite3_column_type(bounds.handle, 0) == SQLITE_NULL || sqlite3_column_int64(bounds.handle, 3) < 3)
      {throw std::runtime_error("missing system_time or odometry samples");}
      const auto first = sqlite3_column_int64(bounds.handle, 0);
      const auto last = sqlite3_column_int64(bounds.handle, 1);
      recording::Statement truth(source.handle,
        "SELECT COUNT(*) FROM rtk_samples WHERE latitude_deg BETWEEN -90 AND 90 "
        "AND longitude_deg BETWEEN -180 AND 180 AND (latitude_deg!=0 OR longitude_deg!=0)");
      if (sqlite3_step(truth.handle) != SQLITE_ROW || sqlite3_column_int64(truth.handle, 0) < 3) {
        throw std::runtime_error("local playback requires RTK samples for evaluation");
      }
      common_start = std::max(common_start, static_cast<int64_t>(first));
      common_end = std::min(common_end, static_cast<int64_t>(last));
      {
        recording::Database destination(run->path / name, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE);
        backup(source.handle, destination.handle);
      }
      QJsonObject robot{{"robot_id", id}, {"file", QString::fromStdString(name)},
        {"source_path", QString::fromStdString(source_path.string())},
        {"first_system_time", static_cast<double>(first)},
        {"last_system_time", static_cast<double>(last)},
        {"frame_count", static_cast<double>(sqlite3_column_int64(bounds.handle, 2))}};
      const auto source_manifest = source_path.parent_path() / "run.json";
      if (recording::fs::exists(source_manifest)) {
        const auto metadata = recording::read_json(source_manifest);
        robot["source_run_uuid"] = metadata.value("run_uuid");
        robot["source_run_index"] = metadata.value("run_index");
      }
      robots.append(robot);
      // The read transaction is released by closing this read-only connection.
    }
    if (common_end <= common_start) {throw std::runtime_error("recordings have no common system_time interval");}
    manifest["status"] = "ready";
    manifest["robots"] = robots;
    manifest["common_start_system_time"] = static_cast<double>(common_start);
    manifest["common_end_system_time"] = static_cast<double>(common_end);
    recording::write_json(run->path / "dataset.json", manifest);
    std::cout << run->path.string() << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    if (run) {
      manifest["status"] = "failed";
      manifest["error"] = error.what();
      try {recording::write_json(run->path / "dataset.json", manifest);} catch (...) {}
    }
    return 1;
  }
}
