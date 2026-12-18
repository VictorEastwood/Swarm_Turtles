#pragma once

#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QUuid>

#include <sqlite3.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>

namespace recording
{
namespace fs = std::filesystem;

inline std::string default_log_root(std::size_t domain_id, const char * directory)
{
  const auto domain_directory = "robot_domain_id_" + std::to_string(domain_id);
  return (fs::path("log") / domain_directory / directory).string();
}

class FileLock
{
public:
  static std::unique_ptr<FileLock> try_exclusive(const fs::path & path, bool create = true)
  {
    const int flags = create ? (O_CREAT | O_RDWR) : O_RDONLY;
    auto lock = std::unique_ptr<FileLock>(new FileLock(::open(path.c_str(), flags | O_CLOEXEC, 0644)));
    if (lock->fd_ < 0) {throw std::runtime_error("cannot open lock: " + path.string());}
    if (flock(lock->fd_, LOCK_EX | LOCK_NB) == 0) {return lock;}
    if (errno == EWOULDBLOCK) {return nullptr;}
    throw std::runtime_error("cannot acquire lock: " + path.string());
  }

  ~FileLock() {if (fd_ >= 0) {::close(fd_);}}
  FileLock(const FileLock &) = delete;
  FileLock & operator=(const FileLock &) = delete;

private:
  explicit FileLock(int fd) : fd_(fd) {}
  int fd_;
};

inline std::string id_text(int id)
{
  if (id < 0 || id > 255) {throw std::runtime_error("robot ID must be in [0,255]");}
  std::ostringstream text;
  text << std::setw(3) << std::setfill('0') << id;
  return text.str();
}

inline void write_json(const fs::path & path, const QJsonObject & object)
{
  QSaveFile file(QString::fromStdString(path.string()));
  const auto bytes = QJsonDocument(object).toJson();
  if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) {
    throw std::runtime_error("cannot atomically write " + path.string());
  }
}

inline QJsonObject read_json(const fs::path & path)
{
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) {throw std::runtime_error("cannot read " + path.string());}
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(file.readAll(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    throw std::runtime_error("invalid JSON: " + path.string());
  }
  return document.object();
}

struct Run
{
  fs::path path;
  uint64_t index;
  QString uuid;

  QJsonObject metadata(const QString & type, int owner) const
  {
    return {{"schema_version", 1}, {"recording_type", type},
      {"run_index", QString::fromStdString(std::to_string(index))},
      {"run_uuid", uuid}, {"owner_id", owner}};
  }
};

inline Run allocate_run(const fs::path & root_path, const std::string & prefix = "run_")
{
  const auto root = fs::absolute(root_path);
  fs::create_directories(root);
  struct Lock
  {
    int fd;
    explicit Lock(const fs::path & path) : fd(::open(path.c_str(), O_CREAT | O_RDWR, 0644))
    {
      if (fd < 0) {throw std::runtime_error("cannot open run-index lock");}
      if (flock(fd, LOCK_EX) != 0) {::close(fd); throw std::runtime_error("cannot lock run index");}
    }
    ~Lock() {flock(fd, LOCK_UN); ::close(fd);}
  } lock(root / ".run_index.lock");

  uint64_t maximum = 0;
  const auto counter_path = root / ".run_index";
  if (fs::exists(counter_path)) {
    std::ifstream input(counter_path);
    std::string value, extra;
    if (!(input >> value) || input >> extra ||
      !std::regex_match(value, std::regex("[0-9]+")))
    {
      throw std::runtime_error("invalid run index: " + counter_path.string());
    }
    maximum = std::stoull(value);
  }
  for (const auto & entry : fs::directory_iterator(root)) {
    const auto name = entry.path().filename().string();
    if (!entry.is_directory() || name.rfind(prefix, 0) != 0) {continue;}
    const auto suffix = name.substr(prefix.size());
    if (std::regex_match(suffix, std::regex("[0-9]+"))) {
      maximum = std::max(maximum, static_cast<uint64_t>(std::stoull(suffix)));
    }
  }
  if (maximum == std::numeric_limits<uint64_t>::max()) {
    throw std::runtime_error("run index exhausted");
  }
  const auto next = maximum + 1;
  std::ostringstream name;
  name << prefix << std::setw(6) << std::setfill('0') << next;
  const auto path = root / name.str();
  if (!fs::create_directory(path)) {throw std::runtime_error("run directory already exists");}
  QSaveFile counter(QString::fromStdString(counter_path.string()));
  const auto bytes = QByteArray::number(static_cast<qulonglong>(next)) + '\n';
  if (!counter.open(QIODevice::WriteOnly) || counter.write(bytes) != bytes.size() || !counter.commit()) {
    throw std::runtime_error("cannot persist run index");
  }
  return {path, next, QUuid::createUuid().toString(QUuid::WithoutBraces)};
}

inline void check(int rc, sqlite3 * db, const char * action)
{
  if (rc != SQLITE_OK) {throw std::runtime_error(std::string(action) + ": " + sqlite3_errmsg(db));}
}

inline void sql(sqlite3 * db, const char * statement)
{
  check(sqlite3_exec(db, statement, nullptr, nullptr, nullptr), db, statement);
}

class Database
{
public:
  sqlite3 * handle{nullptr};
  Database(const fs::path & path, int flags)
  {
    const int rc = sqlite3_open_v2(path.c_str(), &handle, flags, nullptr);
    if (rc != SQLITE_OK) {
      const std::string error = handle ? sqlite3_errmsg(handle) : "cannot allocate database";
      if (handle) {sqlite3_close(handle); handle = nullptr;}
      throw std::runtime_error(path.string() + ": " + error);
    }
    sqlite3_busy_timeout(handle, 2000);
  }
  ~Database() {if (handle) {sqlite3_close(handle);}}
  Database(const Database &) = delete;
  Database & operator=(const Database &) = delete;
};

class Statement
{
public:
  sqlite3_stmt * handle{nullptr};
  Statement(sqlite3 * db, const char * query)
  {check(sqlite3_prepare_v2(db, query, -1, &handle, nullptr), db, query);}
  ~Statement() {sqlite3_finalize(handle);}
  void execute()
  {
    if (sqlite3_step(handle) != SQLITE_DONE) {
      throw std::runtime_error(sqlite3_errmsg(sqlite3_db_handle(handle)));
    }
    sqlite3_reset(handle);
    sqlite3_clear_bindings(handle);
  }
  Statement(const Statement &) = delete;
};
}  // namespace recording
