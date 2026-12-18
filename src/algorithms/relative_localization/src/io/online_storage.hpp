#pragma once

#include "online_se/localization_runtime.hpp"

#include <QJsonObject>

#include <filesystem>
#include <fstream>

namespace online_localization
{
struct ArchivedRun
{
  std::string uuid;
  int receiver;
  std::vector<Observation> observations;
};

ArchivedRun read_archived_run(const std::filesystem::path & run_dir);
QJsonObject diagnostics(
  const std::string & uuid, const std::string & solution_id, const std::string & algorithm,
  const Config & config, const Attempt & attempt, PoseMode mode = PoseMode::planar);

class ReplayOutput
{
public:
  ReplayOutput(
    const std::filesystem::path & run_dir, const std::filesystem::path & result_dir, PoseMode mode);
  const std::filesystem::path & directory() const {return directory_;}
  void write_attempt(const std::string & report);
  void write_pose(
    int64_t elapsed_ns, const std::string & solution_id, int receiver, int status,
    const CurrentPose & result);
  void finish();

private:
  std::filesystem::path directory_;
  PoseMode mode_;
  std::ofstream attempts_, poses_;
};
}  // namespace online_localization
