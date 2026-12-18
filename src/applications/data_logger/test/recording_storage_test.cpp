#include "data_logger/recording_storage.hpp"
#include <QTemporaryDir>
#include <sys/wait.h>
#include <cstdlib>
#include <fstream>

void require(bool condition)
{if (!condition) {throw std::runtime_error("recording storage regression");}}

int main()
{
  QTemporaryDir temporary;
  require(temporary.isValid());
  const recording::fs::path root(temporary.path().toStdString());
  const auto first = recording::allocate_run(root);
  const auto second = recording::allocate_run(root);
  require(first.index == 1 && second.index == 2 && first.uuid != second.uuid);
  recording::fs::remove_all(second.path);
  require(recording::allocate_run(root).index == 3);
  pid_t children[4];
  for (auto & child : children) {
    child = fork();
    require(child >= 0);
    if (child == 0) {
      try {for (int k = 0; k < 5; ++k) {recording::allocate_run(root);}}
      catch (...) {_exit(1);}
      _exit(0);
    }
  }
  for (const auto child : children) {
    int status = 0;
    require(waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0);
  }
  require(recording::allocate_run(root).index == 24);
  const auto corrupt = root / "corrupt";
  recording::fs::create_directory(corrupt);
  {std::ofstream file(corrupt / ".run_index"); file << "bad counter\n";}
  bool rejected = false;
  try {recording::allocate_run(corrupt);} catch (const std::exception &) {rejected = true;}
  require(rejected);
  require(recording::id_text(0) == "000" && recording::id_text(255) == "255");
  return 0;
}
