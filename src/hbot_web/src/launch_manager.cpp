#include "hbot_web/launch_manager.hpp"

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace hbot_web {

LaunchManager::LaunchManager(std::string scripts_dir, bool use_sim_time)
: scripts_dir_(std::move(scripts_dir)),
  use_sim_time_(use_sim_time)
{
}

LaunchManager::~LaunchManager()
{
  stopActiveLaunch();
}

pid_t LaunchManager::spawnProcessGroup(
  const std::string & script_path, const std::string & arg1, const std::string & arg2)
{
  pid_t pid = fork();
  if (pid < 0) {
    return -1;
  }
  if (pid == 0) {
    setsid();
    int devnull = open("/dev/null", O_RDWR);
    if (devnull >= 0) {
      dup2(devnull, STDIN_FILENO);
      dup2(devnull, STDOUT_FILENO);
      dup2(devnull, STDERR_FILENO);
      if (devnull > 2) close(devnull);
    }

    std::vector<char *> argv;
    argv.push_back(const_cast<char *>("bash"));
    argv.push_back(const_cast<char *>(script_path.c_str()));
    if (!arg1.empty()) argv.push_back(const_cast<char *>(arg1.c_str()));
    if (!arg2.empty()) argv.push_back(const_cast<char *>(arg2.c_str()));
    argv.push_back(nullptr);

    execvp("bash", argv.data());
    _exit(127);
  }
  return pid;
}

void LaunchManager::stopActiveLaunchLocked()
{
  if (active_pid_ > 0) {
    killpg(active_pid_, SIGINT);

    // Wait up to 5 seconds for graceful ROS 2 shutdown
    bool exited = false;
    for (int i = 0; i < 50; ++i) {
      int status = 0;
      pid_t r = waitpid(active_pid_, &status, WNOHANG);
      if (r == active_pid_ || r < 0) {
        exited = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!exited) {
      killpg(active_pid_, SIGKILL);
      waitpid(active_pid_, nullptr, 0);
    }
    active_pid_ = -1;
  }
  current_mode_ = "idle";
  active_map_.clear();
}

void LaunchManager::stopActiveLaunch()
{
  std::lock_guard<std::mutex> lock(mutex_);
  stopActiveLaunchLocked();
}

bool LaunchManager::startMappingMode(std::string & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  stopActiveLaunchLocked();

  const std::string script = (fs::path(scripts_dir_) / "start_mapping.sh").string();
  std::error_code ec;
  if (!fs::exists(script, ec) || ec) {
    message = "Mapping script not found: " + script;
    return false;
  }

  const std::string sim_arg = use_sim_time_ ? "True" : "False";
  pid_t pid = spawnProcessGroup(script, sim_arg);
  if (pid <= 0) {
    message = "Failed to spawn mapping process";
    return false;
  }
  active_pid_ = pid;
  current_mode_ = "mapping";
  active_map_.clear();
  message = "Switched to Mapping Mode (Cartographer SLAM)";
  return true;
}

bool LaunchManager::startNavigationMode(
  const std::string & map_name, const std::string & yaml_path, std::string & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  stopActiveLaunchLocked();

  const std::string script = (fs::path(scripts_dir_) / "start_navigation.sh").string();
  std::error_code ec;
  if (!fs::exists(script, ec) || ec) {
    message = "Navigation script not found: " + script;
    return false;
  }

  const std::string sim_arg = use_sim_time_ ? "True" : "False";
  pid_t pid = spawnProcessGroup(script, sim_arg, yaml_path);
  if (pid <= 0) {
    message = "Failed to spawn navigation process";
    return false;
  }
  active_pid_ = pid;
  current_mode_ = "navigation";
  active_map_ = map_name;
  message = "Switched to Navigation Mode with map: " + map_name;
  return true;
}

std::string LaunchManager::currentMode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_mode_;
}

std::string LaunchManager::activeMap() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_map_;
}

}  // namespace hbot_web
