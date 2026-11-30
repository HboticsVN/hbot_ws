#pragma once

#include <sys/types.h>

#include <mutex>
#include <string>

namespace hbot_web {

// Manages on-demand ROS 2 launch subprocesses (mapping / navigation) using
// dedicated process groups (`setsid`) for clean SIGINT -> SIGKILL teardown.
class LaunchManager {
public:
  LaunchManager(std::string scripts_dir, bool use_sim_time);
  ~LaunchManager();

  bool startMappingMode(std::string & message);
  bool startNavigationMode(
    const std::string & map_name, const std::string & yaml_path, std::string & message);
  void stopActiveLaunch();

  std::string currentMode() const;
  std::string activeMap() const;

private:
  void stopActiveLaunchLocked();
  pid_t spawnProcessGroup(const std::string & script_path, const std::string & arg1, const std::string & arg2 = "");

  std::string scripts_dir_;
  bool use_sim_time_{false};

  mutable std::mutex mutex_;
  pid_t active_pid_{-1};
  std::string current_mode_{"idle"};
  std::string active_map_;
};

}  // namespace hbot_web
