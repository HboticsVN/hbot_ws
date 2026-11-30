#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hbot_web {

struct WifiStatus {
  std::string interface_name{"wlan0"};
  std::string mode{"sta"};  // "sta" or "ap"
  std::string ssid;
  int signal{0};
};

struct WifiNetwork {
  std::string ssid;
  int signal{0};
  std::string security;
};

struct WifiSavedConnection {
  std::string name;
  std::string uuid;
};

struct CmdResult {
  int exit_code{-1};
  std::string stdout_str;
  std::string stderr_str;
};

// Safe subprocess execution helper (fork + execvp, NO shell interpolation).
CmdResult execArgs(const std::vector<std::string> & args, int timeout_ms = 5000);

// Asynchronous NetworkManager (`nmcli`) manager.
// Polls WiFi status in a background thread every few seconds so ROS callbacks
// and WebSocket I/O never stall on nmcli.
class WifiManager {
public:
  WifiManager();
  ~WifiManager();

  void startPolling(int interval_sec = 15, std::function<bool()> should_poll = nullptr);
  void stopPolling();

  WifiStatus getCachedStatus() const;
  void refreshStatusNow();
  int readProcWirelessSignal(const std::string & iface) const;

  std::vector<WifiNetwork> scanNetworks();
  std::vector<WifiSavedConnection> getSavedConnections();
  bool connect(const std::string & ssid, const std::string & password, std::string & message);
  bool connectSaved(const std::string & uuid, const std::string & name, std::string & message);
  bool deleteSaved(const std::string & uuid, const std::string & name, std::string & message);
  bool setMode(const std::string & mode, std::string & message);

private:
  std::string detectWifiInterface();
  bool isApActive();

  mutable std::mutex status_mutex_;
  WifiStatus cached_status_;

  std::mutex nmcli_mutex_;  // Serialize mutating nmcli commands
  std::atomic<bool> polling_{false};
  std::thread poll_thread_;
};

}  // namespace hbot_web
