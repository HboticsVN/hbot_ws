#include "hbot_web/wifi_manager.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace hbot_web {

namespace {

std::string trim(const std::string & s)
{
  auto start = s.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    return "";
  }
  auto end = s.find_last_not_of(" \t\r\n");
  return s.substr(start, end - start + 1);
}

std::vector<std::string> splitLines(const std::string & s)
{
  std::vector<std::string> out;
  std::istringstream iss(s);
  std::string line;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      out.push_back(line);
    }
  }
  return out;
}

std::vector<std::string> splitChar(const std::string & s, char delim)
{
  std::vector<std::string> parts;
  std::string item;
  std::istringstream iss(s);
  while (std::getline(iss, item, delim)) {
    parts.push_back(item);
  }
  if (!s.empty() && s.back() == delim) {
    parts.emplace_back("");
  }
  return parts;
}

}  // namespace

CmdResult execArgs(const std::vector<std::string> & args, int timeout_ms)
{
  CmdResult res;
  if (args.empty()) {
    res.stderr_str = "Empty command";
    return res;
  }

  int out_pipe[2]{-1, -1};
  int err_pipe[2]{-1, -1};
  if (pipe(out_pipe) != 0) {
    res.stderr_str = "Failed to create stdout pipe";
    return res;
  }
  if (pipe(err_pipe) != 0) {
    close(out_pipe[0]);
    close(out_pipe[1]);
    res.stderr_str = "Failed to create stderr pipe";
    return res;
  }

  pid_t pid = fork();
  if (pid < 0) {
    close(out_pipe[0]);
    close(out_pipe[1]);
    close(err_pipe[0]);
    close(err_pipe[1]);
    res.stderr_str = "fork() failed";
    return res;
  }

  if (pid == 0) {
    dup2(out_pipe[1], STDOUT_FILENO);
    dup2(err_pipe[1], STDERR_FILENO);
    close(out_pipe[0]);
    close(out_pipe[1]);
    close(err_pipe[0]);
    close(err_pipe[1]);

    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (const auto & a : args) {
      argv.push_back(const_cast<char *>(a.c_str()));
    }
    argv.push_back(nullptr);

    execvp(argv[0], argv.data());
    _exit(127);
  }

  close(out_pipe[1]);
  close(err_pipe[1]);

  fcntl(out_pipe[0], F_SETFL, O_NONBLOCK);
  fcntl(err_pipe[0], F_SETFL, O_NONBLOCK);

  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  bool out_open = true;
  bool err_open = true;
  bool timed_out = false;
  char buf[4096];

  while (out_open || err_open) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      timed_out = true;
      break;
    }
    int remain_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());

    struct pollfd pfds[2];
    nfds_t nfds = 0;
    if (out_open) {
      pfds[nfds++] = {out_pipe[0], POLLIN | POLLHUP, 0};
    }
    if (err_open) {
      pfds[nfds++] = {err_pipe[0], POLLIN | POLLHUP, 0};
    }

    int pr = poll(pfds, nfds, std::min(remain_ms, 200));
    if (pr <= 0) {
      continue;
    }

    for (nfds_t i = 0; i < nfds; ++i) {
      if (pfds[i].revents & (POLLIN | POLLHUP | POLLERR)) {
        ssize_t n = read(pfds[i].fd, buf, sizeof(buf));
        if (n > 0) {
          if (pfds[i].fd == out_pipe[0]) {
            res.stdout_str.append(buf, static_cast<size_t>(n));
          } else {
            res.stderr_str.append(buf, static_cast<size_t>(n));
          }
        } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
          if (pfds[i].fd == out_pipe[0]) {
            out_open = false;
          } else {
            err_open = false;
          }
        }
      }
    }
  }

  close(out_pipe[0]);
  close(err_pipe[0]);

  if (timed_out) {
    kill(pid, SIGKILL);
    waitpid(pid, nullptr, 0);
    res.exit_code = -1;
    res.stderr_str = "Command timeout";
    return res;
  }

  int status = 0;
  waitpid(pid, &status, 0);
  if (WIFEXITED(status)) {
    res.exit_code = WEXITSTATUS(status);
  } else {
    res.exit_code = -1;
  }
  res.stdout_str = trim(res.stdout_str);
  res.stderr_str = trim(res.stderr_str);
  return res;
}

WifiManager::WifiManager()
{
  cached_status_.interface_name = detectWifiInterface();
}

WifiManager::~WifiManager()
{
  stopPolling();
}

std::string WifiManager::detectWifiInterface()
{
  auto r = execArgs({"nmcli", "-t", "-f", "DEVICE,TYPE", "device"}, 3000);
  if (r.exit_code == 0 && !r.stdout_str.empty()) {
    for (const auto & line : splitLines(r.stdout_str)) {
      auto parts = splitChar(line, ':');
      if (parts.size() >= 2 && parts[1] == "wifi") {
        return parts[0];
      }
    }
  }
  return "wlan0";
}

void WifiManager::startPolling(int interval_sec, std::function<bool()> should_poll)
{
  if (polling_.exchange(true)) {
    return;
  }
  const int interval = std::max(5, interval_sec);
  poll_thread_ = std::thread([this, interval, should_poll]() {
    // Prime once on startup so first client sees status immediately
    refreshStatusNow();
    while (polling_.load()) {
      for (int i = 0; i < interval * 5 && polling_.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
      if (!polling_.load()) {
        break;
      }
      if (!should_poll || should_poll()) {
        refreshStatusNow();
      }
    }
  });
}

void WifiManager::stopPolling()
{
  if (!polling_.exchange(false)) {
    return;
  }
  if (poll_thread_.joinable()) {
    poll_thread_.join();
  }
}

int WifiManager::readProcWirelessSignal(const std::string & iface) const
{
  std::ifstream ifs("/proc/net/wireless");
  if (!ifs.is_open()) {
    return 0;
  }
  std::string line;
  std::getline(ifs, line);
  std::getline(ifs, line);
  while (std::getline(ifs, line)) {
    auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string dev = trim(line.substr(0, colon));
    if (dev != iface) continue;
    std::istringstream iss(line.substr(colon + 1));
    int status = 0;
    double link_q = 0.0;
    double level_dbm = 0.0;
    if (iss >> status >> link_q >> level_dbm) {
      // Linux /proc/net/wireless typically reports link quality 0..70 or dBm (-90..-30)
      if (link_q > 0.0 && link_q <= 70.0) {
        return std::clamp(static_cast<int>(std::round(link_q * 100.0 / 70.0)), 0, 100);
      }
      if (level_dbm < 0.0) {
        int pct = static_cast<int>(std::round((level_dbm + 90.0) * 100.0 / 60.0));
        return std::clamp(pct, 0, 100);
      }
    }
  }
  return 0;
}

WifiStatus WifiManager::getCachedStatus() const
{
  WifiStatus copy;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    copy = cached_status_;
  }
  // Always refresh signal from /proc/net/wireless cheaply (0 subprocess)
  if (copy.mode == "sta" && !copy.ssid.empty()) {
    int sig = readProcWirelessSignal(copy.interface_name);
    if (sig > 0) {
      copy.signal = sig;
    }
  }
  return copy;
}

void WifiManager::refreshStatusNow()
{
  std::string iface;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    iface = cached_status_.interface_name;
  }

  WifiStatus next;
  next.interface_name = iface;
  next.mode = "sta";
  next.signal = 0;

  std::string active_conn;
  auto act = execArgs({"nmcli", "-t", "-f", "NAME,TYPE,DEVICE", "connection", "show", "--active"}, 3000);
  if (act.exit_code == 0) {
    for (const auto & line : splitLines(act.stdout_str)) {
      auto parts = splitChar(line, ':');
      if (parts.size() >= 3 && parts[1] == "802-11-wireless" && parts[2] == iface) {
        active_conn = parts[0];
        // Query mode and SSID in a single lightweight nmcli call (never call `nmcli dev wifi` in background!)
        auto m = execArgs(
          {"nmcli", "-t", "-f", "802-11-wireless.mode,802-11-wireless.ssid", "connection", "show", active_conn},
          3000);
        if (m.exit_code == 0) {
          for (const auto & mline : splitLines(m.stdout_str)) {
            auto colon = mline.find(':');
            if (colon == std::string::npos) continue;
            std::string k = mline.substr(0, colon);
            std::string v = mline.substr(colon + 1);
            if (k == "802-11-wireless.mode" && v == "ap") {
              next.mode = "ap";
            } else if (k == "802-11-wireless.ssid" && !v.empty()) {
              next.ssid = v;
            }
          }
        }
        break;
      }
    }
  }

  if (next.mode == "sta") {
    if (next.ssid.empty() && !active_conn.empty()) {
      next.ssid = active_conn;
    }
    if (!next.ssid.empty()) {
      next.signal = readProcWirelessSignal(iface);
    }
  } else if (next.ssid.empty()) {
    next.ssid = active_conn.empty() ? "hbot_ap" : active_conn;
  }

  std::lock_guard<std::mutex> lock(status_mutex_);
  cached_status_ = std::move(next);
}

bool WifiManager::isApActive()
{
  auto r = execArgs({"nmcli", "-t", "-f", "NAME", "connection", "show", "--active"}, 3000);
  if (r.exit_code != 0) {
    return false;
  }
  for (const auto & line : splitLines(r.stdout_str)) {
    if (line == "hbot_ap") {
      return true;
    }
  }
  return false;
}

std::vector<WifiNetwork> WifiManager::scanNetworks()
{
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  execArgs({"nmcli", "dev", "wifi", "rescan"}, 12000);
  auto r = execArgs({"nmcli", "-t", "-f", "SSID,SIGNAL,SECURITY", "dev", "wifi", "list"}, 8000);

  std::unordered_map<std::string, WifiNetwork> best_by_ssid;
  if (r.exit_code == 0) {
    for (const auto & line : splitLines(r.stdout_str)) {
      auto parts = splitChar(line, ':');
      if (parts.size() < 3) {
        continue;
      }
      const std::string security = parts.back().empty() ? "Open" : parts.back();
      int signal = 0;
      try {
        signal = std::stoi(parts[parts.size() - 2]);
      } catch (...) {
        signal = 0;
      }
      std::string ssid;
      for (size_t i = 0; i + 2 < parts.size(); ++i) {
        if (i > 0) ssid.push_back(':');
        ssid += parts[i];
      }
      if (ssid.empty()) {
        continue;
      }
      auto it = best_by_ssid.find(ssid);
      if (it == best_by_ssid.end() || signal > it->second.signal) {
        best_by_ssid[ssid] = WifiNetwork{ssid, signal, security};
      }
    }
  }

  std::vector<WifiNetwork> networks;
  networks.reserve(best_by_ssid.size());
  for (auto & kv : best_by_ssid) {
    networks.push_back(std::move(kv.second));
  }
  std::sort(networks.begin(), networks.end(),
    [](const WifiNetwork & a, const WifiNetwork & b) { return a.signal > b.signal; });
  return networks;
}

std::vector<WifiSavedConnection> WifiManager::getSavedConnections()
{
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  auto r = execArgs({"nmcli", "-t", "-f", "NAME,TYPE,UUID", "connection", "show"}, 5000);
  std::vector<WifiSavedConnection> out;
  if (r.exit_code == 0) {
    for (const auto & line : splitLines(r.stdout_str)) {
      auto parts = splitChar(line, ':');
      if (parts.size() >= 3 && parts[1] == "802-11-wireless" && parts[0] != "hbot_ap") {
        out.push_back(WifiSavedConnection{parts[0], parts[2]});
      }
    }
  }
  return out;
}

bool WifiManager::connect(const std::string & ssid, const std::string & password, std::string & message)
{
  if (ssid.empty()) {
    message = "SSID is required";
    return false;
  }
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  const bool was_ap = isApActive();
  if (was_ap) {
    execArgs({"nmcli", "connection", "down", "hbot_ap"}, 5000);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
  }

  std::vector<std::string> cmd = {"nmcli", "dev", "wifi", "connect", ssid};
  if (!password.empty()) {
    cmd.push_back("password");
    cmd.push_back(password);
  }
  auto r = execArgs(cmd, 30000);
  if (r.exit_code == 0) {
    message = "Connected to " + ssid;
    refreshStatusNow();
    return true;
  }

  if (was_ap) {
    execArgs({"nmcli", "connection", "up", "hbot_ap"}, 5000);
  }
  message = !r.stderr_str.empty() ? r.stderr_str : (!r.stdout_str.empty() ? r.stdout_str : "Connection failed");
  refreshStatusNow();
  return false;
}

bool WifiManager::connectSaved(const std::string & uuid, const std::string & name, std::string & message)
{
  if (uuid.empty()) {
    message = "Connection UUID is required";
    return false;
  }
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  const bool was_ap = isApActive();
  if (was_ap) {
    execArgs({"nmcli", "connection", "down", "hbot_ap"}, 5000);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
  }

  auto r = execArgs({"nmcli", "connection", "up", "uuid", uuid}, 30000);
  if (r.exit_code == 0) {
    message = "Connected to " + name;
    refreshStatusNow();
    return true;
  }

  if (was_ap) {
    execArgs({"nmcli", "connection", "up", "hbot_ap"}, 5000);
  }
  message = !r.stderr_str.empty() ? r.stderr_str : (!r.stdout_str.empty() ? r.stdout_str : "Failed to connect");
  refreshStatusNow();
  return false;
}

bool WifiManager::deleteSaved(const std::string & uuid, const std::string & name, std::string & message)
{
  if (uuid.empty()) {
    message = "Connection UUID is required";
    return false;
  }
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  auto r = execArgs({"nmcli", "connection", "delete", "uuid", uuid}, 5000);
  if (r.exit_code == 0) {
    message = "Deleted " + name;
    return true;
  }
  message = !r.stderr_str.empty() ? r.stderr_str : (!r.stdout_str.empty() ? r.stdout_str : "Failed to delete");
  return false;
}

bool WifiManager::setMode(const std::string & mode, std::string & message)
{
  std::lock_guard<std::mutex> lock(nmcli_mutex_);
  std::string iface;
  {
    std::lock_guard<std::mutex> slock(status_mutex_);
    iface = cached_status_.interface_name;
  }

  if (mode == "ap") {
    auto check = execArgs({"nmcli", "connection", "show", "hbot_ap"}, 3000);
    if (check.exit_code != 0) {
      char hostname[128]{};
      std::string suffix = "robot";
      if (gethostname(hostname, sizeof(hostname) - 1) == 0) {
        std::string h(hostname);
        if (h.size() >= 4) {
          suffix = h.substr(h.size() - 4);
        }
      }
      const std::string ap_ssid = "hbot_ap_" + suffix;
      execArgs({"nmcli", "connection", "add", "type", "wifi", "ifname", iface,
        "mode", "ap", "con-name", "hbot_ap", "ssid", ap_ssid}, 5000);
      execArgs({"nmcli", "connection", "modify", "hbot_ap",
        "802-11-wireless-security.key-mgmt", "wpa-psk"}, 5000);
      execArgs({"nmcli", "connection", "modify", "hbot_ap",
        "802-11-wireless-security.psk", "12345678"}, 5000);
      execArgs({"nmcli", "connection", "modify", "hbot_ap",
        "ipv4.method", "shared"}, 5000);
    }

    auto up = execArgs({"nmcli", "connection", "up", "hbot_ap"}, 10000);
    refreshStatusNow();
    if (up.exit_code == 0) {
      message = "Hotspot is now active!";
      return true;
    }
    message = !up.stderr_str.empty() ? up.stderr_str : "Failed to activate hotspot";
    return false;
  }

  if (mode == "sta") {
    auto down = execArgs({"nmcli", "connection", "down", "hbot_ap"}, 8000);
    refreshStatusNow();
    if (down.exit_code == 0) {
      message = "Deactivated hotspot. Connecting to saved WiFi...";
      return true;
    }
    message = !down.stderr_str.empty() ? down.stderr_str : "Failed to deactivate hotspot";
    return false;
  }

  message = "Unsupported WiFi mode: " + mode;
  return false;
}

}  // namespace hbot_web
