#pragma once

#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace hbot_web {

struct MapRecord {
  int id{0};
  std::string name;
  std::string yaml_path;
  std::string pgm_path;
  std::string created_at;
  bool is_active{false};
};

// Thread-safe SQLite3 catalog for saved ROS 2 maps (`hbot_maps.db`).
class MapStore {
public:
  explicit MapStore(std::string maps_dir);

  bool init();
  const std::string & mapsDir() const { return maps_dir_; }
  const std::string & dbPath() const { return db_path_; }

  bool saveMap(const std::string & name, const std::string & yaml_path, const std::string & pgm_path);
  std::vector<MapRecord> listMaps();
  std::optional<MapRecord> getMapById(int id);
  bool setActiveMap(int id);
  bool deleteMap(int id);

  // Resolve default maps directory from parameter / $HBOT_WS / Pi legacy path
  static std::string resolveDefaultMapsDir(const std::string & param_override = "");

private:
  std::string maps_dir_;
  std::string db_path_;
  std::mutex mutex_;
};

}  // namespace hbot_web
