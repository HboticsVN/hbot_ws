#include "hbot_web/map_store.hpp"

#include <sqlite3.h>

#include <cstdlib>
#include <filesystem>
#include <iostream>

namespace fs = std::filesystem;

namespace hbot_web {

namespace {
bool safeExists(const fs::path & p)
{
  std::error_code ec;
  return fs::exists(p, ec) && !ec;
}
}  // namespace

std::string MapStore::resolveDefaultMapsDir(const std::string & param_override)
{
  if (!param_override.empty()) {
    return param_override;
  }

  if (const char * ws = std::getenv("HBOT_WS"); ws && ws[0] != '\0') {
    fs::path preferred = fs::path(ws) / "maps";
    fs::path legacy_db = fs::path(ws) / "map" / "hbot_maps.db";
    if (!safeExists(preferred / "hbot_maps.db") && safeExists(legacy_db)) {
      return (fs::path(ws) / "map").string();
    }
    return preferred.string();
  }

  // Fallback for Raspberry Pi production layout (preserve legacy /root/hbot_ws/map if DB exists)
  if (safeExists("/root/hbot_ws/maps/hbot_maps.db")) {
    return "/root/hbot_ws/maps";
  }
  if (safeExists("/root/hbot_ws/map/hbot_maps.db")) {
    return "/root/hbot_ws/map";
  }
  if (safeExists("/root/hbot_ws")) {
    return "/root/hbot_ws/maps";
  }

  // Laptop dev fallback: use ./maps if running from workspace root
  if (safeExists("maps")) {
    std::error_code ec;
    auto abs_p = fs::canonical("maps", ec);
    if (!ec) {
      return abs_p.string();
    }
  }

  const char * home = std::getenv("HOME");
  if (home && home[0] != '\0') {
    return (fs::path(home) / "hbot_ws" / "maps").string();
  }
  return "/tmp/hbot_maps";
}

MapStore::MapStore(std::string maps_dir)
: maps_dir_(std::move(maps_dir))
{
  db_path_ = (fs::path(maps_dir_) / "hbot_maps.db").string();
}

bool MapStore::init()
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::error_code ec;
  fs::create_directories(maps_dir_, ec);

  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return false;
  }

  const char * sql =
    "CREATE TABLE IF NOT EXISTS maps ("
    "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
    "  name TEXT NOT NULL UNIQUE,"
    "  yaml_path TEXT NOT NULL,"
    "  pgm_path TEXT NOT NULL,"
    "  created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP,"
    "  is_active INTEGER DEFAULT 0"
    ");";

  char * err_msg = nullptr;
  int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err_msg);
  if (err_msg) {
    sqlite3_free(err_msg);
  }
  sqlite3_close(db);
  return rc == SQLITE_OK;
}

bool MapStore::saveMap(
  const std::string & name, const std::string & yaml_path, const std::string & pgm_path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return false;
  }

  sqlite3_exec(db, "UPDATE maps SET is_active = 0;", nullptr, nullptr, nullptr);

  const char * sql =
    "INSERT OR REPLACE INTO maps (name, yaml_path, pgm_path, is_active) VALUES (?, ?, ?, 1);";
  sqlite3_stmt * stmt = nullptr;
  bool ok = false;
  if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK) {
    sqlite3_bind_text(stmt, 1, name.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 2, yaml_path.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 3, pgm_path.c_str(), -1, SQLITE_TRANSIENT);
    ok = (sqlite3_step(stmt) == SQLITE_DONE);
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return ok;
}

std::vector<MapRecord> MapStore::listMaps()
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<MapRecord> rows;
  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return rows;
  }

  const char * sql =
    "SELECT id, name, yaml_path, pgm_path, created_at, is_active "
    "FROM maps ORDER BY created_at DESC;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK) {
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      MapRecord rec;
      rec.id = sqlite3_column_int(stmt, 0);
      auto colStr = [&](int idx) -> std::string {
        const unsigned char * txt = sqlite3_column_text(stmt, idx);
        return txt ? reinterpret_cast<const char *>(txt) : "";
      };
      rec.name = colStr(1);
      rec.yaml_path = colStr(2);
      rec.pgm_path = colStr(3);
      rec.created_at = colStr(4);
      rec.is_active = (sqlite3_column_int(stmt, 5) != 0);
      rows.push_back(std::move(rec));
    }
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return rows;
}

std::optional<MapRecord> MapStore::getMapById(int id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return std::nullopt;
  }

  const char * sql =
    "SELECT id, name, yaml_path, pgm_path, created_at, is_active FROM maps WHERE id = ?;";
  sqlite3_stmt * stmt = nullptr;
  std::optional<MapRecord> result;
  if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK) {
    sqlite3_bind_int(stmt, 1, id);
    if (sqlite3_step(stmt) == SQLITE_ROW) {
      MapRecord rec;
      rec.id = sqlite3_column_int(stmt, 0);
      auto colStr = [&](int idx) -> std::string {
        const unsigned char * txt = sqlite3_column_text(stmt, idx);
        return txt ? reinterpret_cast<const char *>(txt) : "";
      };
      rec.name = colStr(1);
      rec.yaml_path = colStr(2);
      rec.pgm_path = colStr(3);
      rec.created_at = colStr(4);
      rec.is_active = (sqlite3_column_int(stmt, 5) != 0);
      result = std::move(rec);
    }
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return result;
}

bool MapStore::setActiveMap(int id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return false;
  }

  sqlite3_exec(db, "UPDATE maps SET is_active = 0;", nullptr, nullptr, nullptr);
  const char * sql = "UPDATE maps SET is_active = 1 WHERE id = ?;";
  sqlite3_stmt * stmt = nullptr;
  bool ok = false;
  if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK) {
    sqlite3_bind_int(stmt, 1, id);
    ok = (sqlite3_step(stmt) == SQLITE_DONE);
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return ok;
}

bool MapStore::deleteMap(int id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  sqlite3 * db = nullptr;
  if (sqlite3_open(db_path_.c_str(), &db) != SQLITE_OK) {
    if (db) sqlite3_close(db);
    return false;
  }

  std::string yaml_path, pgm_path;
  bool found = false;
  {
    const char * sql = "SELECT yaml_path, pgm_path FROM maps WHERE id = ?;";
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK) {
      sqlite3_bind_int(stmt, 1, id);
      if (sqlite3_step(stmt) == SQLITE_ROW) {
        const unsigned char * y = sqlite3_column_text(stmt, 0);
        const unsigned char * p = sqlite3_column_text(stmt, 1);
        yaml_path = y ? reinterpret_cast<const char *>(y) : "";
        pgm_path = p ? reinterpret_cast<const char *>(p) : "";
        found = true;
      }
      sqlite3_finalize(stmt);
    }
  }

  if (!found) {
    sqlite3_close(db);
    return false;
  }

  std::error_code ec;
  if (!yaml_path.empty()) fs::remove(yaml_path, ec);
  if (!pgm_path.empty()) fs::remove(pgm_path, ec);

  const char * del_sql = "DELETE FROM maps WHERE id = ?;";
  sqlite3_stmt * stmt = nullptr;
  bool ok = false;
  if (sqlite3_prepare_v2(db, del_sql, -1, &stmt, nullptr) == SQLITE_OK) {
    sqlite3_bind_int(stmt, 1, id);
    ok = (sqlite3_step(stmt) == SQLITE_DONE);
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return ok;
}

}  // namespace hbot_web
