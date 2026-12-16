#include "tools/replay/route.h"

#include <array>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <regex>
#include <vector>

#include "json11/json11.hpp"
#include "common/hardware/hw.h"
#include "tools/replay/py_tools.h"
#include "tools/replay/replay.h"
#include "tools/replay/util.h"

Route::Route(const std::string &route, const std::string &data_dir, bool auto_source)
    : route_string_(route), data_dir_(data_dir), auto_source_(auto_source) {}

RouteIdentifier Route::parseRoute(const std::string &str) {
  RouteIdentifier identifier = {};
  static const std::regex pattern(R"(^(([a-z0-9]{16})[|_/])?(.{20})((--|/)((-?\d+(:(-?\d+)?)?)|(:-?\d+)))?$)");
  std::smatch match;

  if (std::regex_match(str, match, pattern)) {
    identifier.dongle_id = match[2].str();
    identifier.timestamp = match[3].str();
    identifier.str = identifier.dongle_id + "|" + identifier.timestamp;

    const auto separator = match[5].str();
    const auto range_str = match[6].str();
    if (!range_str.empty()) {
      if (separator == "/") {
        const auto pos = range_str.find(':');
        int begin_seg = pos == 0 ? 0 : std::stoi(range_str.substr(0, pos));
        identifier.begin_segment = identifier.end_segment = begin_seg;
        if (pos != std::string::npos) {
          auto end_seg_str = range_str.substr(pos + 1);
          identifier.end_segment = end_seg_str.empty() ? -1 : std::stoi(end_seg_str);
        }
      } else if (separator == "--") {
        identifier.begin_segment = std::atoi(range_str.c_str());
      }
    }
  }
  return identifier;
}

bool Route::load() {
  route_ = parseRoute(route_string_);
  if (route_.str.empty() || (data_dir_.empty() && route_.dongle_id.empty())) {
    rInfo("invalid route format");
    return false;
  }

  // Parse the timestamp from the route identifier (only applicable for old route formats).
  struct tm tm_time = {0};
  if (strptime(route_.timestamp.c_str(), "%Y-%m-%d--%H-%M-%S", &tm_time)) {
    date_time_ = mktime(&tm_time);
  }

  if (!loadSegments()) {
    rInfo("Failed to load segments");
    return false;
  }

  return true;
}

bool Route::loadFromKommuFallback() {
  const std::string base = "https://web.kommu.ai/depot/upload/" + route_.dongle_id;
  const std::string prefix = route_.dongle_id + "---" + route_.timestamp + "--";
  std::string temp_dir = "/tmp";
  const char *tmp = std::getenv("TMPDIR");
  if (tmp && tmp[0]) temp_dir = tmp;

  struct FileSpec {
    const char *suffix;
    const char *local_suffix;
  };
  const FileSpec files[] = {
      {"rlog.bz2", "rlog"},
      {"qlog.bz2", "qlog"},
      {"qcamera.ts", "qcamera"},
      {"fcamera.hevc", "fcamera"},
      {"dcamera.hevc", "dcamera"},
      {"ecamera.hevc", "ecamera"},
  };
  constexpr int CAPABILITY_MISS_THRESHOLD = 1;
  std::vector<bool> capability_enabled(std::size(files), true);
  std::vector<bool> capability_seen(std::size(files), false);
  std::vector<int> capability_misses(std::size(files), 0);

  struct DownloadResult {
    int file_idx = -1;
    bool downloaded = false;
    std::string local_path;
  };

  for (int i = 0; i < 100; ++i) {
    bool has_any = false;
    const std::string segment_dir = temp_dir + "/" + prefix + std::to_string(i);
    util::create_directories(segment_dir, 0755);
    std::vector<std::future<DownloadResult>> jobs;
    jobs.reserve(std::size(files));

    for (int file_idx = 0; file_idx < std::size(files); ++file_idx) {
      if (!capability_enabled[file_idx]) continue;
      const auto &f = files[file_idx];
      jobs.push_back(std::async(std::launch::async, [&, f, file_idx]() -> DownloadResult {
        const std::string url = base + "/" + prefix + std::to_string(i) + "---" + f.suffix;
        const std::string local_path = segment_dir + "/" + f.local_suffix;
        bool downloaded = false;

        // For logs, fetch .bz2 and .zst in parallel and keep the successful one.
        if (std::string(f.suffix) == "rlog.bz2" || std::string(f.suffix) == "qlog.bz2") {
          std::string alt_suffix = std::string(f.suffix);
          alt_suffix.replace(alt_suffix.size() - 3, 3, "zst");
          const std::string alt_url = base + "/" + prefix + std::to_string(i) + "---" + alt_suffix;
          const std::string alt_local_path = local_path + ".zsttmp";

          auto primary_job = std::async(std::launch::async, [&]() {
            return httpDownload(url, local_path);
          });
          auto alt_job = std::async(std::launch::async, [&]() {
            return httpDownload(alt_url, alt_local_path);
          });

          const bool primary_downloaded = primary_job.get();
          const bool alt_downloaded = alt_job.get();
          if (primary_downloaded) {
            downloaded = true;
            if (alt_downloaded) {
              std::filesystem::remove(alt_local_path);
            }
          } else if (alt_downloaded) {
            std::error_code ec;
            std::filesystem::rename(alt_local_path, local_path, ec);
            downloaded = !ec;
            if (ec) {
              std::filesystem::remove(alt_local_path);
            }
          }
        } else {
          downloaded = httpDownload(url, local_path);
        }

        return {file_idx, downloaded, local_path};
      }));
    }

    if (jobs.empty()) break;

    for (auto &job : jobs) {
      auto [file_idx, downloaded, local_path] = job.get();
      if (downloaded) {
        capability_seen[file_idx] = true;
        capability_misses[file_idx] = 0;
        addFileToSegment(i, local_path);
        has_any = true;
      } else if (!capability_seen[file_idx]) {
        if (++capability_misses[file_idx] >= CAPABILITY_MISS_THRESHOLD) {
          capability_enabled[file_idx] = false;
          rDebug("Kommu fallback capability disabled for %s after %d misses", files[file_idx].suffix, capability_misses[file_idx]);
        }
      }
    }
    if (!has_any) {
      break;
    }
  }

  return !segments_.empty();
}

bool Route::loadSegments() {
  if (!auto_source_) {
    bool ret = data_dir_.empty() ? (loadFromServer() || loadFromKommuFallback()) : loadFromLocal();
    if (ret) {
      // Trim segments
      if (route_.begin_segment > 0) {
        segments_.erase(segments_.begin(), segments_.lower_bound(route_.begin_segment));
      }
      if (route_.end_segment >= 0) {
        segments_.erase(segments_.upper_bound(route_.end_segment), segments_.end());
      }
    }
    return !segments_.empty();
  }
  return loadFromAutoSource();
}

bool Route::loadFromAutoSource() {
  auto origin_prefix = getenv("OPENPILOT_PREFIX");
  if (origin_prefix) {
    setenv("OPENPILOT_PREFIX", "", 1);
  }
  auto cmd = util::string_format("../auto_source.py \"%s\"", route_string_.c_str());
  auto log_files = split(util::check_output(cmd), '\n');
  if (origin_prefix) {
    setenv("OPENPILOT_PREFIX", origin_prefix, 1);
  }

  const static std::regex rx(R"(\/(\d+)\/)");
  for (int i = 0; i < log_files.size(); ++i) {
    int seg_num = i;
    std::smatch match;
    if (std::regex_search(log_files[i], match, rx)) {
      seg_num = std::stoi(match[1]);
    }
    addFileToSegment(seg_num, log_files[i]);
  }
  return !segments_.empty();
}

bool Route::loadFromServer() {
  std::string result = PyTools::getRouteFiles(route_.str);
  if (result.empty()) {
    err_ = RouteLoadError::NetworkError;
    rWarning("Failed to fetch route files from server");
    return false;
  }

  // Check for error field in JSON response
  std::string parse_err;
  auto json = json11::Json::parse(result, parse_err);
  if (!parse_err.empty()) {
    err_ = RouteLoadError::NetworkError;
    rWarning("Failed to parse route files response");
    return false;
  }

  if (json.is_object() && json["error"].is_string()) {
    const std::string &error = json["error"].string_value();
    if (error == "unauthorized") {
      rWarning(">> Unauthorized. Authenticate with openpilot/tools/lib/auth.py <<");
      err_ = RouteLoadError::Unauthorized;
    } else if (error == "not_found") {
      rWarning("The specified route could not be found on the server.");
      err_ = RouteLoadError::FileNotFound;
    } else {
      rWarning("API error: %s", error.c_str());
      err_ = RouteLoadError::NetworkError;
    }
    return false;
  }

  return loadFromJson(json);
}

bool Route::loadFromJson(const json11::Json &json) {
  const static std::regex rx(R"(\/(\d+)\/)");
  for (const auto &value : json.object_items()) {
    const auto &urlArray = value.second.array_items();
    for (const auto &url : urlArray) {
      std::string url_str = url.string_value();
      std::smatch match;
      if (std::regex_search(url_str, match, rx)) {
        addFileToSegment(std::stoi(match[1]), url_str);
      }
    }
  }
  return !segments_.empty();
}

bool Route::loadFromLocal() {
  std::string pattern = route_.timestamp + "--";
  for (const auto &entry : std::filesystem::directory_iterator(data_dir_)) {
    if (entry.is_directory() && entry.path().filename().string().find(pattern) != std::string::npos) {
      std::string segment = entry.path().string();
      int seg_num = std::atoi(segment.substr(segment.rfind("--") + 2).c_str());

      for (const auto &file : std::filesystem::directory_iterator(segment)) {
        if (file.is_regular_file()) {
          addFileToSegment(seg_num, file.path().string());
        }
      }
    }
  }
  return !segments_.empty();
}

void Route::addFileToSegment(int n, const std::string &file) {
  std::string name = extractFileName(file);
  auto pos = name.find_last_of("--");
  name = pos != std::string::npos ? name.substr(pos + 2) : name;

  if (name == "rlog.bz2" || name == "rlog.zst" || name == "rlog") {
    segments_[n].rlog = file;
  } else if (name == "qlog.bz2" || name == "qlog.zst" || name == "qlog") {
    segments_[n].qlog = file;
  } else if (name == "fcamera.hevc") {
    segments_[n].narrow_road_cam = file;
  } else if (name == "dcamera.hevc") {
    segments_[n].cabin_cam = file;
  } else if (name == "ecamera.hevc") {
    segments_[n].wide_road_cam = file;
  } else if (name == "qcamera.ts") {
    segments_[n].qcamera = file;
  }
}

// class Segment

Segment::Segment(int n, const SegmentFile &files, uint32_t flags, const std::vector<bool> &filters,
                 std::function<void(int, bool)> callback)
    : seg_num(n), flags(flags), filters_(filters), on_load_finished_(callback) {
  // [NarrowRoadCam, CabinCam, WideRoadCam, log]. fallback to qcamera/qlog
  const std::array file_list = {
      (flags & REPLAY_FLAG_QCAMERA) || files.narrow_road_cam.empty() ? files.qcamera : files.narrow_road_cam,
      flags & REPLAY_FLAG_CABIN_CAMERA ? files.cabin_cam : "",
      flags & REPLAY_FLAG_WIDE_ROAD ? files.wide_road_cam : "",
      files.rlog.empty() ? files.qlog : files.rlog,
  };
  for (int i = 0; i < file_list.size(); ++i) {
    if (!file_list[i].empty() && (!(flags & REPLAY_FLAG_NO_VIPC) || i >= MAX_CAMERAS)) {
      ++loading_;
      threads_.emplace_back(&Segment::loadFile, this, i, file_list[i]);
    }
  }
}

Segment::~Segment() {
  {
    std::lock_guard lock(mutex_);
    on_load_finished_ = nullptr;  // Prevent callback after destruction
  }
  abort_ = true;
  for (auto &thread : threads_) {
    if (thread.joinable()) thread.join();
  }
}

void Segment::loadFile(int id, const std::string file) {
  const bool local_cache = !(flags & REPLAY_FLAG_NO_FILE_CACHE);
  bool success = false;
  if (id < MAX_CAMERAS) {
    frames[id] = std::make_unique<FrameReader>();
    success = frames[id]->load((CameraType)id, file, flags & REPLAY_FLAG_NO_HW_DECODER, &abort_, local_cache);
  } else {
    log = std::make_unique<LogReader>(filters_);
    success = log->load(file, &abort_, local_cache);
  }

  if (!success) {
    // abort all loading jobs.
    abort_ = true;
  }

  if (--loading_ == 0) {
    std::lock_guard lock(mutex_);
    load_state_ = !abort_ ? LoadState::Loaded : LoadState::Failed;
    if (on_load_finished_) {
      on_load_finished_(seg_num, !abort_);
    }
  }
}

Segment::LoadState Segment::getState() {
  std::scoped_lock lock(mutex_);
  return load_state_;
}
