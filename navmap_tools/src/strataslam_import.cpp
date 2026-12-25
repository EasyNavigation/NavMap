// Copyright 2026 José Miguel Guerrero
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "navmap_tools/strataslam_import.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>

#include "navmap_core/Costs.hpp"
#include "navmap_ros/conversions.hpp"
#include "navmap_tools/pcd_stream.hpp"

namespace fs = std::filesystem;

namespace navmap_tools
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

std::vector<char> read_file(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {throw std::runtime_error("cannot read " + path);}
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

template<typename T>
T le(const std::vector<char> & d, std::size_t at)
{
  if (at + sizeof(T) > d.size()) {throw std::runtime_error("truncated TIFF");}
  T v;
  std::memcpy(&v, d.data() + at, sizeof(T));
  return v;
}

YAML::Node load_yaml(const fs::path & p)
{
  try {
    return YAML::LoadFile(p.string());
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(p.string() + ": " + e.what());
  }
}

/// nav2's cost of a trinary map's value (0 occupied, 254 free, else unknown).
std::uint8_t cost_of(float v)
{
  if (std::isnan(v)) {return navmap::NO_INFORMATION;}
  if (v <= 0.5f) {return navmap::LETHAL_OBSTACLE;}
  if (v >= 253.5f) {return navmap::FREE_SPACE;}
  return navmap::NO_INFORMATION;
}

std::uint8_t transition_code(const std::string & type)
{
  if (type == "stairs") {return 1;}
  if (type == "ramp") {return 2;}
  if (type == "elevator") {return 3;}
  if (type == "aerial") {return 4;}
  return 5;
}

/// The median of the lowest points (5th percentile) about the keyframes, in cells of 1 m: where
/// the ground under the robot is, without its traversability layers.
double ground_under_keyframes(const fs::path & dir, const std::vector<float> & xyz)
{
  std::ifstream f(dir / "keyframes.csv");
  std::string line;
  std::getline(f, line);   // header: id,stamp_ns,session,x,y,z,...
  auto key = [](double x, double y) {
      return (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(x)) + (1 << 30)) <<
             32) |
             static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(y)) + (1 << 30));
    };
  std::unordered_map<std::uint64_t, std::vector<float>> cells;
  std::vector<double> kz;
  while (std::getline(f, line)) {
    std::stringstream s(line);
    std::string v[6];
    for (auto & x : v) {
      std::getline(s, x, ',');
    }
    try {
      const double x = std::stod(v[3]), y = std::stod(v[4]);
      kz.push_back(std::stod(v[5]));
      cells[key(x, y)];
    } catch (const std::exception &) {
      continue;
    }
  }
  for (std::size_t k = 0; k + 2 < xyz.size(); k += 3) {
    auto it = cells.find(key(xyz[k], xyz[k + 1]));
    if (it != cells.end()) {it->second.push_back(xyz[k + 2]);}
  }
  std::vector<double> lows;
  for (auto & kv : cells) {
    auto & z = kv.second;
    if (z.size() < 5) {continue;}
    const std::size_t q = z.size() / 20;
    std::nth_element(z.begin(), z.begin() + q, z.end());
    lows.push_back(z[q]);
  }
  if (lows.empty()) {
    if (kz.empty()) {return 0.0;}
    std::nth_element(kz.begin(), kz.begin() + kz.size() / 2, kz.end());
    return kz[kz.size() / 2];
  }
  std::nth_element(lows.begin(), lows.begin() + lows.size() / 2, lows.end());
  return lows[lows.size() / 2];
}

struct FloorPoints
{
  std::vector<float> xyz;
  std::vector<std::uint8_t> rgb;
};

FloorPoints read_floor_cloud(const fs::path & pcd)
{
  FloorPoints out;
  read_pcd(pcd.string(), [&](const PcdChunk & c) {
      out.xyz.insert(out.xyz.end(), c.xyz.begin(), c.xyz.end());
      if (!c.rgb.empty()) {
        out.rgb.resize(out.xyz.size() - c.xyz.size(), kNoColour);
        out.rgb.insert(out.rgb.end(), c.rgb.begin(), c.rgb.end());
      } else if (!out.rgb.empty()) {
        out.rgb.resize(out.xyz.size(), kNoColour);
      }
    });
  return out;
}

void write_cloud(const std::string & path, const FloorPoints & p)
{
  const bool colour = !p.rgb.empty();
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  const std::size_t n = p.xyz.size() / 3;
  f << "VERSION 0.7\nFIELDS x y z" << (colour ? " rgb" : "") << "\nSIZE 4 4 4" <<
    (colour ? " 4" : "") << "\nTYPE F F F" << (colour ? " U" : "") << "\nCOUNT 1 1 1" <<
    (colour ? " 1" : "") << "\nWIDTH " << n << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " <<
    n << "\nDATA binary\n";
  for (std::size_t k = 0; k < n; ++k) {
    f.write(reinterpret_cast<const char *>(&p.xyz[3 * k]), 12);
    if (colour) {
      const std::uint32_t u = (static_cast<std::uint32_t>(p.rgb[3 * k]) << 16) |
        (static_cast<std::uint32_t>(p.rgb[3 * k + 1]) << 8) | p.rgb[3 * k + 2];
      f.write(reinterpret_cast<const char *>(&u), 4);
    }
  }
  if (!f) {throw std::runtime_error("cannot write " + path);}
}

/// The floor-frame height of the ground at (x, y): its layer's, else the floor's.
double ground_at(const StrataFloor & f, const Raster * ground, double x, double y)
{
  if (ground) {
    const float g = ground->at(x, y);
    if (std::isfinite(g)) {return g;}
  }
  return f.ground;
}

const Raster * layer_of(const StrataFloor & f, const std::string & name)
{
  for (const auto & [n, r] : f.layers) {
    if (n == name) {return &r;}
  }
  return nullptr;
}
}  // namespace

float Raster::at(double x, double y) const
{
  if (!(resolution > 0.0)) {return kNaN;}
  const double c = std::floor((x - x0) / resolution), r = std::floor((y - y0) / resolution);
  if (!(c >= 0.0 && r >= 0.0 && c < static_cast<double>(cols) && r < static_cast<double>(rows))) {
    return kNaN;
  }
  return values[static_cast<std::size_t>(r) * cols + static_cast<std::size_t>(c)];
}

Raster read_float_tiff(const std::string & path, double x0, double y0, double resolution)
{
  const auto d = read_file(path);
  if (d.size() < 8 || d[0] != 'I' || d[1] != 'I' || le<std::uint16_t>(d, 2) != 42) {
    throw std::runtime_error(path + ": not a little-endian TIFF");
  }
  const std::uint32_t ifd = le<std::uint32_t>(d, 4);
  const std::uint16_t n = le<std::uint16_t>(d, ifd);
  std::map<std::uint16_t, std::uint32_t> tag;
  for (std::uint16_t k = 0; k < n; ++k) {
    const std::size_t at = ifd + 2 + 12u * k;
    const auto id = le<std::uint16_t>(d, at), type = le<std::uint16_t>(d, at + 2);
    const auto count = le<std::uint32_t>(d, at + 4);
    if (count != 1) {continue;}
    tag[id] = type == 3 ? le<std::uint16_t>(d, at + 8) : le<std::uint32_t>(d, at + 8);
  }
  auto get = [&](std::uint16_t id, std::uint32_t fallback) {
      const auto it = tag.find(id);
      return it == tag.end() ? fallback : it->second;
    };
  if (get(258, 0) != 32 || get(339, 1) != 3 || get(259, 1) != 1 || get(277, 1) != 1 ||
    tag.count(273) == 0 || tag.count(256) == 0 || tag.count(257) == 0)
  {
    throw std::runtime_error(
            path + ": not an uncompressed single-strip float32 TIFF (as StrataSLAM writes)");
  }
  Raster r;
  r.x0 = x0;
  r.y0 = y0;
  r.resolution = resolution;
  r.cols = get(256, 0);
  r.rows = get(257, 0);
  const std::size_t start = get(273, 0), bytes = 4 * r.rows * r.cols;
  if (start + bytes > d.size()) {throw std::runtime_error(path + ": truncated TIFF");}
  r.values.resize(r.rows * r.cols);
  for (std::size_t row = 0; row < r.rows; ++row) {   // the file's top row is the highest y
    std::memcpy(
      &r.values[(r.rows - 1 - row) * r.cols], d.data() + start + 4 * row * r.cols,
      4 * r.cols);
  }
  return r;
}

Raster read_trinary_map(const std::string & yaml_path)
{
  const auto y = load_yaml(yaml_path);
  const fs::path img = fs::path(yaml_path).parent_path() / y["image"].as<std::string>();
  const auto d = read_file(img.string());
  // P5 <w> <h> <maxval> with comments, then one byte a pixel, the top row first
  std::size_t at = 0;
  std::vector<std::string> words;
  while (words.size() < 4 && at < d.size()) {
    if (d[at] == '#') {
      while (at < d.size() && d[at] != '\n') {++at;}
    } else if (std::isspace(static_cast<unsigned char>(d[at]))) {
      ++at;
    } else {
      std::string w;
      while (at < d.size() && !std::isspace(static_cast<unsigned char>(d[at]))) {w += d[at++];}
      words.push_back(w);
    }
  }
  ++at;   // the single whitespace after maxval
  if (words.size() < 4 || words[0] != "P5" || words[3] != "255") {
    throw std::runtime_error(img.string() + ": not an 8-bit binary PGM");
  }
  Raster r;
  r.cols = std::stoul(words[1]);
  r.rows = std::stoul(words[2]);
  if (at + r.rows * r.cols > d.size()) {throw std::runtime_error(img.string() + ": truncated");}
  r.resolution = y["resolution"].as<double>();
  r.x0 = y["origin"][0].as<double>();
  r.y0 = y["origin"][1].as<double>();
  r.values.resize(r.rows * r.cols);
  for (std::size_t row = 0; row < r.rows; ++row) {
    for (std::size_t c = 0; c < r.cols; ++c) {
      const auto v = static_cast<unsigned char>(d[at + row * r.cols + c]);
      r.values[(r.rows - 1 - row) * r.cols + c] = v == 205 ? kNaN : static_cast<float>(v);
    }
  }
  return r;
}

std::vector<StrataFloor> read_strataslam_floors(const std::string & root, Placement which)
{
  const fs::path base(root);
  if (!fs::exists(base / "manifest.yaml")) {
    throw std::runtime_error(root + ": no manifest.yaml (not a complete StrataSLAM map)");
  }
  const auto manifest = load_yaml(base / "manifest.yaml");
  if (!manifest["format_version"] || manifest["format_version"].as<int>() != 1) {
    throw std::runtime_error(root + ": a StrataSLAM map of format_version 1 is expected");
  }
  std::map<int, std::pair<double, std::array<double, 3>>> fused;
  if (which == Placement::Fused && fs::exists(base / "fused" / "floor_transforms.yaml")) {
    const auto ft = load_yaml(base / "fused" / "floor_transforms.yaml");
    for (const auto & f : ft["floors"]) {
      const auto t = f["t"];
      fused[f["floor"].as<int>()] = {f["theta"].as<double>(),
        {t[0].as<double>(), t[1].as<double>(), t[2].as<double>()}};
    }
  }
  std::vector<StrataFloor> out;
  for (const auto & f : manifest["floors"]) {
    StrataFloor fl;
    fl.id = f["id"].as<int>();
    fl.dir = fs::absolute(base / f["dir"].as<std::string>()).string();
    const auto meta = load_yaml(fs::path(fl.dir) / "metadata.yaml");
    if (const auto it = fused.find(fl.id); it != fused.end()) {
      fl.placed = true;
      fl.theta = it->second.first;
      fl.t = it->second.second;
    } else if (meta["placement"] && meta["placement"].IsMap()) {
      fl.placed = true;
      fl.theta = meta["placement"]["theta"].as<double>();
      const auto t = meta["placement"]["t"];
      fl.t = {t[0].as<double>(), t[1].as<double>(), t[2].as<double>()};
    }
    const fs::path trav = base / "traversability" / fs::path(fl.dir).filename();
    if (fs::exists(trav / "layers.yaml")) {
      const auto ly = load_yaml(trav / "layers.yaml");
      const double res = ly["resolution"].as<double>();
      const double x0 = ly["origin"][0].as<double>(), y0 = ly["origin"][1].as<double>();
      for (const auto & kv : ly["layers"]) {
        fl.layers.emplace_back(
          kv.first.as<std::string>(),
          read_float_tiff((trav / kv.second["file"].as<std::string>()).string(), x0, y0, res));
      }
    }
    if (fs::exists(trav / "costmap.yaml")) {
      fl.costmap = read_trinary_map((trav / "costmap.yaml").string());
    }
    if (fs::exists(fs::path(fl.dir) / "occupancy.yaml")) {
      fl.occupancy = read_trinary_map((fs::path(fl.dir) / "occupancy.yaml").string());
    }
    out.push_back(std::move(fl));
  }
  return out;
}

ImportReport import_strataslam(
  const std::string & root, const ImportOptions & opt, navmap::NavMap & out)
{
  auto say = [&](const std::string & s) {if (opt.log) {opt.log(s);}};
  ImportReport rep;
  auto floors = read_strataslam_floors(root, opt.placement);
  std::vector<StrataFloor> used;
  for (auto & f : floors) {
    if (!opt.floors.empty() &&
      std::find(opt.floors.begin(), opt.floors.end(), f.id) == opt.floors.end())
    {
      continue;
    }
    if (!f.placed) {
      rep.warnings.push_back(
        "floor " + std::to_string(f.id) + " has no placement in the map's frame: left out");
      continue;
    }
    if (!fs::exists(fs::path(f.dir) / "floor_cloud.pcd")) {
      rep.warnings.push_back("floor " + std::to_string(f.id) + " has no floor_cloud.pcd: left out");
      continue;
    }
    used.push_back(std::move(f));
  }
  if (used.empty()) {throw std::runtime_error(root + ": no floor to import");}

  // Each floor's ground, placed in the map's frame, into one cloud for the mesher.
  FloorPoints all;
  for (auto & f : used) {
    auto pts = read_floor_cloud(fs::path(f.dir) / "floor_cloud.pcd");
    const Raster * g = layer_of(f, "ground_height");
    double base = 0.0;
    bool have_base = false;
    if (!f.layers.empty()) {
      const auto ly = load_yaml(
        fs::path(root) / "traversability" / fs::path(f.dir).filename() / "layers.yaml");
      if (ly["base_above_ground"]) {
        base = ly["base_above_ground"].as<double>();
        have_base = true;
      }
    }
    if (have_base) {
      // the keyframes' median height, less how far above the ground the base is
      f.ground = ground_under_keyframes(fs::path(f.dir), {}) - base;
    } else {
      f.ground = ground_under_keyframes(fs::path(f.dir), pts.xyz);
    }
    if (!g) {
      rep.warnings.push_back(
        "floor " + std::to_string(f.id) + ": no traversability layers (run `strataslam "
        "traversability` on the map): its ground is the points within the band of one height, a "
        "ramp is cut and no layers but the floor's and the occupancy grid's are made");
    }
    const double c = std::cos(f.theta), s = std::sin(f.theta);
    std::size_t kept = 0;
    const bool colour = !pts.rgb.empty();
    if (colour && all.rgb.empty() && !all.xyz.empty()) {all.rgb.assign(all.xyz.size(), kNoColour);}
    for (std::size_t k = 0; k + 2 < pts.xyz.size(); k += 3) {
      const double x = pts.xyz[k], y = pts.xyz[k + 1], z = pts.xyz[k + 2];
      if (std::abs(z - ground_at(f, g, x, y)) > opt.band) {continue;}
      all.xyz.insert(
        all.xyz.end(), {static_cast<float>(c * x - s * y + f.t[0]),
          static_cast<float>(s * x + c * y + f.t[1]), static_cast<float>(z + f.t[2])});
      if (colour) {
        all.rgb.insert(all.rgb.end(), pts.rgb.begin() + k, pts.rgb.begin() + k + 3);
      } else if (!all.rgb.empty()) {
        all.rgb.insert(all.rgb.end(), {kNoColour, kNoColour, kNoColour});
      }
      ++kept;
    }
    say(
      "floor " + std::to_string(f.id) + ": " + std::to_string(kept) + " ground points of " +
      std::to_string(pts.xyz.size() / 3));
    rep.ground_points += kept;
    rep.floors.push_back(f.id);
  }
  if (rep.ground_points < 3) {throw std::runtime_error(root + ": no ground points to mesh");}

  static std::atomic<int> serial{0};
  const fs::path tmp = fs::temp_directory_path() /
    ("strataslam_to_navmap_" + std::to_string(::getpid()) + "_" + std::to_string(serial++) +
    ".pcd");
  navmap_ros_interfaces::msg::NavMap msg;
  try {
    write_cloud(tmp.string(), all);
    all = FloorPoints();
    rep.mesh = cloud_to_navmap({tmp.string()}, opt.mesh, msg);
  } catch (...) {
    fs::remove(tmp);
    throw;
  }
  fs::remove(tmp);
  out = navmap_ros::from_msg(msg);

  // Each NavCel's floor: the one whose ground (its layer's at the centroid, else its height) is
  // nearest the centroid's height, within the band (twice the mesher's step); none otherwise.
  const std::size_t n = out.navcels.size();
  std::vector<int> floor_of(n, -1);
  std::vector<std::array<double, 2>> local(n);
  const double reach = std::max<double>(opt.band, 2.0 * opt.mesh.max_dz);
  for (std::size_t cid = 0; cid < n; ++cid) {
    const auto p = out.navcel_centroid(static_cast<navmap::NavCelId>(cid));
    double best = reach;
    for (std::size_t k = 0; k < used.size(); ++k) {
      const auto & f = used[k];
      const double c = std::cos(f.theta), s = std::sin(f.theta);
      const double dx = p.x() - f.t[0], dy = p.y() - f.t[1];
      const double x = c * dx + s * dy, y = -s * dx + c * dy, z = p.z() - f.t[2];
      const double dz = std::abs(z - ground_at(f, layer_of(f, "ground_height"), x, y));
      if (dz <= best) {
        best = dz;
        floor_of[cid] = static_cast<int>(k);
        local[cid] = {x, y};
      }
    }
  }
  rep.navcels.assign(used.size(), 0);
  auto floor_layer = out.add_layer<std::uint8_t>(
    "strataslam_floor", "StrataSLAM floor of the NavCel: its id + 1 (0 none)", "", 0);
  out.set_layer_unknown("strataslam_floor", 0.0);
  for (std::size_t cid = 0; cid < n; ++cid) {
    if (floor_of[cid] < 0) {continue;}
    ++rep.navcels[floor_of[cid]];
    floor_layer->data()[cid] = static_cast<std::uint8_t>(std::min(used[floor_of[cid]].id + 1, 255));
  }
  rep.layers.push_back("strataslam_floor");

  // The traversability layers, the costmap and the occupancy grid of each NavCel's floor.
  std::set<std::string> names;
  std::map<std::string, std::string> units;
  for (const auto & f : used) {
    for (const auto & [name, r] : f.layers) {
      names.insert(name);
    }
  }
  for (const auto & f : used) {
    if (f.layers.empty()) {continue;}
    const auto ly = load_yaml(
      fs::path(root) / "traversability" / fs::path(f.dir).filename() / "layers.yaml");
    for (const auto & kv : ly["layers"]) {
      if (kv.second["unit"]) {
        units[kv.first.as<std::string>()] = kv.second["unit"].as<std::string>();
      }
    }
  }
  for (const auto & name : names) {
    const std::string lname = "strataslam_" + name;
    auto view = out.add_layer<float>(lname, "StrataSLAM traversability: " + name, units[name],
        kNaN);
    out.set_layer_unknown(lname, std::numeric_limits<double>::quiet_NaN());
    for (std::size_t cid = 0; cid < n; ++cid) {
      if (floor_of[cid] < 0) {continue;}
      if (const Raster * r = layer_of(used[floor_of[cid]], name)) {
        view->data()[cid] = r->at(local[cid][0], local[cid][1]);
      }
    }
    rep.layers.push_back(lname);
  }
  auto cost_layer = [&](const std::string & lname, const std::string & what,
    const std::optional<Raster> StrataFloor::* which) {
      bool any = false;
      for (const auto & f : used) {
        any = any || (f.*which).has_value();
      }
      if (!any) {return;}
      auto view = out.add_layer<std::uint8_t>(lname, what, "nav2 cost", navmap::NO_INFORMATION);
      out.set_layer_unknown(lname, navmap::NO_INFORMATION);
      for (std::size_t cid = 0; cid < n; ++cid) {
        if (floor_of[cid] < 0) {continue;}
        const auto & r = used[floor_of[cid]].*which;
        if (r) {view->data()[cid] = cost_of(r->at(local[cid][0], local[cid][1]));}
      }
      rep.layers.push_back(lname);
    };
  cost_layer("strataslam_cost", "StrataSLAM traversability costmap (its robot's limits)",
    &StrataFloor::costmap);
  cost_layer("strataslam_occupancy", "StrataSLAM occupancy grid", &StrataFloor::occupancy);

  // Where the transitions leave and reach the floors (StrataSLAM 1.0.0's at_from, at_to).
  const fs::path tr = fs::path(root) / "transitions.yaml";
  if (fs::exists(tr)) {
    const auto doc = load_yaml(tr);
    std::vector<std::tuple<int, double, double, std::uint8_t>> ends;   // floor index, x, y, code
    // The NavCel of floor index `k` nearest (x, y) of its frame, within twice the radius
    auto nearest = [&](int k, double x, double y) -> std::optional<navmap::NavCelId> {
        std::optional<navmap::NavCelId> best;
        double bd = 4.0 * static_cast<double>(opt.transition_radius) * opt.transition_radius;
        for (std::size_t cid = 0; cid < n; ++cid) {
          if (floor_of[cid] != k) {continue;}
          const double dx = local[cid][0] - x, dy = local[cid][1] - y;
          if (dx * dx + dy * dy < bd) {
            bd = dx * dx + dy * dy;
            best = static_cast<navmap::NavCelId>(cid);
          }
        }
        return best;
      };
    for (const auto & t : doc["transitions"]) {
      const std::string type = t["type"] ? t["type"].as<std::string>() : "unknown";
      const auto code = transition_code(type);
      std::optional<navmap::NavCelId> at[2];
      int side = 0;
      for (const auto & [key, end] : {std::pair{"from", "at_from"}, std::pair{"to", "at_to"}}) {
        const int s = side++;
        if (!t[key] || !t[end] || !t[end].IsSequence()) {continue;}
        const int fid = t[key].as<int>();
        for (std::size_t k = 0; k < used.size(); ++k) {
          if (used[k].id == fid) {
            const double x = t[end][0].as<double>(), y = t[end][1].as<double>();
            ends.emplace_back(static_cast<int>(k), x, y, code);
            at[s] = nearest(static_cast<int>(k), x, y);
          }
        }
      }
      // The transition as a link between the floors' NavCels where it leaves and arrives
      if (at[0] && at[1] && *at[0] != *at[1]) {
        const auto lt = type == "stairs" ? navmap::LinkType::STAIRS :
          type == "ramp" ? navmap::LinkType::RAMP :
          type == "elevator" ? navmap::LinkType::ELEVATOR : navmap::LinkType::GENERIC;
        if (out.add_link(*at[0], *at[1], lt) != navmap::NavMap::kInvalidLink) {++rep.links;}
      }
    }
    auto view = out.add_layer<std::uint8_t>(
      "strataslam_transition",
      "StrataSLAM transition near: 1 stairs, 2 ramp, 3 elevator, 4 aerial, 5 unknown (0 none)",
      "", 0);
    const double r2 = static_cast<double>(opt.transition_radius) * opt.transition_radius;
    for (std::size_t cid = 0; cid < n; ++cid) {
      if (floor_of[cid] < 0) {continue;}
      for (const auto & [k, x, y, code] : ends) {
        const double dx = local[cid][0] - x, dy = local[cid][1] - y;
        if (k == floor_of[cid] && dx * dx + dy * dy <= r2) {view->data()[cid] = code;}
      }
    }
    rep.layers.push_back("strataslam_transition");
  }
  return rep;
}

std::string copy_georeference(
  const std::string & root, Placement which, const std::string & navmap_path)
{
  const fs::path map(root);
  const bool fused = which == Placement::Fused && fs::exists(map / "fused/floor_transforms.yaml");
  // The fusion moves the floors: the georeference made before it is of another placement.
  const fs::path from = fused ? map / "fused/georef.yaml" : map / "georef.yaml";
  if (!fs::exists(from)) {return {};}
  const auto doc = load_yaml(from);
  if (!doc["georeferenced"] || !doc["georeferenced"].as<bool>()) {return {};}
  fs::path to(navmap_path);
  to.replace_extension(".georef.yaml");
  fs::copy_file(from, to, fs::copy_options::overwrite_existing);
  return to.string();
}

}  // namespace navmap_tools
