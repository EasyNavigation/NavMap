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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "navmap_core/Costs.hpp"
#include "navmap_tools/strataslam_import.hpp"

namespace fs = std::filesystem;

namespace
{
// A StrataSLAM map as its format (docs/data_format.md of StrataSLAM, version 1) writes it, made
// here so that the test needs nothing of StrataSLAM.

void text(const fs::path & p, const std::string & s)
{
  fs::create_directories(p.parent_path());
  std::ofstream(p) << s;
}

// x y z rgb (U4) and the fields this import does not read (intensity, keyframe, seen, range)
void floor_cloud(const fs::path & p, const std::vector<std::array<float, 3>> & pts)
{
  std::ofstream f(p, std::ios::binary);
  f << "VERSION 0.7\nFIELDS x y z rgb intensity keyframe seen range\nSIZE 4 4 4 4 4 4 2 4\n"
    "TYPE F F F U F U U F\nCOUNT 1 1 1 1 1 1 1 1\nWIDTH " << pts.size() <<
    "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << pts.size() << "\nDATA binary\n";
  for (const auto & q : pts) {
    const std::uint32_t rgb = 0x00ff8000, kf = 3;
    const std::uint16_t seen = 2;
    const float intensity = 7.0f, range = 2.0f;
    f.write(reinterpret_cast<const char *>(q.data()), 12);
    f.write(reinterpret_cast<const char *>(&rgb), 4);
    f.write(reinterpret_cast<const char *>(&intensity), 4);
    f.write(reinterpret_cast<const char *>(&kf), 4);
    f.write(reinterpret_cast<const char *>(&seen), 2);
    f.write(reinterpret_cast<const char *>(&range), 4);
  }
}

// As strataslam_tools.traversability.write_tiff: one strip, float32, the top row first
void tiff(
  const fs::path & p, std::size_t rows, std::size_t cols, const std::function<float(
    std::size_t, std::size_t)> & value)
{
  std::vector<float> img(rows * cols);
  for (std::size_t r = 0; r < rows; ++r) {
    for (std::size_t c = 0; c < cols; ++c) {
      img[(rows - 1 - r) * cols + c] = value(r, c);
    }
  }
  struct Tag {std::uint16_t id, type; std::uint32_t count, value;};
  const std::uint32_t data_at = 8 + 2 + 12 * 10 + 4;
  const Tag tags[] = {{256, 4, 1, static_cast<std::uint32_t>(cols)},
    {257, 4, 1, static_cast<std::uint32_t>(rows)}, {258, 3, 1, 32}, {259, 3, 1, 1},
    {262, 3, 1, 1}, {273, 4, 1, data_at}, {277, 3, 1, 1},
    {278, 4, 1, static_cast<std::uint32_t>(rows)},
    {279, 4, 1, static_cast<std::uint32_t>(4 * rows * cols)}, {339, 3, 1, 3}};
  std::ofstream f(p, std::ios::binary);
  const std::uint32_t ifd = 8;
  const std::uint16_t n = 10;
  f.write("II*\0", 4);
  f.write(reinterpret_cast<const char *>(&ifd), 4);
  f.write(reinterpret_cast<const char *>(&n), 2);
  for (const auto & t : tags) {
    f.write(reinterpret_cast<const char *>(&t.id), 2);
    f.write(reinterpret_cast<const char *>(&t.type), 2);
    f.write(reinterpret_cast<const char *>(&t.count), 4);
    f.write(reinterpret_cast<const char *>(&t.value), 4);
  }
  const std::uint32_t next = 0;
  f.write(reinterpret_cast<const char *>(&next), 4);
  f.write(reinterpret_cast<const char *>(img.data()), static_cast<std::streamsize>(4 * img.size()));
}

// Two floors of 10 x 10 m, the ground at z = 0 of each floor's frame with a wall and a ceiling
// (not ground); floor 1 placed turned 90 deg, 20 m along x and 3 m up. Floor 0 has
// traversability layers (its slope is the cell's x, for the test) and a costmap with a lethal
// square; floor 1 has neither. A stairs from floor 0 at (1, 1) to floor 1 at (2, 2).
fs::path make_map(const std::string & name, bool fused = false)
{
  const fs::path root = fs::temp_directory_path() / ("navmap_strataslam_" + name);
  fs::remove_all(root);
  text(
    root / "manifest.yaml",
    "strataslam_version: 1.0.0\nformat_version: 1\nfloors:\n"
    "  - {id: 0, dir: floor_000, keyframes: 2}\n  - {id: 1, dir: floor_001, keyframes: 2}\n");
  text(
    root / "transitions.yaml",
    "transitions:\n  - type: stairs\n    from: 0\n    to: 1\n    kf_before: 1\n    kf_after: 2\n"
    "    at_from: [1, 1, 0.3]\n    at_to: [2, 2, 0.3]\n");
  for (int k = 0; k < 2; ++k) {
    const fs::path d = root / ("floor_00" + std::to_string(k));
    text(
      d / "metadata.yaml", k == 0 ? "floor_id: 0\nplacement: {theta: 0, t: [0, 0, 0]}\n" :
      "floor_id: 1\nplacement:\n  theta: 1.5707963267948966\n  t: [20, 0, 3]\n");
    text(
      d / "keyframes.csv",
      "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + std::to_string(2 * k) + ",1,0,2,5,0.3,0,0,0,1\n" +
      std::to_string(2 * k + 1) + ",2,0,8,5,0.3,0,0,0,1\n");
    std::vector<std::array<float, 3>> pts;
    for (float x = 0.025f; x < 10.0f; x += 0.05f) {
      for (float y = 0.025f; y < 10.0f; y += 0.05f) {
        pts.push_back({x, y, 0.0f});
        if (std::fmod(x, 0.5f) < 0.05f && std::fmod(y, 0.5f) < 0.05f) {pts.push_back({x, y, 2.5f});}
      }
      for (float z = 0.1f; z < 2.5f; z += 0.05f) {
        pts.push_back({x, 10.0f, z});
      }
    }
    floor_cloud(d / "floor_cloud.pcd", pts);
  }
  const fs::path t = root / "traversability" / "floor_000";
  fs::create_directories(t);
  const std::size_t n = 100;   // cells of 0.1 m from (0, 0)
  text(
    t / "layers.yaml",
    "resolution: 0.1\norigin: [0.0, 0.0, 0.0]\nrows: 100\ncols: 100\nbase_above_ground: 0.3\n"
    "layers:\n  ground_height: {file: ground_height.tif, unit: m}\n"
    "  slope: {file: slope.tif, unit: deg}\n");
  tiff(t / "ground_height.tif", n, n, [](std::size_t, std::size_t) {return 0.0f;});
  tiff(t / "slope.tif", n, n, [](std::size_t, std::size_t c) {return 0.1f * c + 0.05f;});
  // costmap: free, but lethal over x, y in [6, 8)
  std::string pgm = "P5\n# StrataSLAM traversability costmap\n100 100\n255\n";
  for (std::size_t r = 0; r < n; ++r) {   // the top row first: y = 9.95 down to 0.05
    for (std::size_t c = 0; c < n; ++c) {
      const std::size_t row = n - 1 - r;
      pgm += static_cast<char>(row >= 60 && row < 80 && c >= 60 && c < 80 ? 0 : 254);
    }
  }
  text(t / "costmap.pgm", pgm);
  text(
    t / "costmap.yaml",
    "image: costmap.pgm\nmode: trinary\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n");
  if (fused) {
    text(
      root / "fused" / "floor_transforms.yaml",
      "formulation: lie4\nfloors:\n  - floor: 0\n    theta: 0\n    t: [0, 0, 0]\n"
      "  - floor: 1\n    theta: 1.5707963267948966\n    t: [30, 0, 3]\n");
  }
  return root;
}

navmap_tools::ImportOptions options()
{
  navmap_tools::ImportOptions o;
  o.mesh.resolution = 0.5f;
  return o;
}

// The NavCel nearest (x, y, z), its distance
navmap::NavCelId nearest(const navmap::NavMap & nm, float x, float y, float z, float * d = nullptr)
{
  navmap::NavCelId best = 0;
  float bd = 1e30f;
  for (std::size_t c = 0; c < nm.navcels.size(); ++c) {
    const auto p = nm.navcel_centroid(static_cast<navmap::NavCelId>(c));
    const float dd = std::hypot(p.x() - x, p.y() - y, p.z() - z);
    if (dd < bd) {bd = dd; best = static_cast<navmap::NavCelId>(c);}
  }
  if (d) {*d = bd;}
  return best;
}

template<typename T>
T value(const navmap::NavMap & nm, const std::string & layer, navmap::NavCelId c)
{
  return nm.layer_get<T>(layer, c);
}
}  // namespace

TEST(StrataslamImport, TheFloorsGroundIsPlacedMeshedAndTagged)
{
  const auto root = make_map("tagged");
  navmap::NavMap nm;
  const auto rep = navmap_tools::import_strataslam(root.string(), options(), nm);
  ASSERT_EQ(rep.floors, (std::vector<int>{0, 1}));
  ASSERT_GT(rep.navcels[0], 100u);
  ASSERT_GT(rep.navcels[1], 100u);
  // Only the ground (and the foot of the wall, within the band): no NavCel at the ceilings'
  // heights (2.5 m above each floor), nor up the wall
  for (std::size_t c = 0; c < nm.navcels.size(); ++c) {
    const auto p = nm.navcel_centroid(static_cast<navmap::NavCelId>(c));
    EXPECT_TRUE(std::abs(p.z()) < 0.3f || std::abs(p.z() - 3.0f) < 0.3f) << p.transpose();
  }
  float d = 0;
  // Floor 0 where it is; floor 1 turned 90 deg: its (5, 5) is at (20 - 5, 5, 3)
  const auto a = nearest(nm, 5.0f, 5.0f, 0.0f, &d);
  EXPECT_LT(d, 0.3f);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_floor", a), 1);
  const auto b = nearest(nm, 15.0f, 5.0f, 3.0f, &d);
  EXPECT_LT(d, 0.3f);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_floor", b), 2);
  // Floor 0's layers under each NavCel's centroid; floor 1 has none
  const auto pa = nm.navcel_centroid(a);
  EXPECT_NEAR(value<float>(nm, "strataslam_slope", a), std::floor(pa.x() / 0.1f) * 0.1f + 0.05f,
    1e-4);
  EXPECT_TRUE(std::isnan(value<float>(nm, "strataslam_slope", b)));
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_cost", a), navmap::FREE_SPACE);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_cost", nearest(nm, 7.0f, 7.0f, 0.0f)),
    navmap::LETHAL_OBSTACLE);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_cost", b), navmap::NO_INFORMATION);
  // The stairs: near (1, 1) of floor 0 and (2, 2) of floor 1 (at (18, 2, 3)), not elsewhere
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_transition", nearest(nm, 1.0f, 1.0f, 0.0f)), 1);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_transition", nearest(nm, 18.0f, 2.0f, 3.0f)), 1);
  EXPECT_EQ(value<std::uint8_t>(nm, "strataslam_transition", a), 0);
  // and a link of stairs from there to there
  ASSERT_EQ(rep.links, 1u);
  ASSERT_EQ(nm.links().size(), 1u);
  const auto & l = nm.links()[0];
  EXPECT_EQ(l.type, navmap::LinkType::STAIRS);
  EXPECT_LT((nm.navcel_centroid(l.from) - Eigen::Vector3f(1.0f, 1.0f, 0.0f)).norm(), 0.5f);
  EXPECT_LT((nm.navcel_centroid(l.to) - Eigen::Vector3f(18.0f, 2.0f, 3.0f)).norm(), 0.5f);
  EXPECT_FALSE(nm.has_layer("strataslam_occupancy"));   // none saved with this map
  fs::remove_all(root);
}

TEST(StrataslamImport, TheFusionPlacesTheFloorsUnlessTheOdometryIsAskedFor)
{
  const auto root = make_map("fused", true);
  navmap::NavMap fused, odometry;
  navmap_tools::import_strataslam(root.string(), options(), fused);
  float d = 0;
  nearest(fused, 25.0f, 5.0f, 3.0f, &d);   // 30 - 5
  EXPECT_LT(d, 0.3f);
  auto o = options();
  o.placement = navmap_tools::Placement::Odometry;
  navmap_tools::import_strataslam(root.string(), o, odometry);
  nearest(odometry, 15.0f, 5.0f, 3.0f, &d);
  EXPECT_LT(d, 0.3f);
  o.floors = {1};
  navmap::NavMap one;
  const auto rep = navmap_tools::import_strataslam(root.string(), o, one);
  EXPECT_EQ(rep.floors, (std::vector<int>{1}));
  fs::remove_all(root);
}

TEST(StrataslamImport, AFloorNotPlacedIsLeftOutAndSaid)
{
  const auto root = make_map("unplaced");
  text(root / "floor_001" / "metadata.yaml", "floor_id: 1\nplacement: null\n");
  navmap::NavMap nm;
  const auto rep = navmap_tools::import_strataslam(root.string(), options(), nm);
  EXPECT_EQ(rep.floors, (std::vector<int>{0}));
  ASSERT_EQ(rep.warnings.size(), 1u);
  EXPECT_NE(rep.warnings[0].find("floor 1 has no placement"), std::string::npos);
  fs::remove_all(root);
}

TEST(StrataslamImport, WhatIsNotAStrataslamMapIsRefused)
{
  const auto root = make_map("refused");
  text(root / "manifest.yaml", "format_version: 2\nfloors: []\n");
  navmap::NavMap nm;
  EXPECT_THROW(navmap_tools::import_strataslam(root.string(), options(), nm), std::runtime_error);
  fs::remove(root / "manifest.yaml");
  EXPECT_THROW(navmap_tools::import_strataslam(root.string(), options(), nm), std::runtime_error);
  fs::remove_all(root);
}

TEST(StrataslamImport, RastersReadAsStrataslamWritesThem)
{
  const auto root = make_map("rasters");
  const auto t = root / "traversability" / "floor_000";
  const auto r = navmap_tools::read_float_tiff((t / "slope.tif").string(), -1.0, 2.0, 0.1);
  EXPECT_EQ(r.rows, 100u);
  EXPECT_EQ(r.cols, 100u);
  EXPECT_FLOAT_EQ(r.at(-1.0 + 0.35, 2.05), 0.35f);   // column 3
  EXPECT_TRUE(std::isnan(r.at(-1.5, 2.05)));
  const auto c = navmap_tools::read_trinary_map((t / "costmap.yaml").string());
  EXPECT_FLOAT_EQ(c.at(7.0, 7.0), 0.0f);
  EXPECT_FLOAT_EQ(c.at(7.0, 5.0), 254.0f);
  text(t / "bad.tif", "MM\0*garbage");
  EXPECT_THROW(navmap_tools::read_float_tiff((t / "bad.tif").string(), 0, 0, 0.1),
    std::runtime_error);
  fs::remove_all(root);
}

TEST(StrataslamImport, WhereTheMapIsOnTheEarthGoesWithTheNavMap)
{
  const auto read = [](const std::string & p) {
      std::ifstream f(p);
      return std::string(std::istreambuf_iterator<char>(f), {});
    };
  const std::string raw = "georeferenced: true\nheading_deg: 1.0\n";
  const std::string moved = "georeferenced: true\nheading_deg: 2.0\n";
  const fs::path root = make_map("georef", true);
  const std::string out = (root / "building.navmap").string();
  using navmap_tools::Placement;
  // No receiver: nothing to copy.
  EXPECT_EQ(navmap_tools::copy_georeference(root.string(), Placement::Odometry, out), "");
  text(root / "georef.yaml", raw);
  // The floors as fused, but the georeference is of before: not theirs.
  EXPECT_EQ(navmap_tools::copy_georeference(root.string(), Placement::Fused, out), "");
  const std::string copy = (root / "building.georef.yaml").string();
  EXPECT_FALSE(fs::exists(copy));
  EXPECT_EQ(navmap_tools::copy_georeference(root.string(), Placement::Odometry, out), copy);
  EXPECT_EQ(read(copy), raw);
  text(root / "fused" / "georef.yaml", moved);
  EXPECT_EQ(navmap_tools::copy_georeference(root.string(), Placement::Fused, out), copy);
  EXPECT_EQ(read(copy), moved);
  // Fixes that did not place the map.
  text(root / "georef.yaml", "georeferenced: false\nreason: too few fixes\n");
  fs::remove(copy);
  EXPECT_EQ(navmap_tools::copy_georeference(root.string(), Placement::Odometry, out), "");
  EXPECT_FALSE(fs::exists(copy));
}
