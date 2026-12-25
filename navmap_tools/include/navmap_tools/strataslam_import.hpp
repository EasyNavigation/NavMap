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

#ifndef NAVMAP_TOOLS__STRATASLAM_IMPORT_HPP_
#define NAVMAP_TOOLS__STRATASLAM_IMPORT_HPP_

// A StrataSLAM map (its open format: docs/data_format.md of StrataSLAM, format_version 1) as a
// NavMap: the ground of its floors, placed in one frame, meshed, with what StrataSLAM measured of
// each floor's ground as per-NavCel layers. StrataSLAM does not depend on NavMap nor NavMap on
// StrataSLAM: this reads its files.

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "navmap_core/NavMap.hpp"
#include "navmap_tools/cloud_to_navmap.hpp"

namespace navmap_tools
{

/// A single-band raster in a floor's frame: row 0 at the lowest y, NaN unknown.
struct Raster
{
  double x0{0.0}, y0{0.0};   ///< the lower-left corner of cell (0, 0)
  double resolution{0.0};
  std::size_t rows{0}, cols{0};
  std::vector<float> values;
  /// The value of the cell holding (x, y); NaN off the raster.
  float at(double x, double y) const;
};

/// A float32 TIFF as StrataSLAM's `strataslam traversability` writes them (uncompressed, one strip,
/// one band, row 0 at the top), placed by `x0`, `y0`, `resolution`. Throws std::runtime_error on
/// any other TIFF.
Raster read_float_tiff(const std::string & path, double x0, double y0, double resolution);

/// A nav2 map_server trinary PGM (0 occupied, 254 free, 205 unknown, as StrataSLAM writes its
/// occupancy grids and costmaps) and its YAML, as a raster of those values (NaN where 205).
Raster read_trinary_map(const std::string & yaml_path);

/// A floor of the map, as the import uses it.
struct StrataFloor
{
  int id{0};
  std::string dir;                 ///< absolute
  bool placed{false};              ///< has a placement in the map's frame
  double theta{0.0};               ///< yaw about gravity of the placement (rad)
  std::array<double, 3> t{0, 0, 0};  ///< and its translation: map = Rz(theta) floor + t
  double ground{0.0};              ///< the floor's ground height in its frame (m)
  /// Its traversability layers (`strataslam traversability`), by name; empty when not made.
  std::vector<std::pair<std::string, Raster>> layers;
  std::optional<Raster> costmap;   ///< traversability/<floor>/costmap.pgm, if made
  std::optional<Raster> occupancy;   ///< <floor>/occupancy.pgm, if saved
};

/// Which placement of the floors: StrataSLAM's fusion (`fused/floor_transforms.yaml`), else
/// where the odometry left them (each floor's `placement`).
enum class Placement { Fused, Odometry };

/// The floors of the StrataSLAM map at `root` (manifest.yaml), placed as `which` asks (fused falls
/// back on the odometry's when the map was not fused). Throws std::runtime_error on a directory
/// that is not a StrataSLAM map of format 1.
std::vector<StrataFloor> read_strataslam_floors(const std::string & root, Placement which);

struct ImportOptions
{
  Options mesh;                ///< the mesher's (resolution, slope, clearance, holes...)
  Placement placement{Placement::Fused};
  /// Points of a floor within this of its ground (the traversability layer's `ground_height`
  /// at the point, else the floor's ground height) are its ground and meshed; the rest (walls,
  /// tables, ceilings) not.
  float band{0.3f};
  /// NavCels within this (m, in plan) of where a transition leaves or reaches a floor are marked
  /// in the `strataslam_transition` layer.
  float transition_radius{1.0f};
  std::vector<int> floors;     ///< only these (empty: all placed)
  std::function<void(const std::string &)> log;
};

struct ImportReport
{
  Report mesh;
  std::vector<int> floors;             ///< the floors meshed
  std::vector<std::size_t> navcels;    ///< NavCels of each of them
  std::vector<std::string> layers;     ///< the layers written
  std::size_t ground_points{0};
  std::size_t links{0};                ///< transitions made SurfaceLinks
  std::vector<std::string> warnings;
};

/// The NavMap of the StrataSLAM map at `root`: its floors' ground meshed in the map's frame
/// (`opt.placement`), with the per-NavCel layers `strataslam_floor` (U8: the floor's id + 1, 0
/// none), `strataslam_<layer>` (F32) for each traversability layer, `strataslam_cost` (U8, nav2's
/// costs from the costmap), `strataslam_occupancy` (U8, the same from the occupancy grid) and
/// `strataslam_transition` (U8: 1 stairs, 2 ramp, 3 elevator, 4 aerial, 5 unknown; 0 none).
/// Each NavCel takes the values of its floor's cell under its centroid. Each transition placed on
/// both its floors' plans is a SurfaceLink (stairs, ramp, elevator; generic for the rest) between
/// the NavCels nearest where it leaves and where it arrives.
ImportReport import_strataslam(
  const std::string & root, const ImportOptions & opt, navmap::NavMap & out);

/// Copies where the map is on the Earth (StrataSLAM's `georef.yaml`: the latitude, longitude and
/// height of the frame's origin and the heading of its x axis) beside the NavMap at `navmap_path`,
/// as `<its name>.georef.yaml`: the one that goes with the placement `which`. Returns the copy's
/// path; empty when the map has none for that placement or its receiver did not place it.
std::string copy_georeference(
  const std::string & root, Placement which, const std::string & navmap_path);

}  // namespace navmap_tools

#endif  // NAVMAP_TOOLS__STRATASLAM_IMPORT_HPP_
