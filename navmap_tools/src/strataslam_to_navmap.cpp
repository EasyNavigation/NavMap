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

// strataslam_to_navmap: a StrataSLAM map directory -> one NavMap of its floors' ground, placed in
// the map's frame, with StrataSLAM's per-floor layers on its NavCels.

#include <cstdlib>
#include <exception>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "navmap_ros/navmap_io.hpp"
#include "navmap_tools/strataslam_import.hpp"

namespace
{
void usage()
{
  std::cout <<
    "usage: strataslam_to_navmap --map <strataslam_map_dir> --output <map.navmap> [options]\n"
    "\n"
    "The ground of the map's floors (their floor_cloud.pcd, within --band of the ground),\n"
    "placed as StrataSLAM's fusion placed them (fused/floor_transforms.yaml; without it, or with\n"
    "--odometry, each floor's placement), meshed into one NavMap. Its NavCels get the layers\n"
    "strataslam_floor (the floor's id + 1), strataslam_<layer> for each layer `strataslam\n"
    "traversability` wrote (ground_height, step, slope, roughness, clearance, no_ground, driven,\n"
    "transient, observed_free), strataslam_cost (its costmap, as nav2 costs),\n"
    "strataslam_occupancy (the occupancy grid saved with the map) and strataslam_transition\n"
    "(near where a stairs, ramp or elevator leaves or reaches the floor). For the layers, and so\n"
    "that the ground follows the ramps, the map needs its traversability: saved with it when\n"
    "StrataSLAM's profile has output.traversability enabled, or made by running `strataslam\n"
    "traversability <map>` first.\n"
    "\n"
    "A map made with a GNSS receiver is on the Earth: its georef.yaml (the origin's latitude,\n"
    "longitude and height, and the heading of x) is copied beside the NavMap, as\n"
    "<output's name>.georef.yaml.\n"
    "\n"
    "  --resolution m        finest NavCel (default 0.2)\n"
    "  --odometry            the floors where the odometry left them, not the fusion's\n"
    "  --floors 0,2          only these floors\n"
    "  --band m              points this near the ground are the ground (0.3)\n"
    "  --transition-radius m NavCels this near a transition's end are marked (1.0)\n"
    "  --frame-id id         frame of the map (map)\n"
    "  --max-slope-deg d --max-dz m --min-clearance m --max-hole-area m2 --fill-holes m\n"
    "  --min-surface-area m2 --max-surfaces n   as pointcloud_to_navmap\n";
}
}  // namespace

int main(int argc, char * argv[])
{
  navmap_tools::ImportOptions opt;
  opt.mesh.resolution = 0.2f;
  std::string map_dir, output;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {std::cerr << "missing value for " << a << "\n"; std::exit(2);}
        return argv[++i];
      };
    try {
      if (a == "--help" || a == "-h") {
        usage();
        return 0;
      } else if (a == "--map") {
        map_dir = next();
      } else if (a == "--output") {
        output = next();
      } else if (a == "--resolution") {
        opt.mesh.resolution = std::stof(next());
      } else if (a == "--odometry") {
        opt.placement = navmap_tools::Placement::Odometry;
      } else if (a == "--floors") {
        std::stringstream s(next());
        std::string f;
        while (std::getline(s, f, ',')) {opt.floors.push_back(std::stoi(f));}
      } else if (a == "--band") {
        opt.band = std::stof(next());
      } else if (a == "--transition-radius") {
        opt.transition_radius = std::stof(next());
      } else if (a == "--frame-id") {
        opt.mesh.frame_id = next();
      } else if (a == "--max-slope-deg") {
        opt.mesh.max_slope_deg = std::stof(next());
      } else if (a == "--max-dz") {
        opt.mesh.max_dz = std::stof(next());
      } else if (a == "--min-clearance") {
        opt.mesh.min_clearance = std::stof(next());
      } else if (a == "--max-hole-area") {
        opt.mesh.max_hole_area = std::stof(next());
      } else if (a == "--fill-holes") {
        opt.mesh.fill_holes = std::stof(next());
      } else if (a == "--min-surface-area") {
        opt.mesh.min_surface_area = std::stof(next());
      } else if (a == "--max-surfaces") {
        opt.mesh.max_surfaces = std::stoi(next());
      } else {
        std::cerr << "unknown argument: " << a << " (see --help)\n";
        return 2;
      }
    } catch (const std::exception &) {
      std::cerr << "bad value for " << a << "\n";
      return 2;
    }
  }
  if (map_dir.empty() || output.empty()) {
    usage();
    return 2;
  }
  opt.log = [](const std::string & s) {std::cerr << s << "\n";};
  try {
    navmap::NavMap nm;
    const auto rep = navmap_tools::import_strataslam(map_dir, opt, nm);
    std::error_code ec;
    if (!navmap_ros::io::save_to_file(nm, output, {}, &ec)) {
      std::cerr << "strataslam_to_navmap: cannot save " << output << ": " << ec.message() << "\n";
      return 1;
    }
    const auto georef = navmap_tools::copy_georeference(map_dir, opt.placement, output);
    std::cout << output << ": " << rep.mesh.vertices << " vertices, " << rep.mesh.triangles <<
      " NavCels at " << opt.mesh.resolution << " m from " << rep.ground_points <<
      " ground points, " << rep.links << " transition link(s)\n";
    for (std::size_t k = 0; k < rep.floors.size(); ++k) {
      std::cout << "  floor " << rep.floors[k] << ": " << rep.navcels[k] << " NavCels\n";
    }
    std::cout << "  layers:";
    for (const auto & l : rep.layers) {
      std::cout << " " << l;
    }
    std::cout << "\n";
    if (!georef.empty()) {std::cout << "  on the Earth: " << georef << "\n";}
    for (const auto & w : rep.mesh.warnings) {
      std::cerr << "warning: " << w << "\n";
    }
    for (const auto & w : rep.warnings) {
      std::cerr << "warning: " << w << "\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "strataslam_to_navmap: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
