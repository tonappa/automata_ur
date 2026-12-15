#pragma once

#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>

#define HEMISPHERE_UPPER 0
#define HEMISPHERE_LOWER 1
#define HEMISPHERE_FULL  2

struct ScanConfig {
  Eigen::Vector3d center;
  double radius;                // m
  int hemisphere;               // HEMISPHERE_*
};

// Scan poses from a YAML file of unit directions from the center
// (points: [[x, y, z], ...], written by scripts/relaxed_blue_noise.py). At
// every pose the end-effector Y axis points at the center.
// z >= 0 goes to `upper`, z < 0 to `lower`. False with `error` on a bad file.
bool load_waypoints_file(const std::string & path, const Eigen::Vector3d & center, double radius,
                         std::vector<geometry_msgs::msg::Pose> & upper,
                         std::vector<geometry_msgs::msg::Pose> & lower,
                         std::string & error);

// An azimuth slice of one hemisphere (see docs/scan.md, sectors).
struct SectorBlock {
  size_t first_wp = 0;        // first waypoint of the sector, in visit order
  int sector = 0;             // 0 = front (robot side), then counterclockwise from above
  bool upper = true;
};

// Reorders ONE hemisphere by sectors and appends to `out`. phi_front (rad) =
// azimuth of center -> robot base, the middle of sector 0. Rings go pole to
// equator (reversed in odd sectors) in serpentine order.
void order_by_sectors(const std::vector<geometry_msgs::msg::Pose> & pts,
                      const Eigen::Vector3d & center, double phi_front,
                      int num_sectors, bool upper,
                      std::vector<geometry_msgs::msg::Pose> & out,
                      std::vector<SectorBlock> & blocks);
