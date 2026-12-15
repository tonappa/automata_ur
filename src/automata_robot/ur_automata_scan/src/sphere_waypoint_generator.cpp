#include "ur_automata_scan/sphere_waypoint_generator.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <yaml-cpp/yaml.h>

// Pose at `position` with the Y axis (camera optical axis) toward `center`.
static geometry_msgs::msg::Pose make_look_at_pose(
  const Eigen::Vector3d & position, const Eigen::Vector3d & center)
{
  Eigen::Vector3d y_dir = (center - position).normalized();

  // Reference for the other axes: world Z, or X at the poles.
  Eigen::Vector3d ref = Eigen::Vector3d::UnitZ();
  if (y_dir.cross(ref).norm() < 1e-6) {
    ref = Eigen::Vector3d::UnitX();
  }

  Eigen::Vector3d x_dir = (y_dir.cross(ref)).normalized();
  Eigen::Vector3d z_dir = x_dir.cross(y_dir);

  Eigen::Matrix3d rot;
  rot.col(0) = x_dir;
  rot.col(1) = y_dir;
  rot.col(2) = z_dir;

  Eigen::Quaterniond q(rot);

  geometry_msgs::msg::Pose pose;
  pose.position.x = position.x();
  pose.position.y = position.y();
  pose.position.z = position.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

bool load_waypoints_file(const std::string & path, const Eigen::Vector3d & center, double radius,
                         std::vector<geometry_msgs::msg::Pose> & upper,
                         std::vector<geometry_msgs::msg::Pose> & lower,
                         std::string & error)
{
  upper.clear();
  lower.clear();
  std::vector<Eigen::Vector3d> directions;
  try {
    YAML::Node root = YAML::LoadFile(path);
    if (!root["points"] || !root["points"].IsSequence() || root["points"].size() == 0) {
      error = "waypoints file " + path + ": no 'points' list";
      return false;
    }
    for (const YAML::Node & p : root["points"]) {
      if (!p.IsSequence() || p.size() != 3) {
        error = "waypoints file " + path + ": every point needs 3 values";
        return false;
      }
      directions.push_back(Eigen::Vector3d(p[0].as<double>(), p[1].as<double>(), p[2].as<double>()));
    }
  } catch (const YAML::Exception & e) {
    error = "waypoints file " + path + ": " + e.what();
    return false;
  }

  for (Eigen::Vector3d dir : directions) {
    if (dir.norm() < 1e-6) {
      error = "waypoints file " + path + ": zero direction";
      return false;
    }
    dir.normalize();
    geometry_msgs::msg::Pose pose = make_look_at_pose(center + radius * dir, center);
    if (dir.z() >= 0.0) {
      upper.push_back(pose);
    } else {
      lower.push_back(pose);
    }
  }
  return true;
}

void order_by_sectors(const std::vector<geometry_msgs::msg::Pose> & pts,
                      const Eigen::Vector3d & center, double phi_front,
                      int num_sectors, bool upper,
                      std::vector<geometry_msgs::msg::Pose> & out,
                      std::vector<SectorBlock> & blocks)
{
  const double sector_width = 2.0 * M_PI / num_sectors;

  // Per point: sector, angle from the pole (= ring), azimuth from sector 0 start.
  std::vector<int> sector(pts.size());
  std::vector<double> pole_dist(pts.size());
  std::vector<double> rel_phi(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    Eigen::Vector3d v(pts[i].position.x - center.x(),
                      pts[i].position.y - center.y(),
                      pts[i].position.z - center.z());
    pole_dist[i] = std::acos(std::min(1.0, std::abs(v.z()) / v.norm()));
    double phi = std::atan2(v.y(), v.x()) - phi_front + sector_width / 2.0;
    while (phi < 0.0) phi += 2.0 * M_PI;
    while (phi >= 2.0 * M_PI) phi -= 2.0 * M_PI;
    rel_phi[i] = phi;
    sector[i] = std::min(num_sectors - 1, static_cast<int>(phi / sector_width));
    if (pole_dist[i] < 1e-6) sector[i] = 0;   // the pole has no azimuth: first sector
  }

  // Distinct rings, sorted from the pole toward the equator.
  std::vector<double> rings;
  for (double d : pole_dist) {
    bool found = false;
    for (double r : rings) {
      if (std::abs(r - d) < 1e-4) found = true;
    }
    if (!found) rings.push_back(d);
  }
  std::sort(rings.begin(), rings.end());

  for (int s = 0; s < num_sectors; ++s) {
    SectorBlock block;
    block.first_wp = out.size();
    block.sector = s;
    block.upper = upper;
    int count = 0;
    bool forward = true;   // walking direction along the current ring

    for (size_t k = 0; k < rings.size(); ++k) {
      size_t ring_idx = (s % 2 == 0) ? k : rings.size() - 1 - k;
      std::vector<size_t> ring_pts;
      for (size_t i = 0; i < pts.size(); ++i) {
        if (sector[i] == s && std::abs(pole_dist[i] - rings[ring_idx]) < 1e-4) {
          ring_pts.push_back(i);
        }
      }
      if (ring_pts.empty()) continue;
      std::sort(ring_pts.begin(), ring_pts.end(), [&](size_t a, size_t b) {
        return forward ? rel_phi[a] < rel_phi[b] : rel_phi[a] > rel_phi[b];
      });
      for (size_t i : ring_pts) {
        out.push_back(pts[i]);
        ++count;
      }
      forward = !forward;
    }
    if (count > 0) blocks.push_back(block);   // empty sector: no block
  }
}
