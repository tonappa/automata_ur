#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>

#include "ur_automata_scan/sphere_waypoint_generator.hpp"

static const Eigen::Vector3d CENTER(0.133, 0.375, 0.455);
static const double RADIUS = 0.30;

// Test input: one hemisphere as the pole plus 4 rings (15 points at the
// equator, fewer near the pole, even rings shifted by half a step).
static std::vector<geometry_msgs::msg::Pose> ring_points(bool upper)
{
  const int num_rings = 4;
  const int points_per_ring = 15;
  const double exclusion_deg = upper ? 15.0 : 20.0;   // band left free at the equator
  const double pole_theta = upper ? 0.0 : M_PI;
  const double sign = upper ? 1.0 : -1.0;
  const double d_theta = sign * (M_PI / 2.0 - exclusion_deg * M_PI / 180.0) / num_rings;

  std::vector<geometry_msgs::msg::Pose> poses;
  // theta = polar angle (0 = north pole), phi = azimuth.
  auto add_point = [&](double theta, double phi) {
    geometry_msgs::msg::Pose p;
    p.position.x = CENTER.x() + RADIUS * std::sin(theta) * std::cos(phi);
    p.position.y = CENTER.y() + RADIUS * std::sin(theta) * std::sin(phi);
    p.position.z = CENTER.z() + RADIUS * std::cos(theta);
    poses.push_back(p);
  };

  add_point(pole_theta, 0.0);
  for (int ring = 1; ring <= num_rings; ++ring) {
    const double theta = pole_theta + ring * d_theta;
    const bool even = (ring % 2 == 0);
    const int n_points = std::max(1, static_cast<int>(std::round(points_per_ring * std::sin(theta))));
    const double offset = even ? M_PI / n_points : 0.0;
    for (int pt = 0; pt < n_points; ++pt) {
      const int actual_pt = even ? (n_points - 1 - pt) : pt;   // even rings walked backward
      add_point(theta, actual_pt * 2.0 * M_PI / n_points + offset);
    }
  }
  return poses;
}

static Eigen::Vector3d pos(const geometry_msgs::msg::Pose & p)
{
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}

// Every waypoint once, 4 sectors per hemisphere, no jumps inside a sector.
TEST(Sectors, KeepsAllPointsAndGroupsThemBySector)
{
  std::vector<geometry_msgs::msg::Pose> up = ring_points(true);
  std::vector<geometry_msgs::msg::Pose> lo = ring_points(false);

  const double phi_front = std::atan2(-CENTER.y(), -CENTER.x());
  std::vector<geometry_msgs::msg::Pose> out;
  std::vector<SectorBlock> blocks;
  order_by_sectors(up, CENTER, phi_front, 4, true, out, blocks);
  order_by_sectors(lo, CENTER, phi_front, 4, false, out, blocks);

  ASSERT_EQ(out.size(), up.size() + lo.size());
  std::vector<geometry_msgs::msg::Pose> all = up;
  all.insert(all.end(), lo.begin(), lo.end());
  for (const auto & p : all) {
    int found = 0;
    for (const auto & q : out) {
      if ((pos(p) - pos(q)).norm() < 1e-9) ++found;
    }
    EXPECT_EQ(found, 1);
  }

  ASSERT_EQ(blocks.size(), 8u);
  EXPECT_EQ(blocks[0].first_wp, 0u);
  EXPECT_EQ(blocks[4].first_wp, up.size());
  for (size_t b = 0; b < blocks.size(); ++b) {
    EXPECT_EQ(blocks[b].upper, b < 4);
    EXPECT_EQ(blocks[b].sector, static_cast<int>(b % 4));
    size_t end = (b + 1 < blocks.size()) ? blocks[b + 1].first_wp : out.size();
    for (size_t i = blocks[b].first_wp + 1; i < end; ++i) {
      EXPECT_LT((pos(out[i]) - pos(out[i - 1])).norm(), 0.6 * RADIUS);
    }
  }
}

// Sector 0 faces the robot (within +-45 degrees of center -> base).
TEST(Sectors, FirstSectorFacesTheRobot)
{
  std::vector<geometry_msgs::msg::Pose> up = ring_points(true);

  const double phi_front = std::atan2(-CENTER.y(), -CENTER.x());
  std::vector<geometry_msgs::msg::Pose> out;
  std::vector<SectorBlock> blocks;
  order_by_sectors(up, CENTER, phi_front, 4, true, out, blocks);

  ASSERT_GE(blocks.size(), 2u);
  Eigen::Vector3d to_base = -CENTER;
  to_base.z() = 0.0;
  to_base.normalize();
  for (size_t i = blocks[0].first_wp; i < blocks[1].first_wp; ++i) {
    Eigen::Vector3d v = pos(out[i]) - CENTER;
    v.z() = 0.0;
    if (v.norm() < 1e-6) continue;   // the pole
    EXPECT_GE(v.normalized().dot(to_base), std::cos(M_PI / 4.0) - 1e-9);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

// Waypoints file: scaled onto the sphere, split by z, camera Y axis at the center.
TEST(WaypointsFile, LoadsDirectionsOntoTheSphere)
{
  const std::string path = testing::TempDir() + "waypoints_test.yaml";
  {
    std::ofstream f(path);
    f << "points:\n  - [0, 0, 1]\n  - [1, 0, 0]\n  - [0, 2, -2]\n";
  }
  const Eigen::Vector3d center(0.133, 0.375, 0.455);
  std::vector<geometry_msgs::msg::Pose> up, lo;
  std::string error;
  ASSERT_TRUE(load_waypoints_file(path, center, 0.25, up, lo, error)) << error;
  ASSERT_EQ(up.size(), 2u);   // pole and equator
  ASSERT_EQ(lo.size(), 1u);

  std::vector<geometry_msgs::msg::Pose> all = up;
  all.insert(all.end(), lo.begin(), lo.end());
  for (const auto & p : all) {
    EXPECT_NEAR((pos(p) - center).norm(), 0.25, 1e-9);
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    Eigen::Vector3d y_axis = q * Eigen::Vector3d::UnitY();
    EXPECT_NEAR(y_axis.dot((center - pos(p)).normalized()), 1.0, 1e-9);
  }

  EXPECT_FALSE(load_waypoints_file(path + ".missing", center, 0.25, up, lo, error));
}
