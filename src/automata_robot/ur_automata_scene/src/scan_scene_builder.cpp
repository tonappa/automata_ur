#include "ur_automata_scene/scan_scene_builder.hpp"

#include <cmath>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>
#include <geometric_shapes/shapes.h>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <shape_msgs/msg/mesh.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace ur_automata_scene {

namespace {

static geometry_msgs::msg::Quaternion identity_quat() {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = 0.0;
  q.w = 1.0;
  return q;
}

static moveit_msgs::msg::CollisionObject
make_obj(const std::string &id, const shape_msgs::msg::SolidPrimitive &shape,
         const Eigen::Vector3d &position,
         const geometry_msgs::msg::Quaternion &orientation,
         const std::string &frame, const rclcpp::Time &stamp) {
  moveit_msgs::msg::CollisionObject obj;
  obj.header.frame_id = frame;
  obj.header.stamp = stamp;
  obj.id = id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;

  geometry_msgs::msg::Pose pose;
  pose.position.x = position.x();
  pose.position.y = position.y();
  pose.position.z = position.z();
  pose.orientation = orientation;

  obj.primitives.push_back(shape);
  obj.primitive_poses.push_back(pose);
  return obj;
}

static shape_msgs::msg::Mesh load_mesh_msg(const std::string &file_path,
                                           double scale = 1.0) {
  Eigen::Vector3d scale_vec(scale, scale, scale);
  shapes::Mesh *m = shapes::createMeshFromResource(file_path, scale_vec);
  shape_msgs::msg::Mesh mesh_msg;
  shapes::ShapeMsg shape_msg;
  if (m) {
    shapes::constructMsgFromShape(m, shape_msg);
    mesh_msg = boost::get<shape_msgs::msg::Mesh>(shape_msg);
    delete m;
  }
  return mesh_msg;
}

static moveit_msgs::msg::ObjectColor
make_color(const std::string &id, float r, float g, float b, float a = 1.0f) {
  moveit_msgs::msg::ObjectColor oc;
  oc.id = id;
  oc.color.r = r;
  oc.color.g = g;
  oc.color.b = b;
  oc.color.a = a;
  return oc;
}

} // namespace

moveit_msgs::msg::PlanningScene
build_scan_scene(const std::string &global_frame, const Eigen::Vector3d &center,
                 const rclcpp::Time &stamp, const SceneOptions &opt) {
  moveit_msgs::msg::PlanningScene scene;
  scene.is_diff = true;

  shape_msgs::msg::SolidPrimitive table_shape;
  table_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  // Top face 1 mm below the robot base: the UR base mesh goes slightly below
  // z = 0, and a table at exactly z = 0 makes move_group refuse the start state.
  table_shape.dimensions = {1.5, 1.5, 0.10};
  Eigen::Vector3d table_pos(0.0, 0.0, -0.051);
  moveit_msgs::msg::CollisionObject table = make_obj(
      "table", table_shape, table_pos, identity_quat(), global_frame, stamp);

  // Cell walls behind (-y) and beside the robot, never in front; 0 = no wall.
  const bool use_leftwall  = opt.wall_left_x  != 0.0;
  const bool use_rightwall = opt.wall_right_x != 0.0;
  const bool use_backwall  = opt.wall_back_y  != 0.0;

  shape_msgs::msg::SolidPrimitive sidewall_shape;
  sidewall_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  sidewall_shape.dimensions = {0.01, 1.5, 1.5};
  Eigen::Vector3d leftwall_pos(opt.wall_left_x, 0, 0.73);
  moveit_msgs::msg::CollisionObject leftwall =
      make_obj("leftwall", sidewall_shape, leftwall_pos, identity_quat(),
               global_frame, stamp);
  Eigen::Vector3d rightwall_pos(opt.wall_right_x, 0, 0.73);
  moveit_msgs::msg::CollisionObject rightwall =
      make_obj("rightwall", sidewall_shape, rightwall_pos, identity_quat(),
               global_frame, stamp);

  shape_msgs::msg::SolidPrimitive backwall_shape;
  backwall_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  backwall_shape.dimensions = {1.5, 0.01, 1.5};
  Eigen::Vector3d backwall_pos(0, opt.wall_back_y, 0.73);
  moveit_msgs::msg::CollisionObject backwall =
      make_obj("backwall", backwall_shape, backwall_pos, identity_quat(),
               global_frame, stamp);

  const bool use_ceiling = opt.wall_top_z != 0.0;
  shape_msgs::msg::SolidPrimitive ceiling_shape;
  ceiling_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  ceiling_shape.dimensions = {1.5, 2.0, 0.01};
  Eigen::Vector3d ceiling_pos(0, 0.25, opt.wall_top_z);
  moveit_msgs::msg::CollisionObject ceiling =
      make_obj("ceiling", ceiling_shape, ceiling_pos, identity_quat(),
               global_frame, stamp);

  // Mounting wall when the base is not at the origin: 5 mm below the base
  // plane, so the base does not touch it (at the origin the table does this).
  const bool use_mountwall = !opt.base_xyz.isZero() || !opt.base_rpy.isZero();
  moveit_msgs::msg::CollisionObject mountwall;
  if (use_mountwall) {
    const double thickness = 0.05;
    // URDF rpy: fixed-axis roll (X), pitch (Y), yaw (Z)
    Eigen::Quaterniond base_q =
        Eigen::AngleAxisd(opt.base_rpy.z(), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(opt.base_rpy.y(), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(opt.base_rpy.x(), Eigen::Vector3d::UnitX());
    Eigen::Vector3d mw_pos =
        opt.base_xyz + base_q * Eigen::Vector3d(0.0, 0.0, -0.005 - thickness / 2.0);

    shape_msgs::msg::SolidPrimitive mw_shape;
    mw_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
    mw_shape.dimensions = {1.5, 1.5, thickness};

    geometry_msgs::msg::Quaternion mw_q;
    mw_q.x = base_q.x();
    mw_q.y = base_q.y();
    mw_q.z = base_q.z();
    mw_q.w = base_q.w();
    mountwall = make_obj("mountwall", mw_shape, mw_pos, mw_q, global_frame, stamp);
  }

  shape_msgs::msg::SolidPrimitive sphere_shape;
  sphere_shape.type = shape_msgs::msg::SolidPrimitive::SPHERE;
  sphere_shape.dimensions = {0.01};
  moveit_msgs::msg::CollisionObject target =
      make_obj("support_center", sphere_shape, center, identity_quat(),
               global_frame, stamp);

  std::string package_path =
      ament_index_cpp::get_package_share_directory("ur_automata_scene");

  // Platform: the STL of the real one.
  std::string platform_mesh_path =
      "file://" + package_path + "/meshes/" + opt.platform_mesh;

  moveit_msgs::msg::CollisionObject platform;
  platform.header.frame_id = global_frame;
  platform.header.stamp = stamp;
  platform.id = "platform";
  platform.operation = moveit_msgs::msg::CollisionObject::ADD;

  // STL in mm
  shape_msgs::msg::Mesh platform_mesh =
      load_mesh_msg(platform_mesh_path, 0.001);
  platform.meshes.push_back(platform_mesh);

  // Pose such that the top face of the disk is at `center` (measures of
  // platform02.stl: disk 0.20 m from the mesh origin along y, 0.445 m up).
  geometry_msgs::msg::Pose platform_pose;
  platform_pose.position.x = center.x();
  platform_pose.position.y = center.y() + 0.20;
  platform_pose.position.z = center.z() - 0.445;
  Eigen::Quaterniond q_rot =
      Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX());
  platform_pose.orientation.x = q_rot.x();
  platform_pose.orientation.y = q_rot.y();
  platform_pose.orientation.z = q_rot.z();
  platform_pose.orientation.w = q_rot.w();
  platform.mesh_poses.push_back(platform_pose);

  // Object to scan, on the disk.
  std::string mesh_path =
      "file://" + package_path + "/meshes/ceramic_model.obj";

  moveit_msgs::msg::CollisionObject artefact;
  artefact.header.frame_id = global_frame;
  artefact.header.stamp = stamp;
  artefact.id = "artefact";
  artefact.operation = moveit_msgs::msg::CollisionObject::ADD;

  shape_msgs::msg::Mesh mesh_msg = load_mesh_msg(mesh_path);
  artefact.meshes.push_back(mesh_msg);

  geometry_msgs::msg::Pose mesh_pose;
  mesh_pose.position.x = center.x();
  mesh_pose.position.y = center.y();
  mesh_pose.position.z = center.z();
  mesh_pose.orientation = identity_quat();
  artefact.mesh_poses.push_back(mesh_pose);

  // Keep-out volumes: MoveIt collision checks are yes/no, so a safety margin
  // is a larger object around the real obstacle. From platform02.stl: stem
  // axis 0.20 m behind `center` (+y), top of the base 0.379 m below `center`.
  const bool use_stem_base = opt.stem_base_enabled;
  const bool use_stem      = opt.stem_enabled;
  const bool use_disk      = opt.disk_enabled;
  const bool use_riser     = opt.riser_enabled;
  const bool use_support   = opt.support_enabled;
  const bool use_ring      = opt.ring_enabled &&
                             opt.ring_outer_diameter > opt.ring_inner_diameter;
  moveit_msgs::msg::CollisionObject keepout_stem_base, keepout_stem, keepout_disk, keepout_riser,
                                    keepout_support, keepout_ring;

  const double stem_axis_x = center.x();
  const double stem_axis_y = center.y() + 0.20;
  const double base_top_z = center.z() - 0.379;
  // platform02.stl has a second disk, same size, 0.40 m behind `center` (+y):
  // it gets the same disk and riser keep-outs.
  const double second_disk_dy = 0.40;

  if (use_stem_base) {
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    shape.dimensions = {opt.stem_base_height, opt.stem_base_diameter / 2.0};   // height, radius
    Eigen::Vector3d pos(stem_axis_x, stem_axis_y, base_top_z + opt.stem_base_height / 2.0);
    keepout_stem_base = make_obj("keepout_stem_base", shape, pos, identity_quat(),
                                 global_frame, stamp);

    // Square base under the cylinder (platform02.stl, offsets from `center`:
    // x -0.075..0.095, y 0.125..0.436, z -0.445..-0.358). Same margin as the
    // cylinder (real diameter 0.12 m), on the sides and on top.
    double m = (opt.stem_base_diameter - 0.12) / 2.0;
    if (m < 0.0) {
      m = 0.0;
    }
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.170 + 2.0 * m, 0.311 + 2.0 * m, 0.087 + m};
    geometry_msgs::msg::Pose box_pose;
    box_pose.position.x = center.x() + 0.010;
    box_pose.position.y = center.y() + 0.2805;
    box_pose.position.z = center.z() - 0.445 + (0.087 + m) / 2.0;
    box_pose.orientation = identity_quat();
    keepout_stem_base.primitives.push_back(box);
    keepout_stem_base.primitive_poses.push_back(box_pose);
  }
  if (use_stem) {
    // Stands on top of stem_base (also when stem_base is disabled).
    const double bottom_z = base_top_z + opt.stem_base_height;
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    shape.dimensions = {opt.stem_height, opt.stem_diameter / 2.0};
    Eigen::Vector3d pos(stem_axis_x, stem_axis_y, bottom_z + opt.stem_height / 2.0);
    keepout_stem = make_obj("keepout_stem", shape, pos, identity_quat(),
                            global_frame, stamp);
  }
  if (use_disk) {
    // Top face on the disk top face (center.z), going down by disk_height.
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    shape.dimensions = {opt.disk_height, opt.disk_diameter / 2.0};
    Eigen::Vector3d pos(center.x(), center.y(), center.z() - opt.disk_height / 2.0);
    keepout_disk = make_obj("keepout_disk", shape, pos, identity_quat(),
                            global_frame, stamp);
    geometry_msgs::msg::Pose second_pose = keepout_disk.primitive_poses[0];
    second_pose.position.y += second_disk_dy;
    keepout_disk.primitives.push_back(shape);
    keepout_disk.primitive_poses.push_back(second_pose);
  }
  if (use_riser) {
    // Same center as the disk keep-out.
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    shape.dimensions = {opt.riser_height, opt.riser_diameter / 2.0};
    Eigen::Vector3d pos(center.x(), center.y(), center.z() - opt.disk_height / 2.0);
    keepout_riser = make_obj("keepout_riser", shape, pos, identity_quat(),
                             global_frame, stamp);
    geometry_msgs::msg::Pose second_pose = keepout_riser.primitive_poses[0];
    second_pose.position.y += second_disk_dy;
    keepout_riser.primitives.push_back(shape);
    keepout_riser.primitive_poses.push_back(second_pose);
  }
  if (use_ring) {
    // Hollow cylinder on the scan disk only, same center as the riser keep-out.
    // MoveIt has no hollow primitive: a circle of thin boxes.
    const int segments = 32;
    const double r_in = opt.ring_inner_diameter / 2.0;
    const double r_out = opt.ring_outer_diameter / 2.0;
    const double r_mid = (r_in + r_out) / 2.0;
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::BOX;
    // radial thickness, length along the circle, height
    shape.dimensions = {r_out - r_in, 2.0 * r_out * std::tan(M_PI / segments), opt.ring_height};

    keepout_ring.header.frame_id = global_frame;
    keepout_ring.header.stamp = stamp;
    keepout_ring.id = "keepout_ring";
    keepout_ring.operation = moveit_msgs::msg::CollisionObject::ADD;
    for (int i = 0; i < segments; ++i) {
      const double angle = 2.0 * M_PI * i / segments;
      geometry_msgs::msg::Pose pose;
      pose.position.x = center.x() + r_mid * std::cos(angle);
      pose.position.y = center.y() + r_mid * std::sin(angle);
      pose.position.z = center.z() - opt.disk_height / 2.0;
      // rotation by `angle` about Z
      pose.orientation.z = std::sin(angle / 2.0);
      pose.orientation.w = std::cos(angle / 2.0);
      keepout_ring.primitives.push_back(shape);
      keepout_ring.primitive_poses.push_back(pose);
    }
  }
  if (use_support) {
    // Block on top of the stem (0.12 x 0.18 m, from 0.054 m below `center`
    // to 0.007 m above it, between the two disks).
    const double m = opt.support_margin;
    const double bottom_z = center.z() - 0.054 - m;
    const double top_z = center.z() + 0.007 + m;
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape_msgs::msg::SolidPrimitive::BOX;
    shape.dimensions = {0.12 + 2.0 * m, 0.18 + 2.0 * m, top_z - bottom_z};
    Eigen::Vector3d pos(stem_axis_x, stem_axis_y, (bottom_z + top_z) / 2.0);
    keepout_support = make_obj("keepout_support", shape, pos, identity_quat(),
                               global_frame, stamp);
  }

  scene.world.collision_objects.push_back(table);
  scene.world.collision_objects.push_back(target);
  scene.world.collision_objects.push_back(artefact);
  if (use_stem_base)       scene.world.collision_objects.push_back(keepout_stem_base);
  if (use_stem)            scene.world.collision_objects.push_back(keepout_stem);
  if (use_disk)            scene.world.collision_objects.push_back(keepout_disk);
  if (use_riser)           scene.world.collision_objects.push_back(keepout_riser);
  if (use_support)         scene.world.collision_objects.push_back(keepout_support);
  if (use_ring)            scene.world.collision_objects.push_back(keepout_ring);

  scene.world.collision_objects.push_back(platform);
  if (use_leftwall)  scene.world.collision_objects.push_back(leftwall);
  if (use_rightwall) scene.world.collision_objects.push_back(rightwall);
  if (use_backwall)  scene.world.collision_objects.push_back(backwall);
  if (use_ceiling)   scene.world.collision_objects.push_back(ceiling);
  if (use_mountwall) scene.world.collision_objects.push_back(mountwall);

  scene.object_colors.push_back(make_color("table", 1.0f, 1.0f, 1.0f));
  scene.object_colors.push_back(make_color("support_center", 1.0f, 0.0f, 0.0f));
  scene.object_colors.push_back(
      make_color("artefact", 0.75f, 0.75f, 0.75f, 0.7f));
  scene.object_colors.push_back(make_color("platform", 0.8f, 0.8f, 0.85f));
  if (use_stem_base) scene.object_colors.push_back(make_color("keepout_stem_base", 0.4f, 0.7f, 1.0f, 0.2f));
  if (use_stem)      scene.object_colors.push_back(make_color("keepout_stem",      0.4f, 0.7f, 1.0f, 0.2f));
  if (use_disk)      scene.object_colors.push_back(make_color("keepout_disk",      0.4f, 0.7f, 1.0f, 0.2f));
  if (use_riser)     scene.object_colors.push_back(make_color("keepout_riser",     0.4f, 0.7f, 1.0f, 0.2f));
  if (use_support)   scene.object_colors.push_back(make_color("keepout_support",   0.4f, 0.7f, 1.0f, 0.2f));
  if (use_ring)      scene.object_colors.push_back(make_color("keepout_ring",      0.4f, 0.7f, 1.0f, 0.2f));
  if (use_leftwall)  scene.object_colors.push_back(make_color("leftwall",  0.6f, 0.6f, 0.6f, 0.1f));
  if (use_rightwall) scene.object_colors.push_back(make_color("rightwall", 0.6f, 0.6f, 0.6f, 0.1f));
  if (use_backwall)  scene.object_colors.push_back(make_color("backwall",  0.6f, 0.6f, 0.6f, 0.1f));
  if (use_ceiling)   scene.object_colors.push_back(make_color("ceiling",   0.6f, 0.6f, 0.6f, 0.1f));
  if (use_mountwall) scene.object_colors.push_back(make_color("mountwall", 0.6f, 0.6f, 0.6f, 0.1f));

  return scene;
}

} // namespace ur_automata_scene
