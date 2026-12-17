// scan_tsp_node: 3D scan planned offline and executed on request.
//   mode:=plan     plans the whole scan without moving the robot, saves plan_file
//   mode:=execute  loads and checks plan_file, then runs one scan per object on
//                  start_topic with the photo handshake (scan3d: topics)
// Method: package README; usage and topics: docs/scan.md, docs/mqtt.md.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include <geometric_shapes/bodies.h>
#include <geometric_shapes/body_operations.h>
#include <geometric_shapes/shapes.h>

#include "ur_automata_scan/planning_scene_client.hpp"
#include "scan_tsp_node.hpp"

std::atomic<bool> g_paused{false};

double seconds_since(std::chrono::steady_clock::time_point t0)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// One axis-aligned box per world object, saved with the plan.
std::vector<SceneObjectBox> scene_boxes(const planning_scene::PlanningScene & scene)
{
  std::vector<SceneObjectBox> result;
  collision_detection::WorldConstPtr world = scene.getWorld();
  for (const std::string & id : world->getObjectIds()) {
    collision_detection::World::ObjectConstPtr obj = world->getObject(id);
    if (!obj) continue;
    Eigen::AlignedBox3d box;
    for (size_t k = 0; k < obj->shapes_.size(); ++k) {
      const shapes::Shape * shape = obj->shapes_[k].get();
      const Eigen::Isometry3d & pose = obj->global_shape_poses_[k];
      if (shape->type == shapes::MESH) {
        const auto * mesh = static_cast<const shapes::Mesh *>(shape);
        for (unsigned int v = 0; v < mesh->vertex_count; ++v) {
          const double * p = mesh->vertices + 3 * v;
          box.extend(pose * Eigen::Vector3d(p[0], p[1], p[2]));
        }
      } else {
        std::unique_ptr<bodies::Body> body(bodies::createBodyFromShape(shape));
        if (!body) continue;
        body->setPose(pose);
        bodies::AABB aabb;
        body->computeBoundingBox(aabb);
        box.extend(aabb);
      }
    }
    if (box.isEmpty()) continue;
    SceneObjectBox entry;
    entry.id = id;
    entry.box = {box.min().x(), box.min().y(), box.min().z(), box.max().x(), box.max().y(), box.max().z()};
    result.push_back(entry);
  }
  return result;
}

int ScanTsp::shutdown(int code)
{
  rclcpp::shutdown();
  spinner.join();
  return code;
}

void ScanTsp::camera_pose_of(const RecordedSegment & seg, Eigen::Isometry3d & camera)
{
  moveit::core::RobotState st(*current);
  st.setVariablePositions(seg.joint_names, seg.points.back().positions);
  st.update();
  camera = st.getGlobalLinkTransform(ee_link);
}

// OPTICAL FRAME
void ScanTsp::optical_pose_of(const RecordedSegment & seg, Eigen::Isometry3d & camera)
{
  moveit::core::RobotState st(*current);
  st.setVariablePositions(seg.joint_names, seg.points.back().positions);
  st.update();
  camera = st.getGlobalLinkTransform("ee_optical_frame");
}

int ScanTsp::run()
{
  node = rclcpp::Node::make_shared("scan_tsp_node");
  auto logger = node->get_logger();
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_WARN);

  using TriggerSrv = std_srvs::srv::Trigger;
  start_srv = node->create_service<TriggerSrv>(
    "~/start",
    [](const std::shared_ptr<TriggerSrv::Request>, std::shared_ptr<TriggerSrv::Response> res) {
      g_paused = false;
      res->success = true;
      res->message = "execution resumed";
    });
  pause_srv = node->create_service<TriggerSrv>(
    "~/pause",
    [](const std::shared_ptr<TriggerSrv::Request>, std::shared_ptr<TriggerSrv::Response> res) {
      g_paused = true;
      res->success = true;
      res->message = "execution paused (stops after the current motion)";
    });
  // Created early so RViz is connected before the first publication.
  markers_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/scan_waypoints_markers", 10);

  node->declare_parameter<std::string>("global_frame",              "world");
  node->declare_parameter<std::string>("planning_group",            "ur_manipulator");
  node->declare_parameter<std::string>("end_effector_link",         "ee_automata_tcp");
  node->declare_parameter<std::string>("home_pose_name",            "home");
  node->declare_parameter<std::string>("lower_home_pose_name",      "lower_scan_ready");
  node->declare_parameter<double>     ("trajectory_scaling_factor", 0.1);
  node->declare_parameter<std::vector<double>>("scan_center",       {0.0, 0.4, 0.5});
  node->declare_parameter<double>     ("scan_radius",               0.35);
  node->declare_parameter<std::string>("scan_hemisphere",           "upper");
  node->declare_parameter<std::string>("scan_waypoints_file",       "");   // unit directions, required
  node->declare_parameter<bool>       ("scan_lock_pitch",           true);
  node->declare_parameter<bool>       ("scan_occlusion_check",      false);
  node->declare_parameter<double>     ("scan_occlusion_disk_radius", 0.15);
  node->declare_parameter<double>     ("scan_occlusion_margin",     0.01);
  node->declare_parameter<bool>       ("scan_fallback_search",      false);
  node->declare_parameter<double>     ("scan_fallback_radius_mm",   20.0);
  node->declare_parameter<std::vector<std::string>>("scan_planners",
                                                    std::vector<std::string>{"pilz_ptp", "ompl"});
  node->declare_parameter<std::string>("scan_ompl_algorithm",       "RRTConnect");
  node->declare_parameter<std::string>("scan_retry_ompl_algorithm", "RRTConnect");
  node->declare_parameter<std::vector<double>>("scan_retry_planning_times", std::vector<double>{});
  node->declare_parameter<double>     ("scan_pitch_search_range_deg", 90.0);
  node->declare_parameter<double>     ("scan_pitch_search_step_deg",  15.0);
  node->declare_parameter<double>     ("scan_pitch_xparallel_bias",   0.05);
  node->declare_parameter<double>     ("scan_enum_ik_timeout",        0.003);
  node->declare_parameter<double>     ("scan_planning_time",          5.0);
  node->declare_parameter<int>        ("scan_planning_attempts",      1);
  node->declare_parameter<int>        ("scan_sectors",                0);
  node->declare_parameter<double>     ("scan_sector_offset_deg",      0.0);
  // plan | execute
  node->declare_parameter<std::string>("mode",                 "plan");
  // tsp | gtsp | sectors | alternate
  node->declare_parameter<std::string>("order",                "alternate");
  node->declare_parameter<std::string>("plan_file",            "");
  // s per OR-Tools solve
  node->declare_parameter<double>     ("tsp_time_limit",       10.0);
  // extra rounds with the measured durations (0 = none)
  node->declare_parameter<int>        ("refine_iterations",    3);
  // s added to a blocked straight line until its real duration is measured
  node->declare_parameter<double>     ("blocked_penalty_s",    10.0);
  // tsp/gtsp: straight lines checked toward this many cheapest neighbours (0 = off)
  node->declare_parameter<int>        ("tsp_check_neighbours", 10);
  // execute: rad from the plan start state above which the robot first moves there
  node->declare_parameter<double>     ("start_tolerance_rad",  0.01);
  // execute: fraction of the planned speed, max 1.0
  node->declare_parameter<double>     ("speed",                1.0);
  // execute: photo handshake topics (scan3d: in automata_config.yaml)
  node->declare_parameter<std::string>("start_topic",          "/scan3d/start");
  node->declare_parameter<std::string>("capture_topic",        "/scan3d/acquire");
  node->declare_parameter<std::string>("status_topic",         "/scan3d/status");
  node->declare_parameter<std::string>("done_topic",           "/scan3d/done");
  node->declare_parameter<bool>       ("wait_for_next",        true);
  // execute: std_msgs/Bool of the scan lights (digital output), "" = none
  node->declare_parameter<std::string>("light_topic",          "/scan3d/light");
  // execute: m, a motion waits while robot1 is closer than this to it, 0 = robot1 ignored
  node->declare_parameter<double>     ("robot1_min_distance",  0.0);

  global_frame = node->get_parameter("global_frame").as_string();
  planning_group = node->get_parameter("planning_group").as_string();
  ee_link = node->get_parameter("end_effector_link").as_string();
  home_pose_name = node->get_parameter("home_pose_name").as_string();
  lower_home_pose_name = node->get_parameter("lower_home_pose_name").as_string();
  scaling = node->get_parameter("trajectory_scaling_factor").as_double();
  const auto        center_vec      = node->get_parameter("scan_center").as_double_array();
  const double      radius          = node->get_parameter("scan_radius").as_double();
  const std::string hemi_str        = node->get_parameter("scan_hemisphere").as_string();
  const std::string waypoints_file  = node->get_parameter("scan_waypoints_file").as_string();
  lock_pitch = node->get_parameter("scan_lock_pitch").as_bool();
  planner_names = node->get_parameter("scan_planners").as_string_array();
  ompl_algorithm = node->get_parameter("scan_ompl_algorithm").as_string();
  retry_ompl_algorithm = node->get_parameter("scan_retry_ompl_algorithm").as_string();
  pitch_bias = node->get_parameter("scan_pitch_xparallel_bias").as_double();
  planning_time = node->get_parameter("scan_planning_time").as_double();
  const int         num_sectors     = node->get_parameter("scan_sectors").as_int();
  const double      sector_offset_deg = node->get_parameter("scan_sector_offset_deg").as_double();
  const std::string mode            = node->get_parameter("mode").as_string();
  order_method = node->get_parameter("order").as_string();
  plan_path = node->get_parameter("plan_file").as_string();
  tsp_time_limit = node->get_parameter("tsp_time_limit").as_double();
  refine_iterations = node->get_parameter("refine_iterations").as_int();
  blocked_penalty_s = node->get_parameter("blocked_penalty_s").as_double();
  tsp_check_neighbours = node->get_parameter("tsp_check_neighbours").as_int();
  start_tolerance = node->get_parameter("start_tolerance_rad").as_double();
  start_topic = node->get_parameter("start_topic").as_string();
  capture_topic = node->get_parameter("capture_topic").as_string();
  status_topic = node->get_parameter("status_topic").as_string();
  done_topic = node->get_parameter("done_topic").as_string();
  wait_for_next = node->get_parameter("wait_for_next").as_bool();
  light_topic = node->get_parameter("light_topic").as_string();
  robot1_min_distance = node->get_parameter("robot1_min_distance").as_double();

  auto fail = [&](const std::string & message) {
    std::fprintf(stderr, "%s\n", message.c_str());
    rclcpp::shutdown();
    return 1;
  };
  if (center_vec.size() != 3) return fail("scan_center must have exactly 3 values (x, y, z).");
  if (mode != "plan" && mode != "execute") return fail("mode must be plan or execute.");
  if (order_method != "tsp" && order_method != "gtsp" && order_method != "sectors" &&
      order_method != "alternate") {
    return fail("order must be tsp, gtsp, sectors or alternate.");
  }
  if (plan_path.empty()) return fail("plan_file is empty.");
  speed = node->get_parameter("speed").as_double();
  if (speed <= 0.0 || speed > 1.0) return fail("speed must be greater than 0 and at most 1.0.");

  cfg.center = Eigen::Vector3d(center_vec[0], center_vec[1], center_vec[2]);
  cfg.radius = radius;
  if      (hemi_str == "upper") cfg.hemisphere = HEMISPHERE_UPPER;
  else if (hemi_str == "lower") cfg.hemisphere = HEMISPHERE_LOWER;
  else if (hemi_str == "full")  cfg.hemisphere = HEMISPHERE_FULL;
  else return fail("scan_hemisphere must be upper, lower or full.");

  // Waypoints: the file written by relaxed_blue_noise.py.
  if (waypoints_file.empty()) {
    return fail("scan_waypoints_file is empty: set scan.waypoints_file in automata_config.yaml.");
  }
  std::vector<geometry_msgs::msg::Pose> upper_pts, lower_pts;
  std::string waypoints_error;
  if (!load_waypoints_file(waypoints_file, cfg.center, cfg.radius, upper_pts, lower_pts, waypoints_error)) {
    return fail(waypoints_error);
  }
  if (cfg.hemisphere == HEMISPHERE_UPPER) lower_pts.clear();
  if (cfg.hemisphere == HEMISPHERE_LOWER) upper_pts.clear();

  // Saved with the plan and compared before executing it.
  for (const char * name : {"scan_hemisphere", "scan_lock_pitch", "scan_occlusion_check",
                            "scan_occlusion_disk_radius", "scan_occlusion_margin", "scan_fallback_search",
                            "scan_fallback_radius_mm", "scan_pitch_search_range_deg",
                            "scan_pitch_search_step_deg", "scan_sectors", "scan_sector_offset_deg"}) {
    waypoint_params[name] = node->get_parameter(name).value_to_string();
  }

  executor.add_node(node);
  spinner = std::thread([this]() { executor.spin(); });

  move_group = std::make_shared<MoveGroup>(node, planning_group);
  move_group->setEndEffectorLink(ee_link);
  move_group->setPoseReferenceFrame(global_frame);
  move_group->setMaxVelocityScalingFactor(scaling);
  move_group->setMaxAccelerationScalingFactor(scaling);
  move_group->setPlanningTime(planning_time);
  move_group->setNumPlanningAttempts(node->get_parameter("scan_planning_attempts").as_int());
  move_group->setWorkspace(-0.75, -0.625, -0.25, +0.75, +1.125, +1.25);

  model = move_group->getRobotModel();
  jmg = model->getJointModelGroup(planning_group);
  joint_names = jmg->getVariableNames();
  scene = fetch_planning_scene(node, model, logger);
  current = move_group->getCurrentState(10.0);
  if (!current) {
    std::fprintf(stderr, "Current state of the robot not available (/joint_states missing?).\n");
    return shutdown(1);
  }
  current->copyJointGroupPositions(jmg, current_joints);

  // Velocity limits from the URDF, accelerations from joint_limits.yaml
  // (robot_description_planning).
  for (const std::string & name : joint_names) {
    const moveit::core::VariableBounds & b = model->getVariableBounds(name);
    if (!b.velocity_bounded_ || !b.acceleration_bounded_) {
      std::fprintf(stderr, "Joint %s without velocity or acceleration limit in the model: "
                   "launch with scan_tsp.launch.py (it loads joint_limits.yaml).\n", name.c_str());
      return shutdown(1);
    }
    max_velocity.push_back(b.max_velocity_);
    max_acceleration.push_back(b.max_acceleration_);
  }

  std::vector<SectorBlock> blocks;
  if (num_sectors > 0) {
    Eigen::Vector3d base_pos = current->getGlobalLinkTransform("base_link").translation();
    double phi_front = std::atan2(base_pos.y() - cfg.center.y(), base_pos.x() - cfg.center.x())
                     + sector_offset_deg * M_PI / 180.0;
    order_by_sectors(upper_pts, cfg.center, phi_front, num_sectors, true,  waypoints, blocks);
    order_by_sectors(lower_pts, cfg.center, phi_front, num_sectors, false, waypoints, blocks);
  } else {
    waypoints.insert(waypoints.end(), upper_pts.begin(), upper_pts.end());
    waypoints.insert(waypoints.end(), lower_pts.begin(), lower_pts.end());
  }
  upper_count = upper_pts.size();
  for (const auto & p : waypoints) {
    waypoint_values.push_back({p.position.x, p.position.y, p.position.z,
                               p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w});
  }

  if (mode == "execute") return run_execute();
  return run_plan();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ScanTsp scan;
  return scan.run();
}
