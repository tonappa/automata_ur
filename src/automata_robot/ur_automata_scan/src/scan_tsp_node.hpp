#pragma once

// scan_tsp_node: what is prepared at startup and used by the two modes.
//   scan_tsp_node.cpp  parameters, robot model, scene, waypoints
//   scan_plan.cpp      mode:=plan
//   scan_execute.cpp   mode:=execute

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "ur_automata_scan/plan_file.hpp"
#include "ur_automata_scan/sphere_waypoint_generator.hpp"

using MoveGroup = moveit::planning_interface::MoveGroupInterface;

extern std::atomic<bool> g_paused;   // /pause sets it, /start clears it

double seconds_since(std::chrono::steady_clock::time_point t0);

// One axis-aligned box per world object, saved with the plan.
std::vector<SceneObjectBox> scene_boxes(const planning_scene::PlanningScene & scene);

struct ScanTsp {
  rclcpp::Node::SharedPtr node;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub;

  // Parameters, declared in scan_tsp_node.cpp.
  std::string global_frame;
  std::string planning_group;
  std::string ee_link;
  std::string home_pose_name;
  std::string lower_home_pose_name;
  double scaling = 0.0;
  bool lock_pitch = true;
  std::vector<std::string> planner_names;
  std::string ompl_algorithm;
  std::string retry_ompl_algorithm;
  double pitch_bias = 0.0;
  double planning_time = 0.0;
  std::string order_method;
  std::string plan_path;
  double tsp_time_limit = 0.0;
  int refine_iterations = 0;
  double blocked_penalty_s = 0.0;
  int tsp_check_neighbours = 0;
  double start_tolerance = 0.0;
  double speed = 1.0;
  std::string start_topic;
  std::string capture_topic;
  std::string status_topic;
  std::string done_topic;
  bool wait_for_next = true;
  std::string light_topic;
  double robot1_min_distance = 0.0;

  ScanConfig cfg;
  // Saved with the plan and compared before executing it.
  std::map<std::string, std::string> waypoint_params;

  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread spinner;
  std::shared_ptr<MoveGroup> move_group;
  moveit::core::RobotModelConstPtr model;
  const moveit::core::JointModelGroup * jmg = nullptr;
  std::vector<std::string> joint_names;
  planning_scene::PlanningScenePtr scene;
  moveit::core::RobotStatePtr current;                 // robot state at startup
  std::vector<double> current_joints;
  std::vector<double> max_velocity, max_acceleration;
  std::vector<geometry_msgs::msg::Pose> waypoints;     // upper hemisphere first
  size_t upper_count = 0;                              // waypoints of the upper hemisphere
  std::vector<std::vector<double>> waypoint_values;    // per waypoint: x y z qx qy qz qw

  int run();           // parameters and common setup, then one of the two modes
  int run_plan();      // scan_plan.cpp
  int run_execute();   // scan_execute.cpp

  // Stops the node and returns `code`.
  int shutdown(int code);
  // Camera pose at the end of a recorded motion, with the current model.
  void camera_pose_of(const RecordedSegment & seg, Eigen::Isometry3d & camera);
  void optical_pose_of(const RecordedSegment & seg, Eigen::Isometry3d & camera);
};
