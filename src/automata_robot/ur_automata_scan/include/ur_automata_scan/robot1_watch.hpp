#pragma once

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <moveit/collision_detection/collision_common.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ur_automata_scan/planning_scene_client.hpp"

// robot1 (the other robot of the cell) as seen by the scan. Its shapes are read
// once from the MoveIt scene (robot1_scene_node puts them there), its pose from
// TF at every check. The node must be spun by an executor thread.
class Robot1Watch
{
public:
  Robot1Watch(rclcpp::Node::SharedPtr node, const moveit::core::RobotModelConstPtr & model,
              const std::string & planning_group, const std::string & global_frame, double min_distance)
  : node_(node), model_(model), planning_group_(planning_group), global_frame_(global_frame),
    min_distance_(min_distance), tf_buffer_(node->get_clock()), tf_listener_(tf_buffer_, node, false)
  {
  }

  // False until robot1 publishes its joints (its moving links have no TF frame).
  bool visible() const
  {
    return tf_buffer_.canTransform(global_frame_, "robot1/Link6", tf2::TimePointZero);
  }

  // Seconds since the last pose of robot1.
  double pose_age() const
  {
    const auto tf = tf_buffer_.lookupTransform(global_frame_, "robot1/Link6", tf2::TimePointZero);
    return (node_->now() - rclcpp::Time(tf.header.stamp, node_->get_clock()->get_clock_type())).seconds();
  }

  // True when robot1, where it is now, is closer than min_distance to our robot in
  // one of the joint `positions` of a motion. `reason` tells what is close.
  bool blocks(moveit::core::RobotState state, const std::vector<std::string> & joint_names,
              const std::vector<std::vector<double>> & positions, std::string & reason)
  {
    if (!visible()) return false;
    if (!update()) {
      reason = "robot1 non e' ancora nella scena di MoveIt";
      return true;
    }
    collision_detection::DistanceRequest request;
    request.group_name = planning_group_;
    request.enableGroup(model_);
    request.distance_threshold = min_distance_;
    for (const std::vector<double> & joints : positions) {
      state.setVariablePositions(joint_names, joints);
      state.update();
      collision_detection::DistanceResult result;
      scene_->getCollisionEnv()->distanceRobot(request, result, state);
      const auto & closest = result.minimum_distance;
      if (result.collision || closest.distance < min_distance_) {
        char text[200];
        std::snprintf(text, sizeof(text), "%s a %.1f cm da %s", closest.link_names[0].c_str(),
                      100.0 * std::max(closest.distance, 0.0), closest.link_names[1].c_str());
        reason = text;
        return true;
      }
    }
    return false;
  }

private:
  // Shapes the first time, then the current poses. False: robot1 not in the scene yet.
  bool update()
  {
    if (!scene_) {
      planning_scene::PlanningScenePtr all = fetch_planning_scene(node_, model_, node_->get_logger(), true);
      if (!all) return false;
      auto only_robot1 = std::make_shared<planning_scene::PlanningScene>(model_);
      for (const std::string & id : all->getWorld()->getObjectIds()) {
        if (!is_robot1(id)) continue;
        const auto object = all->getWorld()->getObject(id);
        only_robot1->getWorldNonConst()->addToObject(id, object->pose_, object->shapes_, object->shape_poses_);
      }
      if (only_robot1->getWorld()->size() == 0) return false;
      scene_ = only_robot1;
    }
    for (const std::string & id : scene_->getWorld()->getObjectIds()) {
      try {
        const auto tf = tf_buffer_.lookupTransform(global_frame_, id, tf2::TimePointZero);
        scene_->getWorldNonConst()->setObjectPose(id, tf2::transformToEigen(tf));
      } catch (const tf2::TransformException &) {
        return false;
      }
    }
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelConstPtr model_;
  std::string planning_group_;
  std::string global_frame_;
  double min_distance_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  planning_scene::PlanningScenePtr scene_;   // robot1 only
};
