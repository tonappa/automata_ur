#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>

// Objects of robot1, the other robot of the cell (robot1_scene_node).
inline bool is_robot1(const std::string & object_id)
{
  return object_id.rfind("robot1/", 0) == 0;
}

// Local copy of the move_group planning scene (world objects + allowed
// collision matrix), read once: the IK solver does not know the scene, so
// collisions are checked on this copy. nullptr if move_group does not answer.
// robot1 is left out unless asked for: it moves, its pose here would be old.
inline planning_scene::PlanningScenePtr fetch_planning_scene(
  rclcpp::Node::SharedPtr node,
  const moveit::core::RobotModelConstPtr & robot_model,
  const rclcpp::Logger & logger,
  bool with_robot1 = false)
{
  using GetScene   = moveit_msgs::srv::GetPlanningScene;
  using Components = moveit_msgs::msg::PlanningSceneComponents;

  auto client = node->create_client<GetScene>("/get_planning_scene");
  if (!client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(logger,
      "Service /get_planning_scene non disponibile: check collisioni lato client DISABILITATO.");
    return nullptr;
  }

  auto request = std::make_shared<GetScene::Request>();
  request->components.components =
    Components::SCENE_SETTINGS |
    Components::ROBOT_STATE |
    Components::ROBOT_STATE_ATTACHED_OBJECTS |
    Components::WORLD_OBJECT_NAMES |
    Components::WORLD_OBJECT_GEOMETRY |
    Components::TRANSFORMS |
    Components::ALLOWED_COLLISION_MATRIX |
    Components::LINK_PADDING_AND_SCALING;

  // The node is already spun by the executor thread: just wait.
  auto future = client->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_ERROR(logger,
      "Timeout su /get_planning_scene: check collisioni lato client DISABILITATO.");
    return nullptr;
  }

  auto scene = std::make_shared<planning_scene::PlanningScene>(robot_model);
  scene->setPlanningSceneMsg(future.get()->scene);
  if (!with_robot1) {
    for (const std::string & id : scene->getWorld()->getObjectIds()) {
      if (is_robot1(id)) scene->getWorldNonConst()->removeObject(id);
    }
  }
  RCLCPP_WARN(logger, "Planning scene locale caricata: %zu oggetti nel mondo.",
              scene->getWorld()->size());
  return scene;
}
