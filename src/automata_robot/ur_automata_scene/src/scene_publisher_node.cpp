#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>

#include "ur_automata_scene/scan_scene_builder.hpp"

// Builds the planning scene and applies it to MoveIt (/apply_planning_scene),
// then exits: the one-command launcher starts scan and HSI on this exit.
class ScenePublisherNode : public rclcpp::Node
{
public:
  ScenePublisherNode()
  : Node("scene_publisher_node")
  {
    declare_parameter<std::string>("global_frame", "world");

    std::vector<double> default_center = {0.0, 0.4, 0.5};
    declare_parameter<std::vector<double>>("scan_center", default_center);

    declare_parameter<std::string>("platform_mesh", "platform02.stl");

    // Lengths in m.
    declare_parameter<bool>("keepout_stem_base_enabled", false);
    declare_parameter<double>("keepout_stem_base_diameter", 0.14);
    declare_parameter<double>("keepout_stem_base_height", 0.10);
    declare_parameter<bool>("keepout_stem_enabled", false);
    declare_parameter<double>("keepout_stem_diameter", 0.08);
    declare_parameter<double>("keepout_stem_height", 0.30);
    declare_parameter<bool>("keepout_disk_enabled", false);
    declare_parameter<double>("keepout_disk_diameter", 0.36);
    declare_parameter<double>("keepout_disk_height", 0.01);
    declare_parameter<bool>("keepout_riser_enabled", false);
    declare_parameter<double>("keepout_riser_diameter", 0.23);
    declare_parameter<double>("keepout_riser_height", 0.03);
    declare_parameter<bool>("keepout_ring_enabled", false);
    declare_parameter<double>("keepout_ring_inner_diameter", 0.21);
    declare_parameter<double>("keepout_ring_outer_diameter", 0.22);
    declare_parameter<double>("keepout_ring_height", 0.044);
    declare_parameter<bool>("keepout_support_enabled", false);
    declare_parameter<double>("keepout_support_margin", 0.01);

    declare_parameter<double>("wall_back_y", 0.0);
    declare_parameter<double>("wall_left_x", 0.0);
    declare_parameter<double>("wall_right_x", 0.0);
    declare_parameter<double>("wall_top_z", 0.0);
    declare_parameter<std::vector<double>>("base_xyz", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter<std::vector<double>>("base_rpy", std::vector<double>{0.0, 0.0, 0.0});

    client_ = create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
  }

  bool run()
  {
    std::string global_frame = get_parameter("global_frame").as_string();
    std::vector<double> center_vec = get_parameter("scan_center").as_double_array();

    if (center_vec.size() != 3) {
      RCLCPP_FATAL(get_logger(),
        "scan_center must contain 3 values, got %zu", center_vec.size());
      return false;
    }

    Eigen::Vector3d center(center_vec[0], center_vec[1], center_vec[2]);
    ur_automata_scene::SceneOptions opt;
    opt.platform_mesh   = get_parameter("platform_mesh").as_string();
    opt.stem_base_enabled  = get_parameter("keepout_stem_base_enabled").as_bool();
    opt.stem_base_diameter = get_parameter("keepout_stem_base_diameter").as_double();
    opt.stem_base_height   = get_parameter("keepout_stem_base_height").as_double();
    opt.stem_enabled       = get_parameter("keepout_stem_enabled").as_bool();
    opt.stem_diameter      = get_parameter("keepout_stem_diameter").as_double();
    opt.stem_height        = get_parameter("keepout_stem_height").as_double();
    opt.disk_enabled       = get_parameter("keepout_disk_enabled").as_bool();
    opt.disk_diameter      = get_parameter("keepout_disk_diameter").as_double();
    opt.disk_height        = get_parameter("keepout_disk_height").as_double();
    opt.riser_enabled      = get_parameter("keepout_riser_enabled").as_bool();
    opt.riser_diameter     = get_parameter("keepout_riser_diameter").as_double();
    opt.riser_height       = get_parameter("keepout_riser_height").as_double();
    opt.ring_enabled        = get_parameter("keepout_ring_enabled").as_bool();
    opt.ring_inner_diameter = get_parameter("keepout_ring_inner_diameter").as_double();
    opt.ring_outer_diameter = get_parameter("keepout_ring_outer_diameter").as_double();
    opt.ring_height         = get_parameter("keepout_ring_height").as_double();
    opt.support_enabled    = get_parameter("keepout_support_enabled").as_bool();
    opt.support_margin     = get_parameter("keepout_support_margin").as_double();
    opt.wall_back_y     = get_parameter("wall_back_y").as_double();
    opt.wall_left_x     = get_parameter("wall_left_x").as_double();
    opt.wall_right_x    = get_parameter("wall_right_x").as_double();
    opt.wall_top_z      = get_parameter("wall_top_z").as_double();
    std::vector<double> base_xyz = get_parameter("base_xyz").as_double_array();
    std::vector<double> base_rpy = get_parameter("base_rpy").as_double_array();
    if (base_xyz.size() != 3 || base_rpy.size() != 3) {
      RCLCPP_FATAL(get_logger(), "base_xyz and base_rpy must contain 3 values each");
      return false;
    }
    opt.base_xyz = Eigen::Vector3d(base_xyz[0], base_xyz[1], base_xyz[2]);
    opt.base_rpy = Eigen::Vector3d(base_rpy[0], base_rpy[1], base_rpy[2]);

    RCLCPP_INFO(get_logger(), "Waiting for /apply_planning_scene service ...");
    std::chrono::seconds wait_period(1);
    while (!client_->wait_for_service(wait_period)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(get_logger(), "Interrupted while waiting for the service.");
        return false;
      }
      RCLCPP_INFO(get_logger(), "Service not available yet, retrying ...");
    }

    moveit_msgs::msg::PlanningScene scene =
        ur_automata_scene::build_scan_scene(global_frame, center, now(), opt);

    std::shared_ptr<moveit_msgs::srv::ApplyPlanningScene::Request> request =
        std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene = scene;

    RCLCPP_INFO(
      get_logger(),
      "Applying scene: %zu objects in frame '%s', center [%.3f, %.3f, %.3f], "
      "walls back %.2f left %.2f right %.2f top %.2f, "
      "base [%.3f, %.3f, %.3f] rpy [%.3f, %.3f, %.3f]%s",
      scene.world.collision_objects.size(), global_frame.c_str(),
      center.x(), center.y(), center.z(),
      opt.wall_back_y, opt.wall_left_x, opt.wall_right_x, opt.wall_top_z,
      opt.base_xyz.x(), opt.base_xyz.y(), opt.base_xyz.z(),
      opt.base_rpy.x(), opt.base_rpy.y(), opt.base_rpy.z(),
      (opt.base_xyz.isZero() && opt.base_rpy.isZero()) ? "" : " (mounting wall)");

    RCLCPP_INFO(
      get_logger(),
      "Keep-out: stem_base %s (d %.3f h %.3f) | stem %s (d %.3f h %.3f) | disk %s (d %.3f h %.3f) | "
      "riser %s (d %.3f h %.3f) | support %s (margin %.3f) | ring %s (d %.3f..%.3f h %.3f)",
      opt.stem_base_enabled ? "ON" : "off", opt.stem_base_diameter, opt.stem_base_height,
      opt.stem_enabled ? "ON" : "off", opt.stem_diameter, opt.stem_height,
      opt.disk_enabled ? "ON" : "off", opt.disk_diameter, opt.disk_height,
      opt.riser_enabled ? "ON" : "off", opt.riser_diameter, opt.riser_height,
      opt.support_enabled ? "ON" : "off", opt.support_margin,
      opt.ring_enabled ? "ON" : "off", opt.ring_inner_diameter, opt.ring_outer_diameter,
      opt.ring_height);

    // At startup the answer can get lost: the same scene is sent again.
    std::shared_ptr<moveit_msgs::srv::ApplyPlanningScene::Response> response;
    while (!response) {
      auto future = client_->async_send_request(request);
      rclcpp::FutureReturnCode wait_result =
          rclcpp::spin_until_future_complete(get_node_base_interface(), future, std::chrono::seconds(5));
      if (wait_result == rclcpp::FutureReturnCode::SUCCESS) {
        response = future.get();
      } else if (wait_result == rclcpp::FutureReturnCode::TIMEOUT) {
        RCLCPP_WARN(get_logger(), "No answer from /apply_planning_scene in 5 s: sending the scene again.");
        client_->remove_pending_request(future);
      } else {
        RCLCPP_ERROR(get_logger(), "Call to /apply_planning_scene failed.");
        return false;
      }
    }

    if (!response->success) {
      RCLCPP_ERROR(get_logger(), "/apply_planning_scene returned success=false.");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Scene applied successfully.");
    return true;
  }

private:
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<ScenePublisherNode> node = std::make_shared<ScenePublisherNode>();
  bool ok = node->run();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
