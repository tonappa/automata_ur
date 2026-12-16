// Puts robot1 (the other robot of the cell) in the MoveIt scene as collision
// objects: shapes from the <collision> meshes of its URDF, poses from TF.
// One object per link, id = its TF frame (robot1/Link3, ...). docs/domain_bridge.md

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <urdf/model.h>

#include "ur_automata_scene/scan_scene_builder.hpp"

using moveit_msgs::msg::CollisionObject;
using moveit_msgs::srv::ApplyPlanningScene;

// robot1 is sent again only when a link moved more than this.
static const double MIN_MOVE_M = 0.002;
static const double MIN_TURN_RAD = 0.005;

static bool pose_changed(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  const Eigen::Vector3d pa(a.position.x, a.position.y, a.position.z);
  const Eigen::Vector3d pb(b.position.x, b.position.y, b.position.z);
  const Eigen::Quaterniond qa(a.orientation.w, a.orientation.x, a.orientation.y, a.orientation.z);
  const Eigen::Quaterniond qb(b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z);
  return (pa - pb).norm() > MIN_MOVE_M || qa.angularDistance(qb) > MIN_TURN_RAD;
}

class Robot1SceneNode : public rclcpp::Node
{
public:
  Robot1SceneNode()
  : Node("robot1_scene_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    global_frame_ = declare_parameter<std::string>("global_frame", "world");
    client_ = create_client<ApplyPlanningScene>("/apply_planning_scene");
    description_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot1/robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) { load_shapes(msg->data); });
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { update(); });
  }

private:
  // One collision object per link with a collision mesh.
  void load_shapes(const std::string & urdf_text)
  {
    if (!objects_.empty()) return;
    urdf::Model robot1;
    if (!robot1.initString(urdf_text)) {
      RCLCPP_ERROR(get_logger(), "URDF of robot1 not valid: robot1 is not in the MoveIt scene.");
      return;
    }
    for (const auto & entry : robot1.links_) {
      const urdf::CollisionSharedPtr collision = entry.second->collision;
      if (!collision || !collision->geometry) continue;
      const std::string id = "robot1/" + entry.first;
      if (collision->geometry->type != urdf::Geometry::MESH) {
        RCLCPP_ERROR(get_logger(), "%s: only collision meshes are supported, link ignored.", id.c_str());
        continue;
      }
      const auto mesh = std::static_pointer_cast<urdf::Mesh>(collision->geometry);
      const shape_msgs::msg::Mesh shape = ur_automata_scene::load_mesh_msg(
        mesh->filename, Eigen::Vector3d(mesh->scale.x, mesh->scale.y, mesh->scale.z));
      if (shape.triangles.empty()) {
        RCLCPP_ERROR(get_logger(), "%s: mesh not found: %s", id.c_str(), mesh->filename.c_str());
        continue;
      }
      // Mesh pose in the link frame; the link frame itself comes from TF.
      geometry_msgs::msg::Pose mesh_pose;
      mesh_pose.position.x = collision->origin.position.x;
      mesh_pose.position.y = collision->origin.position.y;
      mesh_pose.position.z = collision->origin.position.z;
      collision->origin.rotation.getQuaternion(mesh_pose.orientation.x, mesh_pose.orientation.y,
                                               mesh_pose.orientation.z, mesh_pose.orientation.w);
      CollisionObject object;
      object.id = id;
      object.header.frame_id = global_frame_;
      object.meshes.push_back(shape);
      object.mesh_poses.push_back(mesh_pose);
      objects_.push_back(object);
    }
  }

  void update()
  {
    if (objects_.empty() || request_pending_ || !client_->service_is_ready()) return;

    std::vector<geometry_msgs::msg::Pose> poses;
    bool changed = !added_;
    for (size_t k = 0; k < objects_.size(); ++k) {
      geometry_msgs::msg::Pose pose;
      try {
        const auto tf = tf_buffer_.lookupTransform(global_frame_, objects_[k].id, tf2::TimePointZero).transform;
        pose.position.x = tf.translation.x;
        pose.position.y = tf.translation.y;
        pose.position.z = tf.translation.z;
        pose.orientation = tf.rotation;
      } catch (const tf2::TransformException &) {
        return;   // robot1 has not published its joints yet
      }
      if (added_ && pose_changed(pose, sent_poses_[k])) changed = true;
      poses.push_back(pose);
    }
    if (!changed) return;

    auto request = std::make_shared<ApplyPlanningScene::Request>();
    request->scene.is_diff = true;
    request->scene.robot_state.is_diff = true;
    for (size_t k = 0; k < objects_.size(); ++k) {
      CollisionObject object;
      if (added_) {
        object.id = objects_[k].id;
        object.header = objects_[k].header;
        object.operation = CollisionObject::MOVE;   // pose only, the shapes are already there
      } else {
        object = objects_[k];
        object.operation = CollisionObject::ADD;
        // Invisible in RViz (alpha 0): its RobotModel display already draws the same
        // meshes, and follows robot1 without steps.
        moveit_msgs::msg::ObjectColor color;
        color.id = object.id;
        color.color.a = 0.0f;
        request->scene.object_colors.push_back(color);
      }
      object.pose = poses[k];
      request->scene.world.collision_objects.push_back(object);
    }

    request_pending_ = true;
    client_->async_send_request(request,
      [this, poses](rclcpp::Client<ApplyPlanningScene>::SharedFuture future) {
        request_pending_ = false;
        if (!future.get()->success) {
          RCLCPP_ERROR(get_logger(), "robot1 not updated in the MoveIt scene.");
          return;
        }
        if (!added_) {
          RCLCPP_INFO(get_logger(), "robot1 is in the MoveIt scene: %zu collision objects.", objects_.size());
        }
        added_ = true;
        sent_poses_ = poses;
      });
  }

  std::string global_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Client<ApplyPlanningScene>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<CollisionObject> objects_;
  std::vector<geometry_msgs::msg::Pose> sent_poses_;   // last poses accepted by MoveIt
  bool added_ = false;
  bool request_pending_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot1SceneNode>());
  rclcpp::shutdown();
  return 0;
}
