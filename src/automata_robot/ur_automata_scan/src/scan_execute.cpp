// scan_tsp_node, mode:=execute: loads and checks plan_file, then runs one scan per
// object received on start_topic, with the photo handshake (scan3d: topics).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <nlohmann/json.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "ur_automata_scan/frustum_markers.hpp"
#include "ur_automata_scan/robot1_watch.hpp"
#include "scan_tsp_node.hpp"

static std::atomic<bool> g_scan_running{false};    // a scan is being executed
static std::atomic<bool> g_photo_done{false};      // the camera finished the photo we wait for
static std::mutex g_start_mutex;
static std::string g_start_object;                 // object name from start_topic, "" = none
static std::mutex g_photo_mutex;
static std::string g_photo_object;                 // photo we wait for: object name ...
static int g_photo_waypoint = 0;                   // ... and waypoint number, 0 = none

// Camera state (JSON) on status_topic: sets g_photo_done on "measure_complete"
// for the object and waypoint we wait for.
static void on_camera_status(const std_msgs::msg::String::SharedPtr msg)
{
  nlohmann::json status = nlohmann::json::parse(msg->data, nullptr, false);   // false: no exceptions
  if (status.is_discarded() || !status.is_object()) {
    std::printf("        stato camera non valido (non JSON): %s\n", msg->data.c_str());
    std::fflush(stdout);
    return;
  }
  if (!status.contains("state") || !status["state"].is_string()) return;
  if (status["state"].get<std::string>() != "measure_complete") return;
  if (!status.contains("object") || !status["object"].is_string()) return;
  if (!status.contains("waypoint") || !status["waypoint"].is_number_integer()) return;

  std::lock_guard<std::mutex> lock(g_photo_mutex);
  if (g_photo_waypoint > 0 && status["object"].get<std::string>() == g_photo_object &&
      status["waypoint"].get<int>() == g_photo_waypoint) {
    g_photo_done = true;
  }
}

int ScanTsp::run_execute()
{
  const auto load_t0 = std::chrono::steady_clock::now();
  ScanPlan saved;
  std::string error;
  if (!load_plan(plan_path, saved, error)) {
    std::fprintf(stderr, "Piano non leggibile: %s\nPianificare con mode:=plan.\n", error.c_str());
    return shutdown(1);
  }
  const double load_s = seconds_since(load_t0);
  const auto check_t0 = std::chrono::steady_clock::now();
  const PlanData & d = saved.data;
  const ScanRecording & rec = saved.recording;
  std::printf("Piano: %s (%s, ordine %s)  %zu movimenti, %d/%d waypoint\n", plan_path.c_str(),
              rec.created.c_str(), d.method.c_str(), rec.segments.size(),
              rec.waypoints_reached, rec.waypoints_total);

  std::vector<std::string> reasons;
  char buf[256];
  if (rec.planning_group != planning_group || rec.end_effector_link != ee_link || rec.global_frame != global_frame) {
    reasons.push_back("gruppo, end effector o frame diversi da quelli attuali");
  }
  if (d.joint_names != joint_names) reasons.push_back("giunti del gruppo diversi da quelli del modello");
  for (const auto & kv : waypoint_params) {
    auto it = d.waypoint_params.find(kv.first);
    if (it == d.waypoint_params.end() || it->second != kv.second) {
      std::snprintf(buf, sizeof(buf), "parametro %s: nel piano %s, ora %s", kv.first.c_str(),
                    it == d.waypoint_params.end() ? "assente" : it->second.c_str(), kv.second.c_str());
      reasons.push_back(buf);
    }
  }
  if (d.waypoints.size() != waypoint_values.size()) {
    std::snprintf(buf, sizeof(buf), "waypoint: %zu nel piano, %zu ora", d.waypoints.size(), waypoint_values.size());
    reasons.push_back(buf);
  } else {
    int moved = 0;
    for (size_t i = 0; i < waypoint_values.size(); ++i) {
      const std::vector<double> & a = d.waypoints[i];
      const std::vector<double> & b = waypoint_values[i];
      double dist = std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
      double angle = Eigen::Quaterniond(a[6], a[3], a[4], a[5]).angularDistance(Eigen::Quaterniond(b[6], b[3], b[4], b[5]));
      if (dist > 0.001 || angle > M_PI / 180.0) ++moved;
    }
    if (moved > 0) {
      std::snprintf(buf, sizeof(buf), "%d waypoint in posizione diversa (centro o raggio della sfera cambiati)", moved);
      reasons.push_back(buf);
    }
  }
  if (std::abs(d.scaling - scaling) > 1e-6) {
    std::snprintf(buf, sizeof(buf), "trajectory_scaling_factor: nel piano %.3f, ora %.3f", d.scaling, scaling);
    reasons.push_back(buf);
  }
  for (size_t k = 0; k < joint_names.size() && k < d.max_velocity.size() && k < d.max_acceleration.size(); ++k) {
    if (std::abs(d.max_velocity[k] - max_velocity[k]) > 1e-6 ||
        std::abs(d.max_acceleration[k] - max_acceleration[k]) > 1e-6) {
      std::snprintf(buf, sizeof(buf), "limiti di velocita'/accelerazione di %s cambiati", joint_names[k].c_str());
      reasons.push_back(buf);
    }
  }
  if (d.start_joints.size() != current_joints.size()) {
    reasons.push_back("stato iniziale del piano assente o con un numero di giunti diverso");
  }
  if (!scene) {
    reasons.push_back("planning scene non disponibile: impossibile controllare scena e collisioni");
  } else {
    std::map<std::string, std::vector<double>> now_boxes;
    for (const SceneObjectBox & b : scene_boxes(*scene)) now_boxes[b.id] = b.box;
    std::set<std::string> saved_ids;
    for (const SceneObjectBox & b : d.scene) {
      saved_ids.insert(b.id);
      auto it = now_boxes.find(b.id);
      if (it == now_boxes.end()) {
        reasons.push_back("oggetto '" + b.id + "' della scena non c'e' piu'");
        continue;
      }
      double worst = 0.0;
      for (size_t k = 0; k < 6; ++k) worst = std::max(worst, std::abs(it->second[k] - b.box[k]));
      if (worst > 0.001) {
        std::snprintf(buf, sizeof(buf), "oggetto '%s' spostato o cambiato (%.1f mm)", b.id.c_str(), worst * 1000.0);
        reasons.push_back(buf);
      }
    }
    for (const auto & kv : now_boxes) {
      if (saved_ids.count(kv.first) == 0) reasons.push_back("oggetto '" + kv.first + "' nuovo nella scena");
    }
  }
  // Camera poses with the current model, joints known, no collisions.
  int camera_mismatches = 0;
  bool joints_known = true;
  std::string collision_at;
  for (const RecordedSegment & seg : rec.segments) {
    for (const std::string & name : seg.joint_names) {
      if (!model->hasJointModel(name)) joints_known = false;
    }
    if (!joints_known) break;
    if (seg.camera_pose.size() == 7) {
      Eigen::Isometry3d camera;
      camera_pose_of(seg, camera);
      const Eigen::Vector3d p(seg.camera_pose[0], seg.camera_pose[1], seg.camera_pose[2]);
      const Eigen::Quaterniond q(seg.camera_pose[6], seg.camera_pose[3], seg.camera_pose[4], seg.camera_pose[5]);
      if ((camera.translation() - p).norm() > 0.002 ||
          Eigen::Quaterniond(camera.linear()).angularDistance(q) > M_PI / 180.0) {
        ++camera_mismatches;
      }
    }
    if (scene && collision_at.empty()) {
      moveit::core::RobotState st(*current);
      for (const RecordedPoint & p : seg.points) {
        st.setVariablePositions(seg.joint_names, p.positions);
        st.update();
        if (scene->isStateColliding(st, planning_group)) {
          std::snprintf(buf, sizeof(buf), "il movimento '%s' (t = %.2f s) collide con la scena attuale",
                        seg.label.c_str(), p.time);
          collision_at = buf;
          break;
        }
      }
    }
  }
  if (!joints_known) reasons.push_back("il piano usa giunti assenti nel modello");
  if (camera_mismatches > 0) {
    std::snprintf(buf, sizeof(buf), "%d waypoint: la camera non torna con il modello attuale (TCP, end effector "
                  "o base cambiati)", camera_mismatches);
    reasons.push_back(buf);
  }
  if (!collision_at.empty()) reasons.push_back(collision_at);
  const double check_s = seconds_since(check_t0);

  if (!reasons.empty()) {
    std::fprintf(stderr, "\nPiano NON riutilizzabile:\n");
    for (const std::string & r : reasons) std::fprintf(stderr, "  - %s\n", r.c_str());
    std::fprintf(stderr, "Ripianificare con mode:=plan plan_file:=<nuovo file> (docs/scan.md).\n");
    return shutdown(1);
  }
  double motion_s = 0.0;
  for (const RecordedSegment & seg : rec.segments) motion_s += seg.points.back().time / speed;
  std::printf("Controlli superati. Caricamento %.3f s, controlli %.3f s. Movimenti del piano: %.1f s (speed %.2f)\n",
              load_s, check_s, motion_s, speed);

  // Photo numbers: 1 at the north pole ... N at the south pole, ring by ring,
  // counterclockwise from +X inside a ring.
  std::vector<int> visited;
  for (const RecordedSegment & seg : rec.segments) {
    if (seg.waypoint >= 0) visited.push_back(seg.waypoint);
  }
  auto azimuth = [&](int w) {
    double a = std::atan2(d.waypoints[w][1] - cfg.center.y(), d.waypoints[w][0] - cfg.center.x());
    if (a < 0.0) a += 2.0 * M_PI;
    return a;
  };
  std::sort(visited.begin(), visited.end(), [&](int a, int b) {
    const double za = d.waypoints[a][2];
    const double zb = d.waypoints[b][2];
    if (std::abs(za - zb) > 0.001) return za > zb;   // different rings: higher first
    return azimuth(a) < azimuth(b);
  });
  std::map<int, int> photo_number;   // waypoint index -> photo number (1..N)
  for (size_t k = 0; k < visited.size(); ++k) photo_number[visited[k]] = static_cast<int>(k) + 1;
  std::printf("Foto numerate da 1 (polo nord) a %zu (polo sud).\n", visited.size());

  auto capture_pub  = node->create_publisher<std_msgs::msg::String>(capture_topic, 10);
  auto done_pub     = node->create_publisher<std_msgs::msg::String>(done_topic, 10);
  auto start_sub = node->create_subscription<std_msgs::msg::String>(
    start_topic, 10, [](const std_msgs::msg::String::SharedPtr msg) {
      if (g_scan_running.load()) {
        std::printf("Start '%s' ignorato: scansione in corso.\n", msg->data.c_str());
        std::fflush(stdout);
        return;
      }
      std::lock_guard<std::mutex> lock(g_start_mutex);
      g_start_object = msg->data;
    });
  auto status_sub = node->create_subscription<std_msgs::msg::String>(status_topic, 10, on_camera_status);

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr light_pub;
  if (!light_topic.empty()) {
    light_pub = node->create_publisher<std_msgs::msg::Bool>(light_topic, 10);
  }
  auto set_lights = [&](bool on) {
    if (!light_pub) return;
    if (light_pub->get_subscription_count() == 0) {
      std::fprintf(stderr, "Nessuno ascolta su %s (ur_io_ros2_manager avviato?): luci non comandate.\n",
                   light_topic.c_str());
      return;
    }
    std_msgs::msg::Bool msg;
    msg.data = on;
    light_pub->publish(msg);
    std::printf("Luci %s (%s)\n", on ? "accese" : "spente", light_topic.c_str());
    std::fflush(stdout);
  };
  // Lights off at startup (Ctrl+C mid-scan leaves them on). Wait up to 5 s for
  // the subscriber, or the message is lost.
  if (light_pub) {
    const auto wait_t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() && light_pub->get_subscription_count() == 0 && seconds_since(wait_t0) < 5.0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    set_lights(false);
  }

  std::printf("Topic: start %s | capture %s | status %s | done %s | light %s | wait_for_next %s\n",
              start_topic.c_str(), capture_topic.c_str(), status_topic.c_str(),
              done_topic.c_str(), light_topic.empty() ? "(none)" : light_topic.c_str(),
              wait_for_next ? "true" : "false");

  std::unique_ptr<Robot1Watch> robot1;
  if (robot1_min_distance > 0.0) {
    robot1 = std::make_unique<Robot1Watch>(node, model, planning_group, global_frame, robot1_min_distance);
  }
  // Waits until robot1 leaves the way of a motion. Returns the seconds waited.
  bool robot1_old_pose = false;
  auto wait_for_robot1 = [&](const std::vector<std::string> & names,
                             const std::vector<std::vector<double>> & positions) {
    if (!robot1) return 0.0;
    if (robot1->visible()) {
      const double age = robot1->pose_age();
      if (age > 2.0 && !robot1_old_pose) {
        std::printf("robot1 NON pubblica piu' la sua posizione (da %.0f s): uso l'ultima ricevuta.\n", age);
      }
      robot1_old_pose = age > 2.0;
    }
    const auto wait_t0 = std::chrono::steady_clock::now();
    bool waiting = false;
    std::string reason;
    while (rclcpp::ok() && robot1->blocks(*current, names, positions, reason)) {
      if (!waiting) {
        std::printf("        robot1 sul prossimo movimento (%s): attendo che vada via...\n", reason.c_str());
        std::fflush(stdout);
        waiting = true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    if (!waiting) return 0.0;
    const double waited = seconds_since(wait_t0);
    if (rclcpp::ok()) std::printf("        via libera (%.1f s)\n", waited);
    std::fflush(stdout);
    return waited;
  };

  visualization_msgs::msg::MarkerArray markers = make_frustum_markers(rec, global_frame);
  publish_first_frustums(markers_pub, markers);

  while (rclcpp::ok()) {
    std::printf("\nIn attesa dell'oggetto su %s, es.:\n"
                "  ros2 topic pub --once %s std_msgs/msg/String \"{data: object_1}\"\n",
                start_topic.c_str(), start_topic.c_str());
    std::fflush(stdout);
    std::string object_name;
    while (rclcpp::ok() && object_name.empty()) {
      {
        std::lock_guard<std::mutex> lock(g_start_mutex);
        object_name = g_start_object;
        g_start_object.clear();
      }
      if (object_name.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!rclcpp::ok()) break;
    g_scan_running = true;
    std::printf("\n=== Scansione di '%s' ===\n", object_name.c_str());
    std::fflush(stdout);
    set_lights(true);

    markers = make_frustum_markers(rec, global_frame);
    markers_pub->publish(markers);

    robot1_old_pose = false;
    if (robot1 && !robot1->visible()) {
      std::printf("robot1 NON visibile (non pubblica i suoi giunti): scansione senza controllo su robot1.\n");
    }

    // Not in the start state of the plan: go there first (not counted in the time).
    bool move_to_start = false;
    moveit::core::RobotStatePtr now_ptr = move_group->getCurrentState(5.0);
    if (now_ptr) {
      std::vector<double> now_joints;
      now_ptr->copyJointGroupPositions(jmg, now_joints);
      for (size_t k = 0; k < now_joints.size() && k < d.start_joints.size(); ++k) {
        if (std::abs(d.start_joints[k] - now_joints[k]) > start_tolerance) move_to_start = true;
      }
    } else {
      move_to_start = true;   // state unknown
    }
    bool completed = true;
    if (move_to_start) {
      std::printf("Vado nello stato iniziale del piano...\n");
      std::fflush(stdout);
      wait_for_robot1(d.joint_names, {d.start_joints});
      move_group->setMaxVelocityScalingFactor(scaling * speed);
      move_group->setMaxAccelerationScalingFactor(scaling * speed);
      move_group->setStartStateToCurrentState();
      move_group->setJointValueTarget(d.start_joints);
      MoveGroup::Plan start_plan;
      bool start_ok = false;
      const std::string pipelines[2][2] = {{"pilz_industrial_motion_planner", "PTP"},
                                           {"ompl", "RRTConnectkConfigDefault"}};
      for (const auto & pipeline : pipelines) {
        move_group->setPlanningPipelineId(pipeline[0]);
        move_group->setPlannerId(pipeline[1]);
        if (move_group->plan(start_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
          std::vector<std::vector<double>> positions;
          for (const auto & point : start_plan.trajectory.joint_trajectory.points) {
            positions.push_back(point.positions);
          }
          wait_for_robot1(start_plan.trajectory.joint_trajectory.joint_names, positions);
          start_ok = move_group->execute(start_plan) == moveit::core::MoveItErrorCode::SUCCESS;
          break;
        }
      }
      if (start_ok) {
        std::printf("Robot nello stato iniziale del piano.\n");
      } else {
        std::fprintf(stderr, "Impossibile portare il robot nello stato iniziale del piano.\n");
        completed = false;
      }
      std::fflush(stdout);
    }

    const auto exec_t0 = std::chrono::steady_clock::now();
    double photo_wait_s = 0.0;
    double robot1_wait_s = 0.0;
    int waypoints_done = 0;
    for (size_t k = 0; completed && k < rec.segments.size(); ++k) {
      std::vector<std::vector<double>> positions;
      for (const RecordedPoint & p : rec.segments[k].points) positions.push_back(p.positions);
      // robot1 is checked again after a pause: always right before the motion.
      do {
        while (g_paused.load() && rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        robot1_wait_s += wait_for_robot1(rec.segments[k].joint_names, positions);
      } while (g_paused.load() && rclcpp::ok());
      if (!rclcpp::ok()) {
        completed = false;
        break;
      }
      const RecordedSegment seg = scale_segment_speed(rec.segments[k], speed);
      moveit_msgs::msg::RobotTrajectory traj;
      traj.joint_trajectory.joint_names = seg.joint_names;
      for (const RecordedPoint & p : seg.points) {
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions       = p.positions;
        point.velocities      = p.velocities;
        point.accelerations   = p.accelerations;
        point.time_from_start = rclcpp::Duration::from_seconds(p.time);
        traj.joint_trajectory.points.push_back(point);
      }
      if (move_group->execute(traj) != moveit::core::MoveItErrorCode::SUCCESS) {
        std::fprintf(stderr, "Movimento %zu/%zu ('%s') non eseguito: esecuzione interrotta.\n",
                     k + 1, rec.segments.size(), seg.label.c_str());
        completed = false;
        break;
      }
      std::printf("  %3zu/%zu  %-14s  (%.1f s)\n", k + 1, rec.segments.size(), seg.label.c_str(),
                  seconds_since(exec_t0));
      if (seg.waypoint >= 0) {
        ++waypoints_done;
        set_frustum_reached(markers, k);
        markers_pub->publish(markers);
        const int n = photo_number[seg.waypoint];
        const geometry_msgs::msg::Pose live = move_group->getCurrentPose("ee_optical_frame").pose;
        const std::vector<double> c = {live.position.x, live.position.y, live.position.z,
                                       live.orientation.x, live.orientation.y, live.orientation.z, live.orientation.w};

        // Set before the request, so an older "measure_complete" does not count.
        {
          std::lock_guard<std::mutex> lock(g_photo_mutex);
          g_photo_object = object_name;
          g_photo_waypoint = n;
          g_photo_done = false;
        }

        char text[512];
        std::snprintf(text, sizeof(text),
                      "acquire: %s; camera pose: [%.4f, %.4f, %.4f, %.5f, %.5f, %.5f, %.5f]; waypoint_%d",//; exposure_us: 70000",
                      object_name.c_str(), c[0], c[1], c[2], c[3], c[4], c[5], c[6], n);
        std_msgs::msg::String msg;
        msg.data = text;
        capture_pub->publish(msg);
        std::printf("        -> %s (foto %d/%zu)\n", text, waypoints_done, visited.size());
        std::fflush(stdout);

        if (wait_for_next) {
          std::printf("        attendo measure_complete su %s ...\n", status_topic.c_str());
          std::fflush(stdout);
          const auto wait_t0 = std::chrono::steady_clock::now();
          while (!g_photo_done.load() && rclcpp::ok()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          }
          const double waited = seconds_since(wait_t0);
          photo_wait_s += waited;
          std::printf("        foto fatta (%.1f s)\n", waited);
        }
        {
          std::lock_guard<std::mutex> lock(g_photo_mutex);
          g_photo_waypoint = 0;
        }
      }
      std::fflush(stdout);
    }

    // Lights off, then done.
    set_lights(false);
    // A complete scan only: the camera app processes the photos of the object.
    if (completed) {
      std_msgs::msg::String process_msg;
      process_msg.data = "start_process: " + object_name;
      capture_pub->publish(process_msg);
      std::printf("-> %s\n", process_msg.data.c_str());
    }
    std_msgs::msg::String done_msg;
    done_msg.data = "scan3D " + object_name;
    if (!completed) done_msg.data += " ERROR";
    done_pub->publish(done_msg);
    const double total_s = seconds_since(exec_t0);
    std::printf("\nScansione di '%s' %s: %d/%zu foto in %.1f s (movimento %.1f s + attesa foto %.1f s) "
                "-> %s\n",
                object_name.c_str(), completed ? "completata" : "INTERROTTA", waypoints_done, visited.size(),
                total_s, total_s - photo_wait_s - robot1_wait_s, photo_wait_s, done_msg.data.c_str());
    if (robot1_wait_s > 0.0) std::printf("Attesa di robot1: %.1f s\n", robot1_wait_s);
    std::fflush(stdout);
    g_scan_running = false;
  }
  return shutdown(0);
}
