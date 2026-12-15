// scan_tsp_node, mode:=plan: IK candidates of the waypoints, visit order, IK
// configurations (DP), motions planned with MoveIt, plan saved to plan_file.
// The robot does not move. Method: package README.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include <moveit_msgs/msg/robot_trajectory.hpp>

#include "ur_automata_scan/route_solver.hpp"
#include "ur_automata_scan/scan_common.hpp"
#include "ur_automata_scan/scan_sequence_planner.hpp"
#include "ur_automata_scan/tsp_planning.hpp"
#include "scan_tsp_node.hpp"

// One planned motion; a segment of the tour is one leg, or two through a recovery pose.
struct Leg {
  std::string label;
  int waypoint = -1;                 // waypoint reached at the end, -1 = none
  moveit_msgs::msg::RobotTrajectory trajectory;
  std::string planner;
  double duration = 0.0;             // s
  double joint_motion = 0.0;         // sum over joints of the path length (rad)
};

struct Segment {
  bool ok = false;
  bool via_recovery = false;         // direct motion not plannable: through a recovery pose
  std::vector<Leg> legs;
  double duration() const
  {
    double t = 0.0;
    for (const Leg & leg : legs) t += leg.duration;
    return t;
  }
};

static double trajectory_joint_motion(const moveit_msgs::msg::RobotTrajectory & traj)
{
  double total = 0.0;
  const auto & points = traj.joint_trajectory.points;
  for (size_t k = 1; k < points.size(); ++k) {
    for (size_t j = 0; j < points[k].positions.size() && j < points[k - 1].positions.size(); ++j) {
      total += std::abs(points[k].positions[j] - points[k - 1].positions[j]);
    }
  }
  return total;
}

struct PlanContext {
  MoveGroup * move_group = nullptr;
  const moveit::core::JointModelGroup * jmg = nullptr;
  moveit::core::RobotState * reference = nullptr;
  std::vector<PlannerChoice> planners;
  std::vector<PlannerChoice> retry_planners;
  std::vector<double> retry_times;
  double planning_time = 5.0;
  rclcpp::Logger logger = rclcpp::get_logger("scan_tsp_node");
};

// Plans one motion between two joint configurations: planner chain, then retries.
static bool plan_leg(PlanContext & ctx, const std::vector<double> & from, const std::vector<double> & to,
                     Leg & leg)
{
  MoveGroup & mg = *ctx.move_group;
  moveit::core::RobotState start(*ctx.reference);
  start.setJointGroupPositions(ctx.jmg, from);
  start.update();
  moveit::core::RobotState goal(*ctx.reference);
  goal.setJointGroupPositions(ctx.jmg, to);
  goal.update();

  mg.setStartState(start);
  mg.clearPathConstraints();
  mg.clearPoseTargets();
  mg.setJointValueTarget(goal);
  mg.setPlanningTime(ctx.planning_time);

  MoveGroup::Plan plan;
  bool ok = plan_with_fallback(mg, plan, ctx.planners, ctx.logger, &leg.planner);
  for (double retry_time : ctx.retry_times) {
    if (ok) break;
    mg.setPlanningTime(retry_time);
    ok = plan_with_fallback(mg, plan, ctx.retry_planners, ctx.logger, &leg.planner);
  }
  mg.setPlanningTime(ctx.planning_time);
  if (!ok || plan.trajectory.joint_trajectory.points.empty()) return false;

  leg.trajectory = plan.trajectory;
  leg.duration = rclcpp::Duration(plan.trajectory.joint_trajectory.points.back().time_from_start).seconds();
  leg.joint_motion = trajectory_joint_motion(plan.trajectory);
  return true;
}

// Every IK candidate has a global id; START (current state) and HOME are the
// fixed ends of the tour.
constexpr int START = -1;
constexpr int HOME  = -2;

struct CandidateTable {
  std::vector<int> first_id;                 // per waypoint: global id of its candidate 0
  std::vector<std::pair<int, int>> owner;    // per global id: (waypoint, candidate)
  std::vector<const std::vector<double> *> joints;
};

int ScanTsp::run_plan()
{
  const auto plan_t0 = std::chrono::steady_clock::now();

  // --- 1. IK candidates ---
  EnumSettings es;
  es.group = planning_group;
  es.ee_link = ee_link;
  es.center = cfg.center;
  es.radius = cfg.radius;
  es.pitch_offsets = build_pitch_offsets_rad(node->get_parameter("scan_pitch_search_range_deg").as_double(),
                                             node->get_parameter("scan_pitch_search_step_deg").as_double());
  if (lock_pitch) es.pitch_offsets = {0.0};
  es.ik_timeout = node->get_parameter("scan_enum_ik_timeout").as_double();
  es.occlusion_check = node->get_parameter("scan_occlusion_check").as_bool();
  es.occlusion_disk_radius = node->get_parameter("scan_occlusion_disk_radius").as_double();
  es.occlusion_margin = node->get_parameter("scan_occlusion_margin").as_double();
  es.fallback_search = node->get_parameter("scan_fallback_search").as_bool();
  es.fallback_radius_mm = node->get_parameter("scan_fallback_radius_mm").as_double();
  const EnumResult cands = enumerate_candidates(es, waypoints, *current, scene);
  if (!rclcpp::ok()) return shutdown(1);

  std::vector<int> reachable;   // waypoints with at least one candidate
  int view_blocked = 0;
  CandidateTable table;
  table.first_id.assign(waypoints.size(), -1);
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (!cands.view_blocked_by[i].empty()) ++view_blocked;
    if (cands.layers[i].empty()) continue;
    reachable.push_back(static_cast<int>(i));
    table.first_id[i] = static_cast<int>(table.owner.size());
    for (size_t c = 0; c < cands.layers[i].size(); ++c) {
      table.owner.push_back({static_cast<int>(i), static_cast<int>(c)});
      table.joints.push_back(&cands.layers[i][c].joints);
    }
  }
  const int unreachable = static_cast<int>(waypoints.size() - reachable.size()) - view_blocked;
  std::printf("Candidati: %zu su %zu waypoint raggiungibili (%d vista coperta, %d irraggiungibili) in %.1f s\n",
              cands.total_candidates, reachable.size(), view_blocked, unreachable, cands.seconds);

  moveit::core::RobotState home_state(*current);
  home_state.setToDefaultValues(jmg, home_pose_name);
  std::vector<double> home_joints;
  home_state.copyJointGroupPositions(jmg, home_joints);

  auto joints_of = [&](int id) -> const std::vector<double> & {
    if (id == START) return current_joints;
    if (id == HOME) return home_joints;
    return *table.joints[id];
  };
  auto pitch_cost = [&](int id) -> double {
    if (id < 0) return 0.0;
    return pitch_bias * std::abs(cands.layers[table.owner[id].first][table.owner[id].second].pitch_offset_rad);
  };

  // --- Segment costs: measured duration when known, else PTP estimate ---
  std::vector<double> scaled_velocity, scaled_acceleration;
  for (size_t k = 0; k < max_velocity.size(); ++k) {
    scaled_velocity.push_back(max_velocity[k] * scaling);
    scaled_acceleration.push_back(max_acceleration[k] * scaling);
  }
  std::map<std::pair<int, int>, double> measured;    // (from id, to id) -> planned duration (s)
  std::map<std::pair<int, int>, bool> line_free;     // straight joint line checked: free or not
  auto estimate = [&](int a, int b) { return ptp_time(joints_of(a), joints_of(b), scaled_velocity, scaled_acceleration); };
  // Straight joint line a -> b collision-free? Checked once, then cached.
  auto line_check = [&](int a, int b) -> bool {
    auto it = line_free.find({a, b});
    if (it != line_free.end()) return it->second;
    bool is_free = segment_is_free(scene, *current, jmg, joints_of(a), joints_of(b));
    line_free[{a, b}] = is_free;
    return is_free;
  };
  auto segment_cost = [&](int a, int b) -> double {
    auto m = measured.find({a, b});
    if (m != measured.end()) return m->second;
    double t = estimate(a, b);
    auto f = line_free.find({a, b});
    if (f != line_free.end() && !f->second) t += blocked_penalty_s;
    return t;
  };

  // --- Planning context and cache of planned segments ---
  PlanContext ctx;
  ctx.move_group = move_group.get();
  ctx.jmg = jmg;
  ctx.reference = current.get();
  ctx.planning_time = planning_time;
  ctx.retry_times = node->get_parameter("scan_retry_planning_times").as_double_array();
  ctx.logger = node->get_logger();
  for (const std::string & name : planner_names) {
    PlannerChoice choice;
    if (resolve_planner(name, ompl_algorithm, choice)) ctx.planners.push_back(choice);
  }
  if (ctx.planners.empty()) {
    std::fprintf(stderr, "No valid planner in scan_planners.\n");
    return shutdown(1);
  }
  ctx.retry_planners = ctx.planners;
  for (PlannerChoice & choice : ctx.retry_planners) {
    if (choice.pipeline == "ompl") resolve_planner("ompl", retry_ompl_algorithm, choice);
  }
  std::map<std::pair<int, int>, Segment> planned;
  double moveit_seconds = 0.0;

  auto recovery_joints = [&](const std::string & name) {
    moveit::core::RobotState st(*current);
    st.setToDefaultValues(jmg, name);
    std::vector<double> q;
    st.copyJointGroupPositions(jmg, q);
    return q;
  };
  auto label_of = [&](int id) {
    if (id == HOME) return std::string("posa ") + home_pose_name;
    return "wp " + std::to_string(table.owner[id].first);
  };

  // Segment a -> b (cached): direct, else through the recovery pose of b's
  // hemisphere, else through home.
  auto plan_segment = [&](int a, int b) -> const Segment & {
    auto it = planned.find({a, b});
    if (it != planned.end()) return it->second;
    const auto t0 = std::chrono::steady_clock::now();
    Segment seg;
    Leg leg;
    leg.label = label_of(b);
    leg.waypoint = (b >= 0) ? table.owner[b].first : -1;
    if (plan_leg(ctx, joints_of(a), joints_of(b), leg)) {
      seg.ok = true;
      seg.legs.push_back(leg);
    } else {
      seg.via_recovery = true;
      std::vector<std::string> recovery_names;
      const bool lower = (b >= 0) && static_cast<size_t>(table.owner[b].first) >= upper_count;
      recovery_names.push_back(lower ? lower_home_pose_name : home_pose_name);
      if (recovery_names.front() != home_pose_name) recovery_names.push_back(home_pose_name);
      for (const std::string & name : recovery_names) {
        const std::vector<double> r = recovery_joints(name);
        Leg to_recovery, from_recovery = leg;
        to_recovery.label = "posa " + name;
        if (plan_leg(ctx, joints_of(a), r, to_recovery) &&
            plan_leg(ctx, r, joints_of(b), from_recovery)) {
          seg.ok = true;
          seg.legs = {to_recovery, from_recovery};
          break;
        }
      }
    }
    moveit_seconds += seconds_since(t0);
    return planned.emplace(std::make_pair(a, b), seg).first->second;
  };

  struct Tour {
    std::vector<int> ids;          // START, candidates..., HOME
    std::vector<int> visit_order;  // waypoints, in visit order
    double estimated = 0.0;        // sum of the pure PTP estimates
    double measured_time = 0.0;
    double joint_motion = 0.0;
    int reached = 0;
    int unplannable = 0;           // segments with no direct motion (recovery or dropped)
    int dropped = 0;               // waypoints skipped because nothing reached them
    int recoveries = 0;            // segments planned through a recovery pose
    std::map<std::string, int> planners;
    std::vector<Leg> legs;
  };

  // --- 2 + 3. Order, then IK configurations with the lazy DP ---
  // `chain` receives START, one candidate per waypoint, HOME. Returns the DP
  // cost (estimated s + pitch preference).
  auto run_dp = [&](const std::vector<int> & order, std::vector<int> & chain, int & dp_iterations) -> double {
    // Layers in visit order, plus a last layer with the home pose.
    std::vector<std::vector<SeqCandidate>> layers;
    for (int wp : order) {
      std::vector<SeqCandidate> layer;
      for (const Candidate & c : cands.layers[wp]) {
        SeqCandidate sc;
        sc.joints = c.joints;
        sc.extra_cost = pitch_bias * std::abs(c.pitch_offset_rad);
        layer.push_back(sc);
      }
      layers.push_back(layer);
    }
    layers.push_back({SeqCandidate{home_joints, 0.0}});
    auto id_at = [&](int layer, int c) {
      if (layer < 0) return START;
      if (layer == static_cast<int>(order.size())) return HOME;
      return table.first_id[order[layer]] + c;
    };
    SeqCost dp_cost;
    dp_cost.blocked_penalty = 0.0;   // the penalty is already in segment_cost
    dp_cost.edge_cost = [&](int pl, int pc, int l, int c) { return segment_cost(id_at(pl, pc), id_at(l, c)); };
    EdgeFilter known_free = [&](int, int, int, int) { return true; };
    EdgeFilter check = [&](int pl, int pc, int l, int c) {
      const int a = id_at(pl, pc), b = id_at(l, c);
      if (measured.count({a, b})) return true;   // real duration known: no guess needed
      return line_check(a, b);
    };
    SeqResult seq = choose_sequence_lazy(current_joints, layers, dp_cost, known_free, check, 200, &dp_iterations);
    chain.assign(1, START);
    for (size_t k = 0; k < layers.size(); ++k) {
      if (seq.chosen[k] < 0) continue;
      chain.push_back(id_at(static_cast<int>(k), seq.chosen[k]));
    }
    return seq.total_cost;
  };

  auto build_tour = [&](int round, double & order_s, double & dp_s, std::string & solver_status) -> Tour {
    auto t0 = std::chrono::steady_clock::now();
    std::vector<int> order;   // waypoints
    solver_status = "-";
    if (order_method == "sectors") {
      order = reachable;
    } else if (order_method == "tsp") {
      // Nodes: 0 = start, 1..n = waypoints, n + 1 = home. Cost = cheapest pair
      // of their candidates (lower bound: the DP picks them afterwards).
      const int n = static_cast<int>(reachable.size());
      const int size = n + 2;
      std::vector<int64_t> cost(static_cast<size_t>(size) * size, 0);
      auto ids_of = [&](int node_index) {
        std::vector<int> ids;
        if (node_index == 0) ids.push_back(START);
        else if (node_index == n + 1) ids.push_back(HOME);
        else {
          int wp = reachable[node_index - 1];
          for (size_t c = 0; c < cands.layers[wp].size(); ++c) ids.push_back(table.first_id[wp] + static_cast<int>(c));
        }
        return ids;
      };
      std::vector<std::vector<int>> node_ids(size);
      for (int k = 0; k < size; ++k) node_ids[k] = ids_of(k);
      // Cheapest pair of candidates between two nodes (a, b receive the pair).
      auto best_pair = [&](int x, int y, int & best_a, int & best_b) {
        double best = std::numeric_limits<double>::infinity();
        for (int a : node_ids[x]) {
          for (int b : node_ids[y]) {
            double c = segment_cost(a, b);
            if (c < best) {
              best = c;
              best_a = a;
              best_b = b;
            }
          }
        }
        return best;
      };
      std::vector<double> best_cost(static_cast<size_t>(size) * size, 0.0);
      for (int x = 0; x < size; ++x) {
        for (int y = 0; y < size; ++y) {
          if (x == y || y == 0 || x == n + 1 || (x == 0 && y == n + 1)) continue;
          int a = 0, b = 0;
          best_cost[static_cast<size_t>(x) * size + y] = best_pair(x, y, a, b);
        }
      }
      // Toward the nearest nodes the straight line is checked (blocked = penalty,
      // next pair): otherwise the TSP jumps between hemispheres through the platform.
      for (int x = 0; x <= n && tsp_check_neighbours > 0; ++x) {
        std::vector<std::pair<double, int>> near;
        for (int y = 1; y < size; ++y) {
          if (y == x || (x == 0 && y == n + 1)) continue;
          near.push_back({best_cost[static_cast<size_t>(x) * size + y], y});
        }
        std::sort(near.begin(), near.end());
        if (static_cast<int>(near.size()) > tsp_check_neighbours) near.resize(tsp_check_neighbours);
        for (const auto & entry : near) {
          const int y = entry.second;
          double c = 0.0;
          for (int attempt = 0; attempt < 20; ++attempt) {
            int a = 0, b = 0;
            c = best_pair(x, y, a, b);
            if (measured.count({a, b}) || line_check(a, b)) break;
          }
          best_cost[static_cast<size_t>(x) * size + y] = c;
        }
      }
      for (size_t k = 0; k < cost.size(); ++k) cost[k] = static_cast<int64_t>(std::llround(best_cost[k] * 1000.0));
      RouteResult r = solve_route(cost, size, 0, n + 1, {}, tsp_time_limit);
      solver_status = r.status;
      if (!r.ok) {
        std::printf("  OR-Tools non ha trovato un ordine (%s): uso l'ordine a settori.\n", r.status.c_str());
        order = reachable;
      } else {
        for (int k : r.nodes) order.push_back(reachable[k - 1]);
      }
    } else if (order_method == "alternate") {
      // From the sector solution, alternate TSP on the chosen configurations and
      // DP on the new order; a step is kept only if the DP cost goes down.
      order = reachable;
      std::vector<int> chain;
      int it = 0;
      double current_cost = run_dp(order, chain, it);
      for (int step = 0; step < 20 && rclcpp::ok(); ++step) {
        const int n = static_cast<int>(chain.size()) - 2;   // chain = START, n candidates, HOME
        const int size = n + 2;
        std::vector<int64_t> cost(static_cast<size_t>(size) * size, 0);
        auto arc = [&](int x, int y) { return segment_cost(chain[x], chain[y]) + pitch_cost(chain[y]); };
        for (int x = 0; x < size; ++x) {
          if (x == n + 1) continue;
          std::vector<std::pair<double, int>> near;
          for (int y = 1; y < size; ++y) {
            if (y == x || (x == 0 && y == n + 1)) continue;
            near.push_back({arc(x, y), y});
          }
          std::sort(near.begin(), near.end());
          for (size_t k = 0; k < near.size() && static_cast<int>(k) < tsp_check_neighbours; ++k) {
            const int y = near[k].second;
            if (!measured.count({chain[x], chain[y]})) line_check(chain[x], chain[y]);
          }
          for (int y = 1; y < size; ++y) {
            if (y == x || (x == 0 && y == n + 1)) continue;
            cost[static_cast<size_t>(x) * size + y] = static_cast<int64_t>(std::llround(arc(x, y) * 1000.0));
          }
        }
        std::vector<int> initial;
        for (int k = 1; k <= n; ++k) initial.push_back(k);
        RouteResult r = solve_route(cost, size, 0, n + 1, {}, tsp_time_limit, initial);
        solver_status = r.status;
        if (!r.ok) break;
        std::vector<int> new_order;
        for (int k : r.nodes) new_order.push_back(table.owner[chain[k]].first);
        std::vector<int> new_chain;
        double new_cost = run_dp(new_order, new_chain, it);
        std::printf("    alternanza %d: costo DP %.1f -> %.1f\n", step + 1, current_cost, new_cost);
        if (new_cost >= current_cost - 1e-3) break;
        order = new_order;
        chain = new_chain;
        current_cost = new_cost;
      }
    } else {   // gtsp
      // Nodes: 0 = start, 1..N = every candidate, N + 1 = home; one cluster per waypoint.
      const int n_cand = static_cast<int>(table.owner.size());
      const int size = n_cand + 2;
      auto id_of = [&](int node_index) {
        if (node_index == 0) return START;
        if (node_index == n_cand + 1) return HOME;
        return node_index - 1;
      };
      std::vector<int64_t> cost(static_cast<size_t>(size) * size, 0);
      for (int x = 0; x < size; ++x) {
        for (int y = 0; y < size; ++y) {
          if (x == y || y == 0 || x == n_cand + 1 || (x == 0 && y == n_cand + 1)) continue;
          double c = segment_cost(id_of(x), id_of(y)) + pitch_cost(id_of(y));
          cost[static_cast<size_t>(x) * size + y] = static_cast<int64_t>(std::llround(c * 1000.0));
        }
      }
      // As for tsp, per candidate (at most 3 per waypoint).
      auto waypoint_of = [&](int node_index) {
        const int id = id_of(node_index);
        return id >= 0 ? table.owner[id].first : id;
      };
      for (int x = 0; x <= n_cand && tsp_check_neighbours > 0; ++x) {
        std::vector<std::pair<int64_t, int>> near;
        for (int y = 1; y < size; ++y) {
          if (y == x || (x == 0 && y == n_cand + 1) || waypoint_of(y) == waypoint_of(x)) continue;
          near.push_back({cost[static_cast<size_t>(x) * size + y], y});
        }
        std::sort(near.begin(), near.end());
        std::map<int, int> per_waypoint;
        for (const auto & entry : near) {
          const int y = entry.second;
          int & used = per_waypoint[waypoint_of(y)];
          if (used >= 3) continue;
          if (used == 0 && static_cast<int>(per_waypoint.size()) > tsp_check_neighbours) break;
          ++used;
          const int a = id_of(x), b = id_of(y);
          if (measured.count({a, b}) || line_check(a, b)) continue;
          double c = segment_cost(a, b) + pitch_cost(b);
          cost[static_cast<size_t>(x) * size + y] = static_cast<int64_t>(std::llround(c * 1000.0));
        }
      }
      std::vector<std::vector<int>> clusters;
      for (int wp : reachable) {
        std::vector<int> cluster;
        for (size_t c = 0; c < cands.layers[wp].size(); ++c) cluster.push_back(table.first_id[wp] + static_cast<int>(c) + 1);
        clusters.push_back(cluster);
      }
      RouteResult r = solve_route(cost, size, 0, n_cand + 1, clusters, tsp_time_limit);
      solver_status = r.status;
      if (!r.ok) {
        std::printf("  OR-Tools non ha trovato un ordine (%s): uso l'ordine a settori.\n", r.status.c_str());
        order = reachable;
      } else {
        for (int k : r.nodes) order.push_back(table.owner[k - 1].first);
      }
    }
    order_s = seconds_since(t0);

    t0 = std::chrono::steady_clock::now();
    std::vector<int> chain;
    int dp_iterations = 0;
    run_dp(order, chain, dp_iterations);
    dp_s = seconds_since(t0);

    Tour tour;
    tour.ids = chain;
    tour.visit_order = order;
    for (size_t k = 1; k < tour.ids.size(); ++k) tour.estimated += estimate(tour.ids[k - 1], tour.ids[k]);
    std::printf("  giro %d: ordine %.2f s (%s), DP %.2f s (%d iterazioni)\n", round, order_s,
                solver_status.c_str(), dp_s, dp_iterations);
    return tour;
  };

  // --- 4. Plan every segment of the tour with MoveIt, measure ---
  auto measure_tour = [&](Tour & tour) {
    int at = START;
    std::vector<int> kept = {START};
    for (size_t k = 1; k < tour.ids.size(); ++k) {
      if (!rclcpp::ok()) return;
      const int next = tour.ids[k];
      const Segment & seg = plan_segment(at, next);
      if (seg.via_recovery) ++tour.unplannable;
      if (seg.via_recovery && seg.ok) ++tour.recoveries;
      if (!seg.ok) {
        if (next == HOME) {
          std::printf("  ritorno a home non pianificabile da %s\n", label_of(at).c_str());
          continue;
        }
        ++tour.dropped;   // nothing reaches this waypoint from here: skipped
        continue;
      }
      for (const Leg & leg : seg.legs) {
        tour.legs.push_back(leg);
        tour.measured_time += leg.duration;
        tour.joint_motion += leg.joint_motion;
        ++tour.planners[leg.planner];
      }
      if (next >= 0) ++tour.reached;
      kept.push_back(next);
      at = next;
    }
    tour.ids = kept;
  };

  // --- 5. Rounds: estimate -> plan -> measured costs -> again ---
  Tour best;
  bool have_best = false;
  std::set<std::vector<int>> seen_tours;
  int round = 0;
  double order_total_s = 0.0, dp_total_s = 0.0;
  std::string solver_status;
  for (; round <= refine_iterations && rclcpp::ok(); ++round) {
    double order_s = 0.0, dp_s = 0.0;
    Tour tour = build_tour(round, order_s, dp_s, solver_status);
    order_total_s += order_s;
    dp_total_s += dp_s;
    if (seen_tours.count(tour.ids)) {
      std::printf("  giro %d: stessa sequenza di un giro precedente, fine del raffinamento.\n", round);
      break;
    }
    seen_tours.insert(tour.ids);
    const std::vector<int> planned_ids = tour.ids;
    measure_tour(tour);

    int off = 0;
    double abs_error = 0.0;
    for (size_t k = 1; k < planned_ids.size(); ++k) {
      auto it = planned.find({planned_ids[k - 1], planned_ids[k]});
      if (it == planned.end() || !it->second.ok) continue;
      double e = estimate(planned_ids[k - 1], planned_ids[k]);
      double m = it->second.duration();
      abs_error += std::abs(m - e);
      if (std::abs(m - e) > std::max(0.5, 0.3 * e)) ++off;
      measured[{planned_ids[k - 1], planned_ids[k]}] = m;
    }
    for (const auto & kv : planned) {
      if (!kv.second.ok) measured[kv.first] = 1000.0;   // not plannable: avoid
    }
    std::printf("  giro %d: stima %.1f s, pianificato %.1f s (errore medio %.2f s/tratto, %d tratti lontani "
                "dalla stima) | %d/%zu waypoint, %d tratti non pianificabili, movimento giunti %.1f rad\n",
                round, tour.estimated, tour.measured_time,
                planned_ids.size() > 1 ? abs_error / (planned_ids.size() - 1) : 0.0, off,
                tour.reached, waypoints.size(), tour.unplannable, tour.joint_motion);
    std::fflush(stdout);

    if (!have_best || tour.reached > best.reached ||
        (tour.reached == best.reached && tour.measured_time < best.measured_time)) {
      best = tour;
      have_best = true;
    }
  }
  const double plan_total_s = seconds_since(plan_t0);
  if (!have_best || !rclcpp::ok()) return shutdown(1);

  int ompl_segments = 0;
  for (const auto & kv : best.planners) {
    if (kv.first.rfind("ompl", 0) == 0) ompl_segments += kv.second;
  }
  std::printf("\n=== Piano (ordine %s, %d giri) ===\n", order_method.c_str(), round);
  std::printf("Tempo di pianificazione: %.1f s (candidati %.1f s, ordine %.1f s, DP %.1f s, MoveIt %.1f s)\n",
              plan_total_s, cands.seconds, order_total_s, dp_total_s, moveit_seconds);
  std::printf("Tempo della traiettoria: %.1f s (ritorno a %s incluso) | stima PTP %.1f s\n",
              best.measured_time, home_pose_name.c_str(), best.estimated);
  std::printf("Movimento dei giunti: %.1f rad | waypoint %d/%zu (%d vista coperta, %d irraggiungibili, "
              "%d saltati) | tratti non pianificabili direttamente: %d | tratti OMPL: %d\n",
              best.joint_motion, best.reached, waypoints.size(), view_blocked, unreachable, best.dropped,
              best.unplannable, ompl_segments);
  std::printf("Planner:");
  for (const auto & kv : best.planners) std::printf("  %s %d", kv.first.c_str(), kv.second);
  std::printf("\nOR-Tools: %s (soluzione euristica, nessuna prova di ottimalita').\n", solver_status.c_str());

  // --- Save ---
  ScanPlan out;
  char created[32];
  std::time_t now = std::time(nullptr);
  std::strftime(created, sizeof(created), "%Y-%m-%d %H:%M:%S", std::localtime(&now));
  out.recording.created           = created;
  out.recording.planning_group    = planning_group;
  out.recording.end_effector_link = ee_link;
  out.recording.global_frame      = global_frame;
  out.recording.center            = {cfg.center.x(), cfg.center.y(), cfg.center.z()};
  out.recording.radius            = cfg.radius;
  out.recording.waypoints_total   = static_cast<int>(waypoints.size());
  out.recording.waypoints_reached = best.reached;
  out.recording.recoveries        = best.recoveries;
  for (const Leg & leg : best.legs) {
    RecordedSegment seg;
    seg.label = leg.label;
    seg.waypoint = leg.waypoint;
    seg.joint_names = leg.trajectory.joint_trajectory.joint_names;
    for (const auto & pt : leg.trajectory.joint_trajectory.points) {
      RecordedPoint p;
      p.time          = rclcpp::Duration(pt.time_from_start).seconds();
      p.positions     = pt.positions;
      p.velocities    = pt.velocities;
      p.accelerations = pt.accelerations;
      seg.points.push_back(p);
    }
    if (leg.waypoint >= 0) {
      Eigen::Isometry3d camera;
      camera_pose_of(seg, camera);
      const Eigen::Quaterniond q(camera.linear());
      seg.camera_pose = {camera.translation().x(), camera.translation().y(), camera.translation().z(),
                         q.x(), q.y(), q.z(), q.w()};

      Eigen::Isometry3d camera_optical;
      optical_pose_of(seg, camera_optical);
      const Eigen::Quaterniond q2(camera_optical.linear());
      seg.optical_pose = {camera_optical.translation().x(), camera_optical.translation().y(), camera_optical.translation().z(),
                         q2.x(), q2.y(), q2.z(), q2.w()};
    }
    out.recording.segments.push_back(seg);
  }
  PlanData & d = out.data;
  d.method = order_method;
  d.joint_names = joint_names;
  d.start_joints = current_joints;
  for (size_t k = 1; k < best.ids.size(); ++k) {
    if (best.ids[k] >= 0) d.visit_order.push_back(table.owner[best.ids[k]].first);
  }
  d.waypoints = waypoint_values;
  d.waypoint_params = waypoint_params;
  d.scaling = scaling;
  d.max_velocity = max_velocity;
  d.max_acceleration = max_acceleration;
  if (scene) d.scene = scene_boxes(*scene);
  d.metrics = {
    {"planning_s", plan_total_s},
    {"trajectory_s", best.measured_time},
    {"estimated_s", best.estimated},
    {"joint_motion_rad", best.joint_motion},
    {"waypoints_reached", static_cast<double>(best.reached)},
    {"segments_not_plannable", static_cast<double>(best.unplannable)},
    {"ompl_segments", static_cast<double>(ompl_segments)},
    {"rounds", static_cast<double>(round)},
  };
  std::error_code dir_error;
  std::filesystem::path dir = std::filesystem::path(plan_path).parent_path();
  if (!dir.empty()) std::filesystem::create_directories(dir, dir_error);
  std::string error;
  if (save_plan(plan_path, out, error)) {
    std::printf("Piano salvato: %s (%zu movimenti). Eseguire con mode:=execute.\n",
                plan_path.c_str(), out.recording.segments.size());
  } else {
    std::printf("Piano NON salvato: %s\n", error.c_str());
  }
  std::fflush(stdout);
  return shutdown(0);
}
