//========================================================================
//  This software is free: you can redistribute it and/or modify
//  it under the terms of the GNU Lesser General Public License Version 3,
//  as published by the Free Software Foundation.
//
//  This software is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU Lesser General Public License for more details.
//
//  You should have received a copy of the GNU Lesser General Public License
//  Version 3 in the file COPYING that came with this distribution.
//  If not, see <http://www.gnu.org/licenses/>.
//========================================================================
/*!
\file    navigation.cc
\brief   Implementation for reference Navigation class.
\author  Joydeep Biswas, Jarrett Holtz, Kavan Sikand (C) 2021
*/
//========================================================================

#include "navigation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>

#include "ackermann_motion_primitives.h"
#include "astar.h"
#include "deep_cost_map_evaluator.h"
#include "deep_cost_map_evaluator_service.h"
#include "eigen3/Eigen/Dense"
#include "eigen3/Eigen/Geometry"
#include "eight_connected_domain.h"
#include "gflags/gflags.h"
#include "glog/logging.h"
#include "graph_domain.h"
#include "linear_evaluator.h"
#include "motion_primitives.h"
#include "nlohmann/json.hpp"
#include "math/geometry.h"
#include "math/math_util.h"
#include "util/helpers.h"
#include "util/timer.h"
#include "simple_queue.h"
#include "terrain_evaluator.h"
#include "terrain_evaluator2.h"
using json = nlohmann::json;

using Eigen::Affine2f;
using Eigen::Rotation2Df;
using Eigen::Translation2f;
using Eigen::Vector2f;
using navigation::MotionLimits;
using navigation::Odom;
using navigation::Twist;
using std::atan2;
using std::deque;
using std::max;
using std::min;
using std::set;
using std::shared_ptr;
using std::string;
using std::swap;
using std::unordered_map;
using std::unordered_set;
using std::vector;

using namespace math_util;
using namespace motion_primitives;

// Special test modes.
DEFINE_bool(test_toc, false, "Run 1D time-optimal controller test");
DEFINE_bool(test_obstacle, false, "Run obstacle detection test");
DEFINE_bool(test_avoidance, false, "Run obstacle avoidance test");
DEFINE_bool(test_osm_planner, false, "Run OSM planner test");
DEFINE_bool(test_gps_planner, false, "Run GPS planner test");
DEFINE_bool(test_planner, false, "Run navigation planner test");
DEFINE_bool(test_latency, false, "Run Latency test");
DEFINE_double(test_dist, 0.5, "Test distance");
DEFINE_string(test_log_file, "", "Log test results to file");
DEFINE_string(nav_frame, "utm", "Map Reference frame");
DEFINE_int32(max_unsolvable_iterations, 3,
             "Max unsolvable obstacle avoidance iterations");

DEFINE_double(max_curvature, 2.0, "Maximum curvature of turning");

DEFINE_bool(no_local, false, "can be used to turn off local planner");

namespace {
// Epsilon value for handling limited numerical precision.
const float kEpsilon = 1e-5;

DEFINE_int32(num_options, 41, "Number of options to consider");

// TODO(jaholtz) figure out how to handle this visualization without
// having astar contain ros dependencies
struct EightGridVisualizer {
  EightGridVisualizer(bool visualize) : kVisualize(visualize) {}

  void DrawEdge(const navigation::EightConnectedDomain::State& s1,
                const navigation::EightConnectedDomain::State& s2) {
    if (!kVisualize) return;
    static const bool kDebug = false;
    if (kDebug) {
      printf("%7.2f,%7.2f -> %7.2f,%7.2f\n", s1.x(), s1.y(), s2.x(), s2.y());
    }
    // visualization::DrawLine(s1, s2, 0x606060, global_viz_msg_);
    // viz_pub_.publish(global_viz_msg_);
    if (kDebug) Sleep(0.05);
  }

  const bool kVisualize;
};

struct GraphVisualizer {
  GraphVisualizer(bool visualize) : kVisualize(visualize) {}

  void DrawEdge(const navigation::GraphDomain::State& s1,
                const navigation::GraphDomain::State& s2) {
    if (!kVisualize) return;
    static const bool kDebug = false;
    if (kDebug) {
      printf("%7.2f,%7.2f -> %7.2f,%7.2f\n", s1.loc.x(), s1.loc.y(), s2.loc.x(),
             s2.loc.y());
    }
    // visualization::DrawLine(s1.loc, s2.loc, 0xC0C0C0, global_viz_msg_);
    // viz_pub_.publish(global_viz_msg_);
    if (kDebug) Sleep(0.05);
  }

  const bool kVisualize;
};

}  // namespace

namespace navigation {

Navigation::Navigation()
    : robot_loc_(0, 0),
      robot_angle_(0),
      robot_vel_(0, 0),
      robot_omega_(0),
      gps_initialized_(false),
      gps_goal_index_(-1),
      nav_state_(NavigationState::kInitialize),
      state_machine_(),
      nav_goal_loc_(0, 0),
      nav_goal_angle_(0),
      odom_initialized_(false),
      loc_initialized_(false),
      t_point_cloud_(0),
      t_odometry_(0),
      enabled_(false),
      initialized_(false),
      sampler_(nullptr),
      evaluator_(nullptr),
      intermediate_path_found_(false),
      intermediate_goal_(0,
                         0) {  // parameters are (x/y size in cells, resolution,
                               // bottom left x/y origin coordinates)
  state_machine_.Initialize();
  sampler_ = std::unique_ptr<PathRolloutSamplerBase>(new AckermannSampler());
}

void Navigation::Initialize(const NavigationParameters& params,
                            std::shared_ptr<RosAdapter> ros_adapter,
                            const string& maps_dir, const string& map) {
  // Initialize status message
  params_ = params;
  ros_adapter_ = ros_adapter;
  // const string map_file = GetMapPath(maps_dir, map);
  // planning_domain_ = GraphDomain(map_file, &params_);

  // LoadVectorMap(map_file);
  gps_translator_.SetReferenceFrame(FLAGS_nav_frame);

  sampler_->SetNavParams(params);
  printf("Evaluator type: %s\n", params_.evaluator_type.c_str());
  PathEvaluatorBase* evaluator = nullptr;
  if (params_.evaluator_type == "cost_map") {
    auto cost_map_evaluator = new DeepCostMapEvaluator(params_);
    cost_map_evaluator->LoadModel();
    evaluator = (PathEvaluatorBase*)cost_map_evaluator;
  } else if (params_.evaluator_type == "linear") {
    evaluator = new LinearEvaluator(params_.carrot_planner_type == "learned");
  } else if (params_.evaluator_type == "cost_map_service") {
    printf("Using DeepCostMapEvaluatorService\n");
    evaluator = (PathEvaluatorBase*)new DeepCostMapEvaluatorService(params_);
  } else if (params_.evaluator_type == "terrain2") {
    printf("Using Terrain2 Evaluator\n");
    auto cost_map_evaluator = new CustomTerrainEvaluator();
    cost_map_evaluator->LoadModel();
    evaluator = (PathEvaluatorBase*)cost_map_evaluator;
  } else {
    printf("Unknown evaluator type %s\n", params_.evaluator_type.c_str());
    exit(1);
  }
  evaluator_ = std::unique_ptr<PathEvaluatorBase>(evaluator);

  CarrotBase* carrot_planner = nullptr;
  if (params_.carrot_planner_type == "service") {
    carrot_planner = new CarrotService("/navigation/carrot_planner",
                                       params_.carrot_max_age_s,
                                       params_.carrot_sync,
                                       params_.carrot_reach_dist);
  } else if (params_.carrot_planner_type == "learned") {
    waypoint_planner_ = std::make_unique<WaypointPlannerService>(
        params_.waypoint_action_name, params_.waypoint_timeout_s,
        params_.waypoint_odom_frame, params_.waypoint_plan_frame);
  } else if (params_.carrot_planner_type == "geometric") {
    printf("Geometric carrot planner is built in\n");
  } else {
    printf("Unknown carrot planner type %s\n",
           params_.carrot_planner_type.c_str());
    exit(1);
  }
  carrot_planner_ = std::unique_ptr<CarrotBase>(carrot_planner);
  best_option_ = nullptr;
  last_options_.clear();

  RecoveryServiceBase* recovery_service = nullptr;
  if (params_.recovery_type == "service") {
    recovery_service = new RecoveryService(params_);
  } else if (params_.recovery_type == "none") {
    recovery_service = new NoRecovery();
  } else {
    printf("Unknown recovery type %s (service, none)\n",
           params_.recovery_type.c_str());
    exit(1);
  }
  recovery_service_ = std::unique_ptr<RecoveryServiceBase>(recovery_service);

  // initialize state machine
  initialized_ = true;
  state_machine_.SetState(StateConditions::kIsInitialized, initialized_);
}

void Navigation::InitializeOSM(const OSMPlannerParameters& params) {
  if (params_.carrot_planner_type == "learned" &&
      (params.osrm_path_resolution <= 0.0 || params_.waypoint_lookahead_m <= 0.0 ||
       params_.waypoint_goal_tolerance_m <= 0.0 || params_.carrot_max_age_s <= 0.0)) {
    throw std::invalid_argument("learned planner requires positive route spacing, lookahead, and plan maximum age");
  }
  osm_params_ = params;
  osm_planner_ = OSMPlanner(params.osrm_file, params.osrm_path_resolution);
}

bool Navigation::Enabled() const { return enabled_; }

void Navigation::Enable(bool enable) { enabled_ = enable; }

void Navigation::SetNavGoal(const Vector2f& loc, float angle) {
  state_machine_.SetState(StateConditions::kIsGoalAvailable, true);
  nav_goal_loc_ = loc;
  nav_goal_angle_ = angle;
  plan_path_.clear();
  if (FLAGS_v > 0) printf("SetNavGoal(): %f %f %f\n", loc.x(), loc.y(), angle);
}

MissionStatus Navigation::GetMissionStatus() {
  static int64_t prev_mission_id = -1;
  if (prev_mission_id != mission_status_.mission_id) {
    mission_status_.goals = gps_nav_goals_loc_;
    mission_status_.goals_reached.clear();
    prev_mission_id = mission_status_.mission_id;
    mission_status_.next_goal_id = -1;
  }
  mission_status_.time = GetMonotonicTime();
  mission_status_.status = GetNavStatusUint8();
  mission_status_.next_goal_id = gps_goal_index_;

  int num_goals_reached = int(mission_status_.goals_reached.size());
  for (int i = num_goals_reached; i < gps_goal_index_; i++) {
    const auto& waypoint =
        GPSPoint(mission_status_.time, gps_nav_goals_loc_[i].lat,
                 gps_nav_goals_loc_[i].lon);
    mission_status_.goals_reached.emplace_back(waypoint);
  }

  return mission_status_;
}

void Navigation::SetLanguageGoal(const std::string& text) {
  std::string t = text;
  const auto b = t.find_first_not_of(" \t\r\n");
  t = (b == std::string::npos) ? "" : t.substr(b, t.find_last_not_of(" \t\r\n") - b + 1);
  const bool stop = t.empty() || t == "stop" || t == "halt";
  {
    std::lock_guard<std::mutex> lock(language_goal_mutex_);
    language_goal_ = stop ? "" : t;
  }
  if (stop) {
    if (carrot_planner_) carrot_planner_->Reset();
    if (waypoint_planner_) waypoint_planner_->Reset();
    latest_carrot_plan_.path.clear();
    printf("Language goal cleared.\n");
    return;
  }
  printf("Language goal: %s\n", t.c_str());
  if (carrot_planner_) carrot_planner_->Reset();
  if (waypoint_planner_) waypoint_planner_->Reset();
  latest_carrot_plan_.path.clear();
  ++waypoint_route_revision_;
  // A text goal replaces any GPS goal.
  gps_nav_goals_loc_.clear();
  plan_path_.clear();
  local_target_.setZero();
}

bool Navigation::LanguageGoalActive() {
  std::lock_guard<std::mutex> lock(language_goal_mutex_);
  return !language_goal_.empty();
}

void Navigation::SetGPSNavGoals(const vector<GPSPoint>& goals) {
  {
    // A GPS goal replaces any text goal.
    std::lock_guard<std::mutex> lock(language_goal_mutex_);
    language_goal_.clear();
  }
  state_machine_.SetState(StateConditions::kIsGoalAvailable, true);
  // Skip gps subgoal update if the goal is the same as the current goal
  if (gps_nav_goals_loc_ == goals) {
    return;
  }
  gps_nav_goals_loc_ = goals;
  if (carrot_planner_) carrot_planner_->Reset();
  if (waypoint_planner_) waypoint_planner_->Reset();
  latest_carrot_plan_.path.clear();
  ++waypoint_route_revision_;
  gps_goal_index_ = GetNextGPSGlobalGoal(0);
  plan_path_.clear();
  mission_status_.mission_id++;

  if (FLAGS_v > 0)
    printf("SetGPSNavGoals(): %d\n", int(gps_nav_goals_loc_.size()));
}

bool Navigation::GetNextGPSGoal(gps_util::GPSPoint& goal) {
  if (gps_goal_index_ < 0 || gps_goal_index_ >= int(gps_nav_goals_loc_.size()))
    return false;

  goal = gps_nav_goals_loc_[gps_goal_index_];
  return true;
}

void Navigation::ResetNavGoals() {
  if (carrot_planner_) carrot_planner_->Reset();
  if (waypoint_planner_) waypoint_planner_->Reset();
  latest_carrot_plan_.path.clear();
  ++waypoint_route_revision_;
  {
    std::lock_guard<std::mutex> lock(language_goal_mutex_);
    language_goal_.clear();
  }
  state_machine_.SetState(StateConditions::kIsGoalAvailable, false);
  nav_goal_loc_ = robot_loc_;
  nav_goal_angle_ = robot_angle_;
  gps_nav_goals_loc_.clear();
  local_target_.setZero();
  if (FLAGS_v > 0) printf("ResetNavGoals()\n");
  plan_path_.clear();
}

void Navigation::SetOverride(const Vector2f& loc, float angle) {
  // deprecated: never used
  nav_state_ = NavigationState::kOverride;
  override_target_ = loc;
}

void Navigation::Resume() {
  // deprecated: never used
  nav_state_ = NavigationState::kGoto;
}

// void Navigation::UpdateGPSMap(std::string maps_dir, std::string map_name) {
//   gps_translator_initialized_ = gps_translator_.Load(maps_dir, map_name);
//   printf("GPS Translator Initialized: %d\n", gps_translator_initialized_);
// }

// void Navigation::UpdateMap(const string& map_path) {
//   LoadVectorMap(map_path);
//   planning_domain_.Load(map_path);
//   plan_path_.clear();
//   prev_obstacles_.clear();
//   costmap_obstacles_.clear();
//   if (FLAGS_v > 0) printf("UpdateMap(): %s\n", map_path.c_str());
// }

void Navigation::UpdateLocation(const Eigen::Vector2f& loc, float angle) {
  robot_loc_ = loc;
  robot_angle_ = angle;
  loc_initialized_ = true;
}

void Navigation::PruneLatencyQueue() {
  if (command_history_.empty()) return;
  const double update_time = min(t_point_cloud_, t_odometry_);
  static const bool kDebug = false;
  for (size_t i = 0; i < command_history_.size(); ++i) {
    const double t_cmd = command_history_[i].time;
    if (kDebug) {
      printf("Command %d %f\n", int(i), t_cmd - update_time);
    }
    if (t_cmd < update_time - params_.dt) {
      if (kDebug) {
        printf("Erase %d %f %f\n", int(i), t_cmd - update_time,
               command_history_[i].linear.x());
      }
      command_history_.erase(command_history_.begin() + i);
      --i;
    }
  }
}

void Navigation::PruneOdometryQueue() {
  if (odom_history_.empty()) return;

  while (!odom_history_.empty() &&
         odom_history_.front().time < robot_gps_loc_.time - params_.dt) {
    odom_history_.pop_front();
  }
}

void Navigation::GetCompensatedOdomUTMTransform(Affine2f& T_tp_utm,
                                                Affine2f& T_tp_odom) {
  if (!gps_initialized_ || !odom_initialized_) return;

  // Match initial_odom_msg_ and current robot_gps_loc_ based on time
  size_t min_dtime_idx = 0;
  for (size_t i = 0; i < odom_history_.size(); ++i) {
    const double dtime = fabs(odom_history_[i].time - robot_gps_loc_.time);
    if (dtime < fabs(odom_history_[min_dtime_idx].time - robot_gps_loc_.time)) {
      min_dtime_idx = i;
    }
  }
  // Compute new reference odometry to utm transform
  const auto& sync_odom = odom_history_[min_dtime_idx];
  const auto& T_odom_utm = OdometryToUTMTransform(sync_odom, robot_gps_loc_);

  T_tp_odom = sync_odom.toAffine2f();
  T_tp_utm = T_odom_utm * T_tp_odom;
}

bool Navigation::GetInitialOdom(Odom& odom) const {
  if (!odom_initialized_) return false;
  odom = initial_odom_msg_;
  return true;
}
bool Navigation::GetInitialGPS(GPSPoint& loc) const {
  if (!gps_initialized_) return false;
  loc = initial_gps_loc_;
  return true;
}

Affine2f Navigation::OdometryToUTMTransform(
    const Odom& odom, const GPSPoint& gps_loc) {  // Computes T^odom_utm
  // Assumes that odom and gps_loc correspond to the same time
  // T^odom_utm = T^base_utm * (T^base_odom)^-1
  const auto& T_base_odom = odom.toAffine2f();
  // Evaluate the cast before the returned Vector2d temporary is destroyed.
  const Eigen::Vector2f utm_vec = gps_translator_.GpsToGlobalCoord(gps_loc).cast<float>();
  double utm_theta = gps_translator_.GpsToGlobalHeading(gps_loc);  // radians

  // Compute the transform from odom to gps
  const Affine2f T_base_utm =
      Translation2f(utm_vec.x(), utm_vec.y()) * Rotation2Df(utm_theta);
  const Affine2f T_odom_utm = T_base_utm * T_base_odom.inverse();
  return T_odom_utm;
}

void Navigation::UpdateOdometry(const Odom& msg) {
  last_odometry_update_ = std::chrono::steady_clock::now();
  t_odometry_ = msg.time;
  latest_odom_msg_ = msg;
  PruneLatencyQueue();
  PruneOdometryQueue();
  if (!odom_initialized_) {
    Affine2d T_odom_initial = msg.toAffine2f().cast<double>();
    gps_translator_.SetMapOrigin(T_odom_initial);
    starting_loc_ = Vector2f(msg.position.x(), msg.position.y());
    initial_odom_msg_ = msg;
    odom_initialized_ = true;
  }

  odom_history_.push_back(msg);
}

void Navigation::UpdateGPS(const GPSPoint& msg) {
  robot_gps_loc_ = msg;
  // Change GPS heading
  if (!gps_initialized_) {
    gps_translator_.SetGPSOrigin(msg);
    initial_gps_loc_ = robot_gps_loc_;
    gps_initialized_ = true;
  }

  if (gps_translator_.Initialized()) {
    // Global coords relative to initial GPS location, heading is absolute
    robot_loc_ = gps_translator_.GpsToGlobalCoord(robot_gps_loc_).cast<float>();
    robot_angle_ =
        static_cast<float>(gps_translator_.GpsToGlobalHeading(robot_gps_loc_));
  }
  // Update osm planner with new gps location
  osm_planner_.UpdateLocation(robot_gps_loc_);

  if (FLAGS_v > 2) {
    printf("GPS: %lf %lf\n", msg.lat, msg.lon);
  }
}

void Navigation::UpdateCommandHistory(Twist twist) {
  twist.time += params_.system_latency;
  command_history_.push_back(twist);
  if (false) {
    printf("Push %f %f\n", twist.linear.x(),
           command_history_.back().linear.x());
  }
}

void Navigation::ForwardPredict(double t) {
  if (command_history_.empty()) {
    robot_vel_ = Vector2f(0, 0);
    robot_omega_ = 0;
  } else {
    const Twist latest_twist = command_history_.back();
    robot_vel_ = Vector2f(latest_twist.linear.x(), latest_twist.linear.y());
    robot_omega_ = latest_twist.angular.z();
  }
  if (false) {
    for (size_t i = 0; i < command_history_.size(); ++i) {
      const auto& c = command_history_[i];
      printf("%d %f %f\n", int(i), t - c.time, c.linear.x());
    }
    printf("Predict: %f %f\n", t - t_odometry_, t - t_point_cloud_);
  }
  odom_loc_ =
      Vector2f(latest_odom_msg_.position.x(), latest_odom_msg_.position.y());
  odom_angle_ = 2.0f * atan2f(latest_odom_msg_.orientation.z(),
                              latest_odom_msg_.orientation.w());
  using Eigen::Affine2f;
  using Eigen::Rotation2Df;
  using Eigen::Translation2f;
  Affine2f lidar_tf = Affine2f::Identity();
  for (const Twist& c : command_history_) {
    const double cmd_time = c.time;
    if (cmd_time > t) continue;
    if (cmd_time >= t_odometry_ - params_.dt) {
      const float dt = (t_odometry_ > cmd_time)
                           ? min<double>(t_odometry_ - cmd_time, params_.dt)
                           : min<double>(t - cmd_time, params_.dt);
      odom_loc_ += dt * (Rotation2Df(odom_angle_) *
                         Vector2f(c.linear.x(), c.linear.y()));
      odom_angle_ = AngleMod(odom_angle_ + dt * c.angular.z());
    }
    if (t_point_cloud_ >= cmd_time - params_.dt) {
      // const float dt = (t_point_cloud_ > cmd_time)
      //                      ? min<double>(t_point_cloud_ - cmd_time,
      //                      params_.dt) : min<double>(t - cmd_time,
      //                      params_.dt);
      // lidar_tf = Translation2f(-dt * Vector2f(c.linear.x(), c.linear.y())) *
      //            Rotation2Df(-c.angular.z() * dt) * lidar_tf;
    }
  }
  fp_point_cloud_.resize(point_cloud_.size());
  for (size_t i = 0; i < point_cloud_.size(); ++i) {
    fp_point_cloud_[i] = lidar_tf * point_cloud_[i];
  }
}

// Straight line
// void Navigation::TrapezoidTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
//   if (!odom_initialized_) return;
//   // const float x = (odom_loc_ - starting_loc_).norm();
//   static float x = 0;
//   const float speed = robot_vel_.norm();
//   const float velocity_cmd = Run1DTimeOptimalControl(
//       params_.linear_limits, x, speed, FLAGS_test_dist, 0, params_.dt);
//   cmd_vel = {velocity_cmd, 0};
//   cmd_angle_vel = 0;
//   printf("x: %.3f d:%.3f v: %.3f cmd:%.3f\n", x, FLAGS_test_dist, speed,
//          velocity_cmd);
//   x += params_.dt * velocity_cmd;
// }

// Curved line
void Navigation::TrapezoidTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
  if (!odom_initialized_) return;
  // const float x = (odom_loc_ - starting_loc_).norm();
  static float x = 0;
  const float speed = robot_vel_.norm();
  const float velocity_cmd = Run1DTimeOptimalControl(
      params_.linear_limits, x, speed, FLAGS_test_dist, 0, params_.dt);
  cmd_vel = {velocity_cmd, 0};
  cmd_angle_vel = velocity_cmd * M_PI / 4.0f;
  printf("x: %.3f d:%.3f v: %.3f cmd:%.3f\n", x, FLAGS_test_dist, speed,
         velocity_cmd);
  x += params_.dt * velocity_cmd;
}

void Navigation::LatencyTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
  static FILE* fid = nullptr;
  if (!FLAGS_test_log_file.empty() && fid == nullptr) {
    fid = fopen(FLAGS_test_log_file.c_str(), "w");
  }
  const float kMaxSpeed = 0.75;
  const float kFrequency = 0.4;

  static double t_start_ = GetMonotonicTime();
  const double t = GetMonotonicTime() - t_start_;
  // float v_current = robot_vel_.x();
  float v_cmd = kMaxSpeed * sin(2.0 * M_PI * kFrequency * t);
  cmd_vel = {v_cmd, 0};
  cmd_angle_vel = 0.0;
}

void Navigation::ObstAvTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
  const static Vector2f kTarget(4, 0);
  // Transform target to local frame
  local_target_ = kTarget;
  RunObstacleAvoidance(cmd_vel, cmd_angle_vel);
}

void Navigation::ObstacleTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
  const float speed = robot_vel_.norm();
  float free_path_length = 30.0;
  float clearance = 10;
  GetStraightFreePathLength(&free_path_length, &clearance);
  const float dist_left =
      max<float>(0.0f, free_path_length - params_.obstacle_margin);
  printf("%f\n", free_path_length);
  const float velocity_cmd = Run1DTimeOptimalControl(
      params_.linear_limits, 0, speed, dist_left, 0, params_.dt);
  cmd_vel = {velocity_cmd, 0};
  cmd_angle_vel = 0;
}

Vector2f GetClosestApproach(const PathOption& o, const Vector2f& target) {
  if (fabs(o.curvature) < kEpsilon) {
    // Straight line path
    if (target.x() > o.free_path_length) {
      return Vector2f(o.free_path_length, 0);
    } else if (target.x() < 0.0) {
      return Vector2f(0, 0);
    } else {
      return Vector2f(target.x(), 0);
    }
  }
  const float end_angle = fabs(o.curvature * o.free_path_length);
  const float turn_radius = 1.0f / o.curvature;
  const Vector2f turn_center(0, turn_radius);
  const Vector2f target_radial = target - turn_center;

  const Vector2f start(0, 0);
  const Vector2f middle_radial = fabs(turn_radius) * target_radial.normalized();
  const Vector2f middle = turn_center + middle_radial;
  const float middle_angle =
      atan2(fabs(middle_radial.x()), fabs(middle_radial.y()));

  const Vector2f end(fabs(turn_radius) * sin(end_angle),
                     turn_radius * (1.0f - cos(end_angle)));

  Vector2f closest_point = start;
  if (middle_angle < end_angle && (closest_point - target).squaredNorm() >
                                      (middle - target).squaredNorm()) {
    closest_point = middle;
  }
  if ((closest_point - target).squaredNorm() > (end - target).squaredNorm()) {
    closest_point = end;
  }
  return closest_point;
}

float GetClosestDistance(const PathOption& o, const Vector2f& target) {
  const Vector2f closest_point = GetClosestApproach(o, target);
  return (target - closest_point).norm();
}

void Navigation::ObservePointCloud(const vector<Vector2f>& cloud, double time) {
  point_cloud_ = cloud;
  t_point_cloud_ = time;
  PruneLatencyQueue();
}

void Navigation::ObserveImage(cv::Mat image, double time) {
  latest_image_ = image;
  t_image_ = time;
  // Update latest image observation for cost map evaluators
  if (params_.evaluator_type == "cost_map_service") {
    dynamic_cast<DeepCostMapEvaluatorService*>(evaluator_.get())
        ->UpdateImage(image);
  }
}

vector<int> Navigation::GlobalPlan(const Vector2f& initial,
                                   const Vector2f& end) {
  const bool kDebug = FLAGS_v > 0;

  if (kDebug)
    printf("GlobalPlan(): Planning from %f %f to %f %f\n", initial.x(),
           initial.y(), end.x(), end.y());
  auto plan = Plan(initial, end);
  std::vector<int> path;
  for (auto& node : plan) {
    path.push_back(node.id);
  }
  if (kDebug) printf("GlobalPlan(): Path size %d\n", int(path.size()));
  return path;
}

std::vector<Vector2d> Navigation::GPSRouteToMap(
    const std::vector<GPSPoint>& route) {
  CHECK(gps_initialized_);

  std::vector<Vector2d> map_route;
  for (const auto& point : route) {
    map_route.emplace_back(gps_translator_.GpsToGlobalCoord(point));
  }

  return map_route;
}

vector<GPSPoint> Navigation::GlobalPlan(const GPSPoint& inital,
                                        const vector<GPSPoint>& goals) {
  vector<GPSPoint> path;
  GPSPoint start = inital;
  path.push_back(start);  // Append the last goal point
  /** BEGIN OSRM MAP ROUTING */
  for (const auto& subgoal : goals) {
    const auto& route = osm_planner_.plan(start, subgoal);
    if (!route.empty()) {  // Only append if subpath is not empty
      printf("Route size: %d\n", int(route.size()));
      path.insert(path.end(), route.begin(), route.end());
    }
    start = subgoal;
  }
  /** END OSRM MAP ROUTING */
  path.push_back(
      goals.back());  // Append the last goal point to be prevent index error
  // path.push_back(goals.back());
  CHECK(!path.empty());

  // Override planning domain with GPS points in map frame
  printf("Path size: %d\n", int(path.size()));
  const auto& nodesd = this->GPSRouteToMap(path);

  vector<Vector2f> nodes(nodesd.size());
  vector<Vector2f> edges(nodes.size() - 1);
  for (size_t i = 0; i < path.size(); ++i) {
    if (i + 1 < path.size()) edges[i] = Vector2f(i, i + 1);
    nodes[i] = nodesd[i].cast<float>();
  }
  planning_domain_.ResetDynamicStates();
  planning_domain_.Load(nodes, edges);  // ids correspond to indices

  return path;
}

vector<GraphDomain::State> Navigation::Plan(const Vector2f& initial,
                                            const Vector2f& end) {
  vector<GraphDomain::State> path;
  static CumulativeFunctionTimer function_timer_(__FUNCTION__);
  CumulativeFunctionTimer::Invocation invoke(&function_timer_);
  static const bool kVisualize = true;
  static const bool kDebug = FLAGS_v > 0;
  typedef navigation::GraphDomain Domain;
  planning_domain_.ResetDynamicStates();
  const uint64_t start_id = planning_domain_.AddDynamicState(initial);
  const uint64_t goal_id = planning_domain_.AddDynamicState(end);
  Domain::State start = planning_domain_.states[start_id];
  Domain::State goal = planning_domain_.states[goal_id];
  GraphVisualizer graph_viz(kVisualize);

  if (kDebug) {
    printf("Starting A* with start %ld %f %f goal %ld %f %f\n", start_id,
           start.loc.x(), start.loc.y(), goal_id, goal.loc.x(), goal.loc.y());
  }
  const bool found_path =
      AStar(start, goal, planning_domain_, &graph_viz, &path);
  if (found_path) {
    CHECK(path.size() > 0);
    printf("Path found!\n");
    Vector2f s1 = path[0].loc;  // BUG HERE plan_path_ is empty
    printf("Path: %f %f\n", s1.x(), s1.y());
    for (size_t i = 1; i < path.size(); ++i) {
      Vector2f s2 = path[i].loc;
      s1 = s2;
    }
  } else {
    printf("No path found!\n");
  }
  if (kDebug) {
    printf("Plan(): Path size %d\n", int(path.size()));
  }

  return path;
}

void Navigation::PlannerTest() {
  if (!loc_initialized_) return;
  Plan(robot_loc_, nav_goal_loc_);
}

void Navigation::OSMPlannerTest() {
  if (!gps_initialized_) return;
  if (gps_nav_goals_loc_.empty()) return;  // No goals to plan
  for (size_t i = 0; i + 1 < gps_nav_goals_loc_.size(); i += 2) {
    printf("Start %lf %lf\n", gps_nav_goals_loc_[i].lat,
           gps_nav_goals_loc_[i].lon);
    printf("End %lf %lf\n", gps_nav_goals_loc_[i + 1].lat,
           gps_nav_goals_loc_[i + 1].lon);
    const auto& gps_route =
        osm_planner_.plan(gps_nav_goals_loc_[i], gps_nav_goals_loc_[i + 1]);
    printf("Route: %d\n", int(gps_route.size()));
    for (const auto& p : gps_route) {
      printf("%lf %lf %lf\n", p.time, p.lat, p.lon);
    }
  }
}

void Navigation::GPSPlannerTest(Vector2f& cmd_vel, float& cmd_angle_vel) {
  const static bool kDebug = FLAGS_v > 0;
  printf("GPSPlannerTest()\n");
  // Offset current GPS location by 20 meters in map frame. Set as target.
  if (!gps_initialized_ || gps_nav_goals_loc_.empty()) return;

  // Select next nav goal
  ReplanAndSetNextNavGoal(false);

  printf("Robot loc and heading: %f %f %f\n", robot_loc_.x(), robot_loc_.y(),
         robot_angle_);
  printf("GPSPlannerTest(): %f %f\n", nav_goal_loc_.x(), nav_goal_loc_.y());
  Vector2f carrot;
  GetLocalCarrotHeading(carrot, true);

  // Transform carrot to local frame
  local_target_ = Rotation2Df(-robot_angle_) * (carrot - robot_loc_);
  // Select Carrot Location
  if (kDebug) {
    printf("Map Carrot: %f %f\n", carrot.x(), carrot.y());
    printf("Local Carrot: %f %f\n", local_target_.x(), local_target_.y());
  }
  // Run obstacle avoidance
  RunObstacleAvoidance(cmd_vel, cmd_angle_vel);
}

DEFINE_double(max_plan_deviation, 12.8,
              "Maximum premissible deviation from the plan");
bool Navigation::PlanStillValid() {
  if (plan_path_.size() < 2) return false;
  for (size_t i = 0; i + 1 < plan_path_.size(); ++i) {
    const float dist_from_segment = geometry::DistanceFromLineSegment(
        robot_loc_, plan_path_[i].loc, plan_path_[i + 1].loc);
    if (dist_from_segment < FLAGS_max_plan_deviation) {
      return true;
    }
  }
  return false;
}

Vector2f Navigation::GetPathGoal(float target_distance) {
  CHECK_GE(plan_path_.size(), 2u);

  float total_distance = 0.0;

  for (int i = plan_path_.size() - 1; i >= 0; --i) {
    if (i + 1 < static_cast<int>(plan_path_.size())) {
      total_distance += (plan_path_[i].loc - plan_path_[i + 1].loc).norm();
    }
    if (total_distance > target_distance) {
      return plan_path_[i].loc;
    }
  }
  return plan_path_[0].loc;
}

bool Navigation::GetGlobalCarrot(Vector2f& carrot) {
  for (float carrot_dist = params_.intermediate_goal_tolerance;
       carrot_dist > params_.carrot_dist; carrot_dist -= 0.5) {
    // if (GetCarrot(carrot, true, carrot_dist)) {
    if (GetLocalCarrotHeading(carrot, true)) {
      printf("GetGlobalCarrot() %f %f\n", carrot.x(), carrot.y());
      return true;
    }
  }

  return false;
}

bool Navigation::GetGlobalPlan(std::vector<GPSPoint>& plan) const {
  if (gps_nav_goals_loc_.empty()) return false;

  plan = gps_nav_goals_loc_;
  return true;
}

bool Navigation::GetLocalCarrotHeading(Vector2f& carrot, bool global) {
  if (waypoint_planner_) {
    if (!UpdateLearnedLocalTarget()) return false;
    carrot = global ? Vector2f(robot_loc_ + Rotation2Df(robot_angle_) * local_target_) : local_target_;
    return true;
  }
  const bool kDebug = FLAGS_v > 3;
  if (gps_nav_goals_loc_.empty()) return false;
  if (gps_goal_index_ < 0 || gps_goal_index_ >= int(gps_nav_goals_loc_.size()))
    return false;

  if (kDebug) {
    printf("GetLocalCarrotHeading(): nav goal loc %f %f\n", nav_goal_loc_.x(),
           nav_goal_loc_.y());
  }
  Vector2f T_goal_map = nav_goal_loc_;
  Vector2f T_base_map = robot_loc_;

  // Goal carrot is a point on the carrot circle around robot
  Vector2f goal_vec_norm = (T_goal_map - T_base_map).normalized();
  Vector2f local_carrot = goal_vec_norm * params_.carrot_dist;
  // Correct for heading to align with local frame
  local_carrot = Rotation2Df(-robot_angle_) * local_carrot;

  CarrotPlan plan;
  if (carrot_planner_ != nullptr) {
    plan = carrot_planner_->GetCarrot(local_carrot, latest_odom_msg_);
    if (plan.path.empty()) return false;
    local_carrot =
        plan.path[plan.path_idx];  // override local carrot with service planner
    // printf("Carrot Path Start\n");
    for (auto p : plan.path) {
      printf("%f %f\n", p.x(), p.y());
    }
    // printf("Carrot Path End\n");

    printf("GetLocalCarrotHeading(): Global carrot from planner %f %f\n",
           local_carrot.x(), local_carrot.y());
  }

  if (global) {
    // Rotate back to global frame
    local_carrot = Rotation2Df(robot_angle_) * local_carrot;
    carrot = T_base_map + local_carrot;  // Transform carrot to global frame

    // Update all the carrot points in the plan
    for (auto plan_carrot : plan.path) {
      plan_carrot = Rotation2Df(robot_angle_) * plan_carrot;
      plan_carrot = T_base_map + plan_carrot;
      latest_carrot_plan_.path.emplace_back(plan_carrot);
    }
  } else {
    carrot = local_carrot;
    latest_carrot_plan_ = plan;
  }

  return true;
}

bool Navigation::GetLocalCarrot(Vector2f& carrot) {
  return GetCarrot(carrot, false, params_.carrot_dist);
}

bool Navigation::GetCarrot(Vector2f& carrot, bool global, float carrot_dist) {
  const bool kDebug = FLAGS_v > 2;
  vector<GraphDomain::State> plan_path = plan_path_;
  if (global) {
    plan_path = global_plan_path_;
  }
  if (kDebug)
    printf("GetCarrot(): Global: %d plan_path size %d\n", global,
           int(plan_path.size()));
  const float kSqCarrotDist = Sq(carrot_dist);

  // CHECK_GE(plan_path.size(), 2u);

  if ((plan_path[0].loc - robot_loc_).squaredNorm() < kSqCarrotDist) {
    // Goal is within the carrot dist.
    carrot = plan_path[0].loc;
    return true;
  }

  // Find closest line segment in plan to current location
  float closest_dist = FLT_MAX;
  int i0 = 0, i1 = 1;
  for (size_t i = 0; i + 1 < plan_path.size(); ++i) {
    const Vector2f v0 = plan_path[i].loc;
    const Vector2f v1 = plan_path[i + 1].loc;
    const float dist_to_segment =
        geometry::DistanceFromLineSegment(robot_loc_, v0, v1);
    if (dist_to_segment < closest_dist) {
      closest_dist = dist_to_segment;
      i0 = i;
      i1 = i + 1;
    }
  }
  // printf("closest: %d %d %f\n", i0, i1, closest_dist);

  if (closest_dist > kSqCarrotDist) {
    // Closest edge on the plan is farther than carrot dist to the robot.
    // The carrot will be the projection of the robot loc on to the edge.
    const Vector2f v0 = plan_path[i0].loc;
    const Vector2f v1 = plan_path[i1].loc;
    carrot = geometry::ProjectPointOntoLineSegment(robot_loc_, v0, v1);
    return true;
  }

  // Iterate from current line segment to goal until the segment intersects
  // the circle centered at the robot, of radius kCarrotDist.
  // The goal is not within carrot dist of the robot, and the robot is within
  // carrot dist of some line segment. Hence, there must exist at least one
  // vertex along the plan towards the goal that is out of the carrot dist.
  for (int i = i1; i - 1 >= 0; --i) {
    i0 = i;
    // const Vector2f v0 = plan_path_[i].loc;
    const Vector2f v1 = plan_path[i - 1].loc;
    if ((v1 - robot_loc_).squaredNorm() > kSqCarrotDist) {
      break;
    }
  }
  i1 = i0 - 1;
  // printf("i0:%d i1:%d\n", i0, i1);
  const Vector2f v0 = plan_path[i0].loc;
  const Vector2f v1 = plan_path[i1].loc;
  Vector2f r0, r1;
#define V2COMP(v) v.x(), v.y()
  // printf("%f,%f %f,%f %f,%f %f\n",
  //     V2COMP(robot_loc_), V2COMP(v0), V2COMP(v1), (v0 - v1).norm());
  const int num_intersections = geometry::CircleLineIntersection<float>(
      robot_loc_, carrot_dist, v0, v1, &r0, &r1);
  if (num_intersections == 0) {
    fprintf(stderr,
            "Error obtaining intersections:\n v0: (%f %f), v1: (%f %f), "
            "robot_loc_: (%f %f) sq_carrot_dist: (%f) closest_dist: (%f)\n",
            v0.x(), v0.y(), v1.x(), v1.y(), robot_loc_.x(), robot_loc_.y(),
            kSqCarrotDist, closest_dist);
    return false;
  }

  if (num_intersections == 1 ||
      (r0 - v1).squaredNorm() < (r1 - v1).squaredNorm()) {
    carrot = r0;
  } else {
    carrot = r1;
  }
  return true;
}

void Navigation::GetStraightFreePathLength(float* free_path_length,
                                           float* clearance) {
  // How much the robot's body extends in front of its base link frame.
  const float l = 0.5 * params_.robot_length - params_.base_link_offset +
                  params_.obstacle_margin;
  // The robot's half-width.
  const float w = 0.5 * params_.robot_width + params_.obstacle_margin;
  for (const Vector2f& p : fp_point_cloud_) {
    if (fabs(p.y()) > w || p.x() < 0.0f) continue;
    *free_path_length = min(*free_path_length, p.x() - l);
  }
  *clearance = params_.max_clearance;
  for (const Vector2f& p : point_cloud_) {
    if (p.x() - l > *free_path_length || p.x() < 0.0) continue;
    *clearance = min<float>(*clearance, fabs(fabs(p.y() - w)));
  }
  *clearance = max(0.0f, *clearance);
  *free_path_length = max(0.0f, *free_path_length);
}

Vector2f GetFinalPoint(const PathOption& o) {
  if (fabs(o.curvature) < 0.01) {
    return Vector2f(o.free_path_length, 0);
  } else {
    const float r = 1.0f / o.curvature;
    const float a = o.free_path_length / fabs(r);
    return Vector2f(fabs(r) * sin(a), r * (1.0 - cos(a)));
  }
}

DEFINE_double(tx, 0.4, "Test obstacle point - X");
DEFINE_double(ty, -0.38, "Test obstacle point - Y");

void Navigation::RunObstacleAvoidance(Vector2f& vel_cmd, float& ang_vel_cmd) {
  static int num_unsolvable_iter = 0;
  static CumulativeFunctionTimer function_timer_(__FUNCTION__);
  CumulativeFunctionTimer::Invocation invoke(&function_timer_);
  const bool debug = FLAGS_v > 1;

  // Handling potential carrot overrides from social nav
  Vector2f local_target = local_target_;
  if (nav_state_ == NavigationState::kOverride) {
    local_target = override_target_;
  }
  // Handle evaluator specific updates
  std::vector<Vector2f> reference;
  if (waypoint_planner_ && params_.evaluator_type == "linear" && !latest_carrot_plan_.path.empty()) {
    reference.push_back(waypoint_plan_origin_);
    reference.insert(reference.end(), latest_carrot_plan_.path.begin(), latest_carrot_plan_.path.end());
  }
  const TrackingPolyline tracking_reference(reference, params_.max_free_path_length);
  sampler_->reference_path_length = tracking_reference.Length();
  evaluator_->SetReferencePath(reference, params_.max_free_path_length);
  sampler_->Update(robot_vel_, robot_omega_, local_target, fp_point_cloud_,
                   latest_image_);
  evaluator_->Update(robot_loc_, robot_angle_, robot_vel_, robot_omega_,
                     local_target, fp_point_cloud_, latest_image_,
                     latest_odom_msg_);
  auto paths = sampler_->GetSamples(params_.num_options);
  if (paths.size() == 0) {
    // No options, just stop.
    Halt(vel_cmd, ang_vel_cmd);
    if (debug) printf("No paths found\n");
    return;
  }
  if (debug) {
    std::vector<float> learned_costs;
    std::vector<float> path_costs;
    if (params_.evaluator_type == "cost_map_service") {
      learned_costs =
          dynamic_cast<DeepCostMapEvaluatorService*>(evaluator_.get())
              ->GetLearnedPathCosts();
      path_costs = dynamic_cast<DeepCostMapEvaluatorService*>(evaluator_.get())
                       ->GetPathCosts();
    }
    if (learned_costs.empty() || path_costs.empty()) {
      learned_costs = std::vector<float>(paths.size(), 0.0f);
      path_costs = std::vector<float>(paths.size(), 0.0f);
    }
    printf(
        "%lu options (fpl, length, curvature, clearance, dist_to_goal, "
        "angle_to_goal, learned_cost, path_cost)\n",
        paths.size());
    int i = 0;
    for (auto p : paths) {
      float dist_to_goal = (p->EndPoint().translation - local_target).norm();
      float angle_to_goal =
          geometry::VectorAngle(local_target, p->EndPoint().translation);
      ConstantCurvatureArc arc =
          *reinterpret_cast<ConstantCurvatureArc*>(p.get());
      printf("%3d: %7.5f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f\n", i,
             arc.fpl, arc.length, arc.curvature, arc.clearance, dist_to_goal,
             angle_to_goal, learned_costs[i], path_costs[i]);
      i++;
    }
  }
  auto best_path = evaluator_->FindBest(paths);
  if (tracking_reference.Valid() && best_path == nullptr) {
    // Never replay a previous rollout when every current candidate is blocked.
    vel_cmd.setZero();
    ang_vel_cmd = 0.f;
    best_option_.reset();
    last_options_ = paths;
    return;
  }
  // printf("RunObstacleAvoidance(): best_path is null %d\n",
  //        best_path == nullptr);
  if (best_path == nullptr &&
      num_unsolvable_iter >= FLAGS_max_unsolvable_iterations) {
    if (debug) printf("No best path found\n");

    // No valid path found!
    Eigen::Vector2f prev_local_target = local_target_;
    Eigen::Vector2f temp_target;
    GetCarrot(temp_target, false, params_.recovery_carrot_dist);
    // Eigen::Vector2f temp_target =
    // GetPathGoal(params_.recovery_carrot_dist);
    local_target_ = Rotation2Df(-robot_angle_) * (temp_target - robot_loc_);
    TurnInPlace(vel_cmd, ang_vel_cmd);
    local_target_ = prev_local_target;
    return;
  } else if (best_path == nullptr) {
    num_unsolvable_iter++;
    // Simply execute last best path option if it exists
    best_path = best_option_;
    if (debug) printf("No best path found, iter s%d\n", num_unsolvable_iter);
  } else {
    num_unsolvable_iter = 0;
  }
  if (debug) printf("Found best path\n");
  ang_vel_cmd = 0;
  vel_cmd = {0, 0};

  if (best_path == nullptr) {
    printf("Best option is null\n");
    return;
  }

  float max_map_speed = params_.linear_limits.max_speed;
  planning_domain_.GetClearanceAndSpeedFromLoc(robot_loc_, nullptr,
                                               &max_map_speed);
  auto linear_limits = params_.linear_limits;
  linear_limits.max_speed = min(max_map_speed, params_.linear_limits.max_speed);
  best_path->GetControls(linear_limits, params_.angular_limits, params_.dt,
                         robot_vel_, robot_omega_, vel_cmd, ang_vel_cmd);
  last_options_ = paths;
  best_option_ = best_path;
  if (debug) printf("Finished running obst av\n");
}

void Navigation::Halt(Vector2f& cmd_vel, float& angular_vel_cmd) {
  const float kEpsSpeed = 0.01;
  const float velocity = robot_vel_.x();
  float velocity_cmd = 0;
  if (fabs(velocity) > kEpsSpeed) {
    const float dv = params_.linear_limits.max_deceleration * params_.dt;
    if (velocity < -dv) {
      velocity_cmd = velocity + dv;
    } else if (velocity > dv) {
      velocity_cmd = velocity - dv;
    } else {
      velocity_cmd = 0;
    }
  }
  cmd_vel = {velocity_cmd, 0};
  // TODO: motion profiling for omega
  angular_vel_cmd = 0;
}

void Navigation::TurnInPlace(Vector2f& cmd_vel, float& cmd_angle_vel) {
  // needs to be updated
  static const bool kDebug = false;
  const float kMaxLinearSpeed = 0.1;
  const float velocity = robot_vel_.x();
  cmd_angle_vel = 0;

  if (fabs(velocity) > kMaxLinearSpeed) {
    Halt(cmd_vel, cmd_angle_vel);
    return;
  }
  float dTheta = 0;
  if (nav_state_ == NavigationState::kRun) {
    dTheta = atan2(local_target_.y(), local_target_.x());
  } else if (nav_state_ == NavigationState::kTurnInPlace) {
    dTheta = AngleDiff(nav_goal_angle_, robot_angle_);
  }
  if (kDebug)
    printf("dTheta: %f robot_angle: %f\n", RadToDeg(dTheta),
           RadToDeg(robot_angle_));

  const float s = Sign(dTheta);
  if (robot_omega_ * dTheta < 0.0f) {
    if (kDebug) printf("Wrong way\n");
    const float dv = params_.dt * params_.angular_limits.max_acceleration;
    // Turning the wrong way!
    if (fabs(robot_omega_) < dv) {
      cmd_angle_vel = 0;
    } else {
      cmd_angle_vel = robot_omega_ - Sign(robot_omega_) * dv;
    }
  } else {
    cmd_angle_vel =
        s * Run1DTimeOptimalControl(params_.angular_limits, 0, s * robot_omega_,
                                    s * dTheta, 0, params_.dt);
  }
  cmd_vel = {0, 0};
}

void Navigation::Pause() { nav_state_ = NavigationState::kHalt; }

void Navigation::SetMaxVel(const float vel) {
  // deprecated: move to motion planner implementation
  params_.linear_limits.max_speed = vel;
}

void Navigation::SetMaxAccel(const float accel) {
  // deprecated: move to motion planner implementation
  params_.linear_limits.max_acceleration = accel;
  return;
}

void Navigation::SetMaxDecel(const float decel) {
  // deprecated: move to motion planner implementation
  params_.linear_limits.max_deceleration = decel;
  return;
}

void Navigation::SetAngAccel(const float accel) {
  // deprecated: move to motion planner implementation
  params_.angular_limits.max_acceleration = accel;
  return;
}

void Navigation::SetAngVel(const float vel) {
  // deprecated: move to motion planner implementation
  params_.angular_limits.max_speed = vel;
  return;
}

void Navigation::SetObstacleMargin(const float margin) {
  // deprecated: move to motion planner implementation
  params_.obstacle_margin = margin;
  return;
}

void Navigation::SetClearanceWeight(const float weight) {
  // deprecated: move to motion planner implementation
  LinearEvaluator* evaluator = dynamic_cast<LinearEvaluator*>(evaluator_.get());
  evaluator->SetClearanceWeight(weight);
  return;
}

void Navigation::SetCarrotDist(const float carrot_dist) {
  // deprecated: move to motion planner implementation
  params_.carrot_dist = carrot_dist;
  return;
}

Eigen::Vector2f Navigation::GetTarget() { return local_target_; }

Eigen::Vector2f Navigation::GetOverrideTarget() { return override_target_; }

Eigen::Vector2f Navigation::GetVelocity() { return robot_vel_; }

float Navigation::GetAngularVelocity() { return robot_omega_; }

string Navigation::GetNavStatus() {
  // deprecated: move this to state machine
  switch (nav_state_) {
    case NavigationState::kInitialize: {
      return "Initialize";
    } break;
    case NavigationState::kHalt: {
      return "Halt";
    } break;
    case NavigationState::kRun: {
      return "Run";
    } break;
    case NavigationState::kTurnInPlace: {
      return "TurnInPlace";
    } break;
    case NavigationState::kRecovery: {
      return "Recovery";
    } break;
    default: {
      return "Unknown";
    } break;
  }
}

uint8_t Navigation::GetNavStatusUint8() {
  return static_cast<uint8_t>(nav_state_);
}

vector<Vector2f> Navigation::GetPredictedCloud() { return fp_point_cloud_; }

float Navigation::GetCarrotDist() { return params_.carrot_dist; }

float Navigation::GetObstacleMargin() { return params_.obstacle_margin; }

bool Navigation::GetRobotPose(Eigen::Vector3f& pose) {
  if (!gps_initialized_ || !odom_initialized_) {
    return false;
  }
  // Retrieve uncomponensated robot pose
  Eigen::Vector2f robot_loc =
      gps_translator_.GpsToGlobalCoord(robot_gps_loc_).cast<float>();
  float robot_angle =
      static_cast<float>(gps_translator_.GpsToGlobalHeading(robot_gps_loc_));

  pose = Eigen::Vector3f(robot_loc.x(), robot_loc.y(), robot_angle);
  return true;
}

float Navigation::GetRobotWidth() { return params_.robot_width; }

float Navigation::GetRobotLength() { return params_.robot_length; }

vector<std::shared_ptr<PathRolloutBase>> Navigation::GetLastPathOptions() {
  return last_options_;
}

bool Navigation::GetVisualizationImage(cv::Mat& image, cv::Mat& bev_image) {
  if (params_.evaluator_type == "cost_map") {
    image = dynamic_cast<DeepCostMapEvaluator*>(evaluator_.get())
                ->latest_vis_image_;
    return true;
  } else if (params_.evaluator_type == "cost_map_service") {
    image = dynamic_cast<DeepCostMapEvaluatorService*>(evaluator_.get())
                ->GetAnnotatedRGBImage();
    bev_image = dynamic_cast<DeepCostMapEvaluatorService*>(evaluator_.get())
                    ->GetAnnotatedBEVImage();
    return true;
  } else if (params_.evaluator_type == "terrain2") {
    image =
        dynamic_cast<TerrainEvaluator*>(evaluator_.get())->annotated_rgb_image_;
    bev_image =
        dynamic_cast<TerrainEvaluator*>(evaluator_.get())->latest_vis_image_;
    return true;
  } else {
    std::cerr << "No visualization image for linear evaluator" << std::endl;
    exit(1);
  }
  return false;
}

std::shared_ptr<PathRolloutBase> Navigation::GetOption() {
  return best_option_;
}

vector<GraphDomain::State> Navigation::GetPlanPath() { return plan_path_; }

vector<GraphDomain::State> Navigation::GetGlobalPath() {
  return global_plan_path_;
}

bool Navigation::GetCarrotPlan(CarrotPlan& plan) {
  if (latest_carrot_plan_.path.empty()) return false;
  if (waypoint_planner_ || LanguageGoalActive()) {
    plan = latest_carrot_plan_;  // already transformed into the current local frame
    return true;
  }

  // Transform carrot plan from global to local frame
  for (const auto& p : latest_carrot_plan_.path) {
    Vector2f plan_carrot = Rotation2Df(-robot_angle_) * (p - robot_loc_);
    plan.path.push_back(plan_carrot);
  }
  plan.path_idx = 0;
  return true;
}

bool Navigation::GetRawWaypointPlan(CarrotPlan& plan, double& age_s) {
  if (!waypoint_planner_ || !odom_initialized_) return false;
  WaypointPlan original;
  if (!waypoint_planner_->GetPlan(&original)) return false;
  Eigen::Isometry3f current_pose = Eigen::Isometry3f::Identity();
  current_pose.linear() = latest_odom_msg_.orientation.normalized().toRotationMatrix();
  current_pose.translation() = latest_odom_msg_.position;
  plan.path = TransformWaypointPlan(original, current_pose);
  plan.path_idx = 0;
  age_s = latest_odom_msg_.time - original.stamp + std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_odometry_update_).count();
  return !plan.path.empty();
}

Eigen::Vector2f Navigation::GetIntermediateGoal() { return intermediate_goal_; }

int Navigation::GetNextGPSGlobalGoal(int start_goal_index) {
  if (gps_nav_goals_loc_.empty() || !gps_initialized_) return -1;

  const bool kDebug = FLAGS_v > 2;
  // Never go back, Never surrender
  const auto& final_goal = gps_nav_goals_loc_.back();
  for (int i = start_goal_index + 1; i < int(gps_nav_goals_loc_.size()); ++i) {
    GPSPoint subgoal = gps_nav_goals_loc_[i];
    double robot_to_final_goal = gpsDistance(robot_gps_loc_, final_goal);
    double subgoal_to_final_goal = gpsDistance(subgoal, final_goal);
    double robot_to_subgoal = gpsDistance(robot_gps_loc_, subgoal);

    if (kDebug) {
      printf("Checking subgoal %d\n", i);
      printf("Robot dist to final goal: %f\n", robot_to_final_goal);
      printf("Subgoal dist to final goal: %f\n", subgoal_to_final_goal);
      printf("Robot dist to subgoal: %f\n", robot_to_subgoal);
    }
    if (robot_to_final_goal < subgoal_to_final_goal ||
        robot_to_subgoal < params_.intermediate_goal_tolerance) {
      start_goal_index = i;
    }
  }

  return start_goal_index;
}

bool Navigation::IsGoalAvailable() {
  if (LanguageGoalActive()) return true;
  if (gps_nav_goals_loc_.empty()) return false;
  if (gps_goal_index_ < 0 || gps_goal_index_ >= int(gps_nav_goals_loc_.size()))
    return false;
  return true;
}

bool Navigation::IsGoalInFOV(const Vector2f& local_goal) {
  if (local_goal.x() == 0 && local_goal.y() == 0) return true;
  const float angle_to_goal = atan2(local_goal.y(), local_goal.x());

  return AngleDist(angle_to_goal, 0.0f) < (params_.local_fov / 2.0f);
}

bool Navigation::IsGoalReached() {
  return local_target_.squaredNorm() < Sq(params_.target_dist_tolerance) &&
         robot_vel_.squaredNorm() < Sq(params_.target_vel_tolerance);
}

// bool Navigation::IsGoalInFOV_deprecated(const Vector2f& goal_loc) {
//   if (goal_loc.x() == 0 && goal_loc.y() == 0) return true;
//   // Assumes goal is in map frame
//   const Vector2f local_goal =
//       Rotation2Df(-robot_angle_) * (goal_loc - robot_loc_);
//   const float angle_to_goal = atan2(local_goal.y(), local_goal.x());
//   // const float min_angle = -params_.local_fov / 2;  // in radians
//   // const float max_angle = params_.local_fov / 2;   // in radians

//   return AngleDist(angle_to_goal, 0.0f) < (params_.local_fov / 2.0f);
// }

void Navigation::ReplanAndSetNextNavGoal(bool replan) {
  if (gps_nav_goals_loc_.empty() || !gps_initialized_ ||
      gps_goal_index_ > int(gps_nav_goals_loc_.size()))
    return;

  if (replan) {  // Replans, sets next nav goal, and sets it as next goal
    vector<GPSPoint> goals = {gps_nav_goals_loc_.back()};
    const auto& route = this->GlobalPlan(robot_gps_loc_, goals);
    const auto& map_route = this->GPSRouteToMap(route);
    this->SetGPSNavGoals(route);  // Updates gps_goal_index_
    // Republish new route
    throw std::runtime_error("Replanning not implemented");
  } else {  // Only update next goal if not replanning
    gps_goal_index_ = GetNextGPSGlobalGoal(gps_goal_index_);
  }

  if (gps_goal_index_ < 0 || gps_goal_index_ >= int(gps_nav_goals_loc_.size()))
    return;

  nav_goal_loc_ =
      gps_translator_.GpsToGlobalCoord(gps_nav_goals_loc_[gps_goal_index_])
          .cast<float>();
  nav_goal_angle_ = static_cast<float>(
      gps_translator_.GpsToGlobalHeading(gps_nav_goals_loc_[gps_goal_index_]));
  // Push next nav goal for visualization
}

void Navigation::HandleRun(const double& time, Vector2f& cmd_vel,
                           float& cmd_angle_vel) {
  RunObstacleAvoidance(cmd_vel, cmd_angle_vel);
}

void Navigation::HandleTurnInPlace(const double& time, Vector2f& cmd_vel,
                                   float& cmd_angle_vel) {
  TurnInPlace(cmd_vel, cmd_angle_vel);
}

void Navigation::HandleRecovery(const double& time, Vector2f& cmd_vel,
                                float& cmd_angle_vel) {
  RunObstacleAvoidance(cmd_vel, cmd_angle_vel);
  recovery_service_->Recover();
}

void Navigation::SetStateMachineConditions() {
  // set the state machine conditions
  const bool kDebug = FLAGS_v > 1;

  // check if goal is available
  bool isGoalAvailable = IsGoalAvailable();
  state_machine_.SetState(StateConditions::kIsGoalAvailable,
                          isGoalAvailable);  // halt if goal is not available

  if (LanguageGoalActive()) {
    // Text goal: the carrot service alone drives. A valid carrot means go;
    // none (declined, expired, planner down) means halt until the next one.
    const bool isCarrotValid = UpdateExternalLocalTarget();
    state_machine_.SetState(StateConditions::kIsGoalAvailable, isCarrotValid);
    state_machine_.SetState(StateConditions::kIsGlobalPathValid, true);
    state_machine_.SetState(StateConditions::kIsGoalReached, false);
    state_machine_.SetState(StateConditions::kIsGoalInFOV,
                            IsGoalInFOV(local_target_));
    state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain,
                            false);
    state_machine_.SetState(StateConditions::kIsRecoveryNeeded, false);
    return;
  }

  if (waypoint_planner_) {
    // A missing/expired local plan sets local_target_ to zero. That must never
    // be mistaken for reaching the mission's final GPS destination.
    const bool reached = isGoalAvailable && !gps_nav_goals_loc_.empty() &&
        gpsDistance(robot_gps_loc_, gps_nav_goals_loc_.back()) <= params_.waypoint_goal_tolerance_m;
    const bool valid = isGoalAvailable && !reached && UpdateLearnedLocalTarget();
    state_machine_.SetState(StateConditions::kIsGoalAvailable, valid);
    state_machine_.SetState(StateConditions::kIsGlobalPathValid, true);
    state_machine_.SetState(StateConditions::kIsGoalReached, reached);
    state_machine_.SetState(StateConditions::kIsGoalInFOV, valid && IsGoalInFOV(local_target_));
    state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain, false);
    state_machine_.SetState(StateConditions::kIsRecoveryNeeded, false);
    return;
  }

  // if goal is available
  if (isGoalAvailable) {
    bool isGlobalPathValid = PlanStillValid();
    state_machine_.SetState(StateConditions::kIsGlobalPathValid,
                            isGlobalPathValid);

    bool isCarrotValid = UpdateLocalTarget();
    bool isFailureDetected;
    bool isRecoveryNeeded;
    if (recovery_service_->IsRecoveryInProgress()) {
      // recovery in progress, do not update carrot
      isFailureDetected = true;
      isRecoveryNeeded = true;
      state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain,
                              false);
      state_machine_.SetState(StateConditions::kIsRecoveryNeeded, true);
    } else if (recovery_service_->IsRecoveryTerminated()) {
      // we are in inside the recovery state and should move to halt state
      assert(state_machine_.GetState() == NavigationState::kRecovery);
      state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain,
                              true);
      state_machine_.SetState(StateConditions::kIsRecoveryNeeded, false);
    } else {
      recovery_service_->Update(GetOption());  // sync recovery service with
                                               // previous best path
      FailureStatus failure_status =
          recovery_service_->DetectFailure(isCarrotValid);
      if (failure_status == FailureStatus::Uncertain) {
        state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain,
                                true);
      } else {
        state_machine_.SetState(StateConditions::kIsFailureDetectionUncertain,
                                false);
      }
      isFailureDetected = failure_status == FailureStatus::True;
      isRecoveryNeeded = !isCarrotValid || isFailureDetected;
      state_machine_.SetState(StateConditions::kIsRecoveryNeeded,
                              isRecoveryNeeded);
    }

    bool isGoalReached = IsGoalReached();
    state_machine_.SetState(StateConditions::kIsGoalReached, isGoalReached);

    bool isGoalInFOV = IsGoalInFOV(local_target_);
    state_machine_.SetState(StateConditions::kIsGoalInFOV, isGoalInFOV);

    if (kDebug)
      printf(
          "SetStateMachineConditions() isGoalReached %d isGlobalPathValid %d "
          "isGoalInFOV %d isCarrotValid %d isFailureDetected %d "
          "isRecoveryNeeded %d\n",
          isGoalReached, isGlobalPathValid, isGoalInFOV, isCarrotValid,
          isFailureDetected, isRecoveryNeeded);
  }
}

bool Navigation::UpdateExternalLocalTarget() {
  if (waypoint_planner_) return UpdateLearnedLocalTarget();
  std::string task;
  {
    std::lock_guard<std::mutex> lock(language_goal_mutex_);
    task = language_goal_;
  }
  if (carrot_planner_ == nullptr) return false;
  // The request's pose is a hint (straight ahead); planners driven by text
  // ignore it.
  CarrotPlan plan;
  if (!carrot_planner_->TryGetCarrot(Vector2f(params_.carrot_dist, 0.0f),
                                     latest_odom_msg_, task, &plan) ||
      plan.path.empty()) {
    local_target_.setZero();
    latest_carrot_plan_.path.clear();
    return false;
  }
  local_target_ = plan.path[plan.path_idx];
  latest_carrot_plan_ = plan;
  return true;
}

bool Navigation::UpdateLearnedLocalTarget() {
  std::string task;
  {
    std::lock_guard<std::mutex> lock(language_goal_mutex_);
    task = language_goal_;
  }
  nav_msgs::msg::Path route;
  geometry_msgs::msg::TransformStamped route_to_odom;
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = params_.waypoint_odom_frame;
  goal.pose.orientation.w = 1.0;
  route.header.frame_id = params_.waypoint_odom_frame;
  if (task.empty()) {
    if (gps_nav_goals_loc_.empty() || !gps_initialized_ || odom_history_.empty()) return false;
    ReplanAndSetNextNavGoal(false);
    // Send stable map vertices and their GPS-time placement separately. Memo
    // caches each placement; a later GPS correction must not move an old route
    // snapshot or a predicted local plan. Local plan tracking below uses odom only.
    if (waypoint_gps_stamp_ != robot_gps_loc_.time) {
      Eigen::Affine2f T_base_map, T_base_odom;
      GetCompensatedOdomUTMTransform(T_base_map, T_base_odom);
      waypoint_T_odom_map_ = T_base_odom * T_base_map.inverse();
      waypoint_gps_stamp_ = robot_gps_loc_.time;
    }
    const auto& T_odom_map = waypoint_T_odom_map_;
    route.header.frame_id = "memo_gps_map";
    route.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(robot_gps_loc_.time * 1e9)));
    route_to_odom.header.frame_id = params_.waypoint_odom_frame;
    route_to_odom.header.stamp = route.header.stamp;
    route_to_odom.child_frame_id = route.header.frame_id;
    route_to_odom.transform.translation.x = T_odom_map.translation().x();
    route_to_odom.transform.translation.y = T_odom_map.translation().y();
    const float map_yaw = std::atan2(T_odom_map.linear()(1, 0), T_odom_map.linear()(0, 0));
    route_to_odom.transform.rotation.z = std::sin(map_yaw * .5f);
    route_to_odom.transform.rotation.w = std::cos(map_yaw * .5f);
    for (const auto& gps : gps_nav_goals_loc_) {
      const Eigen::Vector2f point = gps_translator_.GpsToGlobalCoord(gps).cast<float>();
      geometry_msgs::msg::PoseStamped pose;
      pose.header = route.header;
      pose.pose.position.x = point.x();
      pose.pose.position.y = point.y();
      pose.pose.orientation.w = 1.0;
      route.poses.push_back(pose);
    }
    goal = route.poses.back();
  } else {
    // Text-only goals have no OSM route. A robot-local hint lets deployment
    // build a centred straight route, while the instruction carries the task.
    goal.header.frame_id = params_.waypoint_plan_frame;
    goal.pose.position.x = params_.carrot_dist;
  }
  waypoint_planner_->RequestPlan(goal, route, task, waypoint_route_revision_, route_to_odom);
  WaypointPlan original;
  if (!waypoint_planner_->GetPlan(&original)) {
    latest_carrot_plan_.path.clear();
    local_target_.setZero();
    return false;
  }
  const double odom_delay = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_odometry_update_).count();
  const double age = latest_odom_msg_.time - original.stamp + odom_delay;
  if (age < -0.1 || (params_.carrot_max_age_s > 0.0 && age > params_.carrot_max_age_s)) {
    LOG_EVERY_N(WARNING, 20) << "Memo plan cannot be tracked: observation age "
        << age << " s (allowed -0.1 to " << params_.carrot_max_age_s
        << " s); check sensor timestamps and inference latency";
    latest_carrot_plan_.path.clear();
    local_target_.setZero();
    return false;
  }
  Eigen::Isometry3f current_pose = Eigen::Isometry3f::Identity();
  current_pose.linear() = latest_odom_msg_.orientation.normalized().toRotationMatrix();
  current_pose.translation() = latest_odom_msg_.position;
  // T_current_image = inverse(T_odom_current) * T_odom_image. Keep the cached
  // plan untouched; recompute from its image-time pose on every control tick.
  latest_carrot_plan_.path = TransformWaypointPlan(original, current_pose);
  waypoint_plan_origin_ = (current_pose.inverse() * original.image_pose).translation().head<2>();
  latest_carrot_plan_.path_idx = static_cast<int>(WaypointTrackingIndex(
      latest_carrot_plan_.path, params_.waypoint_lookahead_m));
  if (latest_carrot_plan_.path.empty() || latest_carrot_plan_.path.back().norm() <= params_.carrot_reach_dist) {
    latest_carrot_plan_.path.clear();  // raw cache remains available for diagnostics
    local_target_.setZero();
    return false;
  }
  local_target_ = latest_carrot_plan_.path[latest_carrot_plan_.path_idx];
  return true;
}

bool Navigation::UpdateLocalTarget() {
  /**
  Class Modifications: local_target_, plan_path_: intermediate plan
  **/
  static bool kDebug = FLAGS_v > 1;

  CHECK(gps_nav_goals_loc_.size() > 0);
  /**
   * Conditions:
   *  1. If goal is invalid, replan global path.
   *  2. If goal is still valid, update next global goal
   */
  bool isGPSGoalValid = true;  // PlanStillValid();
  ReplanAndSetNextNavGoal(!isGPSGoalValid);

  /** Run intermediate planner */
  if (!PlanStillValid()) {
    if (kDebug) {
      printf("Replanning robot_loc_ %f %f to nav_goal_loc_ %f %f\n",
             robot_loc_.x(), robot_loc_.y(), nav_goal_loc_.x(),
             nav_goal_loc_.y());
    }

    plan_path_ = Plan(robot_loc_, nav_goal_loc_);
  }
  /** Set local target */
  Vector2f carrot(0, 0);
  bool foundCarrot = GetLocalCarrotHeading(carrot, true);
  if (kDebug) {
    printf("Local carrot %f %f\n", carrot.x(), carrot.y());
    printf("Next GPS goal %f %f\n", nav_goal_loc_.x(), nav_goal_loc_.y());
    printf("Current Robot loc %f %f\n", robot_loc_.x(), robot_loc_.y());
  }
  if (!foundCarrot) {
    if (kDebug) printf("UpdaetLocalTarget(): Carrot not found");
    return false;
  }
  // Local Navigation (Convert global to local coordinates)
  local_target_ = Rotation2Df(-robot_angle_) * (carrot - robot_loc_);
  printf("Local target %f %f\n", local_target_.x(), local_target_.y());
  return true;
}

bool Navigation::Run(const double& time, Vector2f& cmd_vel,
                     float& cmd_angle_vel) {
  const bool kDebug = FLAGS_v > 1;
  if (!initialized_) {
    if (kDebug) printf("Parameters and maps not initialized\n");
    return false;
  }
  if (!odom_initialized_) {
    if (kDebug) printf("Odometry not initialized\n");
    return false;
  }
  // A text goal needs only odometry; GPS goals need the GPS fix.
  const bool language_goal = LanguageGoalActive();
  if (!language_goal && !gps_initialized_) {
    if (kDebug) printf("GPS not initialized\n");
    return false;
  }
  if (!language_goal && !gps_translator_.Initialized()) {
    if (kDebug) printf("GPS translator not initialized\n");
    return false;
  }
  if (kDebug) printf("Navigation::Run() before forward predict\n");

  ForwardPredict(time + params_.system_latency);

  if (kDebug) printf("Navigation::Run() after forward predict\n");
  if (FLAGS_test_toc) {
    TrapezoidTest(cmd_vel, cmd_angle_vel);
    return true;
  } else if (FLAGS_test_obstacle) {
    ObstacleTest(cmd_vel, cmd_angle_vel);
    return true;
  } else if (FLAGS_test_avoidance) {
    ObstAvTest(cmd_vel, cmd_angle_vel);
    return true;
  } else if (FLAGS_test_planner) {
    PlannerTest();
    return true;
  } else if (FLAGS_test_osm_planner) {
    OSMPlannerTest();
    return true;
  } else if (FLAGS_test_gps_planner) {
    GPSPlannerTest(cmd_vel, cmd_angle_vel);
    return true;
  }
  if (FLAGS_test_latency) {
    LatencyTest(cmd_vel, cmd_angle_vel);
    return true;
  }

  SetStateMachineConditions();
  state_machine_.TransitionState();
  if (nav_state_ != NavigationState::kHalt &&
      state_machine_.GetState() == NavigationState::kHalt) {
    // Transition to Halt state, clear detection buffer
    recovery_service_->ResetRecovery();
  }
  nav_state_ = state_machine_.GetState();
  if (kDebug) {
    const auto& curr_nav_state_str = state_machine_.GetStateString();
    printf("Navigation::Run() Transitioned to new state %s\n",
           curr_nav_state_str.c_str());
  }

  switch (nav_state_) {
    case NavigationState::kInitialize: {
      cmd_vel = {0, 0};
      cmd_angle_vel = 0;
    } break;
    case NavigationState::kHalt: {
      cmd_vel = {0, 0};
      cmd_angle_vel = 0;
    } break;
    case NavigationState::kRun: {
      HandleRun(time, cmd_vel, cmd_angle_vel);
    } break;
    case NavigationState::kTurnInPlace: {
      HandleTurnInPlace(time, cmd_vel, cmd_angle_vel);
    } break;
    case NavigationState::kRecovery: {
      HandleRecovery(time, cmd_vel, cmd_angle_vel);
    } break;
    default: {
    } break;
  }

  return true;
}

}  // namespace navigation
