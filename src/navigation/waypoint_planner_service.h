#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <amrl_msgs/action/memo_motion_plan.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "waypoint_plan.h"

namespace navigation {

// Local planner client, following DeepCostMapEvaluatorService's separate node
// and protected result cache. Memo exposes an action, so use its actual action
// interface rather than introducing an incompatible ROS service.
class WaypointPlannerService {
 public:
  WaypointPlannerService(const std::string& action_name, double timeout_s,
                        const std::string& odom_frame, const std::string& plan_frame);
  ~WaypointPlannerService();

  // Non-blocking: at most one action in flight. The last successful plan stays
  // available while the next request runs; navigation enforces observation age.
  void RequestPlan(const geometry_msgs::msg::PoseStamped& goal,
                   const nav_msgs::msg::Path& route, const std::string& task,
                   uint64_t route_id = 0,
                   const geometry_msgs::msg::TransformStamped& route_to_odom = {});
  bool GetPlan(WaypointPlan* plan);
  // Mission changes invalidate cached and in-flight results.
  void Reset();

 private:
  using Action = amrl_msgs::action::MemoMotionPlan;
  void Worker();
  std::optional<WaypointPlan> CallPlanner(const Action::Goal& request, uint64_t generation);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic_bool stopping_{false};
  std::mutex mutex_;
  std::condition_variable cv_;
  bool busy_ = false;
  std::atomic_uint64_t generation_{0};
  std::optional<Action::Goal> pending_;
  std::optional<WaypointPlan> latest_;
  double timeout_s_;
  std::string odom_frame_, plan_frame_;
  std::thread worker_;
};

}  // namespace navigation
