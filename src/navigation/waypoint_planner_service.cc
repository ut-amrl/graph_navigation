#include "waypoint_planner_service.h"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>

namespace navigation {
namespace {
using Clock = std::chrono::steady_clock;

double Seconds(const builtin_interfaces::msg::Time& stamp) {
  return stamp.sec + stamp.nanosec * 1e-9;
}

template <typename Future>
bool Wait(rclcpp::Executor& executor, Future& future, Clock::time_point deadline,
          const std::atomic_bool& stopping, const std::atomic_uint64_t& generation,
          uint64_t expected_generation) {
  while (rclcpp::ok() && !stopping && generation == expected_generation && Clock::now() < deadline) {
    const auto status = executor.spin_until_future_complete(future, std::chrono::milliseconds(50));
    if (status == rclcpp::FutureReturnCode::SUCCESS) return true;
    if (status == rclcpp::FutureReturnCode::INTERRUPTED) return false;
  }
  return false;
}
}  // namespace

WaypointPlannerService::WaypointPlannerService(const std::string& action_name,
    double timeout_s, const std::string& odom_frame, const std::string& plan_frame)
    : timeout_s_(timeout_s), odom_frame_(odom_frame), plan_frame_(plan_frame) {
  if (timeout_s <= 0.0) throw std::invalid_argument("waypoint timeout must be positive");
  node_ = rclcpp::Node::make_shared("memo_waypoint_planner_client");
  client_ = rclcpp_action::create_client<Action>(node_, action_name);
  executor_.add_node(node_);
  worker_ = std::thread(&WaypointPlannerService::Worker, this);
}

WaypointPlannerService::~WaypointPlannerService() {
  stopping_ = true;
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  executor_.remove_node(node_);
}

void WaypointPlannerService::RequestPlan(const geometry_msgs::msg::PoseStamped& goal,
    const nav_msgs::msg::Path& route, const std::string& task, uint64_t route_id,
    const geometry_msgs::msg::TransformStamped& route_to_odom) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (busy_ || stopping_) return;
  Action::Goal request;
  request.goal = goal;
  request.route = route;
  request.task = task;
  request.route_id = route_id;
  request.route_to_odom = route_to_odom;
  // Zero stamp selects the latest camera observation, not the request-time pose.
  pending_ = std::move(request);
  busy_ = true;
  cv_.notify_one();
}

bool WaypointPlannerService::GetPlan(WaypointPlan* plan) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latest_) return false;
  *plan = *latest_;
  return true;
}

void WaypointPlannerService::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  ++generation_;
  latest_.reset();
  if (pending_) {
    pending_.reset();
    busy_ = false;
  }
}

void WaypointPlannerService::Worker() {
  while (!stopping_) {
    Action::Goal request;
    uint64_t generation;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
      if (stopping_) return;
      request = std::move(*pending_);
      pending_.reset();
      generation = generation_;
    }
    std::optional<WaypointPlan> plan;
    try {
      plan = CallPlanner(request, generation);
    } catch (const std::exception& exc) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Memo planner request failed: %s", exc.what());
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation == generation_ && plan && (!latest_ || plan->stamp > latest_->stamp)) {
        latest_ = std::move(plan);
      }
      busy_ = false;
    }
  }
}

std::optional<WaypointPlan> WaypointPlannerService::CallPlanner(const Action::Goal& request, uint64_t generation) {
  if (!client_->action_server_is_ready()) return std::nullopt;
  const auto deadline = Clock::now() +
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout_s_));
  auto abandoned = std::make_shared<std::atomic_bool>(false);
  std::weak_ptr<rclcpp_action::Client<Action>> weak_client = client_;
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback = [abandoned, weak_client](auto handle) {
    if (*abandoned && handle) {
      if (auto client = weak_client.lock()) client->async_cancel_goal(handle);
    }
  };
  auto sent = client_->async_send_goal(request, options);
  if (!Wait(executor_, sent, deadline, stopping_, generation_, generation)) {
    *abandoned = true;  // cancel even if the acknowledgement arrives after our timeout/reset
    if (sent.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      if (auto handle = sent.get()) client_->async_cancel_goal(handle);
    }
    if (!stopping_ && generation_ == generation) {
      throw std::runtime_error("timed out waiting for Memo goal acknowledgement");
    }
    return std::nullopt;
  }
  auto handle = sent.get();
  if (!handle) throw std::runtime_error("Memo action server rejected the goal");
  auto result = client_->async_get_result(handle);
  if (!Wait(executor_, result, deadline, stopping_, generation_, generation)) {
    client_->async_cancel_goal(handle);
    if (!stopping_ && generation_ == generation) {
      throw std::runtime_error("timed out waiting for Memo plan result");
    }
    return std::nullopt;
  }
  const auto wrapped = result.get();
  if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result) {
    throw std::runtime_error("Memo action did not succeed (result code " +
                             std::to_string(static_cast<int>(wrapped.code)) + ")");
  }
  const auto& reply = *wrapped.result;
  if (reply.plan.poses.empty() || reply.plan.header.frame_id != plan_frame_ ||
      reply.image_pose.header.frame_id != odom_frame_ ||
      reply.plan.header.stamp != reply.image_stamp || reply.image_pose.header.stamp != reply.image_stamp) {
    throw std::runtime_error("Memo returned an empty plan or inconsistent frames/timestamps");
  }
  WaypointPlan plan;
  plan.stamp = Seconds(reply.image_stamp);
  const auto& p = reply.image_pose.pose.position;
  const auto& q = reply.image_pose.pose.orientation;
  Eigen::Quaternionf rotation(q.w, q.x, q.y, q.z);
  plan.image_pose.translation() = Eigen::Vector3f(p.x, p.y, p.z);
  if (!plan.image_pose.translation().allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < 1e-6f) {
    throw std::runtime_error("Memo returned an invalid image pose");
  }
  plan.image_pose.linear() = rotation.normalized().toRotationMatrix();
  for (const auto& pose : reply.plan.poses) {
    const auto& point = pose.pose.position;
    Eigen::Vector3f xyz(point.x, point.y, point.z);
    if (!xyz.allFinite()) throw std::runtime_error("Memo returned non-finite waypoints");
    plan.points.push_back(xyz);
  }
  return plan;
}

}  // namespace navigation
