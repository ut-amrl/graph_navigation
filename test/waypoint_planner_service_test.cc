#include "navigation/waypoint_planner_service.h"

#include <chrono>
#include <functional>
#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;
using Client = navigation::WaypointPlannerService;
using Action = amrl_msgs::action::MemoMotionPlan;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using HandlePtr = std::shared_ptr<Handle>;

void Require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

bool Until(const std::function<bool()>& predicate, double timeout = 2.) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("memo_waypoint_fake_server");
  std::mutex mutex;
  HandlePtr held;
  std::atomic_bool hold{false}, reject{false};
  std::atomic_int stamp{100}, requests{0}, cancellations{0};
  auto complete = [&](HandlePtr goal, int time) {
    auto reply = std::make_shared<Action::Result>();
    reply->image_stamp.sec = time;
    reply->plan.header.stamp = reply->image_stamp;
    reply->plan.header.frame_id = "base_link";
    reply->image_pose.header.stamp = reply->image_stamp;
    reply->image_pose.header.frame_id = "odom";
    reply->image_pose.pose.position.x = 3.;
    reply->image_pose.pose.orientation.w = 1.;
    geometry_msgs::msg::PoseStamped p;
    p.header = reply->plan.header;
    p.pose.position.x = 2.;
    p.pose.orientation.w = 1.;
    reply->plan.poses.push_back(p);
    goal->succeed(reply);
  };
  auto server = rclcpp_action::create_server<Action>(node, "/test/memo/motion_plan",
      [&](const rclcpp_action::GoalUUID&, std::shared_ptr<const Action::Goal> goal) {
        Require(goal->task == "follow route", "task not forwarded");
        Require(goal->route.poses.size() == 2, "route not forwarded");
        Require(goal->route_id == 7 && goal->route_to_odom.header.frame_id == "odom" &&
                goal->route_to_odom.child_frame_id == "memo_gps_map" &&
                goal->route_to_odom.header.stamp.sec == 99 &&
                goal->route_to_odom.transform.translation.y == 3., "GPS placement metadata not forwarded");
        Require(goal->stamp.sec == 0, "request must select latest observation");
        ++requests;
        return reject ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [&](HandlePtr) {
        ++cancellations;
        // The test does not need a result for the timed-out goal.
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [&](HandlePtr goal) {
        if (hold) {
          std::lock_guard<std::mutex> lock(mutex);
          held = goal;
        } else {
          complete(goal, stamp);
        }
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin([&] { executor.spin(); });
  int status = 0;
  try {
    Client client("/test/memo/motion_plan", .3, "odom", "base_link");
    geometry_msgs::msg::PoseStamped goal;
    nav_msgs::msg::Path route;
    route.header.frame_id = "memo_gps_map";
    route.poses.resize(2);
    geometry_msgs::msg::TransformStamped placement;
    placement.header.frame_id = "odom";
    placement.header.stamp.sec = 99;
    placement.child_frame_id = "memo_gps_map";
    placement.transform.translation.y = 3.;
    placement.transform.rotation.w = 1.;
    auto request_plan = [&] { client.RequestPlan(goal, route, "follow route", 7, placement); };
    navigation::WaypointPlan plan;
    Require(Until([&] {
      request_plan();
      return client.GetPlan(&plan);
    }), "no action result received");
    Require(plan.stamp == 100. && plan.image_pose.translation().x() == 3.f &&
            plan.points[0].x() == 2.f, "observation timestamp/pose/waypoints not cached");
    hold = true;
    Require(Until([&] {
      request_plan();
      std::lock_guard<std::mutex> lock(mutex);
      return bool(held);
    }), "no in-flight goal");
    client.Reset();
    Require(!client.GetPlan(&plan), "mission reset retained old cache");
    {
      std::lock_guard<std::mutex> lock(mutex);
      complete(held, 101);
      held.reset();
    }
    stamp = 102;
    hold = false;
    Require(Until([&] {
      request_plan();
      return client.GetPlan(&plan) && plan.stamp == 102.;
    }), "old mission reply was not discarded or new mission failed");
    reject = true;
    const int before = requests;
    Require(Until([&] {
      request_plan();
      return requests > before;
    }), "rejected request never sent");
    Require(client.GetPlan(&plan) && plan.stamp == 102., "rejection erased last successful plan");
    reject = false;
    hold = true;
    Require(Until([&] {
      request_plan();
      return cancellations > 0;
    }), "timed-out action was not canceled");
    std::cout << "Action transport, stamped cache, mission reset, rejection, and timeout passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    status = 1;
  }
  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return status;
}
