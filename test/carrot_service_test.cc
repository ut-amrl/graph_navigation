// Exercise the real async client with a delayed service. No robot interfaces.
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "navigation/carrot_service.h"

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("fake_carrot_server");
  std::mutex mutex;
  std::condition_variable cv;
  int requests = 0;
  bool release = false;
  auto server = node->create_service<amrl_msgs::srv::CarrotPlannerSrv>("/test/carrot",
    [&](const amrl_msgs::srv::CarrotPlannerSrv::Request::SharedPtr,
        const amrl_msgs::srv::CarrotPlannerSrv::Response::SharedPtr response) {
      std::unique_lock<std::mutex> lock(mutex);
      const int request = ++requests;
      cv.notify_all();
      if (request == 1) cv.wait_for(lock, std::chrono::seconds(5), [&] { return release; });
      response->success.data = request < 3;
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = request == 1 ? 99. : request == 2 ? 8. : 13.;
      response->path.poses.push_back(pose);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin([&] { executor.spin(); });
  try {
    {
      CarrotService planner("/test/carrot", 0., true, .5);
      navigation::Odom odom{};
      odom.position.setZero();
      odom.orientation = Eigen::Quaternionf::Identity();
      navigation::CarrotPlan plan;
      Check(!planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan), "first call must wait");
      {
        std::unique_lock<std::mutex> lock(mutex);
        Check(cv.wait_for(lock, std::chrono::seconds(5), [&] { return requests == 1; }), "no service request");
      }
      planner.Reset(); // identical text is a NEW generation
      Check(!planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan), "reset must clear plan");
      {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
        cv.notify_all();
      }
      bool got = false;
      for (int i=0; i<500; ++i) {
        if (planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan)) {
          Check(std::abs(plan.path.back().x()-8.) < .01, "late old result became active");
          got = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      Check(got, "replacement plan did not arrive");
      odom.position.x() = 8.;
      Check(!planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan), "consumed chunk must clear");
      planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan);
      {
        std::unique_lock<std::mutex> lock(mutex);
        Check(cv.wait_for(lock, std::chrono::seconds(5), [&] { return requests >= 3; }), "no rejection request");
      }
      // The rejected third response cannot become active even though it has poses.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      Check(!planner.TryGetCarrot({8.,0.}, odom, "Door A", &plan), "rejected response became active");
      planner.Reset();
      Check(!planner.TryGetCarrot({8.,0.}, odom, "New goal", &plan), "cancel must clear rejected result");
    }
    executor.cancel(); spin.join(); rclcpp::shutdown();
  } catch (...) {
    { std::lock_guard<std::mutex> lock(mutex); release=true; cv.notify_all(); }
    executor.cancel(); spin.join(); rclcpp::shutdown();
    throw;
  }
  return 0;
}
