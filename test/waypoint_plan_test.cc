#include "navigation/waypoint_plan.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

void Require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

int main() {
  using namespace navigation;
  WaypointPlan plan;
  plan.stamp = 123.5;
  plan.image_pose.translation() = Eigen::Vector3f(4., 5., .5);
  plan.image_pose.linear() = Eigen::AngleAxisf(.7f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  plan.points = {{1., 0., -.5}, {2., .5, -.5}, {3., 1., -.5}};
  auto current = Eigen::Isometry3f::Identity();
  current.translation() = Eigen::Vector3f(5., 4., .3);
  current.linear() = (Eigen::AngleAxisf(-.4f, Eigen::Vector3f::UnitZ()) *
                      Eigen::AngleAxisf(.1f, Eigen::Vector3f::UnitY())).toRotationMatrix();
  const auto transformed = TransformWaypointPlan(plan, current);
  for (size_t i = 0; i < plan.points.size(); ++i) {
    const Eigen::Vector3f world = plan.image_pose * plan.points[i];
    const Eigen::Vector3f expected = current.linear().transpose() * (world - current.translation());
    Require(transformed[i].isApprox(expected.head<2>(), 1e-5f), "image-to-current SE(3) transform");
  }
  const auto repeated = TransformWaypointPlan(plan, current);
  Require(repeated[0].isApprox(transformed[0]), "tracking accumulated drift");
  Require(plan.stamp == 123.5 && plan.points[0].x() == 1.f, "cached plan mutated");
  const std::vector<Eigen::Vector2f> line = {{-1.f, 0.f}, {0.f, 0.f}, {.5f, 0.f}, {1.5f, 0.f}};
  Require(WaypointTrackingIndex(line, 1.f) == 3, "lookahead must follow the closest waypoint");
  Require(WaypointTrackingIndex(line, 100.f) == 3, "lookahead must stop at endpoint");
  std::cout << "Waypoint transforms, immutable cache, and lookahead passed\n";
}
