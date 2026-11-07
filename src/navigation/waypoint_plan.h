#pragma once

#include <algorithm>
#include <vector>

#include <Eigen/Geometry>

namespace navigation {

// Immutable coordinates in base_link at the observation timestamp, plus its
// full SE(3) pose in odom. Always transform the original plan, never a previous
// tracking update, so repeated updates cannot accumulate drift.
struct WaypointPlan {
  double stamp = 0.0;
  Eigen::Isometry3f image_pose = Eigen::Isometry3f::Identity();
  std::vector<Eigen::Vector3f> points;
};

inline std::vector<Eigen::Vector2f> TransformWaypointPlan(
    const WaypointPlan& plan, const Eigen::Isometry3f& current_pose) {
  const Eigen::Isometry3f image_to_current =
      current_pose.inverse() * plan.image_pose;
  std::vector<Eigen::Vector2f> points;
  points.reserve(plan.points.size());
  for (const auto& point : plan.points) {
    points.emplace_back((image_to_current * point).head<2>());
  }
  return points;
}

inline size_t WaypointTrackingIndex(const std::vector<Eigen::Vector2f>& points,
                                    float lookahead_m) {
  if (points.empty()) return 0;
  size_t index = std::min_element(points.begin(), points.end(),
      [](const auto& a, const auto& b) { return a.squaredNorm() < b.squaredNorm(); }) - points.begin();
  float distance = 0.0f;
  while (index + 1 < points.size() && distance < lookahead_m) {
    distance += (points[index + 1] - points[index]).norm();
    ++index;
  }
  return index;
}

}  // namespace navigation
