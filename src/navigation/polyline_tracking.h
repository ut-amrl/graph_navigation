#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Core>

namespace navigation {

// Ordered future path, beginning at the closest projection of the robot.
// Arc-length sampling makes the cost independent of waypoint density.
class TrackingPolyline {
 public:
  TrackingPolyline() = default;
  explicit TrackingPolyline(const std::vector<Eigen::Vector2f>& path,
      float max_length = std::numeric_limits<float>::infinity()) {
    std::vector<Eigen::Vector2f> clean;
    for (const auto& point : path) {
      if (!point.allFinite()) return;
      if (clean.empty() || (point - clean.back()).norm() > 1e-6f) clean.push_back(point);
    }
    if (clean.size() < 2 || !(max_length > 0.f)) return;
    size_t closest = 0;
    float best = std::numeric_limits<float>::infinity();
    Eigen::Vector2f projection = clean.front();
    for (size_t i = 0; i + 1 < clean.size(); ++i) {
      const Eigen::Vector2f delta = clean[i + 1] - clean[i];
      const float t = std::clamp(-clean[i].dot(delta) / delta.squaredNorm(), 0.f, 1.f);
      const Eigen::Vector2f point = clean[i] + t * delta;
      if (point.squaredNorm() < best) {
        best = point.squaredNorm();
        closest = i;
        projection = point;
      }
    }
    points_.push_back(projection);
    arc_.push_back(0.f);
    for (size_t i = closest + 1; i < clean.size(); ++i) {
      const float length = (clean[i] - points_.back()).norm();
      if (length <= 1e-6f) continue;
      const float remaining = max_length - Length();
      if (length >= remaining) {
        points_.push_back(points_.back() + (clean[i] - points_.back()) * (remaining / length));
        arc_.push_back(max_length);
        break;
      }
      points_.push_back(clean[i]);
      arc_.push_back(Length() + length);
    }
  }

  float Length() const { return arc_.empty() ? 0.f : arc_.back(); }
  bool Valid() const { return points_.size() >= 2 && Length() > 1e-6f; }

  Eigen::Vector2f At(float distance) const {
    if (points_.empty()) return Eigen::Vector2f::Zero();
    if (distance <= 0.f) return points_.front();
    if (distance >= Length()) return points_.back();
    const size_t i = std::upper_bound(arc_.begin(), arc_.end(), distance) - arc_.begin();
    const float t = (distance - arc_[i - 1]) / (arc_[i] - arc_[i - 1]);
    return points_[i - 1] + t * (points_[i] - points_[i - 1]);
  }

 private:
  std::vector<Eigen::Vector2f> points_;
  std::vector<float> arc_;
};

// RMS position error at matching arc lengths over the entire reference horizon.
// A rollout clipped by an obstacle holds its endpoint for the remaining samples,
// so stopping early cannot win by scoring only an easy short prefix.
template <typename Sample>
float PolylineTrackingError(const TrackingPolyline& reference, float rollout_length, Sample sample) {
  if (!reference.Valid() || !std::isfinite(rollout_length) || rollout_length <= 1e-6f) {
    return std::numeric_limits<float>::infinity();
  }
  const int steps = std::clamp(static_cast<int>(std::ceil(reference.Length() / .1f)), 2, 128);
  float error = 0.f;
  for (int i = 0; i <= steps; ++i) {
    const float distance = reference.Length() * i / steps;
    const Eigen::Vector2f point = sample(std::min(distance / rollout_length, 1.f));
    if (!point.allFinite()) return std::numeric_limits<float>::infinity();
    error += (point - reference.At(distance)).squaredNorm();
  }
  return std::sqrt(error / (steps + 1));
}

}  // namespace navigation
