#include "navigation/polyline_tracking.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

using Eigen::Vector2f;
using navigation::PolylineTrackingError;
using navigation::TrackingPolyline;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

Vector2f Arc(float curvature, float distance) {
  if (std::abs(curvature) < 1e-6f) return {distance, 0.f};
  return {std::sin(curvature * distance) / curvature,
          (1.f - std::cos(curvature * distance)) / curvature};
}

int main() {
  std::vector<Vector2f> curve;
  for (int i = 0; i <= 60; ++i) curve.push_back(Arc(.5f, i * .05f));
  const TrackingPolyline reference(curve);
  auto cost = [&](float curvature, float length) {
    return PolylineTrackingError(reference, length,
        [=](float f) { return Arc(curvature, f * length); });
  };
  Require(cost(.5f, 3.f) < .002f, "matching arc should follow the whole reference");
  Require(cost(0.f, 3.f) > .5f, "straight shortcut should lose to the curved prediction");
  Require(cost(-.5f, 3.f) > cost(.5f, 3.f), "opposite turn should be penalized");
  Require(cost(.5f, .1f) > .8f, "a clipped prefix must pay for missing the rest of the path");

  const TrackingPolyline s_curve({{0, 0}, {1, .5f}, {2, 0}, {3, -.5f}, {4, 0}});
  const float following = PolylineTrackingError(s_curve, s_curve.Length(),
      [&](float f) { return s_curve.At(f * s_curve.Length()); });
  const float shortcut = PolylineTrackingError(s_curve, 4.f,
      [](float f) { return Vector2f(4.f * f, 0.f); });
  Require(following < 1e-5f && shortcut > .2f,
          "same endpoint must not hide deviations from the intervening polyline");

  // ADE and RMS can rank these candidates differently: a short large
  // deviation has lower mean distance than a persistent smaller deviation.
  const TrackingPolyline line({{0, 0}, {2, 0}});
  const float brief_deviation = PolylineTrackingError(line, 2.f,
      [](float f) { return Vector2f(2.f * f, f > .9f ? 1.f : 0.f); });
  const float persistent_deviation = PolylineTrackingError(line, 2.f,
      [](float f) { return Vector2f(2.f * f, .2f); });
  Require(std::abs(brief_deviation - 2.f / 21.f) < 1e-5f,
          "tracking error must be mean Euclidean distance, not RMS");
  Require(brief_deviation < persistent_deviation,
          "rank candidates by average displacement error");

  const TrackingPolyline progressed({{-2, 0}, {-1, 0}, {0, 0}, {1, 1}, {2, 1}}, 1.5f);
  Require(progressed.At(0).norm() < 1e-6f, "trim reference behind current progress");
  Require(std::abs(progressed.Length() - 1.5f) < 1e-5f, "respect common maximum horizon");
  const TrackingPolyline duplicates({{0, 0}, {0, 0}, {1, 0}, {1, 0}, {2, 0}});
  const TrackingPolyline dense({{0, 0}, {.1f, 0}, {.4f, 0}, {1, 0}, {1.6f, 0}, {2, 0}});
  auto straight = [](float f) { return Vector2f(2.f * f, 0.f); };
  Require(PolylineTrackingError(duplicates, 2.f, straight) < 1e-5f &&
          PolylineTrackingError(dense, 2.f, straight) < 1e-5f,
          "cost must not depend on duplicate or unevenly spaced vertices");
  Require(!TrackingPolyline({{0, 0}, {0, 0}}).Valid(), "stationary path is degenerate");
  Require(!TrackingPolyline({{0, 0}, {NAN, 1}}).Valid(), "reject non-finite references");
  Require(std::isinf(PolylineTrackingError(reference, 0.f, straight)), "reject blocked rollout");
  Require(std::isinf(PolylineTrackingError(TrackingPolyline(), 1.f, straight)), "reject empty reference");
  std::cout << "Full-polyline error, corner cutting, progress, clipping, and degenerate inputs passed\n";
}
