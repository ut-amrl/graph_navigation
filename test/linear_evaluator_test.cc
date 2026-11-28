#include "navigation/ackermann_motion_primitives.h"
#include "navigation/constant_curvature_arcs.h"
#include "navigation/linear_evaluator.h"
#include "config_reader/config_reader.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

using Eigen::Vector2f;
using motion_primitives::ConstantCurvatureArc;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

std::shared_ptr<ConstantCurvatureArc> Arc(float curvature, float length, float clearance) {
  auto arc = std::make_shared<ConstantCurvatureArc>(curvature);
  arc->length = arc->fpl = length;
  arc->angular_length = std::abs(curvature * length);
  arc->clearance = clearance;
  return arc;
}

int main(int argc, char** argv) {
  Require(argc == 2, "pass the Spot robot config");
  config_reader::LuaRead({argv[1]});
  motion_primitives::LinearEvaluator evaluator(true);
  auto matching = Arc(.2f, 3.f, .05f);
  auto straight = Arc(0.f, 3.f, 1.f);
  std::vector<Vector2f> reference;
  for (int i = 0; i <= 60; ++i) {
    reference.push_back(matching->GetIntermediateState(i / 60.f).translation);
  }
  evaluator.SetReferencePath(reference, 5.f);
  Require(evaluator.FindBest({straight, matching}) == matching,
          "clearance must not outweigh better tracking under the Spot config");
  Require(evaluator.FindBest({matching, straight}) == matching,
          "tracking selection must be independent of candidate order");
  auto clearer_match = Arc(.2f, 3.f, 1.f);
  Require(evaluator.FindBest({matching, clearer_match}) == clearer_match,
          "use clearance to break equal tracking scores");
  auto clipped = Arc(.2f, .1f, 1.f);
  auto blocked = Arc(.2f, 0.f, 1.f);
  Require(evaluator.FindBest({blocked, clipped, matching}) == matching,
          "clipped prefixes must pay for missing the full reference horizon");
  Require(!evaluator.FindBest({blocked}), "all blocked candidates must stop");

  // Exercise the actual sampler and its collision clipping, then independently
  // check that no candidate has a smaller full-horizon ADE than the winner.
  motion_primitives::AckermannSampler sampler;
  navigation::NavigationParameters params;
  params.max_free_path_length = 5.f;
  params.max_clearance = 1.f;
  params.linear_limits = navigation::MotionLimits(.5f, .5f, 1.f);
  params.angular_limits = navigation::MotionLimits(.5f, .5f, 1.f);
  sampler.SetNavParams(params);
  const navigation::TrackingPolyline target(reference, 5.f);
  sampler.reference_path_length = target.Length();
  sampler.Update(Vector2f::Zero(), 0.f, reference.back(), {{2.f, .5f}}, cv::Mat());
  const auto paths = sampler.GetSamples(63);
  const auto best = evaluator.FindBest(paths);
  Require(best != nullptr, "sampler must produce a usable candidate");
  auto ade = [&](const std::shared_ptr<motion_primitives::PathRolloutBase>& path) {
    const int steps = std::clamp(static_cast<int>(std::ceil(target.Length() / .1f)), 2, 128);
    float sum = 0.f;
    for (int i = 0; i <= steps; ++i) {
      const float distance = target.Length() * i / steps;
      sum += (path->GetIntermediateState(std::min(distance / path->Length(), 1.f)).translation
              - target.At(distance)).norm();
    }
    return sum / (steps + 1);
  };
  for (const auto& path : paths) {
    if (path->Length() > 0.f) {
      Require(ade(best) <= ade(path) + 1e-6f, "selected rollout must minimize ADE");
    }
  }
  std::cout << "Spot tracking selection, clearance ties, blocked paths, and sampled ADE passed\n";
}
