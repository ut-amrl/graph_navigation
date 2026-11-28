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
\file    linear_evaluator.h
\brief   Path rollout evaluator using a linear weighted cost.
\author  Kavan Sikand, (C) 2020
*/
//========================================================================

#include "linear_evaluator.h"

#include <float.h>
#include <math.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <vector>

#include "ackermann_motion_primitives.h"
#include "config_reader/config_reader.h"
#include "constant_curvature_arcs.h"
#include "eigen3/Eigen/Dense"
#include "eigen3/Eigen/Geometry"
#include "gflags/gflags.h"
#include "math/line2d.h"
#include "math/poses_2d.h"
#include "motion_primitives.h"
#include "navigation_parameters.h"

using Eigen::Vector2f;
using navigation::MotionLimits;
using pose_2d::Pose2Df;
using std::max;
using std::min;
using std::shared_ptr;
using std::vector;
using namespace geometry;
using namespace math_util;

// DEFINE_double(dw, 1, "Distance weight");
// DEFINE_double(cw, -3.0, "Clearance weight");
// DEFINE_double(fw, -1, "Free path weight");
// DEFINE_double(subopt, 1.5, "Max path increase for clearance");

// // Somewhat good paramters!
// DEFINE_double(dw, 1.0, "Distance weight");
// DEFINE_double(cw, 1.5, "Clearance weight");
// DEFINE_double(fw, -2.0, "Free path weight");
// DEFINE_double(subopt, 0.0, "Max path increase for clearance");
// DEFINE_double(cw_beta, 5.0, "Clearance weight beta");

// Somewhat good paramters! 12/10
// DEFINE_double(dw, 1.0, "Distance weight");
// DEFINE_double(cw, 6.0, "Clearance weight");
// DEFINE_double(fw, -2.0, "Free path weight");
// DEFINE_double(subopt, 0.0, "Max path increase for clearance");
// DEFINE_double(cw_beta, 5.0, "Clearance weight beta");

// DEFINE_double(dw, 2.0, "Distance weight");
// DEFINE_double(cw, 6.0, "Clearance weight");
// DEFINE_double(fw, -20.0, "Free path weight");
// DEFINE_double(subopt, 0.0, "Max path increase for clearance");
// DEFINE_double(cw_beta, 5.0, "Clearance weight beta");

CONFIG_FLOAT(dw, "LinearEvaluator.distance_weight");
CONFIG_FLOAT(cw, "LinearEvaluator.clearance_weight");
CONFIG_FLOAT(fw, "LinearEvaluator.free_path_weight");
CONFIG_FLOAT(subopt, "LinearEvaluator.subopt");
CONFIG_FLOAT(cw_beta, "LinearEvaluator.clearance_weight_beta");
namespace motion_primitives {

LinearEvaluator::LinearEvaluator(bool require_tracking_config) {
  if (require_tracking_config &&
      (!std::isfinite(CONFIG_dw) || CONFIG_dw <= 0.f ||
       !std::isfinite(CONFIG_cw) || CONFIG_cw < 0.f ||
       !std::isfinite(CONFIG_cw_beta) || CONFIG_cw_beta < 0.f)) {
    throw std::invalid_argument("learned tracking requires LinearEvaluator.distance_weight > 0 "
                                "and finite nonnegative clearance weights in the robot config");
  }
}

shared_ptr<PathRolloutBase> LinearEvaluator::FindBest(
    const vector<shared_ptr<PathRolloutBase>> &paths) {
  if (paths.size() == 0) return nullptr;

  if (reference_.Valid()) {
    shared_ptr<PathRolloutBase> best;
    float best_tracking = std::numeric_limits<float>::infinity();
    for (const auto& path : paths) {
      if (path->Length() <= 0.f) continue;
      const float tracking = navigation::PolylineTrackingError(reference_, path->Length(),
          [&path](float fraction) { return path->GetIntermediateState(fraction).translation; });
      if (!std::isfinite(tracking)) continue;
      // Collision clipping and stopping-distance checks happen in the sampler.
      // Among feasible rollouts, minimize ADE; an additive clearance cost can
      // otherwise outweigh a closer match to the prediction. Use clearance only
      // for exact ties. Full-horizon error penalizes obstacle-clipped prefixes.
      if (tracking < best_tracking ||
          (best && tracking == best_tracking && path->Clearance() > best->Clearance())) {
        best_tracking = tracking;
        best = path;
      }
    }
    return best;
  }

  // Check if there is any path with an obstacle-free path from the end to the
  // local target.
  vector<float> clearance_to_goal(paths.size(), 0.0);
  vector<float> dist_to_goal(paths.size(), FLT_MAX);
  bool path_to_goal_exists = false;
  for (size_t i = 0; i < paths.size(); ++i) {
    const auto endpoint = paths[i]->EndPoint().translation;
    clearance_to_goal[i] =
        StraightLineClearance(Line2f(endpoint, local_target), point_cloud);
    if (clearance_to_goal[i] > 0.0) {
      dist_to_goal[i] = (endpoint - local_target).norm();
      path_to_goal_exists = true;
    }
  }

  // First find the shortest path.
  shared_ptr<PathRolloutBase> best = nullptr;
  float best_path_length = FLT_MAX;
  for (size_t i = 0; i < paths.size(); ++i) {
    if (paths[i]->Length() <= 0.0f) continue;
    const float path_length =
        (path_to_goal_exists ? (paths[i]->Length() + dist_to_goal[i])
                             : dist_to_goal[i]);
    if (path_length < best_path_length) {
      best_path_length = path_length;
      best = paths[i];
    }
  }

  if (best == nullptr) {
    printf("No valid path found\n");
    // No valid paths!
    return nullptr;
  }

  // Next try to find better paths.
  float best_cost = CONFIG_dw * (best_path_length) +
                    CONFIG_fw * best->Length() + ClearanceCost(best);
  for (size_t i = 0; i < paths.size(); ++i) {
    if (paths[i]->Length() <= 0.0f) continue;
    const float path_length =
        (path_to_goal_exists ? (paths[i]->Length() + dist_to_goal[i])
                             : dist_to_goal[i]);
    const float cost = ClearanceCost(paths[i]) + CONFIG_dw * path_length +
                       CONFIG_fw * paths[i]->Length();
    if (cost < best_cost) {
      best = paths[i];
      best_cost = cost;
    }
  }
  return best;
}

float LinearEvaluator::ClearanceCost(const shared_ptr<PathRolloutBase> &path) {
  return CONFIG_cw * exp(-CONFIG_cw_beta * path->Clearance());
}

void LinearEvaluator::SetClearanceWeight(const float &weight) {
  // Do nothing
}

void LinearEvaluator::SetDistanceWeight(const float &weight) {
  // Do nothing
}

void LinearEvaluator::SetFreePathWeight(const float &weight) {
  // Do nothing
}

void LinearEvaluator::SetSubOpt(const float &threshold) {
  // Do nothing
}

}  // namespace motion_primitives
