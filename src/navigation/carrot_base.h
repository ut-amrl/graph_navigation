#ifndef CARROT_BASE_H
#define CARROT_BASE_H

#include <string>
#include <vector>

#include "eigen3/Eigen/Dense"
#include "navigation_types.h"

using navigation::CarrotPlan;
using navigation::Odom;

class CarrotBase {
 public:
  // Virtual destructor for proper cleanup of derived classes
  virtual ~CarrotBase() {}
  virtual void Reset() {}

  /**
   * Pure virtual function to be implemented by derived classes.
   * @param local_carrot: The target waypoint in local coordinates.
   * @return A struct containing the computed carrot plan.
   */
  virtual struct CarrotPlan GetCarrot(const Eigen::Vector2f& local_carrot,
                                      const Odom& odom) = 0;

  /**
   * Non-blocking variant for goals the planner takes as text (`task`).
   * Triggers a plan request and returns the latest plan moved into the
   * current frame, or false while no valid plan exists (none yet, the last
   * reply was a failure, or it expired). Planners that do not support it
   * return false.
   */
  virtual bool TryGetCarrot(const Eigen::Vector2f& local_carrot,
                            const Odom& odom, const std::string& task,
                            struct CarrotPlan* plan) {
    return false;
  }

 protected:
  Eigen::Vector2f current_carrot_;  // Current carrot location
};

#endif