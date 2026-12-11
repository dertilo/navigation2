// Copyright (c) 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef NAV2_SMAC_PLANNER__HC_RS_LEGS_HPP_
#define NAV2_SMAC_PLANNER__HC_RS_LEGS_HPP_

#include <functional>
#include <limits>
#include <vector>

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace nav2_smac_planner
{

struct PlanPose
{
  double x;
  double y;
  double yaw;
};

/**
 * @brief Replace each cusp-to-cusp leg of a plan by an HC-RS path between the leg's end poses
 * @param poses Plan in world coordinates, replaced in place
 * @param kappa_max Curvature bound, 1 / minimum turning radius
 * @param sigmas Sharpness ladder, tried in order per leg
 * @param discretization Sample spacing of the HC-RS path [m]
 * @param in_collision Footprint collision check of one world pose, true = in collision
 * @param logger Logger, one INFO line per leg
 * @param skip_from Poses from this index on are the HC-RS shot, they stay as they are. The
 *   leg ends at this index, so no leg spans into the shot. Default: no skipping
 * @param skip_kappa Steering curvature at the junction (the shot's start kappa), end curvature
 *   of the leg that ends at skip_from
 *
 * A leg is replaced if the HC-RS path adds no cusp, has no pose in collision and ends
 * within 1 mm and 1e-3 rad of the leg end. Otherwise the next sigma is tried, and after the
 * last sigma the leg stays as it is.
 */
void applyHcRsLegs(
  std::vector<PlanPose> & poses, double kappa_max, const std::vector<double> & sigmas,
  double discretization, const std::function<bool(const PlanPose &)> & in_collision,
  const rclcpp::Logger & logger, size_t skip_from = std::numeric_limits<size_t>::max(),
  double skip_kappa = 0.0);

/**
 * @brief Steering curvature at pose j from 3 consecutive positions (sign flipped when reversing)
 */
double steeringCurvatureAt(const std::vector<PlanPose> & poses, size_t j);

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__HC_RS_LEGS_HPP_
