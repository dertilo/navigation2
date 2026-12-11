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

#include "nav2_smac_planner/hc_rs_legs.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <sstream>
#include <string>

#include "steering_functions/hc_cc_state_space/hc_reeds_shepp_state_space.hpp"

namespace nav2_smac_planner
{

namespace
{

double wrapPi(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

// Signed curvature of the circle through 3 positions, 0 if they coincide or are collinear
double curvature3(const PlanPose & a, const PlanPose & b, const PlanPose & c)
{
  const double ab = std::hypot(b.x - a.x, b.y - a.y);
  const double bc = std::hypot(c.x - b.x, c.y - b.y);
  const double ca = std::hypot(a.x - c.x, a.y - c.y);
  if (ab < 1e-6 || bc < 1e-6 || ca < 1e-6) {
    return 0.0;
  }
  const double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  return 2.0 * cross / (ab * bc * ca);
}

}  // namespace

double steeringCurvatureAt(const std::vector<PlanPose> & poses, size_t j)
{
  if (j < 2 || j >= poses.size()) {
    return 0.0;
  }
  const double along = (poses[j].x - poses[j - 1].x) * std::cos(poses[j - 1].yaw) +
    (poses[j].y - poses[j - 1].y) * std::sin(poses[j - 1].yaw);
  const int dir = (along >= 0.0) ? 1 : -1;
  return dir * curvature3(poses[j - 2], poses[j - 1], poses[j]);
}

void applyHcRsLegs(
  std::vector<PlanPose> & poses, double kappa_max, const std::vector<double> & sigmas,
  double discretization, const std::function<bool(const PlanPose &)> & in_collision,
  const rclcpp::Logger & logger, size_t skip_from, double skip_kappa)
{
  if (poses.size() < 2) {
    return;
  }
  // Driving direction of each segment: sign of the motion along the pose heading
  std::vector<int> dir(poses.size() - 1);
  for (size_t i = 0; i + 1 < poses.size(); i++) {
    const double along = (poses[i + 1].x - poses[i].x) * std::cos(poses[i].yaw) +
      (poses[i + 1].y - poses[i].y) * std::sin(poses[i].yaw);
    dir[i] = (along >= 0.0) ? 1 : -1;
  }
  // Leg ends: start, every pose where the direction changes, goal
  // (with a shot, the junction is one too, so that no leg spans into the shot)
  const bool has_skip = skip_from > 0 && skip_from < poses.size() - 1;
  std::vector<size_t> ends = {0};
  for (size_t i = 0; i + 1 < dir.size(); i++) {
    if (has_skip && i + 1 >= skip_from) {
      break;
    }
    if (dir[i] != dir[i + 1]) {
      ends.push_back(i + 1);
    }
  }
  if (has_skip) {
    ends.push_back(skip_from);
  }
  ends.push_back(poses.size() - 1);

  std::vector<PlanPose> out;
  out.reserve(poses.size());
  for (size_t k = 0; k + 1 < ends.size(); k++) {
    const size_t i = ends[k], j = ends[k + 1];
    if (has_skip && i >= skip_from) {
      // the shot leg: poses as they are, the leg's first pose is the previous leg's last pose
      out.insert(out.end(), poses.begin() + i + 1, poses.begin() + j + 1);
      RCLCPP_INFO(logger, "HC-RS leg %zu (plan poses %zu-%zu): HC-RS shot, skipped", k, i, j);
      continue;
    }
    // Steering curvature at both leg ends, from 3 consecutive positions, clamped
    double k0 = 0.0, k1 = 0.0;
    if (j - i >= 2) {
      k0 = dir[i] * curvature3(poses[i], poses[i + 1], poses[i + 2]);
      k1 = dir[i] * curvature3(poses[j - 2], poses[j - 1], poses[j]);
    }
    if (has_skip && j == skip_from) {
      k1 = skip_kappa;
    }
    k0 = std::clamp(k0, -kappa_max, kappa_max);
    k1 = std::clamp(k1, -kappa_max, kappa_max);

    double smac_len = 0.0;
    for (size_t n = i; n < j; n++) {
      smac_len += std::hypot(poses[n + 1].x - poses[n].x, poses[n + 1].y - poses[n].y);
    }

    std::vector<PlanPose> accepted;
    double accepted_sigma = 0.0;
    std::ostringstream failed;
    for (const double sigma : sigmas) {
      steering::State s0, s1;
      s0.x = poses[i].x; s0.y = poses[i].y; s0.theta = poses[i].yaw; s0.kappa = k0; s0.d = 0.0;
      s1.x = poses[j].x; s1.y = poses[j].y; s1.theta = poses[j].yaw; s1.kappa = k1; s1.d = 0.0;
      std::vector<steering::State> path;
      try {
        steering::HC_Reeds_Shepp_State_Space space(kappa_max, sigma, discretization);
        path = space.get_path(s0, s1);
      } catch (const std::exception & e) {
        failed << " σ " << sigma << ": steering_functions threw (" << e.what() << ");";
        continue;
      }
      if (path.empty()) {
        failed << " σ " << sigma << ": empty path;";
        continue;
      }
      // check 1: no cusp added, direction changes inside the HC-RS path
      int cusps = 0, last_dir = 0;
      for (const auto & st : path) {
        const int d = (st.d > 0.0) ? 1 : ((st.d < 0.0) ? -1 : 0);
        if (d != 0) {
          if (last_dir != 0 && d != last_dir) {
            cusps++;
          }
          last_dir = d;
        }
      }
      if (cusps > 0) {
        failed << " σ " << sigma << ": " << cusps << " cusp(s) added;";
        continue;
      }
      // check 3: end pose within 1 mm and 1e-3 rad of the leg end
      const auto & e = path.back();
      const double pos_err = std::hypot(e.x - poses[j].x, e.y - poses[j].y);
      const double yaw_err = std::fabs(wrapPi(e.theta - poses[j].yaw));
      if (pos_err > 1e-3 || yaw_err > 1e-3) {
        failed << " σ " << sigma << ": end pose off by " << pos_err * 1000.0 << " mm, " <<
          yaw_err << " rad;";
        continue;
      }
      // check 2: footprint collision-free on every pose
      std::vector<PlanPose> cand;
      cand.reserve(path.size());
      size_t bad = 0;
      bool collision = false;
      for (size_t n = 0; n < path.size(); n++) {
        const PlanPose p{path[n].x, path[n].y, path[n].theta};
        if (in_collision(p)) {
          collision = true;
          bad = n;
          break;
        }
        cand.push_back(p);
      }
      if (collision) {
        failed << " σ " << sigma << ": footprint collision at pose " << bad << ";";
        continue;
      }
      accepted = std::move(cand);
      accepted_sigma = sigma;
      break;
    }

    std::ostringstream line;
    line << "HC-RS leg " << k << " (plan poses " << i << "-" << j << ", Smac " << smac_len <<
      " m, κ " << k0 << " -> " << k1 << "): ";
    if (!accepted.empty()) {
      double len = 0.0;
      for (size_t n = 0; n + 1 < accepted.size(); n++) {
        len += std::hypot(accepted[n + 1].x - accepted[n].x, accepted[n + 1].y - accepted[n].y);
      }
      line << "σ " << accepted_sigma << " accepted, " << len << " m";
      if (!failed.str().empty()) {
        line << " (earlier:" << failed.str() << ")";
      }
      // the leg's first pose is the previous leg's last pose
      out.insert(out.end(), accepted.begin() + (k == 0 ? 0 : 1), accepted.end());
    } else {
      line << "fallback, Smac leg kept," << (failed.str().empty() ? " no sigma given" : failed.str());
      out.insert(out.end(), poses.begin() + i + (k == 0 ? 0 : 1), poses.begin() + j + 1);
    }
    RCLCPP_INFO(logger, "%s", line.str().c_str());
  }
  poses = std::move(out);
}

}  // namespace nav2_smac_planner
