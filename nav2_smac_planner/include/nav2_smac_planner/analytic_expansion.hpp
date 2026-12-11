// Copyright (c) 2021, Samsung Research America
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
// limitations under the License. Reserved.

#ifndef NAV2_SMAC_PLANNER__ANALYTIC_EXPANSION_HPP_
#define NAV2_SMAC_PLANNER__ANALYTIC_EXPANSION_HPP_

#include <string>
#include <optional>
#include <functional>
#include <vector>
#include <list>
#include <array>
#include <map>
#include <memory>

#include "nav2_smac_planner/node_2d.hpp"
#include "nav2_smac_planner/node_hybrid.hpp"
#include "nav2_smac_planner/node_lattice.hpp"
#include "nav2_smac_planner/types.hpp"
#include "nav2_smac_planner/constants.hpp"

namespace steering
{
class HC_Reeds_Shepp_State_Space;
}

namespace nav2_smac_planner
{

template<typename NodeT>
class AnalyticExpansion
{
public:
  typedef NodeT * NodePtr;
  typedef typename NodeT::Coordinates Coordinates;
  typedef std::function<bool (const uint64_t &, NodeT * &)> NodeGetter;

  /**
   * @struct nav2_smac_planner::AnalyticExpansion::AnalyticExpansionNodes
   * @brief Analytic expansion nodes and associated metadata
   */
  struct AnalyticExpansionNode
  {
    AnalyticExpansionNode(
      const Coordinates & proposed_coords_in,
      const float & cost_in)
    : proposed_coords(proposed_coords_in),
      cost(cost_in)
    {
    }

    Coordinates proposed_coords;
    float cost;
  };

  typedef std::vector<AnalyticExpansionNode> AnalyticExpansionNodes;

  /**
   * @struct nav2_smac_planner::AnalyticExpansion::ShotInfo
   * @brief What the last accepted shot was built from (HC-RS shot only, else valid stays false)
   */
  struct ShotInfo
  {
    bool valid{false};
    size_t n_poses{0};  // shot poses between the start node and the goal
    bool hc_rs{false};
    double sigma{0.0};
    double start_kappa{0.0};
    int turn_dir{0};  // TurnDirection of the shot's start node, 0 = unknown / none
    int primitive_reproduces{-1};  // 1 = parent pose + stored primitive reproduce the pose, 0 = not, -1 = n/a
    int prim_case{0};  // 0 = n/a, 1 = reproduces, 2 = recovered, 3 = fallback kappa 0
    int used_turn_dir{0};  // TurnDirection that gave the start kappa
  };

  /**
   * @brief Constructor for analytic expansion object
   */
  AnalyticExpansion(
    const MotionModel & motion_model,
    const SearchInfo & search_info,
    const bool & traverse_unknown,
    const unsigned int & dim_3_size);

  /**
   * @brief Sets the collision checker and costmap to use in expansion validation
   * @param collision_checker Collision checker to use
   */
  void setCollisionChecker(GridCollisionChecker * collision_checker);

  /**
   * @brief Attempt an analytic path completion
   * @param node The node to start the analytic path from
   * @param goal The goal node to plan to
   * @param getter Gets a node at a set of coordinates
   * @param iterations Iterations to run over
   * @param best_cost Best heuristic cost to propertionally expand more closer to the goal
   * @return Node pointer reference to goal node if successful, else
   * return nullptr
   */
  NodePtr tryAnalyticExpansion(
    const NodePtr & current_node,
    const NodePtr & goal_node,
    const NodeGetter & getter, int & iterations, int & best_cost);

  /**
   * @brief Perform an analytic path expansion to the goal
   * @param node The node to start the analytic path from
   * @param goal The goal node to plan to
   * @param getter The function object that gets valid nodes from the graph
   * @param state_space State space to use for computing analytic expansions
   * @return std::nullopt if no valid shot exists; else the samples between node and goal
   *   (empty list if node and goal coincide). The samples are float poses, not graph nodes
   */
  std::optional<AnalyticExpansionNodes> getAnalyticPath(
    const NodePtr & node, const NodePtr & goal,
    const NodeGetter & getter, const ompl::base::StateSpacePtr & state_space);

  /**
   * @brief Takes final analytic expansion and appends to current expanded node
   * @param node The node to start the analytic path from
   * @param goal The goal node to plan to
   * @param expanded_nodes Expanded nodes to append to end of current search path
   * @return Node pointer to goal node if successful, else return nullptr
   */
  NodePtr setAnalyticPath(
    const NodePtr & node, const NodePtr & goal,
    const AnalyticExpansionNodes & expanded_nodes);

  /**
   * @brief Takes an expanded nodes to clean up, if necessary, of any state
   * information that may be poluting it from a prior search iteration
   * @param expanded_nodes Expanded node to clean up from search
   */
  void cleanNode(const NodePtr & nodes);

  /**
   * @brief Info on the shot handed to the last setAnalyticPath call
   */
  const ShotInfo & getShotInfo() const {return _shot_info;}

  /**
   * @brief Forget the info of a former plan
   */
  void resetShotInfo() {_shot_info = ShotInfo(); _last_info = ShotInfo();}

protected:
  MotionModel _motion_model;
  SearchInfo _search_info;
  bool _traverse_unknown;
  unsigned int _dim_3_size;
  GridCollisionChecker * _collision_checker;
  std::list<std::unique_ptr<NodeT>> _detached_nodes;
  ShotInfo _last_info;  // of the last getAnalyticPath that returned a shot
  ShotInfo _shot_info;  // of the shot set by setAnalyticPath
  // one HC-RS state space per sigma, built on first use (kappa_max, sigma, res are fixed)
  std::map<double, std::shared_ptr<steering::HC_Reeds_Shepp_State_Space>> _hc_spaces;

  /**
   * @brief Collision and cost check of shot samples given as (x, y, theta in rad), cell units
   * @param count Number of samples
   * @param sample Sample generator, index -> pose; called only up to the first collision
   * @param d Reeds-Shepp length of the shot in cells, for the cost override
   */
  std::optional<AnalyticExpansionNodes> checkShot(
    const NodePtr & node, const NodePtr & goal, float d,
    size_t count, const std::function<std::array<double, 3>(size_t)> & sample);

  /**
   * @brief HC-RS shot samples (x, y, theta in rad) in cell units, without start and goal
   * @return false if no sigma of the ladder gave a collision-free, cost-ok shot
   */
  bool getHcRsShot(
    const NodePtr & node, const NodePtr & goal, float d, AnalyticExpansionNodes & out);
};

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__ANALYTIC_EXPANSION_HPP_
