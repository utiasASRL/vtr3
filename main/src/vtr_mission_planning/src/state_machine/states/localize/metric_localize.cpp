// Copyright 2021, Autonomous Space Robotics Lab (ASRL)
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

/**
 * \file metric_localize.cpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */
#include "vtr_mission_planning/state_machine/states/localize/metric_localize.hpp"

#include <algorithm>
#include <iterator>

namespace vtr {
namespace mission_planning {
namespace localize {

StateInterface::Ptr MetricLocalize::nextStep(
    const StateInterface &new_state) const {
  // If where we are going is not a child, delegate to the parent
  if (!InChain(new_state)) return Parent::nextStep(new_state);

  // If we aren't changing to a different chain, there is no intermediate step
  return nullptr;
}

void MetricLocalize::processGoals(StateMachine &state_machine,
                                  const Event &event) {
  switch (event.signal) {
    case Signal::Continue:
      break;
    case Signal::AttemptClosure:
      // accept the localization: connect to the graph and end the goal
      if (getTactic(state_machine)->isLocalized()) {
        accepted_ = true;
        return Parent::processGoals(state_machine, Event(Action::EndGoal));
      }
      // not an exception: one would bring the whole navigator down
      CLOG(WARNING, "mission.state_machine") << "Ignoring a request to accept the localization: not localized";
      return;
    default:
      return Parent::processGoals(state_machine, event);
  }

  switch (event.action) {
    case Action::Continue:
    {
      [[fallthrough]];
    }
    default:
      return Parent::processGoals(state_machine, event);
  }
}

void MetricLocalize::onExit(StateMachine &state_machine,
                            StateInterface &new_state) {
  // If the new target is a derived class, we are not exiting
  if (InChain(new_state) && !IsType(new_state)) return;

  // Note: This is called *before* we call up the tree, as we destruct from
  // leaves to root

  // Connect only a localization the operator accepted. A cancelled goal is a rejection, or
  // gave up before localizing; either way the chain's branch and T_twig_branch may be wrong
  // or unset, and connecting would add a bogus edge. Check before setPath, which resets the chain.
  auto tactic = getTactic(state_machine);
  if (accepted_ && tactic->isLocalized())
    tactic->connectToTrunk(false);
  else
    CLOG(WARNING, "mission.state_machine") << "Leaving localize without an accepted localization; not connecting to the graph";
  tactic->setPath(PathType(), 0, tactic::EdgeTransform(true), false);


  // Recursively call up the inheritance chain until we get to the least common
  // ancestor
  Parent::onExit(state_machine, new_state);
}

void MetricLocalize::onEntry(StateMachine &state_machine,
                             StateInterface &old_state) {
  // If the previous state was a derived class, we did not leave
  if (InChain(old_state) && !IsType(old_state)) return;

  // Recursively call up the inheritance chain until we get to the least common
  // ancestor
  Parent::onEntry(state_machine, old_state);

  const auto tactic = getTactic(state_machine);
  const auto route_planner = getRoutePlanner(state_machine);

  if (waypoints_.size() > 1) {
    // A search window, as used by merge: the robot is moved to the window's
    // middle vertex (the initial guess) and localizes along the window itself.
    std::list<uint64_t> seq;
    const auto path = route_planner->path(waypoints_.front(), VertexId::List{waypoints_.back()}, seq);
    const auto guess = *std::next(waypoints_.begin(), waypoints_.size() / 2);
    const auto it = std::find(path.begin(), path.end(), guess);
    const unsigned trunk_sid = it != path.end() ? std::distance(path.begin(), it) : path.size() / 2;
    CLOG(INFO, "mission.state_machine") << "Localizing in a window of " << path.size()
                                        << " vertices around " << path.at(trunk_sid);
    tactic->setTrunk(path.at(trunk_sid));
    tactic->setPath(path, trunk_sid, tactic::EdgeTransform(true), false);
    return;
  }

  // a single waypoint: search along the route from the current estimate to it
  const auto persistent_loc = tactic->getPersistentLoc();
  auto path =
      route_planner->path(persistent_loc.v, waypoints_, waypoint_seq_);
  tactic->setPath(path, 0, persistent_loc.T, false);

  // Note: This is called after we call up the tree, as we construct from root
  // to leaves
}

}  // namespace localize 
}  // namespace mission_planning
}  // namespace vtr
