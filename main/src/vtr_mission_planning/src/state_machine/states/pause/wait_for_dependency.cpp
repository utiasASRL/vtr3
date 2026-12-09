// Copyright 2026, Autonomous Space Robotics Lab (ASRL)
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
 * \file wait_for_dependency.cpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */
#include "vtr_mission_planning/state_machine/states/pause/wait_for_dependency.hpp"

namespace vtr {
namespace mission_planning {
namespace pause {

StateInterface::Ptr WaitForDependency::nextStep(
    const StateInterface &new_state) const {
  // If where we are going is not a child, delegate to the parent
  if (!InChain(new_state)) return Parent::nextStep(new_state);

  // If we aren't changing to a different chain, there is no intermediate step
  return nullptr;
}

void WaitForDependency::processGoals(StateMachine &state_machine,
                                     const Event &event) {
  if (event.signal == Signal::DependencyReceived) {
    if (event.dependency == dependency_) {
      CLOG(INFO, "mission.state_machine")
          << "Received action dependency " << event.dependency
          << ", ending the wait.";
      return Parent::processGoals(state_machine, Event(Action::EndGoal));
    }
    CLOG(DEBUG, "mission.state_machine")
        << "Received action dependency " << event.dependency
        << " while waiting for " << dependency_ << ", ignoring.";
    return Parent::processGoals(state_machine, Event());
  }

  return Parent::processGoals(state_machine, event);
}

void WaitForDependency::onExit(StateMachine &state_machine,
                               StateInterface &new_state) {
  // If the new target is a derived class, we are not exiting
  if (InChain(new_state) && !IsType(new_state)) return;

  // Note: This is called *before* we call up the tree, as we destruct from
  // leaves to root

  // Recursively call up the inheritance chain until we get to the least common
  // ancestor
  Parent::onExit(state_machine, new_state);
}

void WaitForDependency::onEntry(StateMachine &state_machine,
                                StateInterface &old_state) {
  // If the previous state was a derived class, we did not leave
  if (InChain(old_state) && !IsType(old_state)) return;

  // Recursively call up the inheritance chain until we get to the least common
  // ancestor
  Parent::onEntry(state_machine, old_state);

  // Note: This is called after we call up the tree, as we construct from root
  // to leaves
  CLOG(INFO, "mission.state_machine")
      << "Waiting for action dependency " << dependency_;
}

}  // namespace pause
}  // namespace mission_planning
}  // namespace vtr
