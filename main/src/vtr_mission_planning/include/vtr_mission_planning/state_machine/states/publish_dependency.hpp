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
 * \file publish_dependency.hpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include "vtr_mission_planning/state_machine/base_state.hpp"

namespace vtr {
namespace mission_planning {

/**
 * \brief Announce an action dependency event (robot id + event hash) when the
 * state is reached, then end the goal immediately so the next goal can start.
 */
class PublishDependency : public BaseState {
 public:
  PTR_TYPEDEFS(PublishDependency);
  INHERITANCE_TESTS(PublishDependency, StateInterface);
  using Parent = BaseState;

  std::string name() const override { return Parent::name() + "::PublishDependency"; }
  PipelineMode pipeline() const override { return PipelineMode::Idle; }
  StateInterface::Ptr entryState() const override;
  StateInterface::Ptr nextStep(const StateInterface &) const override;
  void processGoals(StateMachine &, const Event &) override;
  void onExit(StateMachine &, StateInterface &) override;
  void onEntry(StateMachine &, StateInterface &) override;

  /** \brief Set the dependency event to publish */
  void setDependency(const ActionDependency &dependency) { dependency_ = dependency; }
  const ActionDependency &dependency() const { return dependency_; }

 private:
  ActionDependency dependency_;
};

}  // namespace mission_planning
}  // namespace vtr
