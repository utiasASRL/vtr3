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
 * \file wait_for_dependency.hpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include "vtr_mission_planning/state_machine/states/pause.hpp"

namespace vtr {
namespace mission_planning {
namespace pause {

/**
 * \brief Hold the robot in place until a specific action dependency event,
 * identified by the robot that raises it and the event hash, is received. The
 * goal ends automatically once the matching event arrives.
 */
class WaitForDependency : public Pause {
 public:
  PTR_TYPEDEFS(WaitForDependency);
  INHERITANCE_TESTS(WaitForDependency, StateInterface);
  using Parent = Pause;
  // clang-format off
  std::string name() const override { return Parent::name() + "::WaitForDependency"; }
  PipelineMode pipeline() const override { return PipelineMode::PauseSpin; }
  StateInterface::Ptr nextStep(const StateInterface &) const override;
  void processGoals(StateMachine &, const Event &) override;
  void onExit(StateMachine &, StateInterface &) override;
  void onEntry(StateMachine &, StateInterface &) override;
  // clang-format on

  /** \brief Set the dependency this state waits for */
  void setDependency(const ActionDependency &dependency) { dependency_ = dependency; }
  const ActionDependency &dependency() const { return dependency_; }

 private:
  ActionDependency dependency_;
};

}  // namespace pause
}  // namespace mission_planning
}  // namespace vtr
