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
 * \file test_state_machine.cpp
 * \author Yuchen Wu, Autonomous Space Robotics Lab (ASRL)
 */
#include <gtest/gtest.h>

#include <thread>

#include "vtr_logging/logging_init.hpp"
#include "vtr_mission_planning/state_machine/base_state.hpp"
#include "vtr_mission_planning/state_machine/state_machine.hpp"
#include "vtr_mission_planning/test_utils.hpp"

using namespace ::testing;
using namespace vtr;
using namespace vtr::logging;
using namespace vtr::mission_planning;

struct StateGenerator {
  // clang-format off
  static StateInterface::Ptr Idle() { return std::make_shared<mission_planning::Idle>(); }
  // teach states
  static StateInterface::Ptr TeachBranch() { return std::make_shared<teach::Branch>(); }
  static StateInterface::Ptr TeachMerge() { return std::make_shared<teach::Merge>(); }
  static StateInterface::Ptr TeachTopoLoc() { return std::make_shared<teach::TopologicalLocalize>(); }
  // repeat states
  static StateInterface::Ptr RepeatFollow() { return std::make_shared<repeat::Follow>(); }
  static StateInterface::Ptr RepeatMetrloc() { return std::make_shared<repeat::MetricLocalize>(); }
  static StateInterface::Ptr RepeatTopoloc() { return std::make_shared<repeat::TopologicalLocalize>(); }
  static StateInterface::Ptr RepeatPlan() { return std::make_shared<repeat::Plan>(); }
  // clang-format on
};

class StateMachineTest : public Test {
 protected:
  // clang-format off
  StateMachine::Tactic::Ptr tactic = std::make_shared<TestTactic>();
  StateMachine::RoutePlanner::Ptr route_planner = std::make_shared<TestRoutePlanner>();
  StateMachine::PathPlanner::Ptr path_planner = std::make_shared<TestPathPlanner>();
  StateMachineCallback::Ptr callback = std::make_shared<TestCallback>();
  // clang-format on
};

/// Start a localize goal on one waypoint, then end it with `end`: the GUI accepts a
/// localization with Signal::AttemptClosure and rejects or abandons it with EndGoal (cancel).
static int localizeThenEnd(StateMachine::Tactic::Ptr tactic, StateMachine::RoutePlanner::Ptr route_planner,
                           StateMachine::PathPlanner::Ptr path_planner, StateMachineCallback::Ptr callback,
                           const bool localized, const Event::Ptr& end) {
  const auto test_tactic = std::static_pointer_cast<TestTactic>(tactic);
  test_tactic->localized_ = localized;
  // topological localize needs a starting estimate to search from
  test_tactic->loc_ = tactic::Localization(tactic::VertexId(0, 0));
  {
    StateMachine sm(tactic, route_planner, path_planner, callback);
    sm.handle(Event::StartLocalize({tactic::VertexId(0, 0)}), true);
    sm.wait();
    sm.handle(end, true);
    sm.wait();
  }
  return test_tactic->trunk_connections_;
}
static Event::Ptr accept() { return std::make_shared<Event>(Signal::AttemptClosure); }
static Event::Ptr cancel() { return std::make_shared<Event>(Action::EndGoal); }

TEST_F(StateMachineTest, localize_accepted_connects_to_trunk) {
  EXPECT_EQ(localizeThenEnd(tactic, route_planner, path_planner, callback, true, accept()), 1);
}

TEST_F(StateMachineTest, localize_rejected_adds_no_edge) {
  // localized, but in the wrong place: cancelling must not connect it
  EXPECT_EQ(localizeThenEnd(tactic, route_planner, path_planner, callback, true, cancel()), 0);
}

TEST_F(StateMachineTest, localize_cancelled_before_localizing_adds_no_edge) {
  EXPECT_EQ(localizeThenEnd(tactic, route_planner, path_planner, callback, false, cancel()), 0);
}

TEST_F(StateMachineTest, localize_accept_before_localizing_is_ignored) {
  // no edge, no exception, and the goal keeps running until it is cancelled
  EXPECT_EQ(localizeThenEnd(tactic, route_planner, path_planner, callback, false, accept()), 0);
}

TEST_F(StateMachineTest, constructor_destructor) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
}

TEST_F(StateMachineTest, end_goal) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  // try ending the current state, idle in this case, a new idle is appended
  // automatically
  sm.handle(std::make_shared<Event>(Action::EndGoal));
}

TEST_F(StateMachineTest, idle_to_idle) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  // idle --> idle, pipeline locked, no side effect
  sm.handle(std::make_shared<Event>(Action::NewGoal, StateGenerator::Idle()));
}

TEST_F(StateMachineTest, idle_to_teach_branch) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  // idle --> teach_branch, pass through topo_loc, metric_loc
  sm.handle(
      std::make_shared<Event>(Action::NewGoal, StateGenerator::TeachBranch()));
}

TEST_F(StateMachineTest, teach_branch_to_teach_merge) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  // idle --> teach_branch, pass through topo_loc, metric_loc
  sm.handle(
      std::make_shared<Event>(Action::NewGoal, StateGenerator::TeachBranch()),
      true);

  // teach_branch --> teach_merge
  const auto merge = StateGenerator::TeachMerge();
  std::dynamic_pointer_cast<teach::Merge>(merge)->setTarget(
      std::vector<tactic::VertexId>{{1, 50}, {1, 300}});
  sm.handle(std::make_shared<Event>(Action::SwapGoal, merge), true);
}

TEST_F(StateMachineTest, teach_merge_to_teach_branch) {
  StateMachine sm(tactic, route_planner, path_planner, callback);

  // idle --> teach_branch, pass through topo_loc, metric_loc
  sm.handle(
      std::make_shared<Event>(Action::NewGoal, StateGenerator::TeachBranch()),
      true);

  // teach_branch --> teach_merge
  const auto merge = StateGenerator::TeachMerge();
  std::dynamic_pointer_cast<teach::Merge>(merge)->setTarget(
      std::vector<tactic::VertexId>{{1, 50}, {1, 300}});
  sm.handle(std::make_shared<Event>(Action::SwapGoal, merge), true);

  // continue teach
  sm.handle(std::make_shared<Event>(Signal::ContinueTeach), true);
}

TEST_F(StateMachineTest, teach_merge_to_teach_merge) {
  StateMachine sm(tactic, route_planner, path_planner, callback);

  // idle --> teach_branch, pass through topo_loc, metric_loc
  sm.handle(
      std::make_shared<Event>(Action::NewGoal, StateGenerator::TeachBranch()),
      true);

  // teach_branch --> teach_merge
  const auto merge = StateGenerator::TeachMerge();
  std::dynamic_pointer_cast<teach::Merge>(merge)->setTarget(
      std::vector<tactic::VertexId>{{1, 50}, {1, 300}});
  sm.handle(std::make_shared<Event>(Action::SwapGoal, merge), true);

  // teach_merge --> teach_merge with different window
  const auto merge2 = StateGenerator::TeachMerge();
  std::dynamic_pointer_cast<teach::Merge>(merge2)->setTarget(
      std::vector<tactic::VertexId>{{5, 20}, {3, 100}});
  sm.handle(std::make_shared<Event>(Action::SwapGoal, merge2), true);
}

TEST_F(StateMachineTest, teach_merge_to_idle) {
  StateMachine sm(tactic, route_planner, path_planner, callback);

  // idle --> teach_branch, pass through topo_loc, metric_loc
  sm.handle(
      std::make_shared<Event>(Action::NewGoal, StateGenerator::TeachBranch()),
      true);

  // teach_branch --> teach_merge
  const auto merge = StateGenerator::TeachMerge();
  std::dynamic_pointer_cast<teach::Merge>(merge)->setTarget(
      std::vector<tactic::VertexId>{{1, 50}, {1, 300}});
  sm.handle(std::make_shared<Event>(Action::SwapGoal, merge), true);

  // attempt closure
  sm.handle(std::make_shared<Event>(Signal::AttemptClosure), true);
}

/// The state machine reports success to its callback after wait() returns: poll for it.
static int successesAfter(const std::shared_ptr<TestCallback>& cb, int expected) {
  for (int i = 0; i < 100 && cb->successes < expected; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  return cb->successes;
}

/// Start `start`'s goal with `end` as its end event, as the mission server does.
static Event::Ptr withEndEvent(Event::Ptr start, const ActionDependency& end) {
  start->goal->setEndEvent(end);
  return start;
}

TEST_F(StateMachineTest, wait_ends_on_its_end_event) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  const auto test_callback = std::static_pointer_cast<TestCallback>(callback);
  ActionDependency dependency;
  dependency.robot_id = 3;
  dependency.event_hash = 0xDEADBEEFCAFEull;

  sm.handle(withEndEvent(Event::StartWait(), dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Wait::Wait");

  // a dependency from a different robot, or with a different hash, is ignored
  ActionDependency wrong_robot = dependency;
  wrong_robot.robot_id = 4;
  sm.handle(Event::DependencyReceived(wrong_robot), true);
  ActionDependency wrong_hash = dependency;
  wrong_hash.event_hash += 1;
  sm.handle(Event::DependencyReceived(wrong_hash), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Wait::Wait");
  EXPECT_EQ(test_callback->successes, 0);

  // the matching dependency ends the goal as a success, falling back to idle
  sm.handle(Event::DependencyReceived(dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Idle");
  EXPECT_EQ(successesAfter(test_callback, 1), 1);

  // a dependency no goal ends on is not an error, and ends nothing
  sm.handle(Event::DependencyReceived(dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Idle");
  EXPECT_EQ(successesAfter(test_callback, 2), 1);
}

TEST_F(StateMachineTest, any_goal_ends_on_its_end_event) {
  // a teach passes through localization states on its way to Branch; the event ends the
  // whole goal from wherever it is, not just the state in front
  StateMachine sm(tactic, route_planner, path_planner, callback);
  const auto test_callback = std::static_pointer_cast<TestCallback>(callback);
  ActionDependency dependency;
  dependency.robot_id = 1;
  dependency.event_hash = 42;

  sm.handle(withEndEvent(Event::StartTeach(), dependency), true);
  sm.wait();
  EXPECT_NE(sm.name(), "::Idle");

  sm.handle(Event::DependencyReceived(dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Idle");
  EXPECT_EQ(successesAfter(test_callback, 1), 1);
}

TEST_F(StateMachineTest, goal_without_end_event_ignores_events) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  ActionDependency dependency;
  dependency.robot_id = 1;
  dependency.event_hash = 42;

  sm.handle(Event::StartWait(), true);
  sm.wait();
  sm.handle(Event::DependencyReceived(dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Wait::Wait");
}

TEST_F(StateMachineTest, publish_dependency) {
  StateMachine sm(tactic, route_planner, path_planner, callback);
  ActionDependency dependency;
  dependency.robot_id = 7;
  dependency.event_hash = 123456789012345ull;

  // idle --> publish dependency --> idle, publishing exactly once on the way
  sm.handle(Event::PublishDependency(dependency), true);
  sm.wait();
  EXPECT_EQ(sm.name(), "::Idle");
  const auto& published =
      std::static_pointer_cast<TestCallback>(callback)->published_dependencies;
  ASSERT_EQ(published.size(), 1u);
  EXPECT_EQ(published.front(), dependency);
}

int main(int argc, char** argv) {
  configureLogging("", true);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}