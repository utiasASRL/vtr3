// Copyright 2025, Autonomous Space Robotics Lab (ASRL)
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
 * \file convoy_planning_node.cpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */
#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "vtr_logging/logging_init.hpp"
#include "vtr_navigation_msgs/msg/action_dependency.hpp"
#include "vtr_navigation_msgs/msg/goal_handle.hpp"
#include "vtr_navigation_msgs/msg/mission_command.hpp"
#include "vtr_navigation_msgs/msg/robot_state.hpp"
#include "vtr_navigation_msgs/srv/robot_state.hpp"
#include "vtr_route_planning/route_planning.hpp"
#include "vtr_tactic/types.hpp"

using namespace std::chrono_literals;
using namespace vtr::route_planning;

namespace vtr::multi_robot {

/**
 * Splits a convoy repeat at its direction switches and sends each robot its sections.
 * The robots synchronize at each switch with ADG events (on the shared action_dependency
 * topic), so nothing here has to watch them: after section k each robot raises event
 * (its adg_id, hash_k) and then waits for every other robot's. A follower can't reach
 * the end of a section (it stays behind the leader), so its repeat ends, as a success,
 * on the leader's event.
 */
class ConvoyPlanningNode : public rclcpp::Node {
 public:
  using MissionCommand = vtr_navigation_msgs::msg::MissionCommand;
  using Goal = vtr_navigation_msgs::msg::GoalHandle;
  using GraphPath = pose_graph::Path<tactic::Graph>;
  using RobotState = vtr_navigation_msgs::msg::RobotState;
  using Event = vtr_navigation_msgs::msg::ActionDependency;
  using RobotStateSrv = vtr_navigation_msgs::srv::RobotState;
  using FutureRobotState = rclcpp::Client<RobotStateSrv>::SharedFuture;

  ConvoyPlanningNode() : Node("convoy_planning_node") {
    logging::configureLogging("", true,
                              declare_parameter<std::vector<std::string>>(
                                  "log_enabled", std::vector<std::string>{}));

    subs_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = subs_cb_group_;

    client_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    // Parameters
    std::vector<std::string> robot_names =
        declare_parameter<std::vector<std::string>>("robot_names");

    const auto data_dir = declare_parameter<std::string>("data_dir");
    graph_ = tactic::Graph::MakeShared(
        data_dir + "/graph", false, std::make_shared<tactic::Graph::Callback>(),
        true);
    route_planner_ = std::make_shared<BFSPlanner>(graph_);
    active_path_ = std::make_shared<GraphPath>(graph_);

    // a navigator remembers every event it has received, so each run of the node starts
    // its hashes somewhere new: 1000 per second since the epoch. That stays below 2^53, so
    // the GUI (JavaScript numbers) can tell consecutive hashes apart.
    next_hash_ = static_cast<uint64_t>(now().seconds()) * 1000;

    for (size_t i = 0; i < robot_names.size(); ++i) {
      const auto& robot = robot_names[i];
      const auto adg_id = declare_parameter<int>(robot + ".adg_id", static_cast<int>(i));
      if (adg_id < 0 || adg_id > 16)
        throw std::invalid_argument(robot + ".adg_id must be in [0, 16], got " + std::to_string(adg_id));
      CLOG(DEBUG, "convoy_route")
          << "Robot topic " << ("/" + robot + "/vtr/robot_state_srv");
      robots.push_back({robot,
                        create_publisher<MissionCommand>(
                            "/" + robot + "/vtr/mission_command", 10),
                        create_client<RobotStateSrv>(
                            "/" + robot + "/vtr/robot_state_srv",
                            rmw_qos_profile_services_default, client_cb_group_),
                        static_cast<uint8_t>(adg_id),
                        declare_parameter<std::string>(robot + ".leader_mpc"),
                        declare_parameter<std::string>(robot + ".follower_mpc")});
    }

    // Subscriber: example command topic for convoy control
    command_sub_ = this->create_subscription<MissionCommand>(
        "convoy_command", 10,
        std::bind(&ConvoyPlanningNode::onCommand, this, std::placeholders::_1),
        sub_options);
  }

 private:
  struct RobotInfo {

    RobotInfo(const std::string& name0, rclcpp::Publisher<MissionCommand>::SharedPtr mission_pub0,
      rclcpp::Client<RobotStateSrv>::SharedPtr state_srv0, uint8_t adg_id0,
      std::string leader_mpc, std::string follower_mpc) :
         name{name0}, mission_pub{mission_pub0}, state_srv{state_srv0}, adg_id{adg_id0},
         leader_mpc_ {leader_mpc}, follower_mpc_{follower_mpc} {}

    void addGoal(const Goal& goal) {
      MissionCommand cmd;
      cmd.type = MissionCommand::ADD_GOAL;
      cmd.goal_handle = goal;
      mission_pub->publish(cmd);
      std::this_thread::sleep_for(10ms);
    }

    void selectController() {
      Goal select_controller;
      select_controller.type = Goal::SELECT_CONTROLLER;
      select_controller.controller_name = (isLeader) ? leader_mpc_ : follower_mpc_;
      CLOG(DEBUG, "convoy_route")
          << "Publishing controller " << select_controller.controller_name << " to " << name;
      addGoal(select_controller);
    }

    /** \brief This robot's event `hash`, the one it raises when it finishes a section */
    Event event(uint64_t hash) const {
      Event e;
      e.robot_id = adg_id;
      e.event_hash = hash;
      return e;
    }

    void raise(const Event& e) {
      Goal publish;
      publish.type = Goal::PUBLISH_DEPENDENCY;
      publish.dependency = e;
      addGoal(publish);
    }

    void waitFor(const Event& e) {
      Goal wait;
      wait.type = Goal::WAIT;
      wait.has_dependency = true;
      wait.dependency = e;
      addGoal(wait);
    }

    void setLeader() { isLeader = true; }
    void setFollower() { isLeader = false; }

    std::string name;
    rclcpp::Publisher<MissionCommand>::SharedPtr mission_pub;
    rclcpp::Client<RobotStateSrv>::SharedPtr state_srv;
    uint8_t adg_id;  ///< the robot_id of the events it raises
    std::string leader_mpc_;
    std::string follower_mpc_;
    bool isLeader = false;
  };

  void onCommand(const MissionCommand::SharedPtr msg) {
    CLOG(ERROR, "convoy_route") << "Received msg";
    if (msg->type != MissionCommand::ADD_GOAL ||
        msg->goal_handle.type != Goal::REPEAT) {
      CLOG(INFO, "convoy_route") << "Invalid message type";
      return;
    }

    std::list<FutureRobotState> robot_futures;

    // Resize destination_vector to hold the transformed elements
    robot_futures.resize(robots.size());

    std::transform(robots.begin(), robots.end(), robot_futures.begin(),
                   [](RobotInfo& r) {
                     return r.state_srv->async_send_request(
                         std::make_shared<RobotStateSrv::Request>());
                   });

    std::list<uint64_t> sequence_ids;
    std::list<tactic::VertexId> waypoints(
        msg->goal_handle.waypoints.begin(), msg->goal_handle.waypoints.end());
    tactic::PathType combined_path =
        route_planner_->path(msg->vertex, waypoints, sequence_ids);
    active_path_->setSequence(combined_path);

    std::vector<tactic::PathType> routes;
    routes.push_back({});

    for (GraphPath::Iterator it = active_path_->begin(1);
         it != active_path_->end(); ++it) {
      if (waypoints.size() > 0 && it->from() == waypoints.front()) {
        routes.back().push_back(it->from());
        CLOG(DEBUG, "convoy_route")
            << "Adding waypoint " << it->from();
        waypoints.pop_front();
      }
      if (areVectorsOpposite(it->T(), (it - 1)->T())) {
        CLOG(DEBUG, "convoy_route")
            << "Found a direction switch at " << it->from();
        routes.push_back({});
      }
    }

    if (waypoints.size() > 0) {
      routes.back().push_back(waypoints.front());
      CLOG(DEBUG, "convoy_route")
          << "Adding waypoint " << waypoints.front();
      waypoints.pop_front();
    }

    const auto status_a = robot_futures.front().wait_for(1s);
    const auto status_b = robot_futures.back().wait_for(1s);
    if (status_a != std::future_status::ready ||
        status_b != std::future_status::ready) {
      CLOG(ERROR, "convoy_route") << "Failed to get the services in 1 second";
      return;
    }

    const auto& robot_a_state = robot_futures.front().get()->robot_state;
    const auto& robot_b_state = robot_futures.back().get()->robot_state;
    tactic::PathType inter_robot_vertices =
        route_planner_->path(static_cast<uint64_t>(robot_a_state.index),
                             static_cast<uint64_t>(robot_b_state.index));
    GraphPath inter_robot_path(graph_);
    inter_robot_path.setSequence(inter_robot_vertices);

    if (areVectorsOpposite(inter_robot_path.begin(1)->T(),
                           active_path_->begin(1)->T())) {
      CLOG(DEBUG, "convoy_route")
          << "Robot " << robots.front().name << " is the leader";
      robots.front().setLeader();
      for (size_t i = 1; i < robots.size(); ++i ) {
          robots.at(i).setFollower();
      }
    } else {
      CLOG(DEBUG, "convoy_route")
          << "Robot " << robots.back().name << " is the leader";
      for (size_t i = 0; i < robots.size() - 1; ++i ) {
          robots.at(i).setFollower();
      }
      robots.back().setLeader();
    }



    // The leader is the robot at the front, which is one end of the convoy; at each
    // direction switch the robot at the other end takes over.
    size_t leader = robots.front().isLeader ? 0 : robots.size() - 1;
    for (size_t k = 0; k < routes.size(); ++k) {
      const auto& route = routes[k];
      const uint64_t hash = next_hash_++;
      const bool is_last = k + 1 == routes.size();
      const Event leader_done = robots[leader].event(hash);

      Goal section;
      section.type = Goal::REPEAT;
      section.waypoints.resize(route.size());
      std::transform(route.begin(), route.end(), section.waypoints.begin(),
                     [](const tactic::VertexId& v) { return uint64_t(v); });

      for (size_t i = 0; i < robots.size(); ++i) {
        auto& robot = robots[i];
        robot.isLeader = i == leader;
        robot.selectController();
        CLOG(DEBUG, "convoy_route") << "Publishing route to " << robot.name
                                    << (robot.isLeader ? " (leader)" : " (follower)");
        // a follower stays behind the leader, so it is done once the leader is
        Goal goal = section;
        if (!robot.isLeader) {
          goal.has_dependency = true;
          goal.dependency = leader_done;
        }
        robot.addGoal(goal);
        robot.raise(robot.event(hash));
        // then no one starts the next section until everyone has finished this one
        if (!is_last)
          for (size_t j = 0; j < robots.size(); ++j)
            if (j != i) robot.waitFor(robots[j].event(hash));
      }
      leader = robots.size() - 1 - leader;
    }
  }

  bool areVectorsOpposite(const tactic::EdgeTransform& a,
                          const tactic::EdgeTransform& b) {
    Eigen::Matrix<double, 6, 1> vec_cur = a.vec();
    Eigen::Matrix<double, 6, 1> vec_last = b.vec();

    double r_dot = vec_last.head<3>().dot(vec_cur.head<3>());
    return (r_dot < 0);
  }

  // Members
  std::vector<RobotInfo> robots;
  rclcpp::Subscription<MissionCommand>::SharedPtr command_sub_;
  tactic::Graph::Ptr graph_;
  BFSPlanner::Ptr route_planner_;
  GraphPath::Ptr active_path_;
  uint64_t next_hash_ = 0;  ///< the hash of the next direction switch's events

  rclcpp::CallbackGroup::SharedPtr client_cb_group_;
  rclcpp::CallbackGroup::SharedPtr subs_cb_group_;
};

}  // namespace vtr::multi_robot

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<vtr::multi_robot::ConvoyPlanningNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
