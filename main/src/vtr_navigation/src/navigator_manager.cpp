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
 * \file navigator_manager.cpp
 */
#include "vtr_navigation/navigator_manager.hpp"

#include <cstdlib>
#include <filesystem>

#include "vtr_common/timing/utils.hpp"
#include "vtr_common/utils/filesystem.hpp"
#include "vtr_logging/logging_init.hpp"
#include "vtr_navigation/crash_report.hpp"

namespace fs = std::filesystem;

namespace vtr {
namespace navigation {

using namespace std::chrono_literals;

NavigatorManager::NavigatorManager(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("navigator_manager", options) {
  // the graph to load; set before configure (the GUI does this through the bridge)
  declare_parameter<std::string>("data_dir", "");
  declare_parameter<bool>("start_new_graph", false);
  declare_parameter<bool>("log_to_file", false);
  declare_parameter<bool>("log_debug", false);
  declare_parameter<std::vector<std::string>>("log_enabled", std::vector<std::string>{});
  declare_parameter<std::string>("status", "No pose graph loaded");
  declare_parameter<std::string>("loaded_data_dir", "");
  // why the previous navigator process died, if it did
  declare_parameter<std::string>("last_error", "");
  declare_parameter<std::string>("last_error_data_dir", "");
  declare_parameter<int64_t>("last_error_time", 0);
  // one crash file per navigator namespace, so robots sharing a machine don't mix them up
  std::string ns = get_namespace();
  for (auto& c : ns) if (c == '/') c = '_';
  const char* tmp = std::getenv("VTRTEMP");
  const auto crash_file = declare_parameter<std::string>(
      "crash_file", (fs::path(tmp && *tmp ? tmp : "/tmp") / ("vtr_navigator_crash" + ns + ".txt")).string());

  // console logging until a graph is loaded and there is a folder to log into
  configureLogs("");

  const auto crash = takeCrashReport(crash_file);
  installCrashHandlers(crash_file);
  if (crash) {
    set_parameters({rclcpp::Parameter("last_error", crash->message),
                    rclcpp::Parameter("last_error_data_dir", crash->data_dir),
                    rclcpp::Parameter("last_error_time", static_cast<int64_t>(crash->time))});
    CLOG(ERROR, "navigation") << "The previous navigator process died"
                              << (crash->data_dir.empty() ? "" : " on " + crash->data_dir) << ": " << crash->message;
    // don't load the graph it died on again without being asked: it may die the same way
    setStatus("The navigator crashed; choose a pose graph to load");
    return;
  }

  // a data_dir given at launch loads straight away, as the navigator always did
  if (!get_parameter("data_dir").as_string().empty()) {
    autostart_timer_ = create_wall_timer(0ms, [this] {
      autostart_timer_->cancel();
      if (configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) activate();
    });
  }
}

NavigatorManager::~NavigatorManager() { unload(); }

void NavigatorManager::setStatus(const std::string& status) {
  CLOG(INFO, "navigation") << "Navigator manager: " << status;
  if (rclcpp::ok()) set_parameter(rclcpp::Parameter("status", status));
}

void NavigatorManager::clearLastError() {
  set_parameters({rclcpp::Parameter("last_error", ""), rclcpp::Parameter("last_error_data_dir", ""),
                  rclcpp::Parameter("last_error_time", int64_t(0))});
}

void NavigatorManager::configureLogs(const std::string& data_dir) {
  std::string log_filename;
  if (!data_dir.empty() && get_parameter("log_to_file").as_bool()) {
    // log into the graph's folder, one file per load
    log_filename = (fs::path(data_dir) / ("vtr-" + common::timing::toIsoFilename(common::timing::clock::now()) + ".log")).string();
  }
  logging::configureLogging(log_filename, get_parameter("log_debug").as_bool(),
                            get_parameter("log_enabled").as_string_array());
}

auto NavigatorManager::on_configure(const rclcpp_lifecycle::State&) -> CallbackReturn {
  const auto data_dir = common::utils::expand_user(common::utils::expand_env(get_parameter("data_dir").as_string()));
  const auto new_graph = get_parameter("start_new_graph").as_bool();
  if (data_dir.empty()) {
    setStatus("Set data_dir to the folder holding the pose graph before configuring");
    return CallbackReturn::FAILURE;
  }
  if (!new_graph && !fs::is_directory(fs::path(data_dir) / "graph")) {
    setStatus("No pose graph in " + data_dir + " (expected a graph folder there)");
    return CallbackReturn::FAILURE;
  }
  if (new_graph) {
    std::error_code ec;
    fs::create_directories(data_dir, ec);
    if (ec) {
      setStatus("Could not create " + data_dir + ": " + ec.message());
      return CallbackReturn::FAILURE;
    }
  }

  configureLogs(data_dir);
  setStatus("Loading the pose graph in " + data_dir);
  setCrashContext(data_dir);
  try {
    // the navigator reads its graph location from its own parameters
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("data_dir", data_dir), rclcpp::Parameter("start_new_graph", new_graph)});
    nav_node_ = rclcpp::Node::make_shared("navigator", options);
    // Navigator reads data_dir with get_parameter, so it must be declared first
    nav_node_->declare_parameter<std::string>("data_dir", data_dir);
    navigator_ = std::make_unique<Navigator>(nav_node_);
  } catch (const std::exception& e) {
    navigator_.reset();
    nav_node_.reset();
    setCrashContext("");
    setStatus(std::string("Failed to start the navigator: ") + e.what());
    return CallbackReturn::FAILURE;
  }
  navigator_->setInputEnabled(false);  // until activated

  // 3 threads: sensor input, mission planning server, graph map server
  nav_executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 3);
  nav_executor_->add_node(nav_node_);
  nav_thread_ = std::thread([executor = nav_executor_] { executor->spin(); });

  set_parameter(rclcpp::Parameter("loaded_data_dir", data_dir));
  clearLastError();
  setStatus(std::string(new_graph ? "Started a new pose graph in " : "Loaded the pose graph in ") + data_dir);
  return CallbackReturn::SUCCESS;
}

auto NavigatorManager::on_activate(const rclcpp_lifecycle::State&) -> CallbackReturn {
  if (!navigator_) return CallbackReturn::FAILURE;
  navigator_->setInputEnabled(true);
  setStatus("Running on " + get_parameter("loaded_data_dir").as_string());
  return CallbackReturn::SUCCESS;
}

auto NavigatorManager::on_deactivate(const rclcpp_lifecycle::State&) -> CallbackReturn {
  if (navigator_) navigator_->setInputEnabled(false);
  setStatus("Paused sensor input on " + get_parameter("loaded_data_dir").as_string());
  return CallbackReturn::SUCCESS;
}

auto NavigatorManager::on_cleanup(const rclcpp_lifecycle::State&) -> CallbackReturn {
  unload();
  setStatus("No pose graph loaded");
  return CallbackReturn::SUCCESS;
}

auto NavigatorManager::on_shutdown(const rclcpp_lifecycle::State&) -> CallbackReturn {
  unload();
  return CallbackReturn::SUCCESS;
}

auto NavigatorManager::on_error(const rclcpp_lifecycle::State&) -> CallbackReturn {
  unload();
  setStatus("Recovered from an error; no pose graph loaded");
  return CallbackReturn::SUCCESS;
}

void NavigatorManager::unload() {
  if (nav_executor_) {
    // stop and join the navigator's executor so no callback is running during teardown
    nav_executor_->cancel();
    if (nav_thread_.joinable()) nav_thread_.join();
    if (nav_node_) nav_executor_->remove_node(nav_node_);
  }
  if (navigator_) {
    CLOG(INFO, "navigation") << "Unloading the navigator; saving the pose graph.";
    navigator_.reset();  // saves the graph
  }
  nav_executor_.reset();
  if (nav_node_ && nav_node_.use_count() > 1) {
    CLOG(WARNING, "navigation") << "The navigator node is still referenced " << nav_node_.use_count() - 1
                                << " time(s) after unloading; something kept a pointer to it.";
  }
  nav_node_.reset();
  setCrashContext("");
  // after Ctrl-C the context is already shut down and parameters can't be published
  if (rclcpp::ok()) set_parameter(rclcpp::Parameter("loaded_data_dir", ""));
}

}  // namespace navigation
}  // namespace vtr
