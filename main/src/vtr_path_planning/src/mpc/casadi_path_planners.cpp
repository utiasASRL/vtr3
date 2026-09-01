// Copyright 2024, Autonomous Space Robotics Lab (ASRL)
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
 * \file casadi_path_planners.cpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */

#include <ranges>

#include "vtr_path_planning/mpc/casadi_path_planners.hpp"



namespace vtr::path_planning {


CasadiUnicycleMPC::CasadiUnicycleMPC( bool verbose, casadi::Dict ipopt_opts){
  casadi::Dict opts;
  if (!verbose) { 
    opts["print_time"] = 0;
    ipopt_opts["print_level"] = 0;
  }
  opts["ipopt"] = ipopt_opts;
  solve_mpc = nlpsol("solver", "ipopt", "libsolve_unicycle_mpc.so", opts);
}

std::map<std::string, casadi::DM> CasadiUnicycleMPC::solve(const CasadiMPC::Config& baseMpcConf) {
  using namespace casadi;

  const auto& mpcConf = dynamic_cast<const CasadiUnicycleMPC::Config& >(baseMpcConf);

  std::map<std::string, DM> arg;

  arg["lbx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["ubx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["lbx"].set(-DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  arg["ubx"].set(DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  
  // Velocity constraints
  arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["ubx"].set(mpcConf.vel_max(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));

  arg["lbg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, 1);
  arg["ubg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, 1);

  if (mpcConf.up_barrier_q.size() > 0 && mpcConf.low_barrier_q.size() > 0) {
    arg["ubg"].set(DM(mpcConf.up_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(DM(mpcConf.low_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  } else {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  }
  arg["x0"] = reshape(repmat(mpcConf.T0, 1, mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1), 1);
  arg["x0"] = vertcat(arg["x0"], DM::zeros(mpcConf.nControl* mpcConf.N, 1));

  arg["p"] = mpcConf.T0;

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.reference_poses.at(i));
  }
  arg["p"] = vertcat(arg["p"], mpcConf.previous_vel);

  // Costs and other configurables
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_x));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_y));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_th));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R2));

  auto res = solve_mpc(arg);
  auto stats = solve_mpc.stats();

  if(stats["success"].as_bool() == false) { 
    CLOG(WARNING, "mpc.solver") << "Casadi error: " << stats["return_status"];
    throw std::logic_error("Casadi was unable to find a feasible solution. Barrier constraint likely violated");
  }
  
  std::map<std::string, DM> output;
  output["pose"] = reshape(res["x"](Slice(0, mpcConf.nStates * (mpcConf.N + 1))), mpcConf.nStates,  mpcConf.N + 1);
  output["vel"] = reshape(res["x"](Slice(mpcConf.nStates * (mpcConf.N + 1), mpcConf.nStates * (mpcConf.N + 1) + mpcConf.nControl * mpcConf.N)), mpcConf.nControl,  mpcConf.N);

  return output;
}


CasadiUnicycleMPCFollower::CasadiUnicycleMPCFollower( bool verbose, casadi::Dict ipopt_opts){
  casadi::Dict opts;
  if (!verbose) { 
    opts["print_time"] = 0;
    ipopt_opts["print_level"] = 0;
  }
  opts["ipopt"] = ipopt_opts;
  solve_mpc = nlpsol("solver", "ipopt", "libsolve_unicycle_follower_mpc.so", opts);
}

std::map<std::string, casadi::DM> CasadiUnicycleMPCFollower::solve(const CasadiMPC::Config& baseMpcConf) {
  using namespace casadi;
  std::map<std::string, DM> arg;

  const auto& mpcConf = dynamic_cast<const CasadiUnicycleMPCFollower::Config& >(baseMpcConf);

  arg["lbx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["ubx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["lbx"].set(-DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  arg["ubx"].set(DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  
  // Velocity constraints
  arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["ubx"].set(mpcConf.vel_max(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));

  arg["lbg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N, 1);
  arg["ubg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N, 1);

  if (mpcConf.up_barrier_q.size() > 0 && mpcConf.low_barrier_q.size() > 0) {
    arg["ubg"].set(DM(mpcConf.up_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(DM(mpcConf.low_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  } else {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  }

  arg["ubg"].set(DM(mpcConf.distance + mpcConf.distance_margin), true, Slice(mpcConf.nStates*(mpcConf.N+1)+mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N));
  arg["lbg"].set(DM(mpcConf.distance - mpcConf.distance_margin), true, Slice(mpcConf.nStates*(mpcConf.N+1)+mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N));



  arg["x0"] = reshape(repmat(mpcConf.T0, 1, mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1), 1);
  arg["x0"] = vertcat(arg["x0"], DM::zeros(mpcConf.nControl* mpcConf.N, 1));

  arg["p"] = mpcConf.T0;

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.reference_poses.at(i));
  }
  arg["p"] = vertcat(arg["p"], mpcConf.previous_vel);

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.leader_reference_poses.at(i));
  }
  
  arg["p"] = vertcat(arg["p"], mpcConf.distance);

    // Costs and other configurables
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_x));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_y));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_th));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_dist));

  auto res = solve_mpc(arg);
  auto stats = solve_mpc.stats();

  if(stats["success"].as_bool() == false) { 
    CLOG(ERROR, "mpc.solver") << "Casadi error: " << stats["return_status"];
    throw std::logic_error("Casadi was unable to find a feasible solution. Barrier constraint likely violated");
  }
  
  std::map<std::string, DM> output;
  output["pose"] = reshape(res["x"](Slice(0, mpcConf.nStates * (mpcConf.N + 1))), mpcConf.nStates,  mpcConf.N + 1);
  output["vel"] = reshape(res["x"](Slice(mpcConf.nStates * (mpcConf.N + 1), mpcConf.nStates * (mpcConf.N + 1) + mpcConf.nControl * mpcConf.N)), mpcConf.nControl,  mpcConf.N);

  return output;
}

CasadiBicycleMPC::CasadiBicycleMPC( bool verbose, casadi::Dict ipopt_opts){
  casadi::Dict opts;
  if (!verbose) { 
    opts["print_time"] = 0;
    ipopt_opts["print_level"] = 0;
  }
  opts["ipopt"] = ipopt_opts;
  solve_mpc = nlpsol("solver", "ipopt", "libsolve_bicycle_mpc.so", opts);
}

std::map<std::string, casadi::DM> CasadiBicycleMPC::solve(const CasadiMPC::Config& baseMpcConf) {
  using namespace casadi;
  const auto& mpcConf = dynamic_cast<const CasadiBicycleMPC::Config& >(baseMpcConf);

  std::map<std::string, DM> arg;

  arg["lbx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["ubx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["lbx"].set(-DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  arg["ubx"].set(DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));

  arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["ubx"].set(mpcConf.vel_max(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  if (mpcConf.recovery){
    arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
    arg["lbx"].set(-mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  }

  // Set velocity constraint to zero once we've reached the end of the path
  if (mpcConf.eop_index >= 0 && !mpcConf.recovery){
    arg["ubx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
    arg["lbx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  }

  arg["lbg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, 1);
  arg["ubg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, 1);

  if (mpcConf.up_barrier_q.size() > 0 && mpcConf.low_barrier_q.size() > 0) {
    arg["ubg"].set(DM(mpcConf.up_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(DM(mpcConf.low_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  } else {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  }

  if (mpcConf.recovery) {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + 1));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + 1));
  }

  arg["x0"] = reshape(repmat(mpcConf.T0, 1, mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1), 1);
  arg["x0"] = vertcat(arg["x0"], DM::zeros(mpcConf.nControl * mpcConf.N, 1));

  // Acceleration constraints
  // Assume equal forward and backward acceleration
  arg["lbg"].set(DM(-mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["lbg"].set(DM(-mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  // Set the first constraint based on the previous velocity and acceleration constraints
  arg["lbg"].set(mpcConf.previous_vel(Slice(0)) - mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["lbg"].set(mpcConf.previous_vel(Slice(1)) - mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));
  arg["ubg"].set(mpcConf.previous_vel(Slice(0)) + mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["ubg"].set(mpcConf.previous_vel(Slice(1)) + mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));

  arg["p"] = mpcConf.T0;

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.reference_poses.at(i));
  }
  arg["p"] = vertcat(arg["p"], mpcConf.previous_vel);

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.cost_weights.at(i));
  }

  arg["p"] = vertcat(arg["p"], DM(mpcConf.wheelbase));
  // Now add the tunable costs
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lat));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lon));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_th));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R2));

  auto res = solve_mpc(arg);
  auto stats = solve_mpc.stats();

  if(stats["success"].as_bool() == false) { 
    CLOG(WARNING, "mpc.solver") << "Casadi error: " << stats["return_status"];
    throw std::logic_error("Casadi was unable to find a feasible solution. Barrier constraint likely violated");
  }
  
  std::map<std::string, DM> output;
  output["pose"] = reshape(res["x"](Slice(0, mpcConf.nStates * (mpcConf.N + 1))), mpcConf.nStates,  mpcConf.N + 1);
  output["vel"] = reshape(res["x"](Slice(mpcConf.nStates * (mpcConf.N + 1), mpcConf.nStates * (mpcConf.N + 1) + mpcConf.nControl * mpcConf.N)), mpcConf.nControl,  mpcConf.N);

  return output;
}


CasadiBicycleMPCFollower::CasadiBicycleMPCFollower( bool verbose, casadi::Dict ipopt_opts){
  casadi::Dict opts;
  if (!verbose) { 
    opts["print_time"] = 0;
    ipopt_opts["print_level"] = 0;
  }
  opts["ipopt"] = ipopt_opts;
  solve_mpc = nlpsol("solver", "ipopt", "libsolve_bicycle_follower_mpc.so", opts);
}

std::map<std::string, casadi::DM> CasadiBicycleMPCFollower::solve(const CasadiMPC::Config& baseMpcConf) {
  using namespace casadi;
  const auto& mpcConf = dynamic_cast<const CasadiBicycleMPCFollower::Config& >(baseMpcConf);

  std::map<std::string, DM> arg;

  arg["lbx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["ubx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["lbx"].set(-DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  arg["ubx"].set(DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  
  // Velocity constraints
  arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["ubx"].set(mpcConf.vel_max(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));

  // Set velocity constraint to zero once we've reached the end of the path
  if (mpcConf.eop_index >= 0){
    arg["ubx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
    arg["lbx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  }

  arg["lbg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl + mpcConf.N, 1);
  arg["ubg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl + mpcConf.N, 1);

  if (mpcConf.up_barrier_q.size() > 0 && mpcConf.low_barrier_q.size() > 0) {
    arg["ubg"].set(DM(mpcConf.up_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(DM(mpcConf.low_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  } else {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  }
  arg["x0"] = reshape(repmat(mpcConf.T0, 1, mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1), 1);
  arg["x0"] = vertcat(arg["x0"], DM::zeros(mpcConf.nControl* mpcConf.N, 1));

  // Acceleration constraints
  // Assume equal forward and backward acceleration
  arg["lbg"].set(DM(-mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["lbg"].set(DM(-mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));

  // Set the first constraint based on the previous velocity and acceleration constraints
  arg["lbg"].set(mpcConf.previous_vel(Slice(0)) - mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["lbg"].set(mpcConf.previous_vel(Slice(1)) - mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));
  arg["ubg"].set(mpcConf.previous_vel(Slice(0)) + mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["ubg"].set(mpcConf.previous_vel(Slice(1)) + mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));

  arg["lbg"].set(DM(mpcConf.distance - mpcConf.distance_margin), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N + (mpcConf.N-1)*mpcConf.nControl));
  arg["ubg"].set(DM(mpcConf.distance + mpcConf.distance_margin), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, mpcConf.nStates*(mpcConf.N+1) + 2*mpcConf.N + (mpcConf.N-1)*mpcConf.nControl));

  arg["p"] = mpcConf.T0;

  for(int i = 0; i < mpcConf.N; i++) {
      auto pose_i = mpcConf.reference_poses.at(i);
      if(mpcConf.repeat_flipped)
      {
        pose_i(2) += M_PI;
        while (pose_i(2).scalar() > M_PI) {
            pose_i(2) -= 2 * M_PI;
        }
        while (pose_i(2).scalar() < -M_PI) {
            pose_i(2) += 2 * M_PI;
        }
      }
      arg["p"] = vertcat(arg["p"],
          pose_i);
  }

  arg["p"] = vertcat(arg["p"], mpcConf.previous_vel);
  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.leader_reference_poses.at(i));
  }
  arg["p"] = vertcat(arg["p"], DM(mpcConf.distance));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.wheelbase));
  // Now add the tunable costs
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lat));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lon));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_th));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_dist));

  auto res = solve_mpc(arg);
  auto stats = solve_mpc.stats();

  if(stats["success"].as_bool() == false) { 
    CLOG(WARNING, "mpc.solver") << "Casadi error: " << stats["return_status"];
    throw std::logic_error("Casadi was unable to find a feasible solution. Barrier constraint likely violated");
  }
  
  std::map<std::string, DM> output;
  output["pose"] = reshape(res["x"](Slice(0, mpcConf.nStates * (mpcConf.N + 1))), mpcConf.nStates,  mpcConf.N + 1);
  output["vel"] = reshape(res["x"](Slice(mpcConf.nStates * (mpcConf.N + 1), mpcConf.nStates * (mpcConf.N + 1) + mpcConf.nControl * mpcConf.N)), mpcConf.nControl,  mpcConf.N);

  return output;
}

namespace {
// C++ port of build_gp_block / build_zero_gp_block from
// run_gp_bicycle_mpc.py. Appends the GP tail of P in the exact order
// bicycle_gp_dist_solver_pt.py expects:
//   A_local, valid_mask, alpha_x, ell_x, sf2_x, alpha_y, ell_y, sf2_y,
//   alpha_yaw, ell_yaw, sf2_yaw
// A_local/valid_mask are shared across all three dimensions (one local
// GP training set trains x, y, and yaw), matching P's single
// A_local_param/valid_mask_param -- NOT one set per dimension.
casadi::DM build_gp_block(const CasadiBicycleGpMPC::Config& mpcConf) {
  using namespace casadi;

  if (mpcConf.gp_alphas.size() != 3 || mpcConf.gp_length_scales.size() != 3 ||
      mpcConf.gp_output_variances.size() != 3) {
    throw std::invalid_argument(
        "CasadiBicycleGpMPC::Config gp_alphas/gp_length_scales/gp_output_variances "
        "must each have exactly 3 entries (x, y, yaw).");
  }

  DM block = vertcat(reshape(mpcConf.gp_A_local, -1, 1), mpcConf.gp_valid_mask);
  for (int dim = 0; dim < 3; ++dim) {
    block = vertcat(block,
                     mpcConf.gp_alphas[dim],
                     mpcConf.gp_length_scales[dim],
                     mpcConf.gp_output_variances[dim]);
  }
  return block;
}

// All-zero GP block: valid_mask all zero makes k_star (and thus the GP
// mean) zero regardless of alpha/A_local content, matching the Python
// sim's build_zero_gp_block -- used when no local dataset is available
// yet for the current vertex/velocity bin.
casadi::DM build_zero_gp_block(int n_local, int input_size) {
  using namespace casadi;

  DM A_local = DM::zeros(n_local * input_size, 1);
  DM valid_mask = DM::zeros(n_local, 1);
  DM alpha_zero = DM::zeros(n_local, 1);
  DM ell = DM::ones(input_size, 1);
  DM sf2 = DM(1.0);

  DM block = vertcat(A_local, valid_mask);
  for (int dim = 0; dim < 3; ++dim) {
    block = vertcat(block, alpha_zero, ell, sf2);
  }
  return block;
}
}  // namespace

CasadiBicycleGpMPC::CasadiBicycleGpMPC( bool verbose, casadi::Dict ipopt_opts){
  casadi::Dict opts;
  if (!verbose) { 
    opts["print_time"] = 0;
    ipopt_opts["print_level"] = 0;
  }
  opts["ipopt"] = ipopt_opts;
  solve_mpc = nlpsol("solver", "ipopt", "libsolve_bicycle_gp_mpc.so", opts);
}

std::map<std::string, casadi::DM> CasadiBicycleGpMPC::solve(const CasadiMPC::Config& baseMpcConf) {
  using namespace casadi;
  const auto& mpcConf = dynamic_cast<const CasadiBicycleGpMPC::Config& >(baseMpcConf);

  std::map<std::string, DM> arg;

  arg["lbx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["ubx"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 1);
  arg["lbx"].set(-DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));
  arg["ubx"].set(DM::inf(), true, Slice(0, mpcConf.nStates*(mpcConf.N+1)));

  arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["ubx"].set(mpcConf.vel_max(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  arg["lbx"].set(mpcConf.vel_min(Slice(1)), true, Slice(mpcConf.nStates*(mpcConf.N+1)+1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  if (mpcConf.recovery){
    arg["ubx"].set(mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
    arg["lbx"].set(-mpcConf.vel_max(Slice(0)), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  }

  // Set velocity constraint to zero once we've reached the end of the path
  if (mpcConf.eop_index >= 0 && !mpcConf.recovery){
    arg["ubx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
    arg["lbx"].set(0, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.eop_index, mpcConf.nStates*(mpcConf.N+1) + mpcConf.nControl*mpcConf.N, 2));
  }

  arg["lbg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, 1);
  arg["ubg"] = DM::zeros(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + (mpcConf.N-1)*mpcConf.nControl, 1);

  if (mpcConf.up_barrier_q.size() > 0 && mpcConf.low_barrier_q.size() > 0) {
    arg["ubg"].set(DM(mpcConf.up_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(DM(mpcConf.low_barrier_q), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  } else {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + mpcConf.N));
  }

  if (mpcConf.recovery) {
    arg["ubg"].set(DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + 1));
    arg["lbg"].set(-DM::inf(), true, Slice(mpcConf.nStates*(mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1) + 1));
  }

  arg["x0"] = reshape(repmat(mpcConf.T0, 1, mpcConf.N+1), mpcConf.nStates*(mpcConf.N+1), 1);
  arg["x0"] = vertcat(arg["x0"], DM::zeros(mpcConf.nControl * mpcConf.N, 1));

  // Acceleration constraints
  // Assume equal forward and backward acceleration
  arg["lbg"].set(DM(-mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.lin_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["lbg"].set(DM(-mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  arg["ubg"].set(DM(mpcConf.ang_acc_max*mpcConf.DT), true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N+1, mpcConf.nStates*(mpcConf.N+1) +mpcConf.N + mpcConf.nControl*(mpcConf.N-1), 2));
  // Set the first constraint based on the previous velocity and acceleration constraints
  arg["lbg"].set(mpcConf.previous_vel(Slice(0)) - mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["lbg"].set(mpcConf.previous_vel(Slice(1)) - mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));
  arg["ubg"].set(mpcConf.previous_vel(Slice(0)) + mpcConf.lin_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1));
  arg["ubg"].set(mpcConf.previous_vel(Slice(1)) + mpcConf.ang_acc_max*mpcConf.DT, true, Slice(mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 1, mpcConf.nStates*(mpcConf.N+1) + mpcConf.N + 2));

  arg["p"] = mpcConf.T0;

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.reference_poses.at(i));
  }
  arg["p"] = vertcat(arg["p"], mpcConf.previous_vel);

  for(int i = 0; i < mpcConf.N; i++) {
      arg["p"] = vertcat(arg["p"],
          mpcConf.cost_weights.at(i));
  }

  arg["p"] = vertcat(arg["p"], DM(mpcConf.wheelbase));
  // Now add the tunable costs
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lat));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_lon));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Q_th));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.R2));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R1));
  arg["p"] = vertcat(arg["p"], DM(mpcConf.Acc_R2));

  // GP block: A_local, valid_mask, then (alpha, length_scales, sigma_f2)
  // per dimension (x, y, yaw) 
  if (mpcConf.gp_alphas.size() == 3) {
    arg["p"] = vertcat(arg["p"], build_gp_block(mpcConf));
  } else {
    const int n_local = mpcConf.gp_valid_mask.is_empty()
        ? 0 : static_cast<int>(mpcConf.gp_valid_mask.size1());
    const int input_size = mpcConf.gp_A_local.is_empty()
        ? 0 : static_cast<int>(mpcConf.gp_A_local.size2());
    arg["p"] = vertcat(arg["p"], build_zero_gp_block(n_local, input_size));
  }

  auto res = solve_mpc(arg);
  auto stats = solve_mpc.stats();

  if(stats["success"].as_bool() == false) { 
    CLOG(WARNING, "mpc.solver") << "Casadi error: " << stats["return_status"];
    throw std::logic_error("Casadi was unable to find a feasible solution. Barrier constraint likely violated");
  }
  
  std::map<std::string, DM> output;
  output["pose"] = reshape(res["x"](Slice(0, mpcConf.nStates * (mpcConf.N + 1))), mpcConf.nStates,  mpcConf.N + 1);
  output["vel"] = reshape(res["x"](Slice(mpcConf.nStates * (mpcConf.N + 1), mpcConf.nStates * (mpcConf.N + 1) + mpcConf.nControl * mpcConf.N)), mpcConf.nControl,  mpcConf.N);

  return output;
}


} //namespace vtr::path_planning
