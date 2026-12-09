// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
// Copyright (c) 2023 Open Navigation LLC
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

#include "custom_mppi_controller/critics/custom_critic.hpp"
#include <cmath>

constexpr float PI = 3.141592;

namespace mppi::critics
{

using xt::evaluation_strategy::immediate;

void CustomCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);

  getParam(weight_, "cost_weight", 5.0f);

  RCLCPP_INFO(logger_, "CustomCritic instantiated with %f weight.", weight_);
}

void CustomCritic::score(CriticData & data)
{
  if (!enabled_)
  {
    return;
  }

  const geometry_msgs::msg::Pose goal = data.goal;

  const double& goal_x = goal.position.x;
  const double& goal_y = goal.position.y;

  const auto traj_x = xt::view(data.trajectories.trajectories, xt::all(), xt::all(), 0);
  const auto traj_y = xt::view(data.trajectories.trajectories, xt::all(), xt::all(), 1);

  data.costs += (xt::sum(xt::hypot(traj_x - goal_x, traj_y - goal_y),{1}, immediate) * weight_);

  for (unsigned int trajIndex = 0; trajIndex < data.trajectories.trajectories.shape(0); trajIndex++) {

    // score all positions along time
    for (unsigned int timestep = 0; timestep < data.trajectories.trajectories.shape(1); timestep++) {

      float trajX = data.trajectories.trajectories(trajIndex, timestep, 0);
      float trajY = data.trajectories.trajectories(trajIndex, timestep, 1);
      float yaw = data.trajectories.trajectories(trajIndex, timestep, 2);

      // int closestIndex = 0;
      // float minDist = 999999999;

      // int len = data.path.x.shape(0);
      // for (int i = 0; i < len; i++) {
      //   float pathX = data.path.x(i);
      //   float pathY = data.path.y(i);

      //   float dist = std::sqrt(std::pow(pathX-trajX, 2) + std::pow(pathY-trajY, 2));
      //   if (dist < minDist) {
      //     minDist = dist;
      //     // closestIndex = i;
      //   }
      // }
      
      // while (distToPathPoint < 0.5) {
      //   pathIndex++;
      //   if (pathIndex >= data.path.x.shape(0)) {
      //     pathIndex = data.path.x.shape(0) - 1;
      //     break;
      //   }
      // data.costs(trajIndex) += minDist;

      // float distToGoal = std::sqrt(std::pow(goal_x-trajX, 2) + std::pow(goal_y-trajY, 2));
      // data.costs(trajIndex) += distToGoal * 0.5;

      //   targetX = data.path.x(pathIndex);
      //   targetY = data.path.y(pathIndex);
      //   distToPathPoint = std::sqrt(std::pow(trajX-targetX, 2) + std::pow(trajY-targetY, 2));
      // }

      float targetAngle = std::atan2(goal_y - trajY, goal_x - trajX);

      float angularDiff = 1.0 - std::cos(targetAngle - yaw);
      float distToGoal = std::sqrt(std::pow(trajX-goal_x, 2) + std::pow(trajY-goal_y, 2));
      if (angularDiff < 0.1 || distToGoal < 0.1) {
        angularDiff = 0;
      }

      data.costs(trajIndex) += angularDiff * 10.0;


    }
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mppi::critics::CustomCritic, mppi::critics::CriticFunction)
