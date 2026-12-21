# Copyright 2026 azzamwildan462
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.14)
project(autoware_turn_in_place_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TurnInPlaceCommand.msg"
  "msg/TurnInPlaceStatus.msg"
  "msg/TurnInPlaceSupervisorState.msg"
  "msg/SteeringModeFeedback.msg"
  "msg/ReverseToTurnSpotRequest.msg"
  "msg/TurnaroundRequest.msg"
  "msg/TurnaroundStatus.msg"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

ament_package()
