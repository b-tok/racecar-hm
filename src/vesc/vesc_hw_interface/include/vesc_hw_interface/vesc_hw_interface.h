/*********************************************************************
 * Copyright (c) 2019, SoftBank Corp.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 ********************************************************************/

/*
 * Modified 2022 by Boris Tokic (Hochschule München).
 * Changes: registers a position (steering) and a velocity (drive) interface
 * simultaneously, and loads joint limits for both joints. See repository README.
 */

#ifndef VESC_HW_INTERFACE_
#define VESC_HW_INTERFACE_

#include <cmath>
#include <memory>
#include <string>
#include <functional>

#include <controller_manager/controller_manager.h>

#include <joint_limits_interface/joint_limits.h>
#include <joint_limits_interface/joint_limits_interface.h>
#include <joint_limits_interface/joint_limits_rosparam.h>
#include <joint_limits_interface/joint_limits_urdf.h>

#include <hardware_interface/hardware_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/joint_state_interface.h>
#include <hardware_interface/robot_hw.h>

#include <ros/ros.h>
#include <boost/bind.hpp>
#include <serial/serial.h>
#include <std_msgs/Float64.h>
#include <urdf_parser/urdf_parser.h>
#include <pluginlib/class_list_macros.hpp>

#include "vesc_driver/vesc_packet.h"
#include "vesc_driver/vesc_interface.h"
#include "vesc_msgs/VescStateStamped.h"
#include "vesc_hw_interface/vesc_servo_controller.h"



namespace vesc_hw_interface
{
using vesc_driver::VescInterface;
using vesc_driver::VescPacket;
using vesc_driver::VescPacketValues;
using namespace hardware_interface;
using namespace joint_limits_interface;

class VescHwInterface : public hardware_interface::RobotHW
{
public:
  VescHwInterface();
  ~VescHwInterface();

  bool init(ros::NodeHandle&, ros::NodeHandle&);
  void read();
  void read(const ros::Time&, const ros::Duration&);
  void write();
  void write(const ros::Time&, const ros::Duration&);
  ros::Time getTime() const;
  ros::Duration getPeriod() const;

private:
  VescInterface vesc_interface_;
  void packetCallback(const boost::shared_ptr<VescPacket const>& packet);
  void errorCallback(const std::string& error);

  VescServoController servo_controller_;
  //ros::Publisher state_pub_;
  //ros::Publisher servo_sensor_pub_;

  std::string joint_name_pos_, joint_name_vel_,vel_mode_, pos_mode_;

  //double command_, servo_cmd_;
  double command_[2];
  double position_[2];
  double velocity_[2];
  double effort_[2];

  double gear_ratio_, torque_const_;  // physical params.

  JointStateInterface joint_state_interface_;
  PositionJointInterface joint_position_interface_;
  VelocityJointInterface joint_velocity_interface_;

  JointLimits limits_; // parameter server
  SoftJointLimits soft_limits_pos_; // urdf #
  SoftJointLimits soft_limits_vel_;
  PositionJointSoftLimitsInterface positionSoftLimitsInterface_;
  VelocityJointSoftLimitsInterface velocitySoftLimitsInterface_;
};

}  // namespace vesc_hw_interface

#endif  // VESC_HW_INTERFACE_VESC_
