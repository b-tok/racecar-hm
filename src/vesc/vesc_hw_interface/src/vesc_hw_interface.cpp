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

#include "vesc_hw_interface/vesc_hw_interface.h"

namespace vesc_hw_interface
{
VescHwInterface::VescHwInterface() : 
  vesc_interface_(std::string(), 
                  boost::bind(&VescHwInterface::packetCallback, this, _1),
                  boost::bind(&VescHwInterface::errorCallback, this, _1))
{
}

VescHwInterface::~VescHwInterface()
{
}

bool VescHwInterface::init(ros::NodeHandle& nh, ros::NodeHandle& nh_private)
{
  // reads a port name to open
  std::string port;
  if (!nh_private.getParam("port", port))
  {
    ROS_FATAL("VESC communication port parameter required.");
    ros::shutdown();
  }

  // attempts to open the serial port
  try
  {
    vesc_interface_.connect(port);
  }
  catch (serial::SerialException exception)
  {
    ROS_FATAL("Failed to connect to the VESC, %s.", exception.what());
    // ros::shutdown();
    return false;
  }
  
  // initializes the joint names
  nh_private.param<std::string>("joint_name_pos", joint_name_pos_, "steering_joint");
  nh_private.param<std::string>("joint_name_vel", joint_name_vel_, "velocity_joint");

  // loads joint limits
  std::string robot_description_name, robot_description;
  nh_private.param<std::string>("robot_description_name", robot_description_name, "/robot_description");

  // parses the urdf
  if (nh_private.getParam(robot_description_name, robot_description))
  {
    const urdf::ModelInterfaceSharedPtr urdf = urdf::parseURDF(robot_description);
    const urdf::JointConstSharedPtr urdf_joint_pos = urdf->getJoint(joint_name_pos_);
    const urdf::JointConstSharedPtr urdf_joint_vel = urdf->getJoint(joint_name_vel_);

    if (getSoftJointLimits(urdf_joint_pos, soft_limits_pos_))
    {
      ROS_INFO("Soft joint limits are loaded");
    }
    if (getSoftJointLimits(urdf_joint_vel, soft_limits_vel_))
    {
      ROS_INFO("Soft joint limits are loaded");
    }
  }

  // initializes commands and states
  command_[0] = 0.5304;
  position_[0] = 0.5304;
  command_[1] = 0.0;
  position_[1] = 0.0;

  // reads system parameters
  nh_private.param<double>("gear_ratio", gear_ratio_, 1.0);
  nh_private.param<double>("torque_const", torque_const_, 1.0);
  ROS_INFO("Gear ratio is set to %f", gear_ratio_);
  ROS_INFO("Torque constant is set to %f", torque_const_);

  // reads driving mode setting
  // - assigns an empty string if param. is not found
  nh_private.param<std::string>("velocity_mode", vel_mode_, "");
  nh_private.param<std::string>("position_mode", pos_mode_, "");
  ROS_INFO("vel_mode: %s --- pos_mode: %s", vel_mode_.data(), pos_mode_.data());
  
  if (pos_mode_ == "position")
  {
    // connect and register the joint state interface
    JointStateHandle state_handle_servo(joint_name_pos_, &position_[0], &velocity_[0], &effort_[0]);
    joint_state_interface_.registerHandle(state_handle_servo);

    // connect and register the joint position interface
    JointHandle pos_handle(joint_state_interface_.getHandle(joint_name_pos_), &command_[0]);
    joint_position_interface_.registerHandle(pos_handle);

    // Create Joint Limit interface for steering servo
    // populate joint limits from the ros parameter server
    if(getJointLimits(joint_name_pos_, nh_private, limits_))
      ROS_INFO("Position limits loaded");
    PositionJointSoftLimitsHandle softPosHandle(pos_handle, limits_, soft_limits_pos_);
    positionSoftLimitsInterface_.registerHandle(softPosHandle);

    registerInterface(&joint_position_interface_);
    registerInterface(&positionSoftLimitsInterface_);

    servo_controller_.init(nh_private, &vesc_interface_);
  }
  if (vel_mode_ == "velocity")
  {
    // connect and register the joint state interface
    JointStateHandle state_handle_vel(joint_name_vel_, &position_[1], &velocity_[1], &effort_[1]);
    joint_state_interface_.registerHandle(state_handle_vel);

    // connect and register the joint velocity interface
    JointHandle vel_handle(joint_state_interface_.getHandle(joint_name_vel_), &command_[1]);
    joint_velocity_interface_.registerHandle(vel_handle);

    // Create Joint Limit interface for throttle servo
    if(getJointLimits(joint_name_vel_, nh_private, limits_))
      ROS_INFO("Velocity limits loaded");
    VelocityJointSoftLimitsHandle softVelHandle(vel_handle, limits_, soft_limits_vel_);
    velocitySoftLimitsInterface_.registerHandle(softVelHandle); 

    registerInterface(&joint_velocity_interface_);
    registerInterface(&velocitySoftLimitsInterface_);
  }
  if(pos_mode_ != "position" && vel_mode_ != "velocity")
  {
    ROS_ERROR("Verify your command mode setting");
    // ros::shutdown();
    return false;
  }
  // register joint state interface
  registerInterface(&joint_state_interface_);
  return true;
}

void VescHwInterface::read()
{
  // requests joint states
  // function `packetCallback` will be called after receiveing retrun packets
  vesc_interface_.requestState();
  return;
}

void VescHwInterface::read(const ros::Time& time, const ros::Duration& period)
{
  read();
  return;
}

void VescHwInterface::write()
{
  // sends commands
  if (pos_mode_ == "position")
  {
    // execute fake PID control
    positionSoftLimitsInterface_.enforceLimits(getPeriod());
    servo_controller_.control(command_[0], position_[0]);
  }
  if (vel_mode_ == "velocity")
  {
    velocitySoftLimitsInterface_.enforceLimits(getPeriod());

    // sends a reference velocity command
    vesc_interface_.setSpeed(command_[1]);
  }
  return;
}

void VescHwInterface::write(const ros::Time& time, const ros::Duration& period)
{
  write();
  return;
}

ros::Time VescHwInterface::getTime() const
{
  return ros::Time::now();
}

ros::Duration VescHwInterface::getPeriod() const
{
  return ros::Duration(0.01);
}

void VescHwInterface::packetCallback(const boost::shared_ptr<VescPacket const>& packet)
{
  if (packet->name() == "Values")
  {
    boost::shared_ptr<VescPacketValues const> values =
      boost::dynamic_pointer_cast<VescPacketValues const>(packet);

    const double current = values->current_motor();
    const double velocity_rpm = values->rpm();

    position_[0] = command_[0];// - servo_controller_.getZeroPosition();  // unit: rad or m
    velocity_[1] = velocity_rpm;  // unit: rad/s or m/s
    effort_[1] = current * torque_const_ / gear_ratio_;             // unit: Nm or N
  }
}

void VescHwInterface::errorCallback(const std::string& error)
{
  ROS_ERROR("%s", error.c_str());
  return;
}

}  // namespace vesc_hw_interface

PLUGINLIB_EXPORT_CLASS(vesc_hw_interface::VescHwInterface, hardware_interface::RobotHW)
