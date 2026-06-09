#include "ros/ros.h"
#include "ros/console.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Float64.h"

enum class SelectionState : uint8_t
{
    CONTROLLER    = 0,
    LINE_FOLLOWER = 1,
    // Add elements for additional features
};

class Switch
{
    SelectionState status_ = SelectionState::LINE_FOLLOWER;

    // switch button
    ros::Subscriber selectionSubscriber_;
    // controller
    ros::Subscriber controllerVelocitySubscriber_;
    ros::Subscriber controllerSteeringSubscriber_;
    // line follower
    ros::Subscriber followerVelocitySubscriber_;
    ros::Subscriber followerSteeringSubscriber_;
    // ros control
    ros::Publisher steeringPublisher_;
    ros::Publisher velocityPublisher_;

public:

    Switch(ros::NodeHandle &nh)
    {
        selectionSubscriber_ = nh.subscribe<std_msgs::Bool>("/racecar/switch_selection", 1, &Switch::selectionCallback, this);

        controllerVelocitySubscriber_ = nh.subscribe<std_msgs::Float64>("/racecar/controller_velocity", 1, &Switch::controllerVelocityCallback, this);
        controllerSteeringSubscriber_ = nh.subscribe<std_msgs::Float64>("/racecar/controller_steering", 1, &Switch::controllerSteeringCallback, this);
        
        followerVelocitySubscriber_ = nh.subscribe<std_msgs::Float64>("/racecar/follower_velocity", 1, &Switch::followerVelocityCallback, this);
        followerSteeringSubscriber_ = nh.subscribe<std_msgs::Float64>("/racecar/follower_steering", 1, &Switch::followerSteeringCallback, this);

        steeringPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/joint_position_controller/command", 1);
        velocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/joint_velocity_controller/command", 1);
    }
    ~Switch()
    {
    }

    void selectionCallback(const std_msgs::Bool selection)
    {
//  // if more features are implemented
//        if(selection.data)
//        {
//            switch(status_)
//            {
//            case SelectionState::CONTROLLER:
//                status_ = SelectionState::LINE_FOLLOWER;
//                break;
//            case SelectionState::LINE_FOLLOWER:
//                status_ = SelectionState::CONTROLLER;
//                break;
//            }
//        }
        if(selection.data)
        {
            if(status_ == SelectionState::CONTROLLER)
            {
                ROS_INFO_STREAM("Switch to line following");
                status_ = SelectionState::LINE_FOLLOWER;
            }
            else
            {
                ROS_INFO_STREAM("Switch to controlling");
                status_ = SelectionState::CONTROLLER;
            }
        }
    }

    void controllerVelocityCallback(const std_msgs::Float64 msg)
    {
        if(status_ == SelectionState::CONTROLLER)
        {
            velocityPublisher_.publish(msg);
        }
    }
    void controllerSteeringCallback(const std_msgs::Float64 msg)
    {
        if(status_ == SelectionState::CONTROLLER)
        {
            steeringPublisher_.publish(msg);
        }
    }

    void followerVelocityCallback(const std_msgs::Float64 msg)
    {
        if(status_ == SelectionState::LINE_FOLLOWER)
        {
            velocityPublisher_.publish(msg);
        }
    }
    void followerSteeringCallback(const std_msgs::Float64 msg)
    {
        if(status_ == SelectionState::LINE_FOLLOWER)
        {
            steeringPublisher_.publish(msg);
        }
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "switch");
    ros::NodeHandle nh;

    Switch sw(nh);

    ros::spin();

    return 0;
}
