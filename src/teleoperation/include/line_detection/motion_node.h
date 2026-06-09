#pragma once
#include <cstdlib>
#include "ros/ros.h"
#include "std_msgs/Float64.h"
#include "opencv2/opencv.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/highgui/highgui.hpp>
#include "teleoperation/navigation.h"
#include <ackermann_msgs/AckermannDriveStamped.h>


class MotionNode
{
    public:
        MotionNode(ros::NodeHandle &nh); 

    private:
        int dir = 0;  /// Direction message to read published directions
        //bool useSwitch;
        //std_msgs::Float64 velocity;
        //std_msgs::Float64 steering;
        float velocity = 0.0, steering = 0.5304;
        ackermann_msgs::AckermannDriveStamped ads;

        ros::Subscriber directionSubscriber;
        //ros::Publisher steeringPublisher;
        //ros::Publisher velocityPublisher;
        ros::Publisher pub_Mux;

        void SwitchControl(bool &useSwitch, ros::NodeHandle &nh);
        void subscribeDirection(teleoperation::navigation msg);
        ~MotionNode() {};                  
};
