#include "motion_node.h"


MotionNode::MotionNode(ros::NodeHandle &nh)
{
    directionSubscriber = nh.subscribe("direction", 1, &MotionNode::subscribeDirection, this);
    pub_Mux = nh.advertise<ackermann_msgs::AckermannDriveStamped>("/ackermann_cmd_mux/input/navigation", 1);
};

void MotionNode::subscribeDirection(teleoperation::navigation msg) 
{
    dir = msg.direction;

    // If direction is left
    if (dir == 0) {
        velocity = 0.002;
        steering = 1;
    }
    // If direction is straight
    else if (dir == 1) {
        velocity = 0.005;
        steering = 0;
    }
    // If direction is right
    else if (dir == 2) {
        velocity = 0.002;
        steering = -1;
    }
    // If robot has to search
    else if (dir == 3) {
        // TODO: Implement Searching Algorithm
        //ROS_INFO_STREAM("Searching");
    }
    ads.drive.steering_angle = steering;
	ads.drive.speed = velocity;
	ads.header.stamp = ros::Time::now();
	ads.header.frame_id = "base_link";
    pub_Mux.publish(ads);
}

int main(int argc, char **argv) {
    // Initializing node and object
    ros::init(argc, argv, "motion");
    ros::NodeHandle nh;
    ros::Rate rate(100);

    MotionNode *motion;
    motion = new MotionNode(nh);

    while(ros::ok())
    {
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}
