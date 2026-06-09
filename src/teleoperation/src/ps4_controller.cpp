#include "ros/ros.h"
#include <sensor_msgs/Joy.h>
#include <ackermann_msgs/AckermannDriveStamped.h>

// sensor_msgs/Joy layout for the PS4 controller.
// Sticks: full left/up = +1, full right/down = -1.
// Analog triggers (L2/R2): released = +1, fully pressed = -1.
namespace ps4
{
enum Axis : int
{
    LEFT_STICK_X  = 0,  // steering
    LEFT_STICK_Y  = 1,
    L2            = 2,  // analog
    RIGHT_STICK_X = 3,
    RIGHT_STICK_Y = 4,
    R2            = 5,  // analog
    DPAD_X        = 6,
    DPAD_Y        = 7,
    AXIS_COUNT    = 8,
};

enum Button : int
{
    CROSS        = 0,
    CIRCLE       = 1,
    TRIANGLE     = 2,
    SQUARE       = 3,
    L1           = 4,
    R1           = 5,
    L2_BUTTON    = 6,
    R2_BUTTON    = 7,
    SHARE        = 8,  // toggle controller / line follower
    OPTIONS      = 9,
    PS           = 10,
    L3           = 11,
    R3           = 12,
    BUTTON_COUNT = 13,
};
}  // namespace ps4

enum class SelectionState : uint8_t
{
    CONTROLLER    = 0,
    LINE_FOLLOWER = 1,
    // Add elements for additional features
};

class Controller
{
    public:
        Controller(ros::NodeHandle &nh)
        {
            pub_Mux = nh.advertise<ackermann_msgs::AckermannDriveStamped>("/ackermann_cmd_mux/input/teleop", 1);
            listen2ps4 = nh.subscribe<sensor_msgs::Joy>("joy", 1, &Controller::PS4commands_Callback, this);
            Joy_msgs.axes.resize(ps4::AXIS_COUNT);
            Joy_msgs.buttons.resize(ps4::BUTTON_COUNT);
        };

        ros::Publisher pub_Mux;
        ros::Subscriber listen2ps4;

        sensor_msgs::Joy Joy_msgs;
        ackermann_msgs::AckermannDriveStamped ads;
        float steering = 0.0, throttle = 0.0;

        bool triggerSelect = false;
        SelectionState status = SelectionState::CONTROLLER;

        void PS4commands_Callback(const sensor_msgs::Joy::ConstPtr& msg)
        {
            Joy_msgs = *msg;

            triggerSelect = static_cast<bool>(Joy_msgs.buttons[ps4::SHARE]);

            if(triggerSelect)
            {
                if(status == SelectionState::CONTROLLER)
                {
                    ROS_INFO_STREAM("Switch to line following");
                    status = SelectionState::LINE_FOLLOWER;
                }
                else if(status == SelectionState::LINE_FOLLOWER)
                {
                    ROS_INFO_STREAM("Switch to ps4 controller");
                    status = SelectionState::CONTROLLER;
                }
            }

            steering = Joy_msgs.axes[ps4::LEFT_STICK_X];

            if(Joy_msgs.buttons[ps4::L2_BUTTON])
                throttle = (Joy_msgs.axes[ps4::L2] - 1) / 2;   // forward
            else if(Joy_msgs.buttons[ps4::R2_BUTTON])
                throttle = -(Joy_msgs.axes[ps4::R2] - 1) / 2;  // backward
            else
                throttle = 0.0;

            ads.drive.steering_angle = steering;
            ads.drive.speed = throttle;
            ads.header.stamp = ros::Time::now();
            ads.header.frame_id = "base_link";
        }

        ~Controller() { };
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "ps4");
    ros::NodeHandle nh;
    ros::Rate rate(60);
    Controller gamepad(nh);

    while(ros::ok())
    {
        if(gamepad.status == SelectionState::CONTROLLER)
            gamepad.pub_Mux.publish(gamepad.ads);

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
