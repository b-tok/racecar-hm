#include "ros/ros.h"
#include "ros/console.h"
#include "std_msgs/Float64.h"
#include "std_msgs/Bool.h"
#include <sensor_msgs/Joy.h>


class XboxController
{   
    //################################### Membervariable ###################################//

    // parameters
    bool useSwitch = false;

    // publishers
    ros::Publisher xboxCommandsPublisher_;

    // without switch
    ros::Publisher rightSteeringPublisher_;
    ros::Publisher leftSteeringPublisher_;
    ros::Publisher rightRearVelocityPublisher_;
    ros::Publisher leftRearVelocityPublisher_;
    ros::Publisher rightFrontVelocityPublisher_;
    ros::Publisher leftFrontVelocityPublisher_;

    // with switch
    ros::Publisher steeringPublisher_;
    ros::Publisher velocityPublisher_;
    ros::Publisher selectionPublisher_;

    ros::Subscriber controllerListener_;

    sensor_msgs::Joy Joy_msgs;
    std_msgs::Float64 steering_;
    std_msgs::Float64 velocity_;

    // triggers
    float triggerForward_ = 1;      // 1 means no motion
    float triggerBackward_ = 1;     // 1 means no motion
    bool triggerStart_ = false;
    bool triggerSelect_ = false;

    int gear_ = 1;                  // 10 gears [1;10]


public:
    //################################### Constructor ###################################//
    XboxController(ros::NodeHandle &nh)
    {
        nh.param("use_switch", useSwitch, false);

        if(useSwitch)
        {
            steeringPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/controller_steering", 1);
            velocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/controller_velocity", 1);
            selectionPublisher_ = nh.advertise<std_msgs::Bool>("/racecar/switch_selection", 1);
            ROS_INFO_STREAM("true");
        }
        else
        {
            rightSteeringPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/right_steering_hinge_position_controller/command", 1);
            leftSteeringPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/left_steering_hinge_position_controller/command", 1);
            rightRearVelocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/right_rear_wheel_velocity_controller/command", 1);
            leftRearVelocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/left_rear_wheel_velocity_controller/command", 1);
            rightFrontVelocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/right_front_wheel_velocity_controller/command", 1);
            leftFrontVelocityPublisher_ = nh.advertise<std_msgs::Float64>("/racecar/left_front_wheel_velocity_controller/command", 1);
            ROS_INFO_STREAM("false");
        }

        xboxCommandsPublisher_ = nh.advertise<sensor_msgs::Joy>("/xbox1_commands", 1);
        controllerListener_ = nh.subscribe<sensor_msgs::Joy>("/joy", 1, &XboxController::xboxCommandsCallback, this);

        Joy_msgs.axes.resize(8);
        Joy_msgs.buttons.resize(11);
        velocity_.data = 0.0;
        steering_.data = 0.0;
    }
    //################################### Destructor ###################################//
    ~XboxController()
    {
    }
        
    //################################### Classfunctions ###################################//
    void xboxCommandsCallback(const sensor_msgs::Joy::ConstPtr& msg)
    {
        for(int i = 0; i < 13; i++)
        {
            if(i < 8)
            {
                Joy_msgs.axes[i] = msg->axes[i];
            }

            Joy_msgs.buttons[i] = msg->buttons[i];
        }

        triggerForward_ = (1 - Joy_msgs.axes[5]) * 4;   // right = forward
        triggerBackward_ = (1 - Joy_msgs.axes[2]) * 4;  // left  = backward
        std::cout << "Trigger left:    " << Joy_msgs.axes[2] << "\t\tTrigger right: " << Joy_msgs.axes[5] << std::endl;
        std::cout << "Trigger forward: " << triggerForward_ << "\t\tTrigger backward: " << triggerBackward_ << std::endl;

        triggerStart_ = static_cast<bool>(Joy_msgs.buttons[7]);
        triggerSelect_ = static_cast<bool>(Joy_msgs.buttons[6]);
        std::cout << "Trigger start:   " << triggerStart_<< "\t\tTrigger select: " << triggerSelect_ << std::endl;

        if(gear_ < 10 || gear_ > 1 || gear_ == 10 && Joy_msgs.axes[7] <= 0 || gear_ == 1 && Joy_msgs.axes[7] >= 0)
        {
            gear_ += Joy_msgs.axes[7];  // up = faster; down = slower
        }

        if(triggerSelect_ && useSwitch)
        {
            publishSelection();
        }
        calcCommands();
    }

    void calcCommands()
    {
        float offset = 0.4;

        // Velocity
        if(triggerForward_  > offset && triggerForward_ != 4)
        {
            velocity_.data = triggerForward_ * gear_;
        }
        else if(triggerBackward_ > offset && triggerBackward_ != 4)
        {
            velocity_.data = -triggerBackward_ * gear_;
        }

        // Steering
        steering_.data = Joy_msgs.axes[0] * 0.7;
        std::cout << "Steering:        " << steering_.data << "\t\tVelocity: " << velocity_.data << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        publishCommands();
    }
		

    void publishCommands()
    {
        xboxCommandsPublisher_.publish(Joy_msgs);
        if(useSwitch)
        {
            steeringPublisher_.publish(steering_);
            velocityPublisher_.publish(velocity_);
        }
        else
        {
            rightSteeringPublisher_.publish(steering_);
            leftSteeringPublisher_.publish(steering_);
            rightRearVelocityPublisher_.publish(velocity_);
            leftRearVelocityPublisher_.publish(velocity_);
            rightFrontVelocityPublisher_.publish(velocity_);
            leftFrontVelocityPublisher_.publish(velocity_);
        }
    }
    void publishSelection()
    {
        std_msgs::Bool selected;
        selected.data = true;
        selectionPublisher_.publish(selected);
    }

    bool getStart() { return triggerStart_; }

};



int main(int argc, char **argv)
{
    ros::init(argc, argv, "xbox1");
    ros::NodeHandle nh("~");

    XboxController *xbox1 = nullptr;
    xbox1 = new XboxController(nh);
    
    ros::spin();

    if(xbox1->getStart())
    {
        ros::shutdown();
    }
    
    return 0;
}


/*#######################################################################################################
########################################### Map  XBOX1 ##################################################
#########################################################################################################
#			Axes:										#
#			axes[0] = analogstick_l links = 1, rechts = -1					#
#			axes[1] = analogstick_l up = 1, down = -1					#
#			axes[2] = Trigger_l full -1, released +1					#
#			axes[3] = analogstick_r links = 1, rechts = -1					#
#			axes[4] = analogstick_r up = 1, down = -1					#
#			axes[5] = Trigger_r full -1, released +1					#
#			axes[6] = Steuerkreuz: links = 1, rechts = -1					#
#			axes[7] = Steuerkreuz: up = 1, down = -1					#
#													#
#			Buttons:									#
#			buttons[0] = A								        #
#			buttons[1] = B									#
#			buttons[2] = X                                                                  #
#			buttons[3] = Y									#
#			buttons[4] = LB									#
#			buttons[5] = RB									#
#			buttons[6] = Share								#
#			buttons[7] = Start								#
#			buttons[8] = XBOX								#
#			buttons[9] = L									#
#			buttons[10] = R									#
########################################################################################################*/
