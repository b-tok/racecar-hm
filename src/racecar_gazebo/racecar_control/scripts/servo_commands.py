#!/usr/bin/env python3
import rospy
from std_msgs.msg import Bool
from std_msgs.msg import Float32
from std_msgs.msg import Float64
from ackermann_msgs.msg import AckermannDriveStamped

flag_move = 0

def set_throttle_steer(data):

    global flag_move
    
    pub_steering = rospy.Publisher('/racecar/joint_position_controller/command', Float64, queue_size=1)
    pub_velocity = rospy.Publisher('/racecar/joint_velocity_controller/command', Float64, queue_size=1)

    pub_steering.publish(data.drive.steering_angle)
    pub_velocity.publish(data.drive.speed*100)

def servo_commands():

    rospy.init_node('servo_commands', anonymous=True)

    rospy.Subscriber("/racecar/ackermann_cmd_mux/output", AckermannDriveStamped, set_throttle_steer)

    # spin() simply keeps python from exiting until this node is stopped
    rospy.spin()

if __name__ == '__main__':
    try:
        servo_commands()
    except rospy.ROSInterruptException:
        pass
