#include <cv_bridge/cv_bridge.h>
#include <cstdlib>
#include <string>
#include <opencv2/highgui/highgui.hpp>
#include "opencv2/opencv.hpp"
#include "ros/ros.h"
#include "ros/console.h"
#include "line_detection.h"

int main(int argc, char **argv) {

    ros::init(argc, argv, "detection");
    ros::NodeHandle nh;
    LineDetection ld;
    // topic? /camera/zed/rgb/image_rect_color
    ros::Subscriber imageSubscriber = nh.subscribe("/zed/zed_node/right/image_rect_color", 1, &LineDetection::imageCallback, &ld);
    ros::Publisher directionPublisher = nh.advertise<teleoperation::navigation>("/direction", 1);
    teleoperation::navigation msg;

    while (ros::ok()) {
        if (!ld.image_.empty())
        {
            // Perform image processing
            ld.imageFilter_ = ld.gauss(ld.image_);
            msg.direction = ld.colorThreshold(ld.imageFilter_);
            // Publish direction message
            directionPublisher.publish(msg);
        }
        ros::spinOnce();
    }
    // Closing image viewer
    cv::destroyWindow("ZED Camera");
}
