#ifndef LINE_DETECTION_H
#define LINE_DETECTION_H

#include "ros/ros.h"
#include "sensor_msgs/Image.h"
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>
#include <teleoperation/navigation.h>


class LineDetection
{
private:
    cv::Scalar lowerYellow_;
    cv::Scalar upperYellow_;
    cv::Mat imageHsv_;
    cv::Mat imageMask_;

    sensor_msgs::Image imageMsgs_;

public:
    cv::Mat image_;         /// Input image in opencv matrix format
    cv::Mat imageFilter_;   /// Filtered image in opencv matrix format
    int direction_;         /// Direction message to be published

    LineDetection();
    ~LineDetection();

    cv::Mat gauss(cv::Mat input);
    int colorThreshold(cv::Mat input);

    // Callbacks
    void imageCallback(const sensor_msgs::ImageConstPtr& msg);
};


#endif // LINE_DETECTION_H
