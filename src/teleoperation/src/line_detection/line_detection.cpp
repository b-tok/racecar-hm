#include "line_detection.h"
#include "ros/ros.h"
#include "sensor_msgs/Image.h"
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>


LineDetection::LineDetection()
{
}

LineDetection::~LineDetection()
{
}

void LineDetection::imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    cv_bridge::CvImageConstPtr cvPtr;
    try
    {
        cvPtr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        image_ = cvPtr->image;
        cv::waitKey(30);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
    }
}

cv::Mat LineDetection::gauss(cv::Mat input)
{
    cv::Mat output;
    // Applying Gaussian Filter
    cv::GaussianBlur(input, output, cv::Size(3, 3), 0.1, 0.1);
    return output;
}

int LineDetection::colorThreshold(cv::Mat input)
{
  // Initializaing variables
  cv::Size s = input.size();
  std::vector<std::vector<cv::Point>> v;
  auto w = s.width;
  auto h = s.height;
  auto c_x = 0.0;

  // Detect all objects within the HSV range
  cv::cvtColor(input, LineDetection::imageHsv_, CV_BGR2HSV);
  LineDetection::lowerYellow_ = {20, 100, 100};
  LineDetection::upperYellow_ = {30, 255, 255};
  cv::inRange(LineDetection::imageHsv_, lowerYellow_, upperYellow_, LineDetection::imageMask_);
  imageMask_(cv::Rect(0, 0, w, 0.6 * h)) = 0;

  // Find contours for better visualization
  cv::findContours(LineDetection::imageMask_, v, CV_RETR_LIST, CV_CHAIN_APPROX_NONE);

  // If contours exist add a bounding
  // Choosing contours with maximum area
  if (v.size() != 0) {
	auto area = 0;
	auto idx = 0;
	auto count = 0;

	while (count < v.size()) {
		if (area < v[count].size()) {
			idx = count;
			area = v[count].size();
		}
		count++;
  	}

	cv::Rect rect = boundingRect(v[idx]);
	cv::Point pt1, pt2, pt3;

	pt1.x = rect.x;
	pt1.y = rect.y;
	pt2.x = rect.x + rect.width;
	pt2.y = rect.y + rect.height;
	pt3.x = pt1.x+5;
	pt3.y = pt1.y-5;

	// Drawing the rectangle using points obtained
	rectangle(input, pt1, pt2, CV_RGB(255, 0, 0), 2);

	// Inserting text box
        cv::putText(input, "Line Detected", pt3, cv::FONT_HERSHEY_COMPLEX, 1, CV_RGB(255, 0, 0));
  }
  // Mask image to limit the future turns affecting the output
  imageMask_(cv::Rect(0.7*w, 0, 0.3*w, h)) = 0;
  imageMask_(cv::Rect(0, 0, 0.3*w, h)) = 0;

  // Perform centroid detection of line
  cv::Moments M = cv::moments(LineDetection::imageMask_);
  if (M.m00 > 0) {
    cv::Point p1(M.m10/M.m00, M.m01/M.m00);
    cv::circle(LineDetection::imageMask_, p1, 5, cv::Scalar(155, 200, 0), -1);
  }
  c_x = M.m10/M.m00;

  // Tolerance to choose directions
  auto tol = 5;
  auto count = cv::countNonZero(imageMask_);

  // Turn left if centroid is to the left of the image center minus tolerance
  // Turn right if centroid is to the right of the image center plus tolerance
  // Go straight if centroid is near image center
  if (c_x < w/2-tol) 
  {
    LineDetection::direction_ = 0;
  } 
  else if (c_x > w/2+tol) 
  {
    LineDetection::direction_ = 2;
  } 
  else 
  {
    LineDetection::direction_ = 1;
  }

  // Search if no line detected
  if (count == 0)
  {
    LineDetection::direction_ = 3;
  }

  // Output images viewed by the turtlebot
  cv::namedWindow("ZED Camera");
  imshow("ZED Camera", input);
  return LineDetection::direction_;
}

