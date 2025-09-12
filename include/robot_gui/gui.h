#pragma once

#define CVUI_IMPLEMENTATION
#include "robot_gui/cvui.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "std_msgs/Float64.h"
#include <memory>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>

class GuiManager {
public:
  GuiManager();
  ~GuiManager();

  void run();

private:
  ros::Subscriber robot_info_sub_;
  const std::string robot_info_topic = "/robot_info";
  std::shared_ptr<robotinfo_msgs::RobotInfo10Fields> info_msg_;
  void robotInfoCallback(const robotinfo_msgs::RobotInfo10FieldsConstPtr &msg);
  const std::string WINDOW_NAME = "Robot GUI";

  void renderRobotInfo(cv::Mat &frame);
};