#pragma once

#define CVUI_IMPLEMENTATION
#include "robot_gui/cvui.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include <future>
#include <geometry_msgs/Twist.h>
#include <memory>
#include <nav_msgs/Odometry.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <std_srvs/Trigger.h>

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

  ros::Publisher twist_pub_;
  geometry_msgs::Twist twist_msg;
  const std::string twist_topic_name = "/cmd_vel";
  const float linear_velocity_step = 0.1;
  const float angular_velocity_step = 0.1;

  // Odometry
  ros::Subscriber odom_sub_;
  std::shared_ptr<nav_msgs::Odometry> odom_msg_;
  const std::string odom_topic_name = "/odom";
  void robotOdomCallback(const nav_msgs::Odometry::ConstPtr &msg);

  // Distance Service
  ros::ServiceClient distance_service_client;
  ros::ServiceClient reset_distance_service_client;
  std_srvs::Trigger srv_req;
  const std::string distance_service_name = "/get_distance";
  const std::string reset_distance_service_name = "/reset_distance";
  std::string last_distance_msg = "0.00";
  double last_distance_scale = 1.1;
  uint last_distance_color = 0xffffff;
  std::future<void> service_future_;

  // Render code
  int renderRobotInfo(cv::Mat &frame, int x, int y, int width);
  void renderTeleoperationButtons(cv::Mat &frame, int x, int y, int width,
                                  int height);
  void renderCurrentVelocities(cv::Mat &frame, int x, int y, int width,
                               int height);
  void renderRobotPosition(cv::Mat &frame, int x, int y, int width, int height);
  void renderDistanceTravelled(cv::Mat &frame, int x, int y, int width,
                               int height);
};