#include "robot_gui/gui.h"
#include "nav_msgs/Odometry.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "ros/node_handle.h"
#include <cstddef>
#include <string>

GuiManager::GuiManager() {
  ros::NodeHandle nh("robot_gui_node");

  robot_info_sub_ = nh.subscribe<robotinfo_msgs::RobotInfo10Fields>(
      robot_info_topic, 2, &GuiManager::robotInfoCallback, this);

  twist_pub_ = nh.advertise<geometry_msgs::Twist>(twist_topic_name, 10);

  odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
      odom_topic_name, 2, &GuiManager::robotOdomCallback, this);
}

GuiManager::~GuiManager() {
  //   delete info_msg;
  ROS_INFO("GUI Manager Destructor");
}

void GuiManager::robotInfoCallback(
    const robotinfo_msgs::RobotInfo10FieldsConstPtr &msg) {
  info_msg_ = std::make_shared<robotinfo_msgs::RobotInfo10Fields>(*msg);
  ROS_DEBUG("Info Msg Received: %s", msg->data_field_01.c_str());
}

void GuiManager::robotOdomCallback(const nav_msgs::Odometry::ConstPtr &msg) {
  odom_msg_ = std::make_shared<nav_msgs::Odometry>(*msg);
  ROS_DEBUG("Position x,y,z: [%0.2f, %0.2f, %0.2f]", msg->pose.pose.position.x,
            msg->pose.pose.position.y, msg->pose.pose.position.z);
}

int GuiManager::renderRobotInfo(cv::Mat &frame, int x, int y, int width) {
  int padding = 10;
  int w = width - 2 * padding;
  int single_h = 20;
  int empty_h = 21;

  cv::Point pos(x + padding, y + padding);

  //! info_msg_  is same as info_msg_ == nullptr
  if (!info_msg_ || info_msg_->data_field_01.empty()) {
    cvui::window(frame, pos.x, pos.y, w, empty_h, "Info:");
    return pos.y + empty_h;
  }

  const std::string *fields[10] = {
      &info_msg_->data_field_01, &info_msg_->data_field_02,
      &info_msg_->data_field_03, &info_msg_->data_field_04,
      &info_msg_->data_field_05, &info_msg_->data_field_06,
      &info_msg_->data_field_07, &info_msg_->data_field_08,
      &info_msg_->data_field_09, &info_msg_->data_field_10};

  int total_rows = 0;
  for (int i = 0; i < 10; i++) {
    if (!fields[i]->empty()) {
      total_rows++;
    }
  }

  cvui::window(frame, pos.x, pos.y, w, empty_h + total_rows * single_h,
               "Info:");

  pos.y += 5;
  for (int i = 0; i < 10; i++) {
    if (!fields[i]->empty()) {
      pos.y += single_h;
      cvui::text(frame, pos.x + 5, pos.y, *fields[i], 0.4);
    }
  }

  return pos.y + single_h;
}

void GuiManager::renderTeleoperationButtons(cv::Mat &frame, int x, int y,
                                            int width, int height) {
  int padding = 5;
  int w = (width - padding) / 3, h = (height - padding) / 3;

  cv::Point pos(x + padding, y + padding);

  if (cvui::button(frame, pos.x + w, pos.y, w - padding, h - padding,
                   " Forward ")) {
    twist_msg.linear.x = twist_msg.linear.x + linear_velocity_step;
  }
  pos.y += h;

  if (cvui::button(frame, pos.x, pos.y, w - padding, h - padding,
                   "   Left  ")) {
    twist_msg.angular.z = twist_msg.angular.z + angular_velocity_step;
  }

  if (cvui::button(frame, pos.x + w, pos.y, w - padding, h - padding,
                   "   Stop  ")) {
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = 0.0;
  }

  if (cvui::button(frame, pos.x + w * 2, pos.y, w - padding, h - padding,
                   "   Right  ")) {
    twist_msg.angular.z = twist_msg.angular.z - angular_velocity_step;
  }
  pos.y += h;

  if (cvui::button(frame, pos.x + w, pos.y, w - padding, h - padding,
                   "   Backward  ")) {
    twist_msg.linear.x = twist_msg.linear.x - linear_velocity_step;
  }

  twist_pub_.publish(twist_msg);
}

void GuiManager::renderCurrentVelocities(cv::Mat &frame, int x, int y,
                                         int width, int height) {
  int padding = 5;
  int w = (width - padding) / 2, h = height - padding;

  cv::Point pos(x + padding, y + padding);

  cvui::window(frame, pos.x, pos.y, w - padding, h - padding,
               "Linear velocity:");
  // Show the current velocity inside the window
  cvui::printf(frame, pos.x + w / 3, pos.y + 25, 0.4, 0xff0000, "%.02f m/sec",
               twist_msg.linear.x);
  pos.x += w;

  cvui::window(frame, pos.x, pos.y, w - padding, h - padding,
               "Angular velocity:");
  // Show the current velocity inside the window
  cvui::printf(frame, pos.x + w / 3, pos.y + 25, 0.4, 0xff0000, "%.02f rad/sec",
               twist_msg.angular.z);
}

void GuiManager::renderRobotPosition(cv::Mat &frame, int x, int y, int width,
                                     int height) {
  int padding = 5, w = (width - padding) / 3, h = height - 15 - padding;
  cv::Point pos(x + padding, y + 5);

  cvui::text(frame, pos.x, pos.y,
             "Estimated robot position based off odometry");

  float odom_x, odom_y, odom_z = 0.0;
  if (odom_msg_) {
    odom_x = odom_msg_->pose.pose.position.x;
    odom_y = odom_msg_->pose.pose.position.y;
    odom_z = odom_msg_->pose.pose.position.z;
  }

  pos.y += 15;

  cvui::window(frame, pos.x, pos.y, w - padding, h, "X");
  cvui::printf(frame, odom_x < 0 ? pos.x + 15 : pos.x + 25, pos.y + 60, 0.8,
               0xffffff, "%0.2f", odom_x);
  pos.x += w;

  cvui::window(frame, pos.x, pos.y, w - padding, h, "Y");
  cvui::printf(frame, odom_y < 0 ? pos.x + 15 : pos.x + 25, pos.y + 60, 0.8,
               0xffffff, "%0.2f", odom_y);
  pos.x += w;

  cvui::window(frame, pos.x, pos.y, w - padding, h, "Z");
  cvui::printf(frame, odom_z < 0 ? pos.x + 15 : pos.x + 25, pos.y + 60, 0.8,
               0xffffff, "%0.2f", odom_z);
}

void GuiManager::run() {
  cv::Mat frame = cv::Mat(600, 300, CV_8UC3);

  // Init a OpenCV window and tell cvui to use it.
  cvui::init(WINDOW_NAME);

  while (ros::ok()) {
    // Fill the frame with a nice color
    frame = cv::Scalar(49, 52, 49);

    int posy = renderRobotInfo(frame, 0, 0, 300);
    renderTeleoperationButtons(frame, 0, posy, 300, 150);
    posy += 150;
    renderCurrentVelocities(frame, 0, posy, 300, 50);
    posy += 50;
    renderRobotPosition(frame, 0, posy, 300, 110);
    // TODO: Add distance travelled sevice - may be even use the
    // std::future, check it if will work :) May be make popup with error or
    // something, don't lknow will see.

    // Update cvui internal stuff
    cvui::update();

    // Show everything on the screen
    cv::imshow(WINDOW_NAME, frame);

    // Check if ESC key was pressed
    if (cv::waitKey(20) == 27) {
      break;
    }
    // Spin as a single-threaded node
    ros::spinOnce();
  }
}
