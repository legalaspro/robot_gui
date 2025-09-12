#include "robot_gui/gui.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "ros/node_handle.h"
#include <cstddef>
#include <string>

GuiManager::GuiManager() {
  ros::NodeHandle nh("robot_gui_node");

  robot_info_sub_ = nh.subscribe<robotinfo_msgs::RobotInfo10Fields>(
      robot_info_topic, 2, &GuiManager::robotInfoCallback, this);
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

void GuiManager::renderRobotInfo(cv::Mat &frame) {

  int single_h = 20;
  int empty_h = 25;

  //! info_msg_  is same as info_msg_ == nullptr
  if (!info_msg_ || info_msg_->data_field_01.empty()) {
    cvui::window(frame, 20, 20, 260, empty_h, "Info:");
    return;
  }

  const std::string *fields[10] = {
      &info_msg_->data_field_01, &info_msg_->data_field_02,
      &info_msg_->data_field_03, &info_msg_->data_field_04,
      &info_msg_->data_field_05, &info_msg_->data_field_06,
      &info_msg_->data_field_07, &info_msg_->data_field_08,
      &info_msg_->data_field_09, &info_msg_->data_field_10};

  int total_rows = 0;
  for (int i = 0; i < 10; i++) {
    if (fields[i]->empty()) {
      break;
    }
    total_rows++;
  }

  cvui::window(frame, 20, 20, 260, empty_h + total_rows * single_h, "Info:");

  for (int i = 0; i < total_rows; i++) {
    cvui::text(frame, 25, empty_h + (i + 1) * single_h, *fields[i], 0.4);
  }
}

void GuiManager::run() {
  cv::Mat frame = cv::Mat(600, 300, CV_8UC3);

  // Init a OpenCV window and tell cvui to use it.
  cvui::init(WINDOW_NAME);

  while (ros::ok()) {
    // Fill the frame with a nice color
    frame = cv::Scalar(49, 52, 49);

    renderRobotInfo(frame);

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
