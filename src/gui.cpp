#include "robot_gui/gui.h"
#include "nav_msgs/Odometry.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "ros/node_handle.h"
#include <cstddef>
#include <string>

int getRightAlignedPosX(std::string text, int right_edge, int thickness,
                        double fontScale) {
  int baseline = 0;
  cv::Size textSize = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, fontScale,
                                      thickness, &baseline);
  int adjusted_pos_x = right_edge - textSize.width;
  return adjusted_pos_x;
}

std::string getFormatedFloat(float value) {
  std::stringstream ss;
  ss << std::fixed << std::setprecision(2) << value; // Fixed to 2 decimals
  return ss.str();
}

GuiManager::GuiManager() {
  ros::NodeHandle nh("robot_gui_node");

  // General Info Subscriber
  robot_info_sub_ = nh.subscribe<robotinfo_msgs::RobotInfo10Fields>(
      robot_info_topic, 2, &GuiManager::robotInfoCallback, this);

  // Teleoperation Twist Publisher
  twist_pub_ = nh.advertise<geometry_msgs::Twist>(twist_topic_name, 10);

  // Robot position (odometry) Subscriber
  odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
      odom_topic_name, 2, &GuiManager::robotOdomCallback, this);

  // Distance Travelled Service
  distance_service_client =
      nh.serviceClient<std_srvs::Trigger>(distance_service_name);
  // Reset Distance Service
  reset_distance_service_client =
      nh.serviceClient<std_srvs::Trigger>(reset_distance_service_name);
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

  std::string odom_x, odom_y, odom_z = "0.00";
  if (odom_msg_) {
    odom_x = getFormatedFloat(odom_msg_->pose.pose.position.x);
    odom_y = getFormatedFloat(odom_msg_->pose.pose.position.y);
    odom_z = getFormatedFloat(odom_msg_->pose.pose.position.z);
  }

  pos.y += 15;
  int adjusted_pos_x = getRightAlignedPosX(odom_x, pos.x + w - padding, 1, 0.8);

  cvui::window(frame, pos.x, pos.y, w - padding, h, "X");
  cvui::text(frame, adjusted_pos_x, pos.y + 60, odom_x, 0.8);
  pos.x += w;
  adjusted_pos_x = getRightAlignedPosX(odom_y, pos.x + w - padding, 1, 0.8);

  cvui::window(frame, pos.x, pos.y, w - padding, h, "Y");
  cvui::text(frame, adjusted_pos_x, pos.y + 60, odom_y, 0.8);
  pos.x += w;
  adjusted_pos_x = getRightAlignedPosX(odom_z, pos.x + w - padding, 1, 0.8);

  cvui::window(frame, pos.x, pos.y, w - padding, h, "Z");
  cvui::text(frame, adjusted_pos_x, pos.y + 60, odom_z, 0.8);
}

void GuiManager::renderDistanceTravelled(cv::Mat &frame, int x, int y,
                                         int width, int height) {
  int padding = 5, w = (width - padding) / 3, h = (height - 15 - padding);
  cv::Point pos(x + padding, y + 5);

  cvui::text(frame, pos.x, pos.y, "Distance Travelled");
  pos.y += 15;

  if (cvui::button(frame, pos.x, pos.y, w - padding, h / 2 - padding,
                   "  Call ")) {
    service_future_ = std::async(std::launch::async, [this]() -> void {
      // Send the request and wait for a response
      if (distance_service_client.call(srv_req)) {
        // Print the response message and return true
        ROS_DEBUG("Response message: %s", srv_req.response.message.c_str());
        // set latest service call status
        last_distance_msg = srv_req.response.message;
        last_distance_color = 0xffffff;
        last_distance_scale = 1.1;
      } else {
        last_distance_msg = "Service call failed.";
        last_distance_color = 0xff0000;
        last_distance_scale = 0.6;
      }
    });
  }

  if (cvui::button(frame, pos.x, pos.y + h / 2, w - padding, h / 2,
                   "  Reset ")) {
    service_future_ = std::async(std::launch::async, [this]() -> void {
      if (reset_distance_service_client.call(srv_req)) {
        ROS_DEBUG("Response message: %s", srv_req.response.message.c_str());
      } else {
        last_distance_msg = "Service call failed.";
        last_distance_color = 0xff0000;
        last_distance_scale = 0.6;
      }
    });
    // Display immidiately after the button is pressed, not waiting for the
    // response from the service client in the async thread
    last_distance_msg = "0.00";
    last_distance_color = 0xffffff;
    last_distance_scale = 1.1;
  }

  pos.x += w;
  int adjusted_pos_x = getRightAlignedPosX(last_distance_msg, pos.x + w * 2, 1,
                                           last_distance_scale);

  cvui::window(frame, pos.x, pos.y, w * 2, h, "Distance in meters:");
  cvui::text(frame, adjusted_pos_x, pos.y + 60, last_distance_msg,
             last_distance_scale, last_distance_color);
}

void GuiManager::run() {
  cv::Mat frame = cv::Mat(700, 300, CV_8UC3);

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
    posy += 110;
    renderDistanceTravelled(frame, 0, posy, 300, 110);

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
