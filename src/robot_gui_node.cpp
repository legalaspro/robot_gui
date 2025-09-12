#include "robot_gui/gui.h"
#include <ros/ros.h>

int main(int argc, char **argv) {
  ros::init(argc, argv, "robot_gui");
  GuiManager gui_manager;
  gui_manager.run();
  return 0;
}