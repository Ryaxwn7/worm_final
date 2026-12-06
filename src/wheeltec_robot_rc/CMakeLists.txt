cmake_minimum_required(VERSION 2.8.3)
project(wheeltec_robot_rc)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs joy std_msgs message_generation)

include_directories(${catkin_INCLUDE_DIRS})

add_message_files(FILES Command.msg)

generate_messages(DEPENDENCIES std_msgs geometry_msgs)

catkin_package(
  INCLUDE_DIRS
  CATKIN_DEPENDS roscpp geometry_msgs std_msgs message_generation
  DEPENDS
)


