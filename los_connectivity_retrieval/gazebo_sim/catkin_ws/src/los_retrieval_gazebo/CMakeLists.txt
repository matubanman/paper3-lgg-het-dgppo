cmake_minimum_required(VERSION 3.0.2)
project(los_retrieval_gazebo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  gazebo_msgs
)

catkin_package()
