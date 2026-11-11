cmake_minimum_required(VERSION 3.8)
project(classic_pkg)
find_package(ament_cmake REQUIRED)
# find_package(gazebo_ros REQUIRED)  <- commented out, must be ignored
find_package(gazebo_ros REQUIRED)
find_package(gazebo REQUIRED)
ament_package()
