cmake_minimum_required(VERSION 3.8)
project(modern_pkg)
find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
add_library(my_ported SHARED
  src/my_ported.cc
)
ament_package()
