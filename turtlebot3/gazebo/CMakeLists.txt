cmake_minimum_required(VERSION 3.24)
project(turtlebot3_gazebo LANGUAGES CXX)

find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(turtlebot3_gazebo SHARED transport.cpp)
target_compile_features(turtlebot3_gazebo PRIVATE cxx_std_17)
target_link_libraries(turtlebot3_gazebo PRIVATE gz-transport13::core gz-msgs10::core)
