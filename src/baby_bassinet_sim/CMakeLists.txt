cmake_minimum_required(VERSION 3.8)
project(baby_bassinet_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY assets launch rviz worlds DESTINATION share/${PROJECT_NAME})

ament_package()
