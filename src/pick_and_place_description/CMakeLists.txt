cmake_minimum_required(VERSION 3.8)
project(pick_and_place_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
