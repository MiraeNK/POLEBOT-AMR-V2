cmake_minimum_required(VERSION 3.8)
project(polebot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  description
  meshes
  rviz
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
