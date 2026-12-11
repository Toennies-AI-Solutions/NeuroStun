cmake_minimum_required(VERSION 3.8)
project(fanuc_lrmate200id_camera_wall_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes rviz urdf
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
