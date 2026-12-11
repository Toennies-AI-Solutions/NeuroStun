cmake_minimum_required(VERSION 3.8)
project(fanuc_lrmate200id_camera_wall_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
