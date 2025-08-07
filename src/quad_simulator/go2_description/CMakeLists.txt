cmake_minimum_required(VERSION 3.8)
project(go2_description)

# 一定要启动这两个，否则代码运行速度会非常慢
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)

install(
		DIRECTORY meshes xacro launch config urdf rviz
		DESTINATION share/${PROJECT_NAME}/
)

ament_package()