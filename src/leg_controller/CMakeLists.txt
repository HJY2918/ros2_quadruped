cmake_minimum_required(VERSION 3.8)
project(leg_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 一定要启动这两个，否则代码运行速度会非常慢
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# add_compile_options(-O3 -march=native -DNDEBUG)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  generate_parameter_library
  quad_msgs
  quad_utils
  std_msgs
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  # kdl_parser
  std_srvs
)
# find_package 循环寻找依赖包
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
# include_directories(${xacro_INCLUDE_DIRS})


# set(quad_utils_INCLUDE_DIRS "/home/hjy/quadruped_ws/install/quad_utils/include/quad_utils/")
# # 输出 quad_utils_INCLUDE_DIRS 路径
# message(WARNING "quad_utils_INCLUDE_DIRS = ${quad_utils_INCLUDE_DIRS}")

# Add LegController library related compile commands
generate_parameter_library(LegController_parameters
  src/LegController.yaml
)

add_library(${PROJECT_NAME} SHARED
  src/LegController.cpp
  src/estimators/Go2BasicKF.cpp
  src/estimators/filter_estimator.cpp
  src/estimators/LowPassFilter.cpp
  src/legcontrollers/legcontroller_base.cpp
  src/legcontrollers/inverse_dynamics_controller.cpp
  src/legcontrollers/grf_pd_controller.cpp
)


target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>" # BUILD_INTERFACE:指定编译时包含的头文件目录
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"     # INSTALL_INTERFACE:指定安装时包含的头文件目录
)

target_link_libraries(${PROJECT_NAME} PUBLIC 
LegController_parameters
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_compile_definitions(${PROJECT_NAME} PRIVATE "LEGCONTROLLER_BUILDING_DLL")

pluginlib_export_plugin_description_file(controller_interface leg_controller.xml)

install(
  DIRECTORY include/
  DESTINATION include/LegController
)
install(
  TARGETS 
    ${PROJECT_NAME}
    LegController_parameters
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)

install(
        DIRECTORY launch
        DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)


ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
