cmake_minimum_required(VERSION 3.8)
project(local_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  quad_msgs
  quad_utils
  std_msgs
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)
# find_package 循环寻找依赖包
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# 添加可执行文件
add_executable(local_planner src/local_planner.cpp)

# 链接库
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})


# 安装可执行文件
install(TARGETS
  local_planner
  DESTINATION lib/${PROJECT_NAME})

ament_package()
