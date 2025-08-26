
cmake_minimum_required(VERSION 3.8)
project(local_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 一定要启动这两个，否则代码运行速度会非常慢
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 1、find dependencies 
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  quad_msgs
  quad_utils
  std_msgs
  rclcpp
  nmpc_controller
  mpc_controllers
  rclcpp_lifecycle
  realtime_tools
  grid_map_core
  grid_map_msgs
)
# find_package 循环寻找ROS2依赖包
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# find_package(qpSWIFT REQUIRED) # Ensure qpSWIFT is found
# find_package(OsqpEigen REQUIRED)
# include_directories(/usr/local/include/qpSWIFT) # Add qpSWIFT include directory, if not found by cmake

# # 2、配置头文件路径，核心配置，同时覆盖源码和构建生成的头文件
# include_directories(
#   include
#   ${CMAKE_CURRENT_BINARY_DIR}/include # 为未来可能生成的接口预留
#   /usr/local/include/coin-or  # 添加IPOPT文件路径
# )
# link_directories(/usr/local/lib) # 链接IPOPT库

# 3、创建库
add_library(${PROJECT_NAME} SHARED
  src/local_footstep_planner.cpp
  src/local_planner.cpp
)


# 4、PUBLIC传递依赖关系
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)


# 5、添加链接库，绑定ROS2依赖
ament_target_dependencies(${PROJECT_NAME} PUBLIC 
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# # # 添加链接库
# target_link_libraries(${PROJECT_NAME} PUBLIC
#   # qpSWIFT::qpSWIFT-shared
#   qpSWIFT::qpSWIFT-static
#   OsqpEigen::OsqpEigen
# )  # Link to library

# 6、创建node的可执行文件
add_executable(local_planner_node 
  src/local_planner_node.cpp
)
ament_target_dependencies(local_planner_node PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS} # ROS2依赖
)
target_link_libraries(local_planner_node PRIVATE
  ${PROJECT_NAME} # 链接库，自动获取头文件路径
)

# 7、安装配置
# 安装头文件
install(
  DIRECTORY include/${PROJECT_NAME} # 你想安装的目录路径,它会将该路径下的所有内容（文件和子目录）递归安装，但不包括该目录本身
  DESTINATION include/${PROJECT_NAME} #安装目标目录，也就是安装完成后文件应该放在 install/你的包名/... 下的哪个路径。
)

install(
  TARGETS ${PROJECT_NAME} local_planner_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 安装launch和config文件夹
install(
  DIRECTORY 
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# 8、到处ament配置
# 确保头文件可被发现
ament_export_include_directories(
  include/${PROJECT_NAME} # 你想导出的头文件目录
)
# 导出库目标（确保其他包能找到你的库）
ament_export_libraries(
  ${PROJECT_NAME} # 你想导出的库目标
)
# 导出包的依赖关系
ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS} # 你想导出的依赖包
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()


