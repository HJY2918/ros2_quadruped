cmake_minimum_required(VERSION 3.8)
project(mpc_controllers)


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 一定要启动这两个，否则代码运行速度会非常慢
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# osqp-eigen 已添加到~/.bashrc中了
# set(CMAKE_PREFIX_PATH "/usr/local/osqp-eigen" ${CMAKE_PREFIX_PATH})

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  rclcpp
  quad_msgs
  quad_utils
  grid_map_core
)
# find_package 循环寻找依赖包
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

find_package(qpSWIFT REQUIRED) # Ensure qpSWIFT is found
include_directories(/usr/local/include/qpSWIFT) # Add qpSWIFT include directory, if not found by cmake

find_package(OsqpEigen REQUIRED)


# # ----------------------------
# # qpOASES
# # ----------------------------
# # 手动指定头文件和库路径
# include_directories(/usr/local/include)
# link_directories(/usr/local/lib)

# # 如果你愿意，也可以创建一个 IMPORTED 目标，更干净：
# add_library(qpOASES STATIC IMPORTED)
# set_target_properties(qpOASES PROPERTIES
#   IMPORTED_LOCATION /usr/local/lib/libqpOASES.so
#   INTERFACE_INCLUDE_DIRECTORIES /usr/local/include
# )


add_library(${PROJECT_NAME} SHARED
  src/balance_controller.cpp
  src/balance_controller_qp.cpp
  # src/convexmpc.cpp
  src/RFMPCCtrl.cpp
  src/manifoldMPC.cpp
  src/manifoldMPC_osqp.cpp
  # src/cmpc.cpp
  src/quadProgpp/Array.cc
  src/quadProgpp/QuadProg++.cc
)

# 包含头文件目录
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

# 添加链接库
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_link_libraries(${PROJECT_NAME} PUBLIC 
  qpSWIFT::qpSWIFT-static
  # qpSWIFT::qpSWIFT-shared
  # qpOASES
  OsqpEigen::OsqpEigen
)  # Link to library

# 导出头文件目录（其他包编译时会包含该目录）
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
  qpSWIFT
  OsqpEigen
)

# 安装到库lib
install(
  DIRECTORY include/${PROJECT_NAME} # 你想安装的目录路径,它会将该路径下的所有内容（文件和子目录）递归安装，但不包括该目录本身
  DESTINATION include/${PROJECT_NAME} #安装目标目录，也就是安装完成后文件应该放在 install/你的包名/... 下的哪个路径。
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
)

# 导出 targets（不是只导出库名）
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
