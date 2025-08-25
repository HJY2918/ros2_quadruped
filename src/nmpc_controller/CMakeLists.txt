cmake_minimum_required(VERSION 3.8)
project(nmpc_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 一定要启动这两个，否则代码运行速度会非常慢
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  rclcpp
  std_msgs
  quad_msgs
  quad_utils
  grid_map_core
)
# find_package 循环寻找依赖包
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()


add_library(${PROJECT_NAME} SHARED
  src/gen/eval_g_Go2.cpp
  src/gen/eval_jac_g_Go2.cpp
  src/gen/eval_hess_g_Go2.cpp
  src/gen/eval_g_leg_simple.cpp
  src/gen/eval_jac_g_leg_simple.cpp
  src/gen/eval_hess_g_leg_simple.cpp
  src/gen/eval_g_leg_complex.cpp
  src/gen/eval_jac_g_leg_complex.cpp
  src/gen/eval_hess_g_leg_complex.cpp
  src/gen/eval_g_leg_simple_to_complex.cpp
  src/gen/eval_jac_g_leg_simple_to_complex.cpp
  src/gen/eval_hess_g_leg_simple_to_complex.cpp
  src/gen/eval_g_leg_complex_to_simple.cpp
  src/gen/eval_jac_g_leg_complex_to_simple.cpp
  src/gen/eval_hess_g_leg_complex_to_simple.cpp
  src/quad_nlp_utils.cpp
  src/quad_nlp.cpp
  src/nmpc_controller.cpp
)

# 包含头文件目录
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  /usr/local/include/coin-or  # ipopt头文件目录
)
# include_directories(
#   /usr/local/include/coin-or
# )
# link_directories(/usr/local/lib)

target_link_directories(${PROJECT_NAME} PUBLIC
  /usr/local/lib # ipopt库目录
)

# Link libraries
target_link_libraries(${PROJECT_NAME} PUBLIC
  ipopt  # Link to the Ipopt library
)

# 添加链接库
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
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

# 导出
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
