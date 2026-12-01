cmake_minimum_required(VERSION 3.8)
project(nav2_custom_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= 1. 寻找依赖包 =================
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)

# 💡 新增：寻找代码中用到的其他依赖包
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 包含头文件目录
include_directories(include)

# 定义库名称
set(library_name ${PROJECT_NAME}_plugin)

# 创建共享库
add_library(${library_name} SHARED src/custom_controller.cpp)

# ================= 2. 声明依赖关系 =================
# 💡 修改：把新增的依赖包都加进来，否则会报错找不到头文件或链接失败
ament_target_dependencies(${library_name} 
  nav2_core 
  pluginlib
  nav2_util
  nav2_costmap_2d
  tf2_ros
  tf2
  geometry_msgs
  nav_msgs
)

# 安装库文件到指定目录
install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件到指定目录
install(DIRECTORY include/
  DESTINATION include/
)

# 导出插件描述文件
pluginlib_export_plugin_description_file(nav2_core nav2_custom_controller.xml)

ament_package()