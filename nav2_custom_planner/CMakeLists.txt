cmake_minimum_required(VERSION 3.8)
project(nav2_custom_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 1. 包含头文件目录
include_directories(include)
# 解析：把当前项目下的 `include/` 文件夹加入编译器的头文件搜索路径。
# 这样在 .cpp 文件里写 #include "nav2_custom_planner/nav2_custom_planner.hpp" 时才能找到文件。

# 2. 定义库名称
set(library_name ${PROJECT_NAME}_plugin)
# 解析：定义一个 CMake 变量 library_name。
# ${PROJECT_NAME} 是项目名（例如 nav2_custom_planner），拼接后就是 nav2_custom_planner_plugin。
# 使用变量方便后续统一引用，修改时只需改这一处。

# 3. 创建共享库
add_library(${library_name} SHARED  src/nav2_custom_planner.cpp)
# 解析：将 src/nav2_custom_planner.cpp 编译成一个动态链接库（.so）。
# SHARED 关键字表示生成动态库，这是插件系统在运行时动态加载的前提条件。

# 4. 指定库的依赖关系
ament_target_dependencies(${library_name} nav2_core pluginlib)
# 解析：声明这个动态库依赖 nav2_core 和 pluginlib 包。
# 构建系统会自动包含这两个包的 include 路径，并在链接阶段连接它们的库文件。

# 5. 安装库文件到指定目录
install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib             # 静态库 (.a) 安装到 lib 目录
  LIBRARY DESTINATION lib             # 动态库 (.so) 安装到 lib 目录
  RUNTIME DESTINATION lib/${PROJECT_NAME} # 可执行文件安装到 lib/项目名 目录
)
# 解析：将编译生成的二进制文件安装到 ROS 2 环境的 install 目录中，便于系统查找。

# 6. 安装头文件到指定目录
install(DIRECTORY include/
  DESTINATION include/ )
# 解析：把源码中的 include/ 文件夹及其内部头文件复制到 install 目录。
# 这样其他依赖你这个包的工程，才能正确找到并引用你的头文件。

# 7. 导出插件描述文件
pluginlib_export_plugin_description_file(nav2_core custom_planner_plugin.xml)
# 解析：这是插件系统最核心的一句。
# 告诉 pluginlib：去读取 custom_planner_plugin.xml 这个文件，并将它注册到 ROS 2 系统中。
# 参数1 nav2_core：指明基类所在的包名。
# 参数2 custom_planner_plugin.xml：你编写的插件描述文件名。
# 如果没有这句，即使库编译出来了，Nav2 在运行时也会报错“找不到插件”。

ament_package()
