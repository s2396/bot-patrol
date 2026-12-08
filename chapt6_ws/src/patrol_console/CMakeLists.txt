cmake_minimum_required(VERSION 3.8)
project(patrol_console)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python 模块（网关、路线存储、HTTP API、前端资源）
ament_python_install_package(${PROJECT_NAME})

# 入口脚本
install(PROGRAMS
  scripts/console_server.py
  DESTINATION lib/${PROJECT_NAME}
)

# 前端静态文件、参数与 launch
install(DIRECTORY
  web
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
