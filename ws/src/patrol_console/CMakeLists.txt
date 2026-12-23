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

# 前端静态文件与控制台参数（launch 归 patrol_bringup）
install(DIRECTORY
  web
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_profile test/test_profile.py)
  ament_add_pytest_test(test_mapping3d test/test_mapping3d.py)
endif()

if(BUILD_TESTING)
  # 只跑与 Python/CMake 相关的 lint：
  # - 中文 docstring 不适用英文 PEP257 的首行/句号规则
  # - 离线环境无法下载 package_format3.xsd，xmllint 会一直等到超时
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  ament_flake8()
  ament_lint_cmake()
endif()

ament_package()
