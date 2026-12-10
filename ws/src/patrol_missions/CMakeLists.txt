cmake_minimum_required(VERSION 3.8)
project(patrol_missions)

find_package(ament_cmake REQUIRED)

# 巡检控制节点、语音播报服务节点、可视化录点工具
install(PROGRAMS
  scripts/patrol_node.py
  scripts/speech_text_server.py
  scripts/record_points.py
  DESTINATION lib/${PROJECT_NAME}
)

# 导航点配置文件与节点参数
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
