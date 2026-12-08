cmake_minimum_required(VERSION 3.8)
project(fishbot_patrol)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 语音播报服务接口：/speech_text
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SpeechText.srv"
)

# 巡检控制节点、语音播报服务节点、可视化录点工具
install(PROGRAMS
  scripts/patrol_node.py
  scripts/speech_text_server.py
  scripts/record_points.py
  DESTINATION lib/${PROJECT_NAME}
)

# 导航点配置文件、节点参数与 launch 文件
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
