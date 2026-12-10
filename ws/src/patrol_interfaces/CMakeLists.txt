cmake_minimum_required(VERSION 3.8)
project(patrol_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 平台对外契约：语音播报等
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SpeechText.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
