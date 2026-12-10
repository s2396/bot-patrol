cmake_minimum_required(VERSION 3.8)
project(fishbot_robot)

find_package(ament_cmake REQUIRED)

# 机器人资产：模型、可视化、出厂地图、机器人专属参数、档案
# 注意：launch 归平台（patrol_bringup），机器人包不提供 launch
install(DIRECTORY
  urdf
  rviz
  map
  params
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
