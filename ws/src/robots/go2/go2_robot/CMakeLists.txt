cmake_minimum_required(VERSION 3.8)
project(go2_robot)

find_package(ament_cmake REQUIRED)

# 机器人资产：模型（含宇树官方网格）、机器人专属参数、档案
# 注意：launch 归平台（patrol_bringup），机器人包不提供 launch
install(DIRECTORY
  urdf
  meshes
  params
  config
  DESTINATION share/${PROJECT_NAME}
)
install(FILES LICENSE.unitree DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
