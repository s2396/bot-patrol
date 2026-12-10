cmake_minimum_required(VERSION 3.8)
project(patrol_bringup)

find_package(ament_cmake REQUIRED)

# 平台唯一的启动编排：launch + 场地(world) + 平台级参数
install(DIRECTORY
  launch
  config
  world
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
