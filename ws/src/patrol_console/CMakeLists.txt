cmake_minimum_required(VERSION 3.8)
project(patrol_console)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration kdtree)

# C++ LIO/GICP 节点（3D LiDAR + 6DoF IMU）
add_executable(lidar3d_lio_node src/lidar3d_lio_node.cpp)
target_include_directories(lidar3d_lio_node PRIVATE
  ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(lidar3d_lio_node
  rclcpp::rclcpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  nav_msgs::nav_msgs__rosidl_typesupport_cpp tf2_ros::tf2_ros
  ${PCL_LIBRARIES} pthread)
ament_target_dependencies(lidar3d_lio_node
  rclcpp sensor_msgs nav_msgs tf2_ros pcl_conversions)
install(TARGETS lidar3d_lio_node
  DESTINATION lib/${PROJECT_NAME})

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
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_profile test/test_profile.py)
  ament_add_pytest_test(test_mapping3d test/test_mapping3d.py)
  ament_add_pytest_test(test_mapping_explore test/test_mapping_explore.py)
  ament_add_pytest_test(test_map_quality test/test_map_quality.py)
  ament_add_pytest_test(test_pointcloud_mesh test/test_pointcloud_mesh.py)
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
