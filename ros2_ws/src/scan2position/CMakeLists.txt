cmake_minimum_required(VERSION 3.8)
project(scan2position)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  sensor_msgs
  geometry_msgs
  behaviortree_cpp
  behaviortree_ros2
)

# create the plugins
add_library(scan2position_plugin SHARED src/scan2position.cpp )
target_compile_definitions(scan2position_plugin PRIVATE  BT_PLUGIN_EXPORT )
ament_target_dependencies(scan2position_plugin ${THIS_PACKAGE_INCLUDE_DEPENDS})

add_library(bt_publish_point_node_plugin SHARED src/bt_publish_point_node.cpp )
target_compile_definitions(bt_publish_point_node_plugin PRIVATE  BT_PLUGIN_EXPORT )
ament_target_dependencies(
  bt_publish_point_node_plugin 
  "geometry_msgs"
  "behaviortree_ros2"
)


# create an executable
add_executable(scan2position src/scan2position.cpp src/bt_publish_point_node.cpp)
target_include_directories(scan2position PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(scan2position PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(scan2position ${THIS_PACKAGE_INCLUDE_DEPENDS})

# install plugin for other packages to load
install(TARGETS
  scan2position_plugin
  bt_publish_point_node_plugin
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
)

# install executable
install(TARGETS scan2position
  DESTINATION lib/${PROJECT_NAME})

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

ament_package()
