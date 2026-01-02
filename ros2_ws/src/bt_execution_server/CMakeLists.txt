cmake_minimum_required(VERSION 3.8)
project(bt_execution_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# NOT USED here, only to suppress waring:
option(BUILD_NON_PLUGIN "Build the non-plugin version" ON)
option(BUILD_PLUGIN "Build the plugin version" OFF)

set(dependencies
  ament_index_cpp
  rclcpp
  geometry_msgs
  behaviortree_cpp
  behaviortree_ros2
)

# find dependencies
find_package(ament_cmake REQUIRED)
foreach( dep ${dependencies} )
  find_package( ${dep} REQUIRED )
endforeach()

add_executable(bt_execution_server src/bt_execution_server.cpp)
target_include_directories(bt_execution_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(bt_execution_server PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(bt_execution_server ${dependencies})

install(TARGETS bt_execution_server
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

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
