cmake_minimum_required(VERSION 3.8)
project(open_manipulator_x_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# set build options toggle with:
# --cmake-args -DBUILD_NON_PLUGIN=ON
option(BUILD_NON_PLUGIN "Build the non-plugin version" OFF)
# --cmake-args -DBUILD_PLUGIN=OFF
option(BUILD_PLUGIN "Build the plugin version" ON)

set(dependencies
  rclcpp
  rclcpp_action
  geometry_msgs
  moveit_ros_planning_interface
  behaviortree_cpp
  behaviortree_ros2
)
# find dependencies
find_package(ament_cmake REQUIRED)
foreach( dep ${dependencies} )
  find_package( ${dep} REQUIRED )
endforeach()

# make plugin version
if(BUILD_PLUGIN)
  # create the plugins
  add_library(open_manipulator_x_control_plugin SHARED src/open_manipulator_x_control.cpp )
  target_compile_definitions(open_manipulator_x_control_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(open_manipulator_x_control_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(open_manipulator_x_control_plugin ${dependencies})

  add_library(bt_subscribe_point_node_plugin SHARED src/bt_subscribe_point_node.cpp )
  target_compile_definitions(bt_subscribe_point_node_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(bt_subscribe_point_node_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(
    bt_subscribe_point_node_plugin 
    "geometry_msgs"
    "behaviortree_ros2"
  )

  add_library(gripper_control_plugin SHARED src/gripper_control.cpp )
  target_compile_definitions(gripper_control_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(gripper_control_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(
    gripper_control_plugin 
    "moveit_ros_planning_interface"
    "behaviortree_cpp"
    "behaviortree_ros2"
  )

  # install plugin for other packages to load
  install(TARGETS
    open_manipulator_x_control_plugin
    bt_subscribe_point_node_plugin
    gripper_control_plugin
    LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
    ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
    RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
  )
endif()

# make non-plugin version
if(BUILD_NON_PLUGIN)
  add_executable(open_manipulator_x_control src/open_manipulator_x_control.cpp src/bt_subscribe_point_node.cpp src/gripper_control.cpp)
  target_include_directories(open_manipulator_x_control PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_features(open_manipulator_x_control PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(open_manipulator_x_control ${dependencies})

  install(TARGETS open_manipulator_x_control
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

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
