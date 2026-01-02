cmake_minimum_required(VERSION 3.8)
project(get_workpiece_position_client)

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
  behaviortree_ros2
  detection_interfaces
)
# find dependencies
find_package(ament_cmake REQUIRED)
foreach( dep ${dependencies} )
  find_package( ${dep} REQUIRED )
endforeach()

# make plugin version
if(BUILD_PLUGIN)
  # create the plugins
  add_library(get_workpiece_position_client_plugin SHARED src/get_workpiece_position_client.cpp )
  target_compile_definitions(get_workpiece_position_client_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(get_workpiece_position_client_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(get_workpiece_position_client_plugin ${dependencies})


  # install plugin for other packages to load
  install(TARGETS
    get_workpiece_position_client_plugin
    LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
    ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
    RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
  )
endif()

# make non-plugin version
if(BUILD_NON_PLUGIN)
  add_executable(get_workpiece_position_client src/get_workpiece_position_client.cpp)
  target_include_directories(get_workpiece_position_client PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_features(get_workpiece_position_client PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(get_workpiece_position_client ${dependencies})

  install(TARGETS get_workpiece_position_client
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
