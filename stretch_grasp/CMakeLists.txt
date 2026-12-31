cmake_minimum_required(VERSION 3.8)
project(stretch_grasp)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveToPregrasp.action"
  "srv/DepthMap.srv"
  "srv/PixelToPoint.srv"
  "srv/PointToPixel.srv"
  DEPENDENCIES geometry_msgs action_msgs builtin_interfaces
)

# Not named stretch_grasp: that Python package is the one generated from the interfaces.
ament_python_install_package(stretch_grasp_nodes)

install(PROGRAMS
  stretch_grasp_nodes/rgbd_lookup.py
  stretch_grasp_nodes/pregrasp_server.py
  stretch_grasp_nodes/click_ui.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_clearance test/test_clearance.py)
  ament_add_pytest_test(test_geometry test/test_geometry.py)
  ament_add_pytest_test(test_planner test/test_planner.py)
  ament_add_pytest_test(test_nodes test/test_nodes.py TIMEOUT 300)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
