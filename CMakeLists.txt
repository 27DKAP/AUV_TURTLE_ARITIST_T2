cmake_minimum_required(VERSION 3.8)
project(auv_turtle_artist)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_IS_CLANG)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclpy REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/DrawShape.action"
  "srv/GetStats.srv"
  DEPENDENCIES action_msgs std_msgs
)

install(DIRECTORY auv_turtle_artist DESTINATION lib/python3.10/site-packages)

install(PROGRAMS
  auv_turtle_artist/shape_server.py
  auv_turtle_artist/stats_node.py
  auv_turtle_artist/tf_broadcaster.py
  auv_turtle_artist/tf_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_geometry test/test_geometry.py)
endif()

ament_package()