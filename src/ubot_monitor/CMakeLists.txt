cmake_minimum_required(VERSION 3.8)
project(ubot_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################ FIND DEPENDENCIES  #################
find_package(ament_cmake_python REQUIRED)   	# python (optional)
find_package(rclpy REQUIRED)                	# python (optional)

# Add other dependencies here
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ubot_interfaces REQUIRED)
find_package(ubot_control REQUIRED)
######################################################

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  DESTINATION share/${PROJECT_NAME})

ament_package()
