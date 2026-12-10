cmake_minimum_required(VERSION 3.8)
project(ubot_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################ FIND DEPENDENCIES  #################
find_package(ament_cmake_python REQUIRED)   	# python
find_package(rclpy REQUIRED)                	# python

# Add other dependencies here
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ubot_interfaces REQUIRED)
######################################################

# Install Python Module
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/ubot.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
