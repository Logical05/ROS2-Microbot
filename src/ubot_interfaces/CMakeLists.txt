cmake_minimum_required(VERSION 3.8)
project(ubot_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################ FIND DEPENDENCIES  #################
find_package(ament_cmake REQUIRED)

# Add other dependencies here
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
######################################################

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SlotReservation.msg"
  "msg/Monitor.msg"
)

ament_package()
