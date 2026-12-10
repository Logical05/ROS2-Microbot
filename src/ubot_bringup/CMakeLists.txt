cmake_minimum_required(VERSION 3.8)
project(ubot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################ FIND DEPENDENCIES  #################
find_package(ament_cmake_python REQUIRED)   	# python (optional)
# ######################################################

################ INSTALL LAUNCH, ETC #################
install(DIRECTORY
  # add directories here
  launch
  config
  DESTINATION share/${PROJECT_NAME})

ament_package()
