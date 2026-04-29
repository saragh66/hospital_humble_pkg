cmake_minimum_required(VERSION 3.8)
project(pharmabot_system)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install directories
install(
  DIRECTORY
    worlds
    maps
    config
    launch
    urdf
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
