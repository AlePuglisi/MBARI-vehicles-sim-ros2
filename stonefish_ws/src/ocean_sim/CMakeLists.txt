cmake_minimum_required(VERSION 3.8)
project(ocean_sim)

find_package(ament_cmake REQUIRED)

# Shared underwater worlds, reusable objects and their assets (no compiled code).
install(DIRECTORY launch scenarios data
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
