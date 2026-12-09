cmake_minimum_required(VERSION 3.5)
project(vesc)
find_package(ament_cmake_auto REQUIRED)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../LICENSE" DESTINATION share/${PROJECT_NAME})

ament_auto_package()
