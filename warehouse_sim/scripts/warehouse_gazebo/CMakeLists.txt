cmake_minimum_required(VERSION 3.8)
project(warehouse_gazebo)
find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds scripts DESTINATION share/${PROJECT_NAME})
install(FILES geometry_manifest.json DESTINATION share/${PROJECT_NAME})

# Sourcing install/setup.bash adds our worlds to GZ_SIM_RESOURCE_PATH.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_package()
