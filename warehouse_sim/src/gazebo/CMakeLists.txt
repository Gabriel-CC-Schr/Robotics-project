cmake_minimum_required(VERSION 3.8)
project(warehouse_gazebo)
find_package(ament_cmake REQUIRED)

install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
# Our worlds now live in src/other_worlds/worlds (the project world is Clearpath's).
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../other_worlds/worlds DESTINATION share/${PROJECT_NAME})
install(FILES geometry_manifest.json DESTINATION share/${PROJECT_NAME})

# Sourcing install/setup.bash adds our worlds to GZ_SIM_RESOURCE_PATH.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_package()
