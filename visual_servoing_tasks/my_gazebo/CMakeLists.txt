cmake_minimum_required(VERSION 3.8)
project(my_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

add_executable(lidar_node src/lidar_node.cc)

target_link_libraries(lidar_node
  ignition-transport11::core
  ignition-msgs8::ignition-msgs8
)

install(TARGETS lidar_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  models
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
