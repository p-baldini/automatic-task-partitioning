cmake_minimum_required(VERSION 3.22)
project(ros_utils NONE)

find_package(ament_cmake REQUIRED)

# Library crate, nothing to build: ship its sources as ROS message crates do, in share/<package>/rust
install(FILES Cargo.toml DESTINATION share/${PROJECT_NAME}/rust)
install(DIRECTORY src DESTINATION share/${PROJECT_NAME}/rust)

ament_package()
