cmake_minimum_required(VERSION 3.22)
project(ros_evaluation C)  # C only so that find_package finds the system libraries ROS exports

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(service_msgs REQUIRED) # needed by std_srvs
find_package(std_srvs REQUIRED)
find_program(CARGO cargo REQUIRED)

# The message crates are not on crates.io: use the Rust sources that ROS packages ship in share/<package>/rust
set(PATCHES)
foreach(MSGS builtin_interfaces std_msgs geometry_msgs service_msgs std_srvs)
    list(APPEND PATCHES --config "patch.crates-io.${MSGS}.path=\"${${MSGS}_DIR}/../rust\"")
endforeach()

set(BINARY ${CMAKE_CURRENT_BINARY_DIR}/release/evaluation)
add_custom_target(evaluation ALL
    COMMAND ${CARGO} build --release --quiet --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml
            --target-dir ${CMAKE_CURRENT_BINARY_DIR} ${PATCHES}
    BYPRODUCTS ${BINARY}
    USES_TERMINAL VERBATIM)
install(PROGRAMS ${BINARY} DESTINATION lib/${PROJECT_NAME})

ament_package()
