# Fuzz harnesses for robot_calibration, built against the sanitized install of the package
# (mayhem/build.sh passes CMAKE_PREFIX_PATH). Each harness is linked twice: a libFuzzer binary and a
# run-once `-standalone` reproducer over $STANDALONE_FUZZ_MAIN.
cmake_minimum_required(VERSION 3.14)
project(robot_calibration_fuzz C CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(robot_calibration REQUIRED)
find_package(robot_calibration_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(urdf REQUIRED)
find_package(urdfdom REQUIRED)
find_package(console_bridge REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Ceres REQUIRED)
find_package(kdl_parser REQUIRED)

set(FUZZ_ENGINE "-fsanitize=fuzzer" CACHE STRING "libFuzzer link flag")
set(STANDALONE_MAIN "" CACHE FILEPATH "LLVM StandaloneFuzzTargetMain.c")
set(LSAN_OFF "" CACHE FILEPATH "mayhem/lsan_off.cc: __lsan_is_turned_off() hook")

add_library(standalone_main OBJECT ${STANDALONE_MAIN})
add_library(lsan_off OBJECT ${LSAN_OFF})

foreach(h fuzz_update_urdf fuzz_poses_from_yaml fuzz_optimize)
  foreach(variant fuzzer standalone)
    if(variant STREQUAL "fuzzer")
      set(exe ${h})
    else()
      set(exe ${h}-standalone)
    endif()
    add_executable(${exe} ${h}.cpp $<TARGET_OBJECTS:lsan_off>)
    target_include_directories(${exe} PRIVATE ${robot_calibration_INCLUDE_DIRS} ${orocos_kdl_INCLUDE_DIRS} ${urdfdom_INCLUDE_DIRS})
    target_link_libraries(${exe}
      ${robot_calibration_LIBRARIES}
      ${robot_calibration_msgs_TARGETS}
      ${orocos_kdl_LIBRARIES}
      rclcpp::rclcpp
      urdf::urdf
      ${urdfdom_LIBRARIES}
      console_bridge::console_bridge
      yaml-cpp
      kdl_parser::kdl_parser
      Ceres::ceres)
    if(variant STREQUAL "fuzzer")
      target_link_options(${exe} PRIVATE ${FUZZ_ENGINE})
    else()
      target_sources(${exe} PRIVATE $<TARGET_OBJECTS:standalone_main>)
    endif()
  endforeach()
endforeach()

# Seed generator for fuzz_optimize (serializes upstream's error_block_tests samples); not a fuzz target.
add_executable(gen_optimize_seeds gen_optimize_seeds.cpp $<TARGET_OBJECTS:lsan_off>)
target_link_libraries(gen_optimize_seeds ${robot_calibration_msgs_TARGETS} rclcpp::rclcpp)
