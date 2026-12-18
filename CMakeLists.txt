cmake_minimum_required(VERSION 3.8)
project(se3_global_fusion)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
# av_msgs (LocalizationHealth) is a team-internal interface package. Without it
# the node builds and runs the same, minus /localization/health.
find_package(av_msgs QUIET)
find_package(sbg_driver REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
# Map projection (transverse Mercator / UTM). robot_localization depends on it,
# so a ROS vehicle image already has it.
find_library(GEOGRAPHICLIB_LIBRARY NAMES Geographic REQUIRED)

# manif is vendored header-only under third_party/ so the package builds without
# any system install. manif pulls tl::optional, vendored as a single header.
set(MANIF_INCLUDE
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/manif/include
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/tl_optional)

# Bind live transcripts to the core/publication code and compilation settings.
# Reconfigure automatically when any input changes, even in a dirty worktree.
file(GLOB_RECURSE REPLAY_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/*")
list(APPEND REPLAY_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/fusion_node.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/offline_filter.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${REPLAY_SOURCES})
set(REPLAY_ID_INPUT "${CMAKE_CXX_COMPILER_ID};${CMAKE_CXX_COMPILER_VERSION};${CMAKE_BUILD_TYPE};${CMAKE_CXX_FLAGS};${CMAKE_CXX_FLAGS_RELEASE};${CMAKE_CXX_FLAGS_DEBUG};${CMAKE_CXX_FLAGS_RELWITHDEBINFO}")
foreach(source IN LISTS REPLAY_SOURCES)
  file(SHA256 "${source}" digest)
  string(APPEND REPLAY_ID_INPUT "${digest}")
endforeach()
string(SHA256 REPLAY_BUILD_ID "${REPLAY_ID_INPUT}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/replay_build_id.hpp.tmp"
  "#pragma once\n#define SE3_REPLAY_BUILD_ID \"${REPLAY_BUILD_ID}\"\n")
configure_file("${CMAKE_CURRENT_BINARY_DIR}/replay_build_id.hpp.tmp"
  "${CMAKE_CURRENT_BINARY_DIR}/replay_build_id.hpp" COPYONLY)

add_executable(fusion_node src/fusion_node.cpp)
target_include_directories(fusion_node PRIVATE include ${MANIF_INCLUDE} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(fusion_node Eigen3::Eigen ${GEOGRAPHICLIB_LIBRARY})
ament_target_dependencies(fusion_node rclcpp nav_msgs geometry_msgs std_msgs diagnostic_msgs
  sbg_driver tf2 tf2_ros)
if(av_msgs_FOUND)
  target_compile_definitions(fusion_node PRIVATE SE3_HAVE_AV_MSGS)
  ament_target_dependencies(fusion_node av_msgs)
else()
  message(STATUS "av_msgs not found: building fusion_node without /localization/health")
endif()

# Replays logged pose CSVs through the same filter, so tuning does not require
# another real-time pass over the bag. No ROS dependencies.
add_executable(offline_filter src/offline_filter.cpp)
target_include_directories(offline_filter PRIVATE include ${MANIF_INCLUDE} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(offline_filter Eigen3::Eigen)

# Optional: the three trajectories plus the scans snapped to the fused poses.
# Iridescence is not a package dependency -- it is a desktop viewer and the
# package must still build on a machine without it, so this target disappears
# rather than failing the build.
find_package(iridescence QUIET)
if(iridescence_FOUND)
  add_executable(trajectory_viewer src/trajectory_viewer.cpp)
  target_include_directories(trajectory_viewer PRIVATE include ${MANIF_INCLUDE})
  target_link_libraries(trajectory_viewer Eigen3::Eigen Iridescence::Iridescence)
  install(TARGETS trajectory_viewer DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "iridescence not found: skipping trajectory_viewer")
endif()

install(TARGETS fusion_node offline_filter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_results.py scripts/inspect_bag.py
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_core_trace test/test_core_trace.cpp)
  target_include_directories(test_core_trace PRIVATE include ${MANIF_INCLUDE} ${CMAKE_CURRENT_BINARY_DIR})
  target_link_libraries(test_core_trace Eigen3::Eigen)
  target_compile_options(test_core_trace PRIVATE -UNDEBUG)
  add_test(NAME test_core_trace COMMAND test_core_trace ${CMAKE_CURRENT_BINARY_DIR}/core_trace_test.csv)
  add_executable(test_covariance_reset test/test_covariance_reset.cpp)
  target_include_directories(test_covariance_reset PRIVATE include ${MANIF_INCLUDE})
  target_link_libraries(test_covariance_reset Eigen3::Eigen)
  target_compile_options(test_covariance_reset PRIVATE -UNDEBUG)
  add_test(NAME covariance_reset COMMAND test_covariance_reset)
  add_executable(test_input_health test/test_input_health.cpp)
  target_include_directories(test_input_health PRIVATE include)
  target_compile_options(test_input_health PRIVATE -UNDEBUG)
  add_test(NAME input_health_ins_restart COMMAND test_input_health)
  add_executable(test_se3_filter test/test_se3_filter.cpp)
  target_include_directories(test_se3_filter PRIVATE include ${MANIF_INCLUDE})
  target_link_libraries(test_se3_filter Eigen3::Eigen)
  # The checks are assert()-based, and Release defines NDEBUG, which would
  # silently compile every one of them away and let the binary print OK.
  target_compile_options(test_se3_filter PRIVATE -UNDEBUG)
  add_test(NAME test_se3_filter COMMAND test_se3_filter)
  add_executable(test_robustness test/test_robustness.cpp)
  target_include_directories(test_robustness PRIVATE include ${MANIF_INCLUDE})
  target_link_libraries(test_robustness Eigen3::Eigen)
  target_compile_options(test_robustness PRIVATE -UNDEBUG)
  foreach(defect F01 F03 F02 F04 F05 F06 F07 F08 F09 F10 F11 F12 F13)
    add_test(NAME robustness_${defect} COMMAND test_robustness ${defect})
    set_tests_properties(robustness_${defect} PROPERTIES TIMEOUT 10)
  endforeach()
endif()

ament_package()
