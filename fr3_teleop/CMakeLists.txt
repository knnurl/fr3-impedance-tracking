cmake_minimum_required(VERSION 3.8)
project(fr3_teleop)

# Release unless told otherwise, as in fr3_tracking: an unoptimised build
# missed the 1 kHz FCI deadline there.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type (default Release)" FORCE)
endif()

# Quest 2 teleoperation on top of the impedance controller. The teleop law is
# header-only and tested without a robot; it reuses fr3_tracking's law for the
# checks TRACK already proved (finite poses, norm clamps, and later the
# joint-limit veto and the buzz meter).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(tf2 REQUIRED)
find_package(fr3_tracking REQUIRED)

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_teleop_law test/test_teleop_law.cpp)
  target_include_directories(test_teleop_law PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_features(test_teleop_law PRIVATE cxx_std_17)
  ament_target_dependencies(test_teleop_law tf2 fr3_tracking)
endif()

ament_export_include_directories(include)
ament_export_dependencies(tf2 fr3_tracking)
ament_package()
