cmake_minimum_required(VERSION 3.8)
project(fr3_teleop)

# Release unless told otherwise, as in fr3_tracking: an unoptimised build
# missed the 1 kHz FCI deadline there.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type (default Release)" FORCE)
endif()

# Quest 2 teleoperation on top of the impedance controller: the XrInput
# message the bridge publishes, the teleop law (header-only, tested without a
# robot) and teleop_node, which streams the controller's equilibrium from it.
# The law reuses fr3_tracking's for the checks TRACK already proved (finite
# poses, norm clamps, the joint-limit veto and the buzz meter).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(fr3_tracking REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/XrInput.msg"
  "msg/TeleopFeedback.msg"
  DEPENDENCIES std_msgs geometry_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# The law, header-only, as a target: message generation exports targets, and
# then ament_target_dependencies uses targets only, so a plain exported
# include directory would be dropped for downstream users.
add_library(teleop_law INTERFACE)
target_include_directories(teleop_law INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(teleop_law INTERFACE cxx_std_17)
ament_target_dependencies(teleop_law INTERFACE tf2 fr3_tracking)
install(TARGETS teleop_law EXPORT export_${PROJECT_NAME})

add_executable(teleop_node src/teleop_node.cpp)
target_include_directories(teleop_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(teleop_node PUBLIC cxx_std_17)
ament_target_dependencies(teleop_node
  rclcpp rclcpp_action geometry_msgs diagnostic_msgs sensor_msgs std_msgs std_srvs
  controller_manager_msgs lifecycle_msgs franka_msgs tf2 tf2_geometry_msgs fr3_tracking)
target_link_libraries(teleop_node "${cpp_typesupport_target}")

install(TARGETS teleop_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)

# The bridge from the WebXR page: its protocol as a Python package, the node
# as `ros2 run fr3_teleop xr_bridge`, the USB helper, and the page itself.
ament_python_install_package(fr3_teleop_bridge)
install(PROGRAMS scripts/xr_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME xr_bridge)
install(PROGRAMS scripts/quest_usb.sh
  DESTINATION lib/${PROJECT_NAME})
# The numbers in a teleop bag (`ros2 run fr3_teleop teleop_metrics BAG`).
install(PROGRAMS scripts/teleop_metrics.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_metrics)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/web)
  install(DIRECTORY web DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  set(ament_cmake_flake8_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../setup.cfg")
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_teleop_law test/test_teleop_law.cpp)
  target_include_directories(test_teleop_law PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_features(test_teleop_law PRIVATE cxx_std_17)
  ament_target_dependencies(test_teleop_law tf2 fr3_tracking)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(bridge_protocol test/test_bridge_protocol.py)
  # teleop_metrics against data whose answer is known, and a whole bag
  # written with rosbag2 and read back through its command line.
  ament_add_pytest_test(teleop_metrics test/test_teleop_metrics.py)

  # The real xr_bridge, fed by a scripted page, into the real teleop_node, on
  # DDS domain 89.
  find_program(PYTHON3 python3 REQUIRED)
  ament_add_test(bridge_smoke
    COMMAND "${PYTHON3}" "${CMAKE_CURRENT_SOURCE_DIR}/test/bridge_smoke.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 180)

  # The page's pure logic, in node (web/page_logic.js).
  find_program(NODE NAMES node nodejs REQUIRED)
  ament_add_test(page_logic
    COMMAND "${NODE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_page_logic.js"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 60)
  # Frames the page builds pass the bridge's parser, and the other way round.
  ament_add_pytest_test(page_contract test/test_page_contract.py)

  # The real page in headless Chromium with a fake headset, through the real
  # xr_bridge, on DDS domain 90. Needs Python Playwright and its Chromium,
  # which are not ROS packages: without them it is left out, loudly.
  execute_process(COMMAND "${PYTHON3}" -c "import playwright.sync_api"
    RESULT_VARIABLE playwright_missing OUTPUT_QUIET ERROR_QUIET)
  if(playwright_missing)
    message(WARNING "page_smoke NOT registered: Python Playwright is missing. "
      "pip install playwright && python3 -m playwright install chromium")
  else()
    ament_add_test(page_smoke
      COMMAND "${PYTHON3}" "${CMAKE_CURRENT_SOURCE_DIR}/test/page_smoke.py"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      TIMEOUT 180)
  endif()

  # The real teleop_node in a fake cell with a fake headset, on DDS domain 86.
  ament_add_test(teleop_smoke
    COMMAND "${PYTHON3}" "${CMAKE_CURRENT_SOURCE_DIR}/test/teleop_smoke.py"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 300)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime tf2 fr3_tracking)
ament_package()
