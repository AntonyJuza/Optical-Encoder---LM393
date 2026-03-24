cmake_minimum_required(VERSION 3.8)
project(optical_encoder_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Need pigpio for GPIO interrupts
find_library(PIGPIO_LIBRARIES pigpio)
find_library(PIGPIO_IF2_LIBRARIES pigpiod_if2)

add_executable(optical_encoder_node src/optical_encoder_node.cpp)
target_include_directories(optical_encoder_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(optical_encoder_node PUBLIC c_std_99 cxx_std_17)  # Require C++17

ament_target_dependencies(
  optical_encoder_node
  "rclcpp"
  "sensor_msgs"
  "std_msgs"
  "geometry_msgs"
)

# Link hardware libraries
if(PIGPIO_IF2_LIBRARIES)
  target_link_libraries(optical_encoder_node ${PIGPIO_IF2_LIBRARIES})
else()
  # fallback
  target_link_libraries(optical_encoder_node pigpiod_if2)
endif()

# Install rule for the executable
install(TARGETS
  optical_encoder_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch and config directories
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
