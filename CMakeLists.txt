cmake_minimum_required(VERSION 3.8)
project(auto_sound)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(auto_sound_node src/auto_sound_node.cpp)
target_include_directories(auto_sound_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(auto_sound_node
  ament_index_cpp
  rclcpp
  std_msgs
)

add_executable(auto_sound src/auto_sound.cpp)
target_link_libraries(auto_sound auto_sound_node)
ament_target_dependencies(auto_sound rclcpp)

install(TARGETS
  auto_sound_node
  auto_sound
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES include/auto_sound/auto_sound_node.hpp
  DESTINATION include/auto_sound
)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py"
)
install(FILES config/params.yaml
  DESTINATION share/${PROJECT_NAME}/config
)
install(FILES
  sounds/plate_prefix.mp3
  sounds/plate_suffix.mp3
  DESTINATION share/${PROJECT_NAME}/sounds
)
install(DIRECTORY sounds/number
  DESTINATION share/${PROJECT_NAME}/sounds
)

ament_package()
