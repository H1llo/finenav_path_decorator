cmake_minimum_required(VERSION 3.22)
project(finenav_path_decorator)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(finenav_cmake REQUIRED)
set(dependencies
  rclcpp
  geometry_msgs
  finenav_common
  finenav_core
  finenav_visualizer
  generate_parameter_library
)
foreach(pkg IN LISTS dependencies)
  find_package(${pkg} REQUIRED)
endforeach()

generate_parameter_library(path_decorator_params path_decorator.yaml)
generate_parameter_library(follow_path_builder_params follow_path_builder.yaml)

add_library(finenav_path_decorator SHARED
  src/path_decorator_planner.cpp
  src/follow_path_builder.cpp
)
target_include_directories(finenav_path_decorator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(finenav_path_decorator ${dependencies})
target_link_libraries(finenav_path_decorator
  path_decorator_params
  follow_path_builder_params
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_decorator test/test_path_decorator.cpp)
  target_link_libraries(test_path_decorator finenav_path_decorator)
  ament_target_dependencies(test_path_decorator geometry_msgs)
endif()

install(TARGETS
  finenav_path_decorator
  path_decorator_params
  follow_path_builder_params
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_libraries(finenav_path_decorator)
ament_export_dependencies(${dependencies})
finenav_register_algo_plugin(finenav_path_decorator)
ament_package()
