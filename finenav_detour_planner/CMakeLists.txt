cmake_minimum_required(VERSION 3.22)
project(finenav_detour_planner)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(finenav_cmake REQUIRED)
set(dependencies rclcpp geometry_msgs finenav_common finenav_core generate_parameter_library)
foreach(pkg IN LISTS dependencies)
  find_package(${pkg} REQUIRED)
endforeach()

generate_parameter_library(finenav_detour_planner_params detour_planner.yaml)
add_library(finenav_detour_planner SHARED
  src/detour_planner.cpp
  src/search.cpp
)
target_include_directories(finenav_detour_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(finenav_detour_planner ${dependencies})
target_link_libraries(finenav_detour_planner finenav_detour_planner_params)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(detour_test test/detour_test.cpp)
  target_link_libraries(detour_test finenav_detour_planner)
endif()

install(TARGETS finenav_detour_planner finenav_detour_planner_params
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_libraries(finenav_detour_planner)
ament_export_dependencies(${dependencies})
finenav_register_algo_plugin(finenav_detour_planner)
ament_package()
