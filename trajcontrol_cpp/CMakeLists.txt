cmake_minimum_required(VERSION 3.8)
project(trajcontrol_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(smart_template_interfaces REQUIRED)
find_package(trajcontrol_cpp_interfaces REQUIRED)

# The controller maths, without ROS
add_library(trajcontrol_core
  src/tip_model.cpp
  src/jacobian_estimator.cpp
  src/step_controller.cpp
  src/insertion_controller.cpp
)
target_include_directories(trajcontrol_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(trajcontrol_core PUBLIC Eigen3::Eigen)
target_compile_features(trajcontrol_core PUBLIC cxx_std_17)

add_executable(trajcontrol_node src/trajcontrol_node.cpp)
target_link_libraries(trajcontrol_node trajcontrol_core)
ament_target_dependencies(trajcontrol_node
  rclcpp rclcpp_action ament_index_cpp geometry_msgs sensor_msgs std_srvs tf2 tf2_ros tf2_eigen
  smart_template_interfaces trajcontrol_cpp_interfaces)

add_executable(needle_tip_node src/needle_tip_node.cpp)
target_link_libraries(needle_tip_node trajcontrol_core)
ament_target_dependencies(needle_tip_node rclcpp geometry_msgs tf2 tf2_ros tf2_eigen)

install(TARGETS trajcontrol_core EXPORT export_trajcontrol_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS trajcontrol_node needle_tip_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_trajcontrol_core
    test/test_tip_model.cpp
    test/test_jacobian_estimator.cpp
    test/test_step_controller.cpp
    test/test_insertion_controller.cpp)
  target_link_libraries(test_trajcontrol_core trajcontrol_core)
  target_compile_definitions(test_trajcontrol_core PRIVATE
    JACOBIAN_INITIAL_CSV="${CMAKE_CURRENT_SOURCE_DIR}/config/jacobian_initial.csv")
endif()

ament_export_targets(export_trajcontrol_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
