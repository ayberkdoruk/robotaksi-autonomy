cmake_minimum_required(VERSION 3.8)
project(surus_karar)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robotaksi_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(mutex_karar STATIC src/mutex_node.cpp)
target_include_directories(mutex_karar PUBLIC src)
ament_target_dependencies(mutex_karar rclcpp std_msgs robotaksi_msgs nav_msgs sensor_msgs)
add_executable(mutex_node src/main.cpp)
target_link_libraries(mutex_node mutex_karar)

install(TARGETS mutex_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kacis_karari test/test_kacis_karari.cpp)
  target_include_directories(test_kacis_karari PRIVATE src)
  ament_add_gtest(test_mutex_node test/test_mutex_node.cpp)
  target_link_libraries(test_mutex_node mutex_karar)
endif()

ament_package()
