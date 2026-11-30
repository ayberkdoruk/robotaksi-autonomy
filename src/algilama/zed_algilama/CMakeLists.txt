cmake_minimum_required(VERSION 3.8)
project(zed_algilama)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(zed_msgs REQUIRED)        # apt: ros-jazzy-zed-msgs (ZED SDK gerekmez)
find_package(robotaksi_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# zed_alan_node: ZED'in yaya / araç kutularından seçilen alandakiler -> /zed_alan/durum
add_executable(zed_alan_node src/zed_alan_node.cpp)
ament_target_dependencies(zed_alan_node rclcpp sensor_msgs std_msgs zed_msgs robotaksi_msgs)
target_link_libraries(zed_alan_node ${OpenCV_LIBS})
target_include_directories(zed_alan_node PRIVATE ${OpenCV_INCLUDE_DIRS})

install(TARGETS zed_alan_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
