cmake_minimum_required(VERSION 3.8)
project(rota_surus)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # NDT hızlı olsun
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)

add_executable(lokalizasyon_node src/lokalizasyon_node.cpp)
target_include_directories(lokalizasyon_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(lokalizasyon_node ${PCL_LIBRARIES})
ament_target_dependencies(lokalizasyon_node
  rclcpp sensor_msgs geometry_msgs std_msgs tf2_ros pcl_conversions)

install(TARGETS lokalizasyon_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/kacis_planlayici.py DESTINATION lib/${PROJECT_NAME} RENAME kacis_planlayici)
install(PROGRAMS scripts/rota_takip.py DESTINATION lib/${PROJECT_NAME} RENAME rota_takip)
install(PROGRAMS scripts/harita_hazirla.py DESTINATION lib/${PROJECT_NAME} RENAME harita_hazirla)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(kacis test/test_kacis.py)
  ament_add_pytest_test(dugumler test/test_dugumler.py
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
  ament_add_pytest_test(lokalizasyon_kayit test/test_lokalizasyon_kayit.py
    ENV "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
