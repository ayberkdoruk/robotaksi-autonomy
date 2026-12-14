cmake_minimum_required(VERSION 3.8)
project(kontrol_paneli)

# Derlenecek kod yok: Python arayüzü kurulur.
#   kontrol_paneli        : Robotaksi Kontrol Merkezi (ros2 run kontrol_paneli kontrol_paneli)
#   kontrol_paneli_baslat : ortamı yükleyip açar, çıktıyı ~/.ros/kontrol_paneli/ altına yazar
# Kod scripts/panel/ paketinde (programın yanına kurulur). Mimari: docs/kontrol_paneli_mimari.md
find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/kontrol_paneli.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME kontrol_paneli
)
install(PROGRAMS scripts/kontrol_paneli_baslat.sh
  DESTINATION lib/${PROJECT_NAME}
  RENAME kontrol_paneli_baslat
)
install(DIRECTORY scripts/panel
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(surus_panel test/test_surus_panel.py
    ENV "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log")
endif()

ament_package()
