cmake_minimum_required(VERSION 3.8)
project(slam_kayit)

# Derlenecek kod yok: launch, ayar ve durum betiği kurulur.
find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/kayit_durum.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME kayit_durum
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
