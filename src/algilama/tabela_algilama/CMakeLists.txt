cmake_minimum_required(VERSION 3.8)
project(tabela_algilama)

# Python YOLO tabela algılama düğümü, ayarlar ve model kurulur.
find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/tabela_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME tabela_node
)

install(DIRECTORY config models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
