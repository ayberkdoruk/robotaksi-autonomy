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

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(tabela_onayi test/test_tabela_onayi.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
endif()

ament_package()
