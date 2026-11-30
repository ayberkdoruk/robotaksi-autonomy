cmake_minimum_required(VERSION 3.8)
project(robotaksi_baslat)

# Derlenecek kod yok: ekibin ortak ROS ortamı ve ayarları.
#   scripts/ros_ortami.sh            : masaüstü kısayollarıyla açılan betiklerin yüklediği ortam
#   config/fastdds_buyuk_mesaj.xml   : büyük mesajlar (nokta bulutu) için Fast DDS ayarı
#   config/arac_olculeri.yaml        : aracın ölçüleri (LiDAR konumu); algılama geometrisi bundan hesaplanır
#   config/lidar_surucu.yaml         : LiDAR sürücüsünün ayarı + takılış açısı düzeltmesi
#   scripts/lidar_yon_ayari.py       : takılış açısını ölçüp lidar_surucu.yaml'a yazar
#                                      (ros2 run robotaksi_baslat lidar_yon_ayari)
#   robotaksi_baslat/olculer.py      : araç ölçülerinden algılama / sürüş parametreleri (launch'lar
#                                      ve Kontrol Merkezi kullanır: from robotaksi_baslat.olculer import ...)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/lidar_yon_ayari.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME lidar_yon_ayari
)

ament_package()
