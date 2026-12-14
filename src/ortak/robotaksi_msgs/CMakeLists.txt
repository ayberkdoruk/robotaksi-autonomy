cmake_minimum_required(VERSION 3.8)
project(robotaksi_msgs)

# Ekibin ortak mesaj tanımları. Ayrı paket olmasının sebebi: her sürüş yöntemi ve araç katmanı
# başka hiçbir paketin kodunu çekmeden bu mesajları kullanabilsin.
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EngelDurumu.msg"
  "msg/AcilKalkan.msg"
  "msg/OdometriDurumu.msg"
  "msg/Nesne.msg"
  "msg/NesneDizisi.msg"
  "msg/SinifliNesne.msg"
  "msg/SinifliNesneDizisi.msg"
  "msg/ZeminDurumu.msg"
  "msg/AracKomutu.msg"
  "msg/KameraAlanDurumu.msg"
  "msg/RotaKomutu.msg"
  "msg/Tabela.msg"
  "msg/TabelaDizisi.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
