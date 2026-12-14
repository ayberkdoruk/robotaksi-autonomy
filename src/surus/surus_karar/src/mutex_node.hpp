#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <robotaksi_msgs/msg/arac_komutu.hpp>
#include <robotaksi_msgs/msg/acil_kalkan.hpp>
#include <robotaksi_msgs/msg/sinifli_nesne_dizisi.hpp>
#include "kacis_karari.hpp"
#include <robotaksi_msgs/msg/engel_durumu.hpp>
#include <robotaksi_msgs/msg/kamera_alan_durumu.hpp>
#include <robotaksi_msgs/msg/nesne_dizisi.hpp>
#include <robotaksi_msgs/msg/rota_komutu.hpp>
#include <robotaksi_msgs/msg/tabela_dizisi.hpp>

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

using surus::Durum;
using robotaksi_msgs::msg::AcilKalkan;
using robotaksi_msgs::msg::SinifliNesneDizisi;
using robotaksi_msgs::msg::AracKomutu;
using robotaksi_msgs::msg::EngelDurumu;
using robotaksi_msgs::msg::KameraAlanDurumu;
using robotaksi_msgs::msg::NesneDizisi;
using robotaksi_msgs::msg::RotaKomutu;
using robotaksi_msgs::msg::TabelaDizisi;

class MutexNode : public rclcpp::Node
{
public:
  explicit MutexNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct SensorDamgaTakip
  {
    rclcpp::Time son{0, 0, RCL_ROS_TIME};
    std::optional<int64_t> en_az_fark_ns;
    bool ros_saati = false;
    bool saat_eslesti = false;
  };
  struct DurduranTabela
  {
    std::string sinif;
    rclcpp::Time son_gorulme;
    std::optional<rclcpp::Time> dur_baslangic;
  };

  bool damgaGecerli(SensorDamgaTakip & takip, const builtin_interfaces::msg::Time & stamp);
  double zamanAsimi() const;
  static const char * ad(Durum d);
  void yonGeldi(const char * kaynak, double x, double y, double z, double w);
  int nesneKarari(std::string & sebep, bool & hareketli_ttc) const;
  void tabelaGeldi(const TabelaDizisi & m);
  void tur();

  rclcpp::Clock saat_;   // tazelik ve süreler: kayıt oynatırken de duvar saati
  rclcpp::Publisher<AracKomutu>::SharedPtr komut_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr durum_pub_;
  rclcpp::Subscription<EngelDurumu>::SharedPtr engel_sub_;
  rclcpp::Subscription<NesneDizisi>::SharedPtr nesne_sub_;
  rclcpp::Subscription<KameraAlanDurumu>::SharedPtr zed_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<RotaKomutu>::SharedPtr rota_sub_;
  bool kacis_ = false;
  SensorDamgaTakip engel_damga_, nesne_damga_, zed_damga_, ayrim_damga_, kalkan_damga_;
  rclcpp::Subscription<AcilKalkan>::SharedPtr kalkan_sub_;
  rclcpp::Subscription<SinifliNesneDizisi>::SharedPtr ayrim_sub_;
  std::optional<rclcpp::Time> kalkan_zamani_, ayrim_zamani_;
  AcilKalkan kalkan_;
  bool kamera_gecerli_ = false, konumsuz_yaya_ = false;
  rclcpp::Subscription<TabelaDizisi>::SharedPtr tabela_sub_;
  rclcpp::Time tabela_damgasi_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> tabela_zamani_, tabela_bos_baslangic_;
  bool tabela_fren_ = false;
  std::map<uint64_t, DurduranTabela> durduran_tabelalar_;
  std::map<uint64_t, rclcpp::Time> tamamlanan_tabelalar_;
  std::string durduran_tabela_sinifi_;
  std::optional<float> izlenen_tabela_;
  rclcpp::TimerBase::SharedPtr timer_;
  RotaKomutu rota_;
  rclcpp::Time rota_zamani_{0, 0, RCL_STEADY_TIME};
  bool rota_alindi_ = false;

  EngelDurumu engel_;
  NesneDizisi nesneler_;
  rclcpp::Time engel_zamani_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time nesne_zamani_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time baslangic_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time son_dur_{0, 0, RCL_STEADY_TIME};
  bool engel_alindi_ = false;
  bool nesne_alindi_ = false;
  KameraAlanDurumu zed_;
  rclcpp::Time zed_zamani_{0, 0, RCL_STEADY_TIME};
  bool zed_alindi_ = false;
  bool onceki_aktif_ = false;
  bool sure_doldu_ = false;
  int son_gecerli_direksiyon_ = 82;
  std::string yon_kaynagi_;
  double yon_ = 0.0;          // son yön (derece)
  double hedef_yon_ = 0.0;    // sürüş başlatıldığındaki yön
  bool yon_alindi_ = false;
  bool hedef_var_ = false;
  rclcpp::Time yon_zamani_{0, 0, RCL_STEADY_TIME};
  Durum onceki_durum_ = Durum::GIDIYOR;
};
