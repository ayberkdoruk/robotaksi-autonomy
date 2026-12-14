// mutex_node: rotalı ve rotasız sürüş için nihai otonom komut ve karar nedeni.
//
// Girdi : /engel/durum  (robotaksi_msgs/EngelDurumu, engel_node)  -> yelpazede DUR / DİKKAT
//         /nesne/liste  (robotaksi_msgs/NesneDizisi, nesne_node)  -> yol koridorundaki nesneler
//         /tabela/liste (robotaksi_msgs/TabelaDizisi) -> yakın tabelada dur, boş kareleri bekle
//         /zed_alan/durum (robotaksi_msgs/KameraAlanDurumu, zed_algilama/zed_alan_node)
//                                                                 -> ZED alanında yaya (zed_kullan)
// Çıktı : /arac/komut   (robotaksi_msgs/AracKomutu, 20 Hz)        -> arac_haberlesme/serial_comm_node
//         /mutex_node/durum (std_msgs/String)                    -> şu anki karar + sebep
//
// Kaçışta ortak veri kontrollerinden sonra kacis_karari.hpp uygulanır.
// Kaçış kapalıyken karar sırası (ilk tutan kazanır), her 50 ms'de bir:
//   1) surus_aktif = false            -> BEKLIYOR    (fren)
//   2) azami_surus_suresi doldu       -> SURE_DOLDU  (fren, yeniden aktif edilene kadar)
//   3) algılama verisi bayat / yok    -> VERI_YOK    (fren)  LiDAR, ZED ya da düğüm düşerse araç durur
//      ya da LiDAR kör (/engel/durum kor: alanda zemin görülmüyor, önü kapalı / LiDAR oynamış)
//      Rota takibi durma istiyorsa -> ROTA_DUR (fren)
//   4) engel DUR ya da koridorda yakın / çarpışmak üzere nesne -> DUR (fren)
//   5) ZED koridorunda yaya var             -> ZED_DUR     (fren)
//      Onaylı tabela yakın                 -> TABELA_DUR  (sınıf ve takip kimliğine göre fren)
//   6) son DUR / VERI_YOK'tan beri kalkis_bekleme geçmedi -> KALKIS_BEKLE (fren)
//   7) engel DİKKAT ya da koridorda nesne -> DIKKAT (dikkatte_gaz_kes ise gaz kesilir, fren yok)
//   8) yol boş                        -> GIDIYOR     (gaz)
//
// Direksiyon: yon_tutma = "kapali" ise hep duz_direksiyon. "lidar" ya da "imu" ise sürüş
// başlatıldığı andaki yön hedef alınır; araç saparsa direksiyon ters yöne düzeltilir:
//   direksiyon = duz_direksiyon - yon_kazanc * (hedef_yon - yon)   [derece, sola dönüş +]
//   (25 = tam sol, 165 = tam sağ: sola düzeltmek için değer küçülür)
// Yön verisi veri_zaman_asimi'ndan uzun süre gelmezse VERI_YOK (fren).
// yon_tutma = "rota": direksiyon rota takipçisinden (/rota/komut, rota_surus/rota_takip) gelir:
//   direksiyon = duz_direksiyon - rota_birim_derece * direksiyon_derece   (sola +)
//   Takipçi "dur" derse (rota bitti, konum kayıp, rotadan sapıldı) -> ROTA_DUR (fren).
//   Komut veri_zaman_asimi'ndan uzun süre gelmezse VERI_YOK (fren). Engel kuralları aynen geçerli.
//
// Araç önce surus_aktif=false (fren) ile açılır. Başlatmak:
//   ros2 param set /mutex_node surus_aktif true
// Durdurmak:
//   ros2 param set /mutex_node surus_aktif false

#include "mutex_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

MutexNode::MutexNode(const rclcpp::NodeOptions & options)
: Node("mutex_node", options), saat_(RCL_STEADY_TIME)
{
  declare_parameter<bool>("surus_aktif", false);
  declare_parameter<bool>("engel_kullan", true);
  declare_parameter<bool>("nesne_kullan", true);
  declare_parameter<bool>("zed_kullan", false);
  rcl_interfaces::msg::ParameterDescriptor secim;
  secim.read_only = true;
  kacis_ = declare_parameter<bool>("kacis_aktif", false, secim);
  // Kalkan ve planlayıcı bu üç ayarı da açılışta okur.
  rcl_interfaces::msg::ParameterDescriptor ortak;
  ortak.read_only = kacis_;
  declare_parameter<int64_t>("duz_direksiyon", 82, ortak);
  const bool tabela_kullan = declare_parameter<bool>("tabela_kullan", false, secim);
  rcl_interfaces::msg::ParameterDescriptor esik;
  auto & aralik = esik.floating_point_range.emplace_back();
  aralik.from_value = 0.1;
  aralik.to_value = 35.0;
  declare_parameter<double>("tabela_izleme_mesafesi", 35.0, esik);
  declare_parameter<double>("tabela_dur_mesafesi", 3.0, esik);
  declare_parameter<double>("tabela_kalkis_bekleme", 2.0, esik);
  declare_parameter<double>("tabela_dur_suresi", 3.0, esik);
  declare_parameter<std::vector<std::string>>(
    "tabela_dur_siniflari", {"dur", "yayagecidi", "kirmizi_isik", "tasitgiremez"});
  declare_parameter<std::vector<std::string>>(
    "tabela_gecilebilir_siniflar", {"dur", "yayagecidi"});
  declare_parameter<double>("veri_zaman_asimi", 0.5);
  declare_parameter<double>("nesne_dur_mesafesi", 3.0);
  declare_parameter<double>("nesne_dikkat_mesafesi", 6.0);
  declare_parameter<double>("carpisma_suresi_dur", 2.5, ortak);
  declare_parameter<bool>("dikkatte_gaz_kes", false);
  declare_parameter<double>("kalkis_bekleme", 2.0);
  declare_parameter<double>("azami_surus_suresi", 0.0);
  yon_kaynagi_ = declare_parameter<std::string>("yon_tutma", "kapali");
  declare_parameter<double>("yon_kazanc", 1.0);
  declare_parameter<int64_t>("yon_siniri", 15);
  const auto imu_topic = declare_parameter<std::string>("imu_topic", "/zed/zed_node/imu/data");
  declare_parameter<double>("rota_birim_derece", 2.3, ortak);

  komut_pub_ = create_publisher<AracKomutu>("/arac/komut", 10);
  durum_pub_ = create_publisher<std_msgs::msg::String>("/mutex_node/durum", 10);

  engel_sub_ = create_subscription<EngelDurumu>(
    "/engel/durum", 10, [this](const EngelDurumu::SharedPtr m) {
      if (!damgaGecerli(engel_damga_, m->header.stamp)) {
        return;
      }
      engel_ = *m;
      engel_zamani_ = saat_.now();
      engel_alindi_ = true;
    });
  nesne_sub_ = create_subscription<NesneDizisi>(
    "/nesne/liste", 10, [this](const NesneDizisi::SharedPtr m) {
      if (!damgaGecerli(nesne_damga_, m->header.stamp)) {
        return;
      }
      nesneler_ = *m;
      nesne_zamani_ = saat_.now();
      nesne_alindi_ = true;
    });
  zed_sub_ = create_subscription<KameraAlanDurumu>(
    "/zed_alan/durum", 10, [this](const KameraAlanDurumu::SharedPtr m) {
      if (!damgaGecerli(zed_damga_, m->header.stamp)) {
        return;
      }
      zed_ = *m;
      zed_zamani_ = saat_.now();
      zed_alindi_ = true;
    });

  if (kacis_) {
    kalkan_sub_ = create_subscription<AcilKalkan>(
      "/engel/acil_kalkan", 1, [this](const AcilKalkan & m) {
        if (!damgaGecerli(kalkan_damga_, m.header.stamp)) {
          return;
        }
        kalkan_ = m;
        kalkan_zamani_ = saat_.now();
      });
    ayrim_sub_ = create_subscription<SinifliNesneDizisi>(
      "/algilama/sinifli_nesneler", 1, [this](const SinifliNesneDizisi & m) {
        if (!damgaGecerli(ayrim_damga_, m.header.stamp)) {
          return;
        }
        kamera_gecerli_ = m.kamera_gecerli;
        konumsuz_yaya_ = m.konumsuz_yaya;
        ayrim_zamani_ = saat_.now();
      });
  }
  if (tabela_kullan) {
    tabela_sub_ = create_subscription<TabelaDizisi>(
      "/tabela/liste", 1, [this](const TabelaDizisi & m) { tabelaGeldi(m); });
  }

  // Yön kaynakları (yon_tutma). İkisine de abone olunur; hangisinin kullanılacağı
  // yon_tutma parametresinden okunur, çalışırken değiştirilebilir.
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/nesne/odometri", 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {
      yonGeldi("lidar", m->pose.pose.orientation.x, m->pose.pose.orientation.y,
        m->pose.pose.orientation.z, m->pose.pose.orientation.w);
    });
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    imu_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu::SharedPtr m) {
      yonGeldi("imu", m->orientation.x, m->orientation.y, m->orientation.z, m->orientation.w);
    });

  rota_sub_ = create_subscription<RotaKomutu>(
    "/rota/komut", kacis_ ? 1 : 10, [this](const RotaKomutu::SharedPtr m) {
      rota_ = *m;
      rota_zamani_ = saat_.now();
      rota_alindi_ = true;
    });

  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { tur(); });

  RCLCPP_INFO(get_logger(),
    "mutex_node hazir (surus_aktif=false, FREN). Baslatmak icin: "
    "ros2 param set /mutex_node surus_aktif true");
}

double MutexNode::zamanAsimi() const
{
  const double ayar = get_parameter("veri_zaman_asimi").as_double();
  return kacis_ ? std::min(ayar, 0.5) : ayar;
}

bool MutexNode::damgaGecerli(SensorDamgaTakip & takip, const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec == 0 && stamp.nanosec == 0) {
    return true;
  }
  if (stamp.sec < 0) {
    return false;
  }
  const rclcpp::Time damga(stamp);
  const bool ros_saati = get_clock()->ros_time_is_active();
  if (ros_saati != takip.ros_saati) {
    takip = {};
    takip.ros_saati = ros_saati;
  }
  // Büyük geri sıçramada yeni kayıt turu başlar. Küçük sapma veya tekrar veri yenilemez.
  if (damga <= takip.son && (takip.son - damga).seconds() <= 0.5) {
    return false;
  }
  const auto simdi = now();
  const double yas = (simdi - damga).seconds();
  // /clock olsa da LiDAR'ın donanım saati kayıttan yıllarca farklı olabilir.
  if (std::abs(yas) <= 0.25 || (ros_saati && std::abs(yas) < 86400.0)) {
    takip.saat_eslesti = true;
  }
  const double sinir = zamanAsimi();
  if (takip.saat_eslesti && yas > std::max(sinir, 0.5)) {
    return false;
  }
  // Yalnız akışın en kısa alım farkına göre biriken ek gecikmeyi ölç.
  const auto fark = (ros_saati ? simdi : saat_.now()).nanoseconds() - damga.nanoseconds();
  if (damga < takip.son || !takip.en_az_fark_ns || fark < *takip.en_az_fark_ns) {
    takip.en_az_fark_ns = fark;
  }
  if (fark - *takip.en_az_fark_ns > sinir * 1e9) {
    return false;
  }
  takip.son = damga;
  return true;
}

const char * MutexNode::ad(Durum d)
{
  switch (d) {
    case Durum::BEKLIYOR: return "BEKLIYOR";
    case Durum::SURE_DOLDU: return "SURE_DOLDU";
    case Durum::VERI_YOK: return "VERI_YOK";
    case Durum::ROTA_DUR: return "ROTA_DUR";
    case Durum::ACIL_DUR: return "ACIL_DUR";
    case Durum::YAYA_DUR: return "YAYA_DUR";
    case Durum::KACIS_KAPALI: return "KACIS_KAPALI";
    case Durum::DUR: return "DUR";
    case Durum::ZED_DUR: return "ZED_DUR";
    case Durum::TABELA_DUR: return "TABELA_DUR";
    case Durum::KALKIS_BEKLE: return "KALKIS_BEKLE";
    case Durum::DIKKAT: return "DIKKAT";
    case Durum::GIDIYOR: return "GIDIYOR";
  }
  return "BILINMEYEN";
}

// Dörtlükten (quaternion) z ekseni etrafındaki açıyı (yaw, derece) çıkarır
void MutexNode::yonGeldi(const char * kaynak, double x, double y, double z, double w)
{
  if (get_parameter("yon_tutma").as_string() != kaynak) {
    return;
  }
  yon_ = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) * 180.0 / M_PI;
  yon_zamani_ = saat_.now();
  yon_alindi_ = std::isfinite(yon_) && (x != 0.0 || y != 0.0 || z != 0.0 || w != 0.0);
}

// Yol koridorundaki nesnelere bakar: 2 = dur, 1 = dikkat, 0 = boş
int MutexNode::nesneKarari(std::string & sebep, bool & hareketli_ttc) const
{
  const double dur_m = get_parameter("nesne_dur_mesafesi").as_double();
  const double dikkat_m = get_parameter("nesne_dikkat_mesafesi").as_double();
  const double ttc_dur = get_parameter("carpisma_suresi_dur").as_double();

  int karar = 0;
  char yazi[160];
  for (const auto & n : nesneler_.nesneler) {
    if (!n.yol_uzerinde) {
      continue;
    }
    // -1 yaklaşma yok, 0 ise tampon hizasında temas.
    const bool ttc_tehlike = n.carpisma_suresi >= 0.0 && n.carpisma_suresi < ttc_dur;
    if (karar < 2 && (n.mesafe < dur_m || ttc_tehlike)) {
      std::snprintf(yazi, sizeof(yazi), "nesne #%u %s %.1f m%s", n.id, n.etiket.c_str(),
        n.mesafe, ttc_tehlike ? " (carpisma yakin)" : "");
      sebep = yazi;
      karar = 2;
    }
    // Kaçışta ilk DUR sebebini koru, sonraki hareketli nesnede ACIL_DUR aramayı sürdür.
    if (karar == 2) {
      hareketli_ttc = n.hareketli && ttc_tehlike;
      if (!kacis_ || hareketli_ttc) {return 2;}
      continue;
    }
    if (n.mesafe < dikkat_m && karar < 1) {
      std::snprintf(yazi, sizeof(yazi), "nesne #%u %s %.1f m", n.id, n.etiket.c_str(),
        n.mesafe);
      sebep = yazi;
      karar = 1;
    }
  }
  return karar;
}

void MutexNode::tabelaGeldi(const TabelaDizisi & m)
{
  if (m.header.stamp.sec < 0) {
    return;
  }
  const rclcpp::Time damga(m.header.stamp);
  if (damga.nanoseconds() <= 0) {
    return;
  }
  if (tabela_damgasi_.nanoseconds() > 0 && damga <= tabela_damgasi_) {
    if ((tabela_damgasi_ - damga).seconds() <= 0.5) {
      return;
    }
    // Kayıt başa döndü. Aynı takip kimliği yeni turda başka bir tabelaya ait olabilir.
    tabela_damgasi_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    tabela_zamani_.reset();
    tabela_bos_baslangic_.reset();
    izlenen_tabela_.reset();
    tabela_fren_ = false;
    durduran_tabelalar_.clear();
    tamamlanan_tabelalar_.clear();
    durduran_tabela_sinifi_.clear();
  }

  const auto simdi = saat_.now();
  const double zaman_asimi = zamanAsimi();
  if (!tabela_zamani_ || (simdi - *tabela_zamani_).seconds() > zaman_asimi ||
    (damga - tabela_damgasi_).seconds() > zaman_asimi)
  {
    tabela_bos_baslangic_.reset();
  }
  tabela_damgasi_ = damga;
  tabela_zamani_ = simdi;
  izlenen_tabela_.reset();

  // Kimlik hafızası, kesintisiz boş kare beklemesinden bağımsızdır.
  for (auto it = durduran_tabelalar_.begin(); it != durduran_tabelalar_.end(); ) {
    if ((simdi - it->second.son_gorulme).seconds() > 1.5) {
      it = durduran_tabelalar_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = tamamlanan_tabelalar_.begin(); it != tamamlanan_tabelalar_.end(); ) {
    if ((simdi - it->second).seconds() > 8.0) {
      it = tamamlanan_tabelalar_.erase(it);
    } else {
      ++it;
    }
  }

  const bool aktif = get_parameter("surus_aktif").as_bool();
  const double esik = get_parameter("tabela_dur_mesafesi").as_double();
  const double menzil = get_parameter("tabela_izleme_mesafesi").as_double();
  const double sure = get_parameter("tabela_dur_suresi").as_double();
  const auto dur_siniflari = get_parameter("tabela_dur_siniflari").as_string_array();
  const auto gecilebilirler = get_parameter("tabela_gecilebilir_siniflar").as_string_array();
  bool goruldu = false;
  bool kaldirildi = false;
  for (const auto & t : m.tabelalar) {
    const bool mesafe_var = std::isfinite(t.mesafe) && t.mesafe > 0;
    if (mesafe_var && t.mesafe <= menzil && (!izlenen_tabela_ || t.mesafe < *izlenen_tabela_)) {
      izlenen_tabela_ = t.mesafe;
    }

    const auto tamam = tamamlanan_tabelalar_.find(t.takip_id);
    if (tamam != tamamlanan_tabelalar_.end()) {
      tamam->second = simdi;
    }
    const auto icerir = [&t](const auto & liste) {
      return std::find(liste.begin(), liste.end(), t.sinif) != liste.end();
    };
    const bool gecilebilir = icerir(gecilebilirler);
    if (!icerir(dur_siniflari) || (gecilebilir && tamam != tamamlanan_tabelalar_.end())) {
      // Örneğin aynı ışık yeşile döndü. Boş kare bekleme.
      if (durduran_tabelalar_.erase(t.takip_id)) {
        kaldirildi = true;
      }
      continue;
    }
    if (!(mesafe_var && t.mesafe <= esik) && !durduran_tabelalar_.count(t.takip_id)) {
      continue;
    }
    auto & kayit = durduran_tabelalar_[t.takip_id];
    if (!aktif || kayit.sinif != t.sinif) {
      kayit.dur_baslangic.reset();
    }
    kayit.sinif = t.sinif;
    kayit.son_gorulme = simdi;
    if (aktif && !kayit.dur_baslangic) {
      kayit.dur_baslangic = simdi;
    }
    if (gecilebilir && kayit.dur_baslangic && (simdi - *kayit.dur_baslangic).seconds() >= sure) {
      tamamlanan_tabelalar_[t.takip_id] = simdi;
      durduran_tabelalar_.erase(t.takip_id);
      kaldirildi = true;
      continue;
    }
    if (!goruldu) {
      durduran_tabela_sinifi_ = t.sinif;
    }
    goruldu = true;
  }

  if (kaldirildi && durduran_tabelalar_.empty()) {
    tabela_fren_ = false;
    tabela_bos_baslangic_.reset();
  } else if (goruldu) {
    tabela_fren_ = true;
    tabela_bos_baslangic_.reset();
  } else if (tabela_fren_) {
    if (!tabela_bos_baslangic_) {
      tabela_bos_baslangic_ = simdi;
    }
    const double bekleme = get_parameter("tabela_kalkis_bekleme").as_double();
    if ((simdi - *tabela_bos_baslangic_).seconds() >= bekleme) {
      tabela_fren_ = false;
      tabela_bos_baslangic_.reset();
      durduran_tabelalar_.clear();
    }
  }
}

void MutexNode::tur()
{
  const rclcpp::Time simdi = saat_.now();
  const bool aktif = get_parameter("surus_aktif").as_bool();
  const bool engel_kullan = get_parameter("engel_kullan").as_bool();
  const bool nesne_kullan = get_parameter("nesne_kullan").as_bool();
  const bool zed_kullan = get_parameter("zed_kullan").as_bool();
  const double zaman_asimi = zamanAsimi();
  const double azami_sure = get_parameter("azami_surus_suresi").as_double();
  const std::string yon_tutma = get_parameter("yon_tutma").as_string();
  const bool yon_acik = yon_tutma == "lidar" || yon_tutma == "imu";
  if (yon_tutma != yon_kaynagi_) {   // kaynak değişti: eski kaynağın açısı geçersiz
    yon_kaynagi_ = yon_tutma;
    yon_alindi_ = false;
    hedef_var_ = false;
  }
  const bool yon_taze = yon_alindi_ && (simdi - yon_zamani_).seconds() <= zaman_asimi;
  const bool rota_modu = yon_tutma == "rota";
  const bool rota_taze = rota_alindi_ && (simdi - rota_zamani_).seconds() <= zaman_asimi;

  // Aktif edildiği an: süreyi başlat, kalkmadan önce kalkis_bekleme kadar bekle
  if (aktif && !onceki_aktif_) {
    baslangic_ = simdi;
    hedef_var_ = false;   // hedef yön: aktif edildikten sonraki ilk yön verisi
    son_dur_ = simdi;
    sure_doldu_ = false;
  }
  if (!aktif && onceki_aktif_) {
    for (auto & kayit : durduran_tabelalar_) {
      kayit.second.dur_baslangic.reset();
    }
  }
  onceki_aktif_ = aktif;

  Durum d = Durum::GIDIYOR;
  std::string sebep;

  char yazi[160];
  if (!aktif) {
    d = Durum::BEKLIYOR;
  } else if (sure_doldu_ ||
    (azami_sure > 0.0 && (simdi - baslangic_).seconds() > azami_sure))
  {
    sure_doldu_ = true;
    d = Durum::SURE_DOLDU;
    std::snprintf(yazi, sizeof(yazi), "azami_surus_suresi %.0f sn doldu", azami_sure);
    sebep = yazi;
  } else if (kacis_ && (!rota_modu || !engel_kullan || !nesne_kullan || !zed_kullan ||
    !(zaman_asimi > 0.0)))
  {
    d = Durum::VERI_YOK;
    sebep = "Kaçış için rota yönü, LiDAR, nesne ve ZED denetimi gerekli";
  } else if (!yon_acik && !rota_modu && yon_tutma != "kapali") {
    d = Durum::VERI_YOK;
    sebep = "gecersiz yon_tutma: " + yon_tutma;
  } else if (yon_acik && !yon_taze) {
    d = Durum::VERI_YOK;
    sebep = yon_tutma == "imu" ?
      "yon (IMU) gelmiyor: " + get_parameter("imu_topic").as_string() :
      std::string("yon (/nesne/odometri) gelmiyor");
  } else if (rota_modu && !rota_taze) {
    d = Durum::VERI_YOK;
    sebep = kacis_ ? "Kaçış planlayıcısından komut gelmiyor" :
      "/rota/komut gelmiyor (lokalizasyon / rota_takip?)";
  } else if (rota_modu && !std::isfinite(rota_.direksiyon_derece)) {
    d = Durum::VERI_YOK;
    sebep = "gecersiz rota direksiyonu";
  } else if (engel_kullan &&
    (!engel_alindi_ || (simdi - engel_zamani_).seconds() > zaman_asimi))
  {
    d = Durum::VERI_YOK;
    sebep = "/engel/durum gelmiyor (engel_node / LiDAR?)";
  } else if (engel_kullan && engel_.kor) {
    d = Durum::VERI_YOK;
    std::snprintf(yazi, sizeof(yazi),
      "LiDAR kor: onde zemin gorulmuyor (%u nokta). On kapali / kirli ya da LiDAR oynamis?",
      engel_.zemin_nokta_sayisi);
    sebep = yazi;
  } else if (nesne_kullan &&
    (!nesne_alindi_ || (simdi - nesne_zamani_).seconds() > zaman_asimi))
  {
    d = Durum::VERI_YOK;
    sebep = "/nesne/liste gelmiyor (nesne_node?)";
  } else if (zed_kullan &&
    (!zed_alindi_ || (simdi - zed_zamani_).seconds() > zaman_asimi))
  {
    d = Durum::VERI_YOK;
    sebep = "/zed_alan/durum gelmiyor (ZED / zed_alan_node?)";
  } else if (zed_kullan && zed_.kor) {
    d = Durum::VERI_YOK;
    sebep = "ZED kor: " + zed_.kor_sebebi;
  } else if (tabela_sub_ && (!tabela_zamani_ || (simdi - *tabela_zamani_).seconds() > zaman_asimi)) {
    d = Durum::VERI_YOK;
    sebep = "/tabela/liste gelmiyor";
  } else if (kacis_ && (!ayrim_zamani_ || (simdi - *ayrim_zamani_).seconds() > zaman_asimi ||
    !kamera_gecerli_))
  {
    d = Durum::VERI_YOK;
    sebep = "Yaya–engel ayrımı veya ZED verisi geçersiz";
  } else if (kacis_ && (!kalkan_zamani_ || (simdi - *kalkan_zamani_).seconds() > zaman_asimi ||
    !kalkan_.gecerli))
  {
    d = Durum::VERI_YOK;
    sebep = "Acil kalkan verisi eksik veya geçersiz";
  } else if (kacis_ && rota_sub_->get_publisher_count() != 1) {
    d = Durum::VERI_YOK;
    sebep = "Kaçış için tek bir direksiyon kaynağı gerekli";
  } else if (!kacis_ && rota_modu && rota_.dur) {
    d = Durum::ROTA_DUR;
    sebep = rota_.sebep;
  } else {
    std::string nesne_sebep;
    bool hareketli_ttc = false;
    const int nesne = nesne_kullan ? nesneKarari(nesne_sebep, hareketli_ttc) : 0;
    const bool engel_dur = engel_kullan && engel_.durum == EngelDurumu::DUR;
    const bool engel_dikkat = engel_kullan && engel_.durum == EngelDurumu::DIKKAT;
    const bool lidar_dur = engel_dur || nesne == 2;
    const bool lidar_dikkat = engel_dikkat || nesne == 1;
    std::string engel_sebep;
    if (engel_dur || engel_dikkat) {
      std::snprintf(yazi, sizeof(yazi), "engel %.1f m", engel_.mesafe);
      engel_sebep = yazi;
    }

    if (kacis_) {
      surus::KacisKontrol kontrol;
      kontrol.ttc = hareketli_ttc;
      kontrol.lidar_dur = lidar_dur;
      kontrol.lidar_sebebi = engel_dur ? engel_sebep : nesne_sebep;
      kontrol.lidar_dikkat = lidar_dikkat;
      kontrol.dikkat_sebebi = engel_dikkat ? engel_sebep : nesne_sebep;
      kontrol.kalkan = kalkan_.acil_engel_var;
      kontrol.konumsuz_yaya = konumsuz_yaya_;
      kontrol.zed_yaya = zed_.nesne_var;
      kontrol.tabela = tabela_fren_;
      kontrol.tabela_sebebi = (tabela_bos_baslangic_ ? "kayboldu " : "goruluyor ") +
        durduran_tabela_sinifi_;
      kontrol.bekleme = get_parameter("kalkis_bekleme").as_double() - (simdi - son_dur_).seconds();
      const auto karar = kontrol.sec(
        rota_.kacis_durumu, rota_.dur, rota_.direksiyon_derece, rota_.sebep);
      d = karar.durum;
      sebep = karar.sebep;
    } else if (lidar_dur) {
      d = Durum::DUR;
      sebep = engel_dur ? engel_sebep : nesne_sebep;
    } else if (zed_kullan && zed_.nesne_var && zed_.etiket == "yaya") {
      d = Durum::ZED_DUR;
      std::snprintf(yazi, sizeof(yazi), "ZED yaya %.1f m", zed_.mesafe);
      sebep = yazi;
    } else if (tabela_fren_) {
      // Kendi boş-kare beklemesini uygular; genel kalkış sayacını ikinci kez başlatma.
      d = Durum::TABELA_DUR;
      sebep = (tabela_bos_baslangic_ ? "kayboldu " : "goruluyor ") + durduran_tabela_sinifi_;
    } else if ((simdi - son_dur_).seconds() < get_parameter("kalkis_bekleme").as_double()) {
      d = Durum::KALKIS_BEKLE;
      std::snprintf(yazi, sizeof(yazi), "%.1f sn",
        get_parameter("kalkis_bekleme").as_double() - (simdi - son_dur_).seconds());
      sebep = yazi;
    } else if (lidar_dikkat) {
      d = Durum::DIKKAT;
      sebep = engel_dikkat ? engel_sebep : nesne_sebep;
    } else if (izlenen_tabela_) {
      std::snprintf(yazi, sizeof(yazi), "Tabela izleniyor %.1f m", *izlenen_tabela_);
      sebep = yazi;
    }
  }

  // Veri kesilmesi de DUR sayılır: veri geri gelince kalkis_bekleme kadar beklemeden kalkma
  if (d == Durum::ACIL_DUR || d == Durum::YAYA_DUR || d == Durum::KACIS_KAPALI ||
    d == Durum::DUR || d == Durum::ZED_DUR || d == Durum::VERI_YOK || d == Durum::ROTA_DUR) {
    son_dur_ = simdi;
  }

  AracKomutu k;
  k.header.stamp = now();
  k.kaynak = "mutex_node";
  // Direksiyon: düz + yön düzeltmesi
  const int duz = static_cast<int>(get_parameter("duz_direksiyon").as_int());
  const auto sinirla = [](int deger) {
    return std::clamp<int>(deger, AracKomutu::DIREKSIYON_SOL, AracKomutu::DIREKSIYON_SAG);
  };
  int direksiyon = duz;
  std::string yon_yazi;
  if (!aktif) {
    son_gecerli_direksiyon_ = duz;
  } else if (d == Durum::SURE_DOLDU) {
    direksiyon = duz;
  } else if (d == Durum::VERI_YOK) {
    direksiyon = son_gecerli_direksiyon_;
  } else if (!kacis_ && yon_acik && yon_taze) {
    if (!hedef_var_) {
      hedef_yon_ = yon_;
      hedef_var_ = true;
    }
    double hata = hedef_yon_ - yon_;            // + = araç sağa sapmış, sola dönmeli
    hata = std::remainder(hata, 360.0);          // -180..180
    const int sinir = static_cast<int>(get_parameter("yon_siniri").as_int());
    const int duzeltme = std::clamp(
      static_cast<int>(std::lround(get_parameter("yon_kazanc").as_double() * hata)),
      -sinir, sinir);
    direksiyon = sinirla(duz - duzeltme);
    son_gecerli_direksiyon_ = direksiyon;
    std::snprintf(yazi, sizeof(yazi), " (yon hatasi %+.1f derece, direksiyon %d)", hata,
      direksiyon);
    yon_yazi = yazi;
  } else if (rota_modu && rota_taze && std::isfinite(rota_.direksiyon_derece) &&
    std::abs(rota_.direksiyon_derece) <= 30.0)
  {
    const double derece = rota_.direksiyon_derece;   // sola + -> Teensy değeri küçülür
    direksiyon = sinirla(duz - static_cast<int>(std::lround(
      get_parameter("rota_birim_derece").as_double() * derece)));
    son_gecerli_direksiyon_ = direksiyon;
    std::snprintf(yazi, sizeof(yazi), " (rota %+.1f derece, direksiyon %d)", derece, direksiyon);
    yon_yazi = yazi;
  } else if (rota_modu) {
    direksiyon = son_gecerli_direksiyon_;
  }
  k.direksiyon = static_cast<int16_t>(sinirla(direksiyon));
  k.geri = false;
  switch (d) {
    case Durum::GIDIYOR:
      k.gaz = true;
      k.fren = false;
      break;
    case Durum::DIKKAT:
      k.gaz = !get_parameter("dikkatte_gaz_kes").as_bool();
      k.fren = false;
      break;
    default:
      k.gaz = false;
      k.fren = true;
  }
  komut_pub_->publish(k);

  std_msgs::msg::String s;
  s.data = (sebep.empty() ? ad(d) : std::string(ad(d)) + ": " + sebep) + yon_yazi;
  durum_pub_->publish(s);

  // Durum değişince bir satır (sebebin içindeki mesafe her turda değişir, onu saymıyoruz)
  if (d != onceki_durum_) {
    RCLCPP_WARN(get_logger(), "%s  [gaz=%d fren=%d]", s.data.c_str(), k.gaz, k.fren);
    onceki_durum_ = d;
  }
}
