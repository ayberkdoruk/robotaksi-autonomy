// lokalizasyon_node: hazır haritada (harita.pcd) aracın nerede olduğunu bulur.
//
// Girdi : /rslidar_points  (LiDAR)
//         /initialpose     (geometry_msgs/PoseWithCovarianceStamped; Kontrol Merkezi ya da RViz
//                           "2D Pose Estimate"): "araç kabaca burada" -> çevresi aranır
// Çıktı : /lokalizasyon/poz    (geometry_msgs/PoseStamped, çerçeve "harita"; LiDAR'ın konumu)
//         /lokalizasyon/durum  (std_msgs/String) "TAMAM ..." | "ZAYIF ..." | "ARANIYOR ..." | "KAYIP ..."
//         /lokalizasyon/harita (sensor_msgs/PointCloud2, seyrek, RViz için, bir kez)
//         TF harita -> rslidar
//
// Yöntem: her tarama aracın gövdesi kesilip seyreltilir, NDT ile haritaya oturtulur. Başlangıç
// tahmini: son konum + son hareket (sabit hız). Açılışta / yeni başlangıç konumunda tahminin
// çevresinde konum ve yön adayları denenir, en iyi oturan seçilir. Oturma kötüyse (uygunluk
// sınırın üstünde) üst üste kayip_sayisi kez -> KAYIP; KAYIP iken son iyi konumun çevresi yeniden aranır.
// Mantık denetimi: araç bir taramada bu kadar yer değiştiremez / dönemez / yatamaz dediğimiz sonuç
// (maks_sicrama, maks_donus, maks_dikey, maks_egim) iyi otursa bile kabul edilmez, zayıf tur sayılır.
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using Nokta = pcl::PointXYZ;
using Bulut = pcl::PointCloud<Nokta>;

// NDT durma eşiği. PCL bunu son adımın uzaklığının KARESİYLE karşılaştırır (m^2): 1e-4 = 1 cm.
// Aramada önce kaba (10 cm), seçilen adayı doğrularken ve takipte hassas (1 cm).
constexpr double EPS_TAKIP = 1e-4;
constexpr double EPS_ARAMA = 0.01;

class LokalizasyonNode : public rclcpp::Node
{
public:
  LokalizasyonNode()
  : Node("lokalizasyon")
  {
    const auto harita_dosyasi = declare_parameter<std::string>("harita_dosyasi", "");
    harita_voksel_ = declare_parameter<double>("harita_voksel", 0.3);
    tarama_voksel_ = declare_parameter<double>("tarama_voksel", 0.4);
    maks_mesafe_ = declare_parameter<double>("maks_mesafe", 40.0);
    uygunluk_siniri_ = declare_parameter<double>("uygunluk_siniri", 0.5);   // m^2, ortalama kare uzaklık
    zaman_asimi_ms_ = 1000.0 * declare_parameter<double>("zaman_asimi", 0.5);
    kayip_sayisi_ = declare_parameter<int64_t>("kayip_sayisi", 5);
    zayif_tolerans_ = std::max<int64_t>(0, declare_parameter<int64_t>("zayif_tolerans", 1));
    arama_konum_ = declare_parameter<double>("arama_konum", 1.5);   // m: başlangıçta ± bu kadar
    arama_aci_ = declare_parameter<double>("arama_aci", 30.0);      // derece: başlangıçta ± bu kadar
    govde_min_ = declare_parameter<std::vector<double>>("govde_min", {-2.2, -0.75, -1.05});
    govde_max_ = declare_parameter<std::vector<double>>("govde_max", {0.7, 0.75, 1.0});
    const double bx = declare_parameter<double>("baslangic_x", 0.0);
    const double by = declare_parameter<double>("baslangic_y", 0.0);
    const double bz = declare_parameter<double>("baslangic_z", 0.0);
    const double byaw = declare_parameter<double>("baslangic_yaw", 0.0);
    lidar_cerceve_ = declare_parameter<std::string>("lidar_cerceve", "rslidar");
    hareket_tahmini_ = declare_parameter<double>("hareket_tahmini", 1.0);
    maks_sicrama_ = declare_parameter<double>("maks_sicrama", 0.3);
    maks_donus_ = declare_parameter<double>("maks_donus", 3.0);
    maks_dikey_ = declare_parameter<double>("maks_dikey", 0.2);
    maks_egim_ = declare_parameter<double>("maks_egim", 10.0);

    poz_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/lokalizasyon/poz", 10);
    durum_pub_ = create_publisher<std_msgs::msg::String>("/lokalizasyon/durum", 10);
    harita_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lokalizasyon/harita", rclcpp::QoS(1).transient_local());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // ---- harita ----
    Bulut::Ptr ham(new Bulut);
    if (harita_dosyasi.empty() || pcl::io::loadPCDFile(harita_dosyasi, *ham) != 0 || ham->empty()) {
      RCLCPP_FATAL(get_logger(), "HARITA YUKLENEMEDI: '%s'", harita_dosyasi.c_str());
      throw std::runtime_error("harita yok");
    }
    harita_.reset(new Bulut);
    seyrelt(ham, harita_, harita_voksel_);
    ndt_.setStepSize(0.1);
    ndt_.setResolution(declare_parameter<double>("ndt_cozunurluk", 1.0));
    ndt_.setMaximumIterations(static_cast<int>(declare_parameter<int64_t>("ndt_maks_tur", 30)));
    ndt_.setInputTarget(harita_);
    // Harita sabit. Ön eleme ve NDT uygunluk hesabı aynı KD ağacını kullanır.
    const auto agac = ndt_.getSearchMethodTarget();
    agac->setInputCloud(harita_);
    ndt_.setSearchMethodTarget(agac, true);
    RCLCPP_INFO(get_logger(), "Harita yuklendi: %zu nokta (seyrek %zu) <- %s", ham->size(),
      harita_->size(), harita_dosyasi.c_str());

    sensor_msgs::msg::PointCloud2 hm;
    Bulut::Ptr gosterim(new Bulut);
    seyrelt(harita_, gosterim, 0.5);
    pcl::toROSMsg(*gosterim, hm);
    hm.header.frame_id = "harita";
    hm.header.stamp = now();
    harita_pub_->publish(hm);

    baslangicAyarla(bx, by, bz, byaw, "parametre");

    tarama_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/rslidar_points", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr m) { taramaGeldi(*m); });
    ilk_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10, [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
        const auto & p = m->pose.pose;
        const double yaw = std::atan2(2.0 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
          1.0 - 2.0 * (p.orientation.y * p.orientation.y + p.orientation.z * p.orientation.z));
        // z verilmez (2B tıklama): son bilinen yükseklik kullanılır
        baslangicAyarla(p.position.x, p.position.y, poz_.translation().z(), yaw, "/initialpose");
      });
  }

private:
  static void seyrelt(const Bulut::Ptr & giris, Bulut::Ptr & cikis, double voksel)
  {
    pcl::VoxelGrid<Nokta> vg;
    vg.setLeafSize(voksel, voksel, voksel);
    vg.setInputCloud(giris);
    vg.filter(*cikis);
  }

  static Eigen::Isometry3d poz(double x, double y, double z, double yaw)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() << x, y, z;
    return T;
  }

  void baslangicAyarla(double x, double y, double z, double yaw, const char * kaynak)
  {
    poz_ = poz(x, y, z, yaw);
    hareket_ = Eigen::Isometry3d::Identity();
    durum_ = Durum::ARANIYOR;
    kotu_ = 0;
    RCLCPP_WARN(get_logger(), "Baslangic (%s): x=%.2f y=%.2f yaw=%.1f derece -> cevresi aranacak",
      kaynak, x, y, yaw * 180.0 / M_PI);
  }

  // NDT ile oturt; uygunluk (ortalama kare uzaklık) döner, oturmazsa sonsuz
  double oturt(const Bulut::Ptr & tarama, const Eigen::Isometry3d & tahmin, Eigen::Isometry3d & sonuc,
    double eps)
  {
    ndt_.setTransformationEpsilon(eps);
    ndt_.setInputSource(tarama);
    Bulut hizali;
    ndt_.align(hizali, tahmin.matrix().cast<float>());
    if (!ndt_.hasConverged()) {
      return std::numeric_limits<double>::infinity();
    }
    sonuc = Eigen::Isometry3d(ndt_.getFinalTransformation().cast<double>());
    return ndt_.getFitnessScore(4.0);   // 2 m'den uzak eşleşmeler (dinamik nesne) sayılmaz
  }

  // Aracın yatma / kalkma açısı (derece): harita z'si ile LiDAR z'si arasındaki açı
  static double egim(const Eigen::Isometry3d & T)
  {
    return std::acos(std::clamp(T.linear()(2, 2), -1.0, 1.0)) * 180.0 / M_PI;
  }

  // Sonuç fiziksel olarak mümkün mü? Boş döner; değilse neden. kat: kaç taramalık süre geçti (>= 1)
  std::string mantiksiz(const Eigen::Isometry3d & tahmin, const Eigen::Isometry3d & sonuc, double kat) const
  {
    char yazi[80] = "";
    const Eigen::Isometry3d fark = tahmin.inverse() * sonuc;
    const double sicrama = fark.translation().head<2>().norm();
    const double donus = std::abs(std::atan2(fark.linear()(1, 0), fark.linear()(0, 0))) * 180.0 / M_PI;
    const double dikey = std::abs(sonuc.translation().z() - poz_.translation().z());
    if (egim(sonuc) > maks_egim_) {
      std::snprintf(yazi, sizeof(yazi), "egim %.0f derece", egim(sonuc));
    } else if (sicrama > maks_sicrama_ * kat) {
      std::snprintf(yazi, sizeof(yazi), "sicrama %.2f m", sicrama);
    } else if (donus > maks_donus_ * kat) {
      std::snprintf(yazi, sizeof(yazi), "ani donus %.1f derece", donus);
    } else if (dikey > maks_dikey_ * kat) {
      std::snprintf(yazi, sizeof(yazi), "dikey %.2f m", dikey);
    }
    return yazi;
  }

  // Tahminin çevresinde konum / yön adaylarından en iyi oturanı bulur
  bool ara(const Bulut::Ptr & tarama, const Eigen::Isometry3d & merkez, double konum, double aci_derece,
    double & en_iyi_uygunluk)
  {
    const double yaw0 = std::atan2(merkez.linear()(1, 0), merkez.linear()(0, 0));
    const double x0 = merkez.translation().x(), y0 = merkez.translation().y(), z0 = merkez.translation().z();
    en_iyi_uygunluk = std::numeric_limits<double>::infinity();
    if (!merkez.matrix().allFinite()) {
      return false;
    }
    // Her aday için aynı örnekleri değerlendir. Uzak noktaları atmak, haritayla
    // az örtüşen bir adayın birkaç yakın noktayla öne çıkmasına yol açardı.
    struct Aday {
      double hata;
      Eigen::Isometry3d tahmin;
    };
    std::vector<Aday> adaylar;
    const auto agac = ndt_.getSearchMethodTarget();
    const size_t ornek = std::min<size_t>(96, tarama->size());
    std::vector<int> indeks(1);
    std::vector<float> uzaklik(1);
    const double adim_k = std::max(0.5, konum / 2.0);
    const double adim_a = 10.0;
    for (double da = -aci_derece; da <= aci_derece + 1e-6; da += adim_a) {
      for (double dx = -konum; dx <= konum + 1e-6; dx += adim_k) {
        for (double dy = -konum; dy <= konum + 1e-6; dy += adim_k) {
          const auto tahmin = poz(x0 + dx, y0 + dy, z0, yaw0 + da * M_PI / 180.0);
          const auto T = tahmin.cast<float>();
          double hata = 0.0;
          for (size_t i = 0; i < ornek; ++i) {
            Nokta p;
            p.getVector3fMap() = T * (*tarama)[i * tarama->size() / ornek].getVector3fMap();
            hata += agac->nearestKSearch(p, 1, indeks, uzaklik) ?
              std::min(uzaklik[0], 4.0f) : 4.0f;
          }
          adaylar.push_back({hata / ornek, tahmin});
        }
      }
    }
    const auto son = adaylar.begin() + std::min<size_t>(3, adaylar.size());
    std::partial_sort(adaylar.begin(), son, adaylar.end(),
      [](const Aday & a, const Aday & b) {return a.hata < b.hata;});
    Eigen::Isometry3d en_iyi = merkez;
    for (auto it = adaylar.begin(); it != son; ++it) {
      Eigen::Isometry3d s;
      const double u = oturt(tarama, it->tahmin, s, EPS_ARAMA);
      if (u < en_iyi_uygunluk && egim(s) <= maks_egim_) {
        en_iyi_uygunluk = u;
        en_iyi = s;
      }
    }
    if (!(en_iyi_uygunluk < uygunluk_siniri_)) {
      return false;
    }
    Eigen::Isometry3d sonuc;
    en_iyi_uygunluk = oturt(tarama, en_iyi, sonuc, EPS_TAKIP);
    if (en_iyi_uygunluk < uygunluk_siniri_ && egim(sonuc) <= maks_egim_) {
      poz_ = sonuc;
      hareket_ = Eigen::Isometry3d::Identity();
      return true;
    }
    return false;
  }

  void taramaGeldi(const sensor_msgs::msg::PointCloud2 & m)
  {
    const auto t0 = std::chrono::steady_clock::now();
    Bulut ham;
    pcl::fromROSMsg(m, ham);
    // Aracın kendi gövdesini ve çok uzak / çok yakın noktaları at
    const Eigen::Vector3f alt(govde_min_[0], govde_min_[1], govde_min_[2]);
    const Eigen::Vector3f ust(govde_max_[0], govde_max_[1], govde_max_[2]);
    Bulut::Ptr yakin(new Bulut), tarama(new Bulut);
    yakin->reserve(ham.size());
    const double m2 = maks_mesafe_ * maks_mesafe_;
    for (const auto & p : ham) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      if (p.x >= alt.x() && p.x <= ust.x() && p.y >= alt.y() && p.y <= ust.y() &&
        p.z >= alt.z() && p.z <= ust.z())
      {
        continue;
      }
      const double r2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y;
      if (r2 < m2 && r2 > 1.0) {
        yakin->push_back(p);
      }
    }
    seyrelt(yakin, tarama, tarama_voksel_);
    if (tarama->size() < 100) {
      yayinla(m.header.stamp, "KAYIP: taramada nokta yok (" + std::to_string(tarama->size()) + ")", false);
      return;
    }

    // Son taramadan beri kaç taramalık (0.1 s) süre geçti: tarama atlandıysa sınırlar o kadar geniş
    const double damga = rclcpp::Time(m.header.stamp).seconds();
    const double kat = (son_damga_ > 0.0 && damga > son_damga_)
      ? std::clamp((damga - son_damga_) / 0.1, 1.0, 5.0) : 1.0;
    son_damga_ = damga;

    double uygunluk = 0.0;
    bool iyi = false;
    std::string neden;
    if (durum_ == Durum::ARANIYOR) {
      iyi = ara(tarama, poz_, arama_konum_, arama_aci_, uygunluk);
    } else if (durum_ == Durum::KAYIP) {
      iyi = ara(tarama, poz_, 1.0, 20.0, uygunluk);
    } else {
      Eigen::Isometry3d sonuc;
      // hareket_ tek taramalık (0.1 s) öteleme ve dönüşü tutar.
      const double olcek = hareket_tahmini_ * kat;
      Eigen::Isometry3d adim = Eigen::Isometry3d::Identity();
      adim.translation() = olcek * hareket_.translation();
      const Eigen::AngleAxisd aa(hareket_.linear());
      adim.linear() = Eigen::AngleAxisd(aa.angle() * olcek, aa.axis()).toRotationMatrix();
      const Eigen::Isometry3d tahmin = poz_ * adim;
      uygunluk = oturt(tarama, tahmin, sonuc, EPS_TAKIP);
      iyi = uygunluk < uygunluk_siniri_;
      if (iyi) {
        neden = mantiksiz(tahmin, sonuc, kat);
        iyi = neden.empty();
      }
      if (iyi) {
        const Eigen::Isometry3d fark = poz_.inverse() * sonuc;
        hareket_.translation() = fark.translation() / kat;
        const Eigen::AngleAxisd donus(fark.linear());
        hareket_.linear() = Eigen::AngleAxisd(donus.angle() / kat, donus.axis()).toRotationMatrix();
        poz_ = sonuc;
      } else {
        poz_ = tahmin;   // tahminle devam, birkaç kötü turda KAYIP
      }
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    bool poz_gecerli = iyi;
    char yazi[200];
    if (iyi) {
      if (durum_ != Durum::TAMAM) {
        RCLCPP_WARN(get_logger(), "KONUM BULUNDU (uygunluk %.3f)", uygunluk);
      }
      durum_ = Durum::TAMAM;
      kotu_ = 0;
      std::snprintf(yazi, sizeof(yazi), "TAMAM uygunluk=%.3f sure=%.0fms", uygunluk, ms);
    } else if (durum_ == Durum::TAMAM && ++kotu_ < kayip_sayisi_) {
      poz_gecerli = kotu_ <= zayif_tolerans_ && neden.empty();
      if (poz_gecerli) {
        std::snprintf(yazi, sizeof(yazi), "TAMAM (zayif %ld/%ld) uygunluk=%.3f sure=%.0fms",
          kotu_, kayip_sayisi_, uygunluk, ms);
      } else {
        std::snprintf(yazi, sizeof(yazi), "ZAYIF %ld/%ld%s%s uygunluk=%.3f sure=%.0fms", kotu_,
          kayip_sayisi_, neden.empty() ? "" : ": ", neden.c_str(), uygunluk, ms);
      }
    } else {
      if (durum_ == Durum::TAMAM) {
        RCLCPP_WARN(get_logger(), "KONUM KAYBOLDU (uygunluk %.3f%s%s)", uygunluk,
          neden.empty() ? "" : ", ", neden.c_str());
        durum_ = Durum::KAYIP;
      }
      std::snprintf(yazi, sizeof(yazi), "%s uygunluk=%.3f sure=%.0fms",
        durum_ == Durum::ARANIYOR ? "ARANIYOR: baslangic konumu bulunamadi" : "KAYIP", uygunluk, ms);
    }
    // Uzun aramanın sonucunu sonraki NDT tahmininde kullan, sürüşe güncel konum diye verme.
    if (poz_gecerli && ms >= zaman_asimi_ms_) {
      poz_gecerli = false;
      std::snprintf(yazi, sizeof(yazi), "ZAYIF: konum hesabi gecikti (%.0f ms), yeni tarama bekleniyor", ms);
    }
    yayinla(m.header.stamp, yazi, poz_gecerli);
  }

  void yayinla(const builtin_interfaces::msg::Time & stamp, const std::string & durum, bool poz_gecerli)
  {
    std_msgs::msg::String s;
    s.data = durum;
    durum_pub_->publish(s);
    if (!poz_gecerli) {
      return;
    }
    const Eigen::Quaterniond q(poz_.linear());
    geometry_msgs::msg::PoseStamped p;
    p.header.stamp = stamp;
    p.header.frame_id = "harita";
    p.pose.position.x = poz_.translation().x();
    p.pose.position.y = poz_.translation().y();
    p.pose.position.z = poz_.translation().z();
    p.pose.orientation.x = q.x();
    p.pose.orientation.y = q.y();
    p.pose.orientation.z = q.z();
    p.pose.orientation.w = q.w();
    poz_pub_->publish(p);

    geometry_msgs::msg::TransformStamped t;
    t.header = p.header;
    t.child_frame_id = lidar_cerceve_;
    t.transform.translation.x = p.pose.position.x;
    t.transform.translation.y = p.pose.position.y;
    t.transform.translation.z = p.pose.position.z;
    t.transform.rotation = p.pose.orientation;
    tf_->sendTransform(t);
  }

  enum class Durum { ARANIYOR, TAMAM, KAYIP };

  pcl::NormalDistributionsTransform<Nokta, Nokta> ndt_;
  Bulut::Ptr harita_;
  Eigen::Isometry3d poz_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d hareket_ = Eigen::Isometry3d::Identity();
  Durum durum_ = Durum::ARANIYOR;
  int64_t kotu_ = 0;
  double harita_voksel_, tarama_voksel_, maks_mesafe_, uygunluk_siniri_, arama_konum_, arama_aci_;
  double hareket_tahmini_ = 1.0;
  double zaman_asimi_ms_;
  double maks_sicrama_, maks_donus_, maks_dikey_, maks_egim_;
  double son_damga_ = 0.0;   // s: son taramanın zamanı
  int64_t kayip_sayisi_, zayif_tolerans_;
  std::vector<double> govde_min_, govde_max_;
  std::string lidar_cerceve_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr poz_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr durum_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr harita_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr tarama_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr ilk_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<LokalizasyonNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lokalizasyon"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
