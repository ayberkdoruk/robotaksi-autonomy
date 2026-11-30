// zed_alan_node: ZED 2'nin gördüğü yaya / araçlardan, seçilen alanın (açı + mesafe) içinde
// olanları bulur.
//
// Yayayı KENDİSİ BULMAZ: yaya ve araç kutularını ZED ROS 2 wrapper'ının nesne algılaması
// (ZED SDK, MULTI_CLASS) verir. Bu düğüm her nesnenin kameraya göre yatay açısına ve mesafesine
// bakar; sadece alanın içindekileri sayar.
//
// Girdi : /zed/zed_node/obj_det/objects             zed_msgs/ObjectsStamped (konum: kamera frame'i,
//                                                     x ileri, y sol, metre)
//         /zed/zed_node/rgb/color/rect/image        sensor_msgs/Image   (sadece çizim için)
//         /zed/zed_node/rgb/color/rect/camera_info  sensor_msgs/CameraInfo (açı çizgileri için)
//         /lidar_surus/durum                        std_msgs/String     (karar yazısı, çizim için)
// Çıktı : /zed_alan/durum   robotaksi_msgs/KameraAlanDurumu  her nesne listesinde bir kez
//         /zed_alan/gorsel  sensor_msgs/Image (bgr8)         alan + kutular + karar, gorsel_hz ile,
//                                                            sadece dinleyen varsa
//
// Alan üç şartın kesişimi:
//   - açı    : merkez_aci (0 = tam ileri, + = sol) etrafında gorus_genisligi. Görüntüde iki dikey
//              çizgi (düz bir kamerada belli bir yatay açı hep aynı dikey çizgiye düşer).
//   - koridor: koridor_genislik > 0 ise merkez_aci yönünde aracın önündeki şerit; nesnenin
//              aracın orta çizgisinden yana uzaklığı koridor_genislik / 2'den az olmalı.
//              Kamera aracın ortasında değilse kamera_sol_kayma ile düzeltilir.
//   - mesafe : min_mesafe..max_mesafe (koridor açıksa ileri, kapalıysa yatay uzaklık).
//
// Kör kamera: görüntü kor_suresi boyunca çok karanlık / çok parlak / kontrastsızsa ya da 1 sn
// gelmezse kor = true. O zaman "alan boş" bilgisine güvenilmemeli.
//
// Yanlış alarm süzgeci: alanda nesne onay_suresi boyunca kesintisiz görülmeden nesne_var true
// olmaz; alan birakma_suresi boyunca boş kalmadan false olmaz.
//
// Bütün parametreler çalışırken değiştirilebilir: ros2 param set /zed_alan <ad> <deger>

#include <rclcpp/rclcpp.hpp>
#include <robotaksi_msgs/msg/kamera_alan_durumu.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <zed_msgs/msg/objects_stamped.hpp>

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>

using robotaksi_msgs::msg::KameraAlanDurumu;
using zed_msgs::msg::Object;
using zed_msgs::msg::ObjectsStamped;

namespace
{
const cv::Scalar kKirmizi(0, 0, 255);
const cv::Scalar kYesil(0, 200, 0);
const cv::Scalar kSari(0, 220, 255);
const cv::Scalar kGri(170, 170, 170);
const cv::Scalar kBeyaz(240, 240, 240);
const cv::Scalar kSiyah(0, 0, 0);

std::string buyukHarf(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  return s;
}

// Wrapper sürümüne göre sınıf adı label ya da sublabel alanında, "Person" / "People" /
// "Vehicle" / "Car" ... olarak gelebilir.
std::string sinifi(const Object & o)
{
  const std::string l = buyukHarf(o.label);
  const std::string s = buyukHarf(o.sublabel);
  for (const std::string & a : {l, s}) {
    if (a == "PERSON" || a == "PEOPLE") {
      return "yaya";
    }
  }
  for (const std::string & a : {l, s}) {
    if (a == "VEHICLE" || a == "CAR" || a == "BUS" || a == "TRUCK" || a == "MOTORBIKE" ||
      a == "BICYCLE")
    {
      return "arac";
    }
  }
  return "";
}

// ZED takipçisi gözden kaybolan nesneyi bir süre tahminle yayınlar (tracking_state 2 SEARCHING).
// O kutu gerçek nesnenin üstünde değildir; sadece bu karede görülenler (1 OK) ya da takip
// kapalıyken gelenler (0 OFF) sayılır.
bool gercektenGorulen(const Object & o)
{
  return o.tracking_state == 0 || o.tracking_state == 1;
}
}  // namespace

class ZedAlanNode : public rclcpp::Node
{
public:
  ZedAlanNode()
  : Node("zed_alan"), saat_(RCL_STEADY_TIME)
  {
    declare_parameter<double>("merkez_aci", 0.0);        // derece, 0 = ileri, + = sol
    declare_parameter<double>("gorus_genisligi", 90.0);  // derece, toplam
    declare_parameter<double>("koridor_genislik", 1.95); // metre, 0 = koridor yok (sadece açı)
    declare_parameter<double>("kamera_sol_kayma", 0.0);  // metre, kamera aracın ortasının ne kadar solunda
    declare_parameter<double>("min_mesafe", 0.5);        // metre
    declare_parameter<double>("max_mesafe", 6.0);        // metre
    declare_parameter<bool>("yaya_kullan", true);
    declare_parameter<bool>("arac_kullan", true);
    declare_parameter<double>("onay_suresi", 0.2);       // saniye
    declare_parameter<double>("birakma_suresi", 0.5);    // saniye
    declare_parameter<int64_t>("od_image_width", 1280);  // kutuların geldiği (yakalama) genişliği
    declare_parameter<double>("gorsel_hz", 15.0);
    declare_parameter<double>("kor_karanlik", 25.0);     // ortalama parlaklık bundan azsa kör
    declare_parameter<double>("kor_parlak", 230.0);      // ortalama parlaklık bundan çoksa kör
    declare_parameter<double>("kor_kontrast", 8.0);      // parlaklığın sapması bundan azsa kör
    declare_parameter<double>("kor_suresi", 1.0);        // saniye: bu kadar sürmeden kör denmez
    const auto nesne_topic = declare_parameter<std::string>(
      "nesne_topic", "/zed/zed_node/obj_det/objects");
    const auto goruntu_topic = declare_parameter<std::string>(
      "goruntu_topic", "/zed/zed_node/rgb/color/rect/image");
    const auto bilgi_topic = declare_parameter<std::string>(
      "kamera_bilgi_topic", "/zed/zed_node/rgb/color/rect/camera_info");
    const auto surus_topic = declare_parameter<std::string>(
      "surus_durum_topic", "/lidar_surus/durum");

    durum_pub_ = create_publisher<KameraAlanDurumu>("/zed_alan/durum", 10);
    gorsel_pub_ = create_publisher<sensor_msgs::msg::Image>("/zed_alan/gorsel", 1);

    // Sadece en son mesaj önemli: kuyrukta eski kare birikmesin
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    nesne_sub_ = create_subscription<ObjectsStamped>(
      nesne_topic, qos, [this](const ObjectsStamped::SharedPtr m) {nesnelerGeldi(m);});
    goruntu_sub_ = create_subscription<sensor_msgs::msg::Image>(
      goruntu_topic, qos, [this](const sensor_msgs::msg::Image::SharedPtr m) {goruntuGeldi(*m);});
    bilgi_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      bilgi_topic, qos, [this](const sensor_msgs::msg::CameraInfo::SharedPtr m) {
        fx_ = m->k[0];
        cx_ = m->k[2];
        bilgi_genislik_ = m->width;
      });
    surus_sub_ = create_subscription<std_msgs::msg::String>(
      surus_topic, 10, [this](const std_msgs::msg::String::SharedPtr m) {
        surus_yazi_ = m->data;
        surus_zamani_ = saat_.now();
      });

    RCLCPP_INFO(get_logger(), "zed_alan hazir: %s -> /zed_alan/durum, /zed_alan/gorsel",
      nesne_topic.c_str());
  }

private:
  // Bir nesnenin alana göre yeri
  enum class Yer { ALANDA, MESAFE_DISI, DISARIDA, MESAFE_YOK, YOK_SAYILAN };

  struct Olcum
  {
    std::string sinif;  // "yaya" | "arac" | "" (kullanılmayan sınıf)
    double mesafe = std::numeric_limits<double>::infinity();
    double aci = 0.0;
    double yanal = 0.0;   // aracın orta çizgisinden yana uzaklık (+ = sol)
    Yer yer = Yer::YOK_SAYILAN;
  };

  Olcum olc(const Object & o) const
  {
    Olcum s;
    s.sinif = sinifi(o);
    const bool kullan = (s.sinif == "yaya" && get_parameter("yaya_kullan").as_bool()) ||
      (s.sinif == "arac" && get_parameter("arac_kullan").as_bool());
    if (!kullan || !gercektenGorulen(o)) {
      s.yer = Yer::YOK_SAYILAN;
      return s;
    }
    const double x = o.position[0];
    const double y = o.position[1];
    if (!std::isfinite(x) || !std::isfinite(y)) {   // derinlik yok: mesafe bilinmiyor
      s.yer = Yer::MESAFE_YOK;
      return s;
    }
    s.aci = std::atan2(y, x) * 180.0 / M_PI;
    const double merkez = get_parameter("merkez_aci").as_double();
    const double yarim = get_parameter("gorus_genisligi").as_double() / 2.0;
    const double koridor = get_parameter("koridor_genislik").as_double();
    // merkez_aci yönüne göre ileri ve yan bileşen; yan, aracın orta çizgisinden
    const double m = merkez * M_PI / 180.0;
    const double ileri = x * std::cos(m) + y * std::sin(m);
    s.yanal = y * std::cos(m) - x * std::sin(m) + get_parameter("kamera_sol_kayma").as_double();
    s.mesafe = koridor > 0.0 ? ileri : std::hypot(x, y);
    const double fark = std::remainder(s.aci - merkez, 360.0);
    if (std::abs(fark) > yarim || (koridor > 0.0 && std::abs(s.yanal) > koridor / 2.0)) {
      s.yer = Yer::DISARIDA;
    } else if (s.mesafe < get_parameter("min_mesafe").as_double() ||
      s.mesafe > get_parameter("max_mesafe").as_double())
    {
      s.yer = Yer::MESAFE_DISI;
    } else {
      s.yer = Yer::ALANDA;
    }
    return s;
  }

  void nesnelerGeldi(const ObjectsStamped::SharedPtr & m)
  {
    const rclcpp::Time simdi = saat_.now();
    son_nesneler_ = m;

    KameraAlanDurumu d;
    d.header = m->header;
    uint32_t sayi = 0;
    const Object * en_yakin = nullptr;
    Olcum en_yakin_olcum;
    for (const auto & o : m->objects) {
      const Olcum s = olc(o);
      if (s.yer != Yer::ALANDA) {
        continue;
      }
      ++sayi;
      if (!en_yakin || s.mesafe < en_yakin_olcum.mesafe) {
        en_yakin = &o;
        en_yakin_olcum = s;
      }
    }
    if (en_yakin) {   // alanda son görülen nesne (birakma_suresi boyunca da raporlanır)
      etiket_ = en_yakin_olcum.sinif;
      mesafe_ = en_yakin_olcum.mesafe;
      aci_ = en_yakin_olcum.aci;
      guven_ = en_yakin->confidence;
    }

    // Süzgeç: onay_suresi kesintisiz görülünce var, birakma_suresi boş kalınca yok
    if (sayi > 0) {
      if (!goruluyor_) {
        goruluyor_ = true;
        ilk_gorulme_ = simdi;
      }
      son_gorulme_ = simdi;
      if (!nesne_var_ && (simdi - ilk_gorulme_).seconds() >= get_parameter("onay_suresi").as_double()) {
        nesne_var_ = true;
      }
    } else {
      goruluyor_ = false;
      if (nesne_var_ &&
        (simdi - son_gorulme_).seconds() >= get_parameter("birakma_suresi").as_double())
      {
        nesne_var_ = false;
      }
    }
    if (!nesne_var_ && sayi == 0) {
      etiket_.clear();
      mesafe_ = std::numeric_limits<double>::infinity();
      aci_ = 0.0;
      guven_ = 0.0;
    }

    d.nesne_var = nesne_var_;
    d.nesne_sayisi = sayi;
    d.etiket = etiket_;
    d.mesafe = static_cast<float>(mesafe_);
    d.aci = static_cast<float>(aci_);
    d.guven = static_cast<float>(guven_);

    // Görüntü 1 sn'dir gelmiyorsa kamera kör sayılır (nesne listesi gelse bile)
    const bool goruntu_yok = goruntu_zamani_.nanoseconds() == 0 ||
      (simdi - goruntu_zamani_).seconds() > 1.0;
    d.kor = goruntu_yok || kor_;
    d.kor_sebebi = goruntu_yok ? "goruntu gelmiyor" : (kor_ ? kor_sebebi_ : "");
    d.parlaklik = static_cast<float>(parlaklik_);
    d.kontrast = static_cast<float>(kontrast_);
    durum_pub_->publish(d);
    if (d.kor != onceki_kor_) {
      if (d.kor) {
        RCLCPP_ERROR(get_logger(), "ZED KOR: %s (parlaklik %.0f, kontrast %.0f)",
          d.kor_sebebi.c_str(), parlaklik_, kontrast_);
      } else {
        RCLCPP_WARN(get_logger(), "ZED yeniden goruyor");
      }
      onceki_kor_ = d.kor;
    }

    if (nesne_var_ != onceki_nesne_var_) {
      if (nesne_var_) {
        RCLCPP_WARN(get_logger(), "ZED alaninda %s: %.1f m, %.0f derece", etiket_.c_str(), mesafe_,
          aci_);
      } else {
        RCLCPP_INFO(get_logger(), "ZED alani bos");
      }
      onceki_nesne_var_ = nesne_var_;
    }
  }

  // Görüntünün x pikselinde verilen yatay açı (derece, + = sol). fx/cx yoksa -1.
  int aciPikseli(double aci_derece, int genislik) const
  {
    if (fx_ <= 0.0 || bilgi_genislik_ == 0) {
      return -1;
    }
    // camera_info başka çözünürlükteyse ölçekle
    const double o = static_cast<double>(genislik) / bilgi_genislik_;
    const double a = std::clamp(aci_derece, -89.0, 89.0) * M_PI / 180.0;
    return static_cast<int>(std::lround(o * (cx_ - fx_ * std::tan(a))));
  }

  bool bgrYap(const sensor_msgs::msg::Image & m, cv::Mat & cikti)
  {
    namespace enc = sensor_msgs::image_encodings;
    auto * veri = const_cast<uint8_t *>(m.data.data());   // sadece okunur
    const int h = static_cast<int>(m.height);
    const int w = static_cast<int>(m.width);
    if (m.encoding == enc::BGRA8) {
      cv::cvtColor(cv::Mat(h, w, CV_8UC4, veri, m.step), cikti, cv::COLOR_BGRA2BGR);
    } else if (m.encoding == enc::RGBA8) {
      cv::cvtColor(cv::Mat(h, w, CV_8UC4, veri, m.step), cikti, cv::COLOR_RGBA2BGR);
    } else if (m.encoding == enc::BGR8) {
      cv::Mat(h, w, CV_8UC3, veri, m.step).copyTo(cikti);
    } else if (m.encoding == enc::RGB8) {
      cv::cvtColor(cv::Mat(h, w, CV_8UC3, veri, m.step), cikti, cv::COLOR_RGB2BGR);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Desteklenmeyen goruntu formati: %s", m.encoding.c_str());
      return false;
    }
    return true;
  }

  static void yazi(cv::Mat & img, const std::string & s, cv::Point p, double boy,
    const cv::Scalar & zemin, const cv::Scalar & renk)
  {
    int taban = 0;
    const cv::Size b = cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, boy, 1, &taban);
    p.x = std::clamp(p.x, 0, std::max(0, img.cols - b.width - 6));
    p.y = std::clamp(p.y, 0, std::max(0, img.rows - b.height - 6));
    cv::rectangle(img, p, {p.x + b.width + 6, p.y + b.height + 6}, zemin, cv::FILLED);
    cv::putText(img, s, {p.x + 3, p.y + b.height + 2}, cv::FONT_HERSHEY_SIMPLEX, boy, renk, 1,
      cv::LINE_AA);
  }

  // Kör kamera kontrolü: küçültülmüş gri görüntünün ortalaması ve sapması (saniyede 5 kez)
  void korKontrol(const sensor_msgs::msg::Image & m, const rclcpp::Time & simdi)
  {
    goruntu_zamani_ = simdi;
    if (kor_olcum_zamani_.nanoseconds() > 0 && (simdi - kor_olcum_zamani_).seconds() < 0.2) {
      return;
    }
    kor_olcum_zamani_ = simdi;
    namespace enc = sensor_msgs::image_encodings;
    const int kanal = (m.encoding == enc::BGRA8 || m.encoding == enc::RGBA8) ? 4 :
      (m.encoding == enc::BGR8 || m.encoding == enc::RGB8) ? 3 : 0;
    if (kanal == 0) {
      return;
    }
    auto * veri = const_cast<uint8_t *>(m.data.data());   // sadece okunur
    const cv::Mat tam(static_cast<int>(m.height), static_cast<int>(m.width),
      kanal == 4 ? CV_8UC4 : CV_8UC3, veri, m.step);
    cv::Mat kucuk, gri;
    cv::resize(tam, kucuk, cv::Size(64, 36), 0, 0, cv::INTER_AREA);
    cv::cvtColor(kucuk, gri, kanal == 4 ? cv::COLOR_BGRA2GRAY : cv::COLOR_BGR2GRAY);
    cv::Scalar ort, sapma;
    cv::meanStdDev(gri, ort, sapma);
    parlaklik_ = ort[0];
    kontrast_ = sapma[0];

    const char * sebep = parlaklik_ < get_parameter("kor_karanlik").as_double() ? "cok karanlik" :
      parlaklik_ > get_parameter("kor_parlak").as_double() ? "cok parlak" :
      kontrast_ < get_parameter("kor_kontrast").as_double() ? "kontrast yok" : "";
    if (sebep[0] == '\0') {
      kor_aday_ = false;
      kor_ = false;
      kor_sebebi_.clear();
      return;
    }
    if (!kor_aday_) {
      kor_aday_ = true;
      kor_baslangic_ = simdi;
    }
    if ((simdi - kor_baslangic_).seconds() >= get_parameter("kor_suresi").as_double()) {
      kor_ = true;
      kor_sebebi_ = sebep;
    }
  }

  void goruntuGeldi(const sensor_msgs::msg::Image & m)
  {
    const rclcpp::Time simdi = saat_.now();
    korKontrol(m, simdi);
    if (gorsel_pub_->get_subscription_count() == 0) {
      return;
    }
    const double hz = get_parameter("gorsel_hz").as_double();
    if (hz > 0.0 && gorsel_zamani_.nanoseconds() > 0 && (simdi - gorsel_zamani_).seconds() < 1.0 / hz) {
      return;
    }
    gorsel_zamani_ = simdi;

    cv::Mat img;
    if (!bgrYap(m, img)) {
      return;
    }

    // --- Alan: iki dikey çizgi, dışı karartılır
    const double merkez = get_parameter("merkez_aci").as_double();
    const double yarim = get_parameter("gorus_genisligi").as_double() / 2.0;
    const cv::Scalar alan_rengi = nesne_var_ ? kKirmizi : kYesil;
    const int sol = aciPikseli(merkez + yarim, img.cols);
    const int sag = aciPikseli(merkez - yarim, img.cols);
    if (sol >= 0) {
      cv::Mat karanlik = img.clone();
      const int a = std::clamp(sol, 0, img.cols);
      const int b = std::clamp(sag, 0, img.cols);
      if (a > 0) {
        karanlik(cv::Rect(0, 0, a, img.rows)).setTo(kSiyah);
      }
      if (b < img.cols) {
        karanlik(cv::Rect(b, 0, img.cols - b, img.rows)).setTo(kSiyah);
      }
      cv::addWeighted(karanlik, 0.45, img, 0.55, 0.0, img);
      for (const int x : {sol, sag}) {
        if (x >= 0 && x < img.cols) {
          cv::line(img, {x, 0}, {x, img.rows - 1}, alan_rengi, 2, cv::LINE_AA);
        }
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "camera_info gelmedi: alan cizgileri cizilemiyor (%s)",
        get_parameter("kamera_bilgi_topic").as_string().c_str());
    }

    // --- Kutular: kırmızı = alanda (sayılıyor), sarı = açı içinde ama mesafe dışında,
    //     gri = alan dışında / mesafesi bilinmiyor
    const bool taze = son_nesneler_ && std::abs(
      (rclcpp::Time(m.header.stamp) - rclcpp::Time(son_nesneler_->header.stamp)).seconds()) <= 0.3;
    if (taze) {
      const int od_w = std::max<int>(1, static_cast<int>(get_parameter("od_image_width").as_int()));
      const float olcek = static_cast<float>(img.cols) / od_w;
      for (const auto & o : son_nesneler_->objects) {
        const Olcum s = olc(o);
        if (s.yer == Yer::YOK_SAYILAN) {
          continue;
        }
        float x1 = 1e9f, y1 = 1e9f, x2 = -1e9f, y2 = -1e9f;
        for (const auto & c : o.bounding_box_2d.corners) {
          x1 = std::min(x1, c.kp[0] * olcek);
          y1 = std::min(y1, c.kp[1] * olcek);
          x2 = std::max(x2, c.kp[0] * olcek);
          y2 = std::max(y2, c.kp[1] * olcek);
        }
        const cv::Rect kutu = cv::Rect(cv::Point(static_cast<int>(x1), static_cast<int>(y1)),
          cv::Point(static_cast<int>(x2), static_cast<int>(y2))) & cv::Rect(0, 0, img.cols, img.rows);
        if (kutu.area() <= 0) {
          continue;
        }
        const cv::Scalar renk = s.yer == Yer::ALANDA ? kKirmizi :
          s.yer == Yer::MESAFE_DISI ? kSari : kGri;
        cv::rectangle(img, kutu, renk, s.yer == Yer::ALANDA ? 3 : 1);
        const std::string ad = s.sinif == "yaya" ? "YAYA" : "ARAC";
        const std::string etiket = s.yer == Yer::MESAFE_YOK ?
          cv::format("%s ? m %%%.0f", ad.c_str(), o.confidence) :
          cv::format("%s %.1fm yan%+.1f %%%.0f", ad.c_str(), s.mesafe, s.yanal, o.confidence);
        yazi(img, etiket, {kutu.x, kutu.y - 20}, 0.42, renk, kSiyah);
      }
    }

    // --- Üst: ZED alanı ve sürüş kararı
    std::string alan_yazi = nesne_var_ ?
      cv::format("ZED ALAN: %s %.1f m", etiket_ == "yaya" ? "YAYA" : "ARAC", mesafe_) :
      std::string(taze ? "ZED ALAN: BOS" : "ZED ALAN: nesne listesi yok");
    if (kor_) {
      alan_yazi = cv::format("ZED KOR: %s (parlaklik %.0f, kontrast %.0f) - yok sayiliyor",
        kor_sebebi_.c_str(), parlaklik_, kontrast_);
    }
    yazi(img, alan_yazi, {6, 6}, 0.55, kor_ ? kSari : (nesne_var_ ? kKirmizi : (taze ? kYesil : kGri)),
      nesne_var_ && !kor_ ? kBeyaz : kSiyah);
    const bool surus_taze = surus_zamani_.nanoseconds() > 0 && (simdi - surus_zamani_).seconds() < 1.0;
    const std::string karar = surus_taze ? surus_yazi_ : std::string("surus: veri yok");
    const bool fren = surus_taze && karar.rfind("GIDIYOR", 0) != 0 && karar.rfind("DIKKAT", 0) != 0;
    yazi(img, karar, {6, 34}, 0.5, !surus_taze ? kGri : (fren ? kKirmizi : kYesil),
      fren ? kBeyaz : kSiyah);

    // --- Alt: alan ayarı
    const double koridor = get_parameter("koridor_genislik").as_double();
    yazi(img, cv::format("alan: merkez %+.0f dr, aci %.0f dr, %s, %.1f-%.1f m", merkez, 2.0 * yarim,
      koridor > 0.0 ? cv::format("koridor %.2f m", koridor).c_str() : "koridor yok",
      get_parameter("min_mesafe").as_double(), get_parameter("max_mesafe").as_double()),
      {6, img.rows - 26}, 0.42, kSiyah, kBeyaz);

    sensor_msgs::msg::Image cikti;
    cikti.header = m.header;
    cikti.height = static_cast<uint32_t>(img.rows);
    cikti.width = static_cast<uint32_t>(img.cols);
    cikti.encoding = sensor_msgs::image_encodings::BGR8;
    cikti.is_bigendian = false;
    cikti.step = static_cast<uint32_t>(img.cols * 3);
    cikti.data.assign(img.data, img.data + img.total() * img.elemSize());
    gorsel_pub_->publish(cikti);
  }

  rclcpp::Clock saat_;   // süzgeç süreleri: duvar saati
  rclcpp::Publisher<KameraAlanDurumu>::SharedPtr durum_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr gorsel_pub_;
  rclcpp::Subscription<ObjectsStamped>::SharedPtr nesne_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr goruntu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr bilgi_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr surus_sub_;

  ObjectsStamped::SharedPtr son_nesneler_;
  bool nesne_var_ = false;
  bool onceki_nesne_var_ = false;
  bool goruluyor_ = false;
  rclcpp::Time ilk_gorulme_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time son_gorulme_{0, 0, RCL_STEADY_TIME};
  std::string etiket_;
  double mesafe_ = std::numeric_limits<double>::infinity();
  double aci_ = 0.0;
  double guven_ = 0.0;

  double fx_ = 0.0;
  double cx_ = 0.0;
  uint32_t bilgi_genislik_ = 0;
  std::string surus_yazi_;
  rclcpp::Time surus_zamani_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time gorsel_zamani_{0, 0, RCL_STEADY_TIME};

  // Kör kamera
  rclcpp::Time goruntu_zamani_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time kor_olcum_zamani_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time kor_baslangic_{0, 0, RCL_STEADY_TIME};
  bool kor_aday_ = false;
  bool kor_ = false;
  bool onceki_kor_ = false;
  std::string kor_sebebi_;
  double parlaklik_ = 0.0;
  double kontrast_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ZedAlanNode>());
  rclcpp::shutdown();
  return 0;
}
