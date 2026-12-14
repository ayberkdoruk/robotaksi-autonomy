#pragma once

#include <cmath>
#include <string>

namespace surus
{
enum class Durum {
  BEKLIYOR, SURE_DOLDU, VERI_YOK, ROTA_DUR, DUR, ACIL_DUR, YAYA_DUR,
  ZED_DUR, KACIS_KAPALI, TABELA_DUR, KALKIS_BEKLE, DIKKAT, GIDIYOR
};

struct Karar
{
  Durum durum;
  std::string sebep;
};

// Aktiflik, süre, tazelik ve körlük kontrolleri bu fonksiyondan önce yapılır.
// Planlayıcı TTC ve yayayı izlenen dünya yolu üzerinde değerlendirir.
struct KacisKontrol
{
  bool kalkan = false;
  bool ttc = false;
  bool konumsuz_yaya = false;
  bool zed_yaya = false;
  bool lidar_dur = false;
  std::string lidar_sebebi;
  bool lidar_dikkat = false;
  std::string dikkat_sebebi;
  bool tabela = false;
  std::string tabela_sebebi;
  double bekleme = 0.0;

  Karar sec(const std::string & plan, bool dur, double derece, const std::string & sebep) const
  {
    const bool manevra = plan == "KACISTA" || plan == "DONUSTE";
    const bool ilerle = manevra || plan == "NORMAL" || plan == "IZLIYOR";
    const bool fren = plan == "VERI_YOK" || plan == "BEKLIYOR" || plan == "ROTA_DUR" ||
      plan == "KACIS_DUR" || plan == "ACIL_DUR" || plan == "YAYA_DUR" ||
      plan == "ZED_DUR" || plan == "KACIS_KAPALI";
    if ((dur ? !fren : !ilerle) || !std::isfinite(derece) || std::abs(derece) > 30.0) {
      return {Durum::VERI_YOK, "Geçersiz kaçış komutu"};
    }
    if (plan == "VERI_YOK" || plan == "BEKLIYOR") {
      return {Durum::VERI_YOK, sebep};
    }
    if (plan == "ROTA_DUR" || plan == "KACIS_DUR") {
      return {Durum::ROTA_DUR, sebep};
    }
    if (kalkan || plan == "ACIL_DUR" || (!manevra && ttc)) {
      return {Durum::ACIL_DUR, kalkan ? "Ön tamponun dönüş yolunda engel var" :
        "Çarpışma tehlikesi"};
    }
    if (konumsuz_yaya || plan == "YAYA_DUR") {
      return {Durum::YAYA_DUR, konumsuz_yaya ? "Yayanın konumu belirlenemedi" : sebep};
    }
    if (plan == "ZED_DUR" || zed_yaya) {
      return {Durum::ZED_DUR, "ZED koridorunda yaya var"};
    }
    if (!manevra && lidar_dur) {
      return {Durum::DUR, lidar_sebebi.empty() ? "LiDAR engel" : lidar_sebebi};
    }
    if (plan == "KACIS_KAPALI") {
      return {Durum::KACIS_KAPALI, sebep};
    }
    if (tabela) {
      return {Durum::TABELA_DUR, tabela_sebebi};
    }
    if (bekleme > 0.0) {
      return {Durum::KALKIS_BEKLE, std::to_string(static_cast<int>(std::ceil(bekleme))) + " sn"};
    }
    if (!manevra && lidar_dikkat) {
      return {Durum::DIKKAT, dikkat_sebebi.empty() ? "LiDAR dikkat" : dikkat_sebebi};
    }
    return {Durum::GIDIYOR, sebep.empty() ? "Referans çizgisi izleniyor" : sebep};
  }
};
}  // namespace surus
