#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace kalkan
{
constexpr double PI = 3.14159265358979323846;

struct Komut
{
  bool gecerli;
  double derece;
  std::chrono::steady_clock::time_point zaman;
};

inline std::optional<double> aciSec(
  const Komut & kacis, const Komut & arac, std::chrono::steady_clock::time_point simdi,
  bool cerceve_gecerli)
{
  if (!cerceve_gecerli) {return std::nullopt;}
  for (const auto * komut : {&kacis, &arac}) {
    if (komut->gecerli && komut->zaman <= simdi &&
      simdi - komut->zaman <= std::chrono::milliseconds(500))
    {
      return komut->derece;
    }
  }
  return std::nullopt;
}

struct Olculer
{
  double dingil, lidar_arka_dingil, on_tampon, yari_genislik, mesafe;
};

inline bool olculerGecerli(const Olculer & o)
{
  return std::isfinite(o.dingil) && o.dingil > 0.0 &&
         std::isfinite(o.lidar_arka_dingil) && o.lidar_arka_dingil >= 0.0 &&
         std::isfinite(o.on_tampon) && o.on_tampon >= 0.0 &&
         std::isfinite(o.lidar_arka_dingil + o.on_tampon) &&
         std::isfinite(o.yari_genislik) && o.yari_genislik > 0.0 &&
         std::isfinite(o.mesafe) && o.mesafe > 0.0;
}

inline double azamiDerece(const Olculer & o, double ust_sinir = 45.0)
{
  if (!olculerGecerli(o) || !std::isfinite(ust_sinir) || ust_sinir <= 0.0) {return 0.0;}
  const double sinir = std::atan2(o.dingil, o.yari_genislik) * 180.0 / PI - 0.5;
  return std::clamp(sinir, 0.0, ust_sinir);
}

// Dönüş merkezi arka dingil hizasındadır. Gövdenin her noktası bu merkez
// etrafında aynı açıyla döner. Sağ dönüşü y ekseninde yansıtarak sola indirgeme.
class Supurme
{
public:
  Supurme(const Olculer & o, double derece)
  : o_(o), kol_(o.lidar_arka_dingil + o.on_tampon), yon_(derece < 0 ? -1.0 : 1.0)
  {
    if (!olculerGecerli(o) || !std::isfinite(derece) || std::abs(derece) >= 90.0) {
      throw std::invalid_argument("Gecersiz kalkan geometrisi");
    }
    if (std::abs(derece) >= 1.0) {
      r_ = o.dingil / std::tan(std::abs(derece) * PI / 180.0);
      if (!std::isfinite(r_) || r_ <= o.yari_genislik) {
        throw std::invalid_argument("Gecersiz kalkan donus yaricapi");
      }
    }
  }

  bool duz() const {return r_ == 0.0;}

  // s: arka dingilin katettiği yay uzunluğu. Gövde koordinatları LiDAR'a göre.
  std::pair<double, double> govdeNokta(double s, double x_arac, double yanal) const
  {
    if (duz()) {return {x_arac + s, yanal};}
    const double aci = s / r_, c = std::cos(aci), t = std::sin(aci);
    const double ileri = x_arac + o_.lidar_arka_dingil, dis = r_ - yon_ * yanal;
    return {ileri * c + dis * t - o_.lidar_arka_dingil, yon_ * (r_ + ileri * t - dis * c)};
  }

  std::pair<double, double> nokta(double s, double yanal) const
  {
    return govdeNokta(s, o_.on_tampon, yanal);
  }

  double mesafe(double x, double y) const
  {
    constexpr double yok = std::numeric_limits<double>::infinity();
    constexpr double eps = 1e-6;
    if (!std::isfinite(x) || !std::isfinite(y)) {return yok;}
    const bool yanal_icinde = std::abs(y) <= o_.yari_genislik + eps;
    if (yanal_icinde && x >= -o_.lidar_arka_dingil - eps && x <= o_.on_tampon + eps) {
      return 0.0;
    }
    if (duz()) {
      const double s = x - o_.on_tampon;
      return yanal_icinde && s > 0.0 && s <= o_.mesafe + eps ? s : yok;
    }

    const double ileri = x + o_.lidar_arka_dingil, dis = r_ - yon_ * y;
    const double R2 = ileri * ileri + dis * dis;
    const double phi = std::atan2(ileri, dis);
    const double dis_ic = r_ - o_.yari_genislik, dis_dis = r_ + o_.yari_genislik;
    double en_yakin = yok;
    const auto aday = [&](double u0, double v0) {
        double aci = phi - std::atan2(u0, v0);
        if (aci < -eps) {aci += 2.0 * PI;}
        const double s = r_ * aci;
        if (s >= -eps && s <= o_.mesafe + eps) {
          en_yakin = std::min(en_yakin, std::max(0.0, s));
        }
      };

    // Noktanın dönüş merkezine uzaklığı sabit. İlk temas ön tamponda
    // veya dönüşün iç tarafındaki gövde kenarında olabilir.
    const double v0_kare = R2 - kol_ * kol_;
    if (v0_kare >= -1e-9) {
      const double v0 = std::sqrt(std::max(0.0, v0_kare));
      if (v0 >= dis_ic - eps && v0 <= dis_dis + eps) {aday(kol_, v0);}
    }
    const double u0_kare = R2 - dis_ic * dis_ic;
    if (u0_kare >= -1e-9) {
      const double u0 = std::sqrt(std::max(0.0, u0_kare));
      if (u0 >= -eps && u0 <= kol_ + eps) {aday(u0, dis_ic);}
    }
    return en_yakin;
  }

private:
  Olculer o_;
  double kol_, yon_, r_ = 0.0;
};

inline std::optional<Supurme> guvenliSupurme(const Olculer & o, double derece)
{
  try {
    return Supurme(o, derece);
  } catch (const std::invalid_argument &) {
    return std::nullopt;
  }
}
}  // namespace kalkan
