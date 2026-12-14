#include <gtest/gtest.h>
#include "acil_kalkan.hpp"

const kalkan::Olculer olcu{1.48, 1.737, 0.60, 0.725, 1.5};

TEST(Kalkan, Duz)
{
  const kalkan::Supurme k(olcu, 0.9);
  EXPECT_NEAR(k.mesafe(2.1, 0.725), 1.5, 1e-6);
  EXPECT_DOUBLE_EQ(k.mesafe(0.59, 0), 0.0);
  EXPECT_DOUBLE_EQ(k.mesafe(-olcu.lidar_arka_dingil, -olcu.yari_genislik), 0.0);
  EXPECT_DOUBLE_EQ(k.mesafe(olcu.on_tampon, olcu.yari_genislik), 0.0);
  EXPECT_TRUE(std::isinf(k.mesafe(-olcu.lidar_arka_dingil - 0.01, 0)));
  EXPECT_TRUE(std::isinf(k.mesafe(2.11, 0)));
  EXPECT_TRUE(std::isinf(k.mesafe(1, -0.73)));
}

TEST(Kalkan, OnTamponDonusu)
{
  for (double yon : {-1., 1.}) {
    const kalkan::Supurme k(olcu, yon * 30);
    EXPECT_TRUE(std::isfinite(k.mesafe(1.5, yon * 1.4)));
    EXPECT_TRUE(std::isinf(k.mesafe(1.9, 0)));
    for (double y : {-0.725, 0., 0.725}) {
      for (double s : {0., 0.75, 1.5}) {
        auto [x1, y1] = k.nokta(s, y);
        EXPECT_NEAR(k.mesafe(x1, y1), s, 1e-6);
      }
    }
  }
}

TEST(Kalkan, IcYanGovdeDonusu)
{
  for (double yon : {-1., 1.}) {
    const kalkan::Supurme k(olcu, yon * 30);
    const double s = k.mesafe(0.30, yon * 0.90);
    ASSERT_TRUE(std::isfinite(s));
    EXPECT_GT(s, 0.0);
    EXPECT_LT(s, 0.4);

    // Temas anında iç kenarda aynı yarıçapı taşıyan gövde noktasını ileri döndür.
    const double r = olcu.dingil / std::tan(kalkan::PI / 6.0);
    const double ileri = 0.30 + olcu.lidar_arka_dingil;
    const double dis = r - 0.90, ic = r - olcu.yari_genislik;
    const double x_arac = std::sqrt(ileri * ileri + dis * dis - ic * ic) - olcu.lidar_arka_dingil;
    const auto [x, y] = k.govdeNokta(s, x_arac, yon * olcu.yari_genislik);
    EXPECT_NEAR(x, 0.30, 1e-6);
    EXPECT_NEAR(y, yon * 0.90, 1e-6);
    EXPECT_DOUBLE_EQ(k.mesafe(-1.0, yon * 0.70), 0.0);
    EXPECT_TRUE(std::isinf(k.mesafe(-1.0, yon * 1.5)));
    EXPECT_TRUE(std::isinf(k.mesafe(0.30, -yon * 0.90)));
  }
}

TEST(Kalkan, KomutSecimi)
{
  using namespace std::chrono_literals;
  const auto simdi = std::chrono::steady_clock::time_point{} + 1s;
  const kalkan::Komut kacis{true, -30.0, simdi - 500ms};
  const kalkan::Komut arac{true, 10.0, simdi - 10ms};
  const kalkan::Komut gecersiz{false, 0.0, simdi};
  const kalkan::Komut bayat{true, 25.0, simdi - 501ms};
  EXPECT_EQ(kalkan::aciSec(kacis, arac, simdi, true), -30.0);
  EXPECT_EQ(kalkan::aciSec(gecersiz, arac, simdi, true), 10.0);
  EXPECT_EQ(kalkan::aciSec(bayat, arac, simdi, true), 10.0);
  EXPECT_FALSE(kalkan::aciSec(bayat, gecersiz, simdi, true));
  EXPECT_FALSE(kalkan::aciSec(gecersiz, bayat, simdi, true));
  EXPECT_FALSE(kalkan::aciSec(kacis, arac, simdi, false));
  EXPECT_EQ(kalkan::aciSec({true, 0.0, simdi}, arac, simdi, true), 0.0);
}

TEST(Kalkan, AsiriAciVeHataliOlcuGuvenligi)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double sonsuz = std::numeric_limits<double>::infinity();
  using O = kalkan::Olculer;
  for (auto alan : {&O::dingil, &O::lidar_arka_dingil, &O::on_tampon, &O::yari_genislik, &O::mesafe}) {
    for (double deger : {nan, sonsuz, -1.0}) {
      auto hatali = olcu;
      hatali.*alan = deger;
      EXPECT_THROW(kalkan::Supurme(hatali, 0.0), std::invalid_argument);
      EXPECT_DOUBLE_EQ(kalkan::azamiDerece(hatali), 0.0);
      EXPECT_FALSE(kalkan::guvenliSupurme(hatali, 0.0));
    }
  }
  for (double aci : {nan, sonsuz, 90.0, -90.0}) {
    EXPECT_THROW(kalkan::Supurme(olcu, aci), std::invalid_argument);
    EXPECT_FALSE(kalkan::guvenliSupurme(olcu, aci));
  }
  EXPECT_DOUBLE_EQ(kalkan::azamiDerece(olcu), 45.0);
  EXPECT_DOUBLE_EQ(kalkan::azamiDerece(olcu, 20.0), 20.0);
  auto genis = olcu;
  genis.yari_genislik = 2.0;
  const double sinir = kalkan::azamiDerece(genis);
  EXPECT_GT(sinir, 0.0);
  EXPECT_LT(sinir, 45.0);
  for (double yon : {-1., 1.}) {
    EXPECT_THROW(kalkan::Supurme(genis, yon * 45.0), std::invalid_argument);
    EXPECT_FALSE(kalkan::guvenliSupurme(genis, yon * 45.0));
    EXPECT_TRUE(kalkan::guvenliSupurme(genis, yon * sinir));
  }
}
