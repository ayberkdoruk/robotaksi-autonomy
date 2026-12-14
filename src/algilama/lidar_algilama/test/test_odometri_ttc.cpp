#include <limits>

#include <gtest/gtest.h>

#include "nesne/odometri.hpp"
#include "nesne/tipler.hpp"

TEST(Odometri, BesArdisikHataSonrasiSifirlandi)
{
  nesne::LidarOdometri odometri;
  nesne::Bulut ilk, ikinci;
  // 100 eşleşme, iki tarama arasında araç 5 cm ilerliyor.
  for (int x = 1; x <= 10; ++x) {
    for (int y = -5; y < 5; ++y) {
      ilk.push_back(nesne::Nokta(x, y, 0.5f));
      ikinci.push_back(nesne::Nokta(x - 0.05f, y, 0.5f));
    }
  }
  ASSERT_TRUE(odometri.guncelle(ilk, 1.0).gecerli);
  const auto hareket = odometri.guncelle(ikinci, 1.1);
  ASSERT_TRUE(hareket.gecerli);
  ASSERT_FALSE(hareket.sifirlandi);
  ASSERT_GT(hareket.vx, 0.0f);

  const nesne::Bulut bos;
  for (int i = 1; i <= 4; ++i) {
    const auto hata = odometri.guncelle(bos, 1.1 + i * 0.1);
    EXPECT_FALSE(hata.gecerli);
    EXPECT_FALSE(hata.sifirlandi);
    EXPECT_FLOAT_EQ(hata.vx, hareket.vx);
  }
  const auto besinci = odometri.guncelle(bos, 1.6);
  EXPECT_FALSE(besinci.gecerli);
  EXPECT_TRUE(besinci.sifirlandi);
  EXPECT_FLOAT_EQ(besinci.vx, 0.0f);
  EXPECT_FLOAT_EQ(besinci.vy, 0.0f);
  EXPECT_FLOAT_EQ(besinci.wz, 0.0f);
}

TEST(Ttc, TamponOfseti)
{
  using nesne::carpismaSuresi;
  EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 1.0f, 2.60f, 0.60f), 2.0f);
  EXPECT_FLOAT_EQ(carpismaSuresi(0.40f, 1.0f, 0.40f, 0.60f), 0.0f);
  EXPECT_FLOAT_EQ(carpismaSuresi(0.60f, 1.0f, 0.0f, 0.60f), 0.0f);
  EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 0.05f, 2.60f, 0.60f), -1.0f);
  EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, -1.0f, 2.60f, 0.60f), -1.0f);
  EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 1.0f, -2.60f, 0.60f), 2.60f);
  EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 2.0f, 2.60f, -0.60f), 1.30f);
  for (float deger : {std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity()})
  {
    EXPECT_FLOAT_EQ(carpismaSuresi(deger, 1.0f, 1.0f, 0.60f), -1.0f);
    EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, deger, 1.0f, 0.60f), -1.0f);
    EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 1.0f, deger, 0.60f), -1.0f);
    EXPECT_FLOAT_EQ(carpismaSuresi(2.60f, 1.0f, 1.0f, deger), -1.0f);
  }
}
