#include <gtest/gtest.h>
#include <limits>
#include "kacis_karari.hpp"

using surus::Durum;
using surus::KacisKontrol;

TEST(Kacis, GecersizKomutHareketEttirmez)
{
  KacisKontrol k;
  for (const auto * ad : {"", "BILINMEYEN", "VERI_YOK", "BEKLIYOR", "ROTA_DUR", "ACIL_DUR"}) {
    EXPECT_EQ(k.sec(ad, false, 0, "").durum, Durum::VERI_YOK);
  }
  EXPECT_EQ(k.sec("NORMAL", true, 0, "").durum, Durum::VERI_YOK);
  EXPECT_EQ(k.sec("KACISTA", false, std::numeric_limits<double>::quiet_NaN(), "").durum,
    Durum::VERI_YOK);
  EXPECT_EQ(k.sec("DONUSTE", false, -32, "").durum, Durum::VERI_YOK);
}

TEST(Kacis, Oncelikler)
{
  KacisKontrol k;
  k.kalkan = k.konumsuz_yaya = k.zed_yaya = k.tabela = true;
  k.bekleme = 2;
  EXPECT_EQ(k.sec("VERI_YOK", true, 0, "").durum, Durum::VERI_YOK);
  EXPECT_EQ(k.sec("ROTA_DUR", true, 0, "").durum, Durum::ROTA_DUR);
  EXPECT_EQ(k.sec("KACIS_DUR", true, 0, "").durum, Durum::ROTA_DUR);
  EXPECT_EQ(k.sec("YAYA_DUR", true, 0, "").durum, Durum::ACIL_DUR);
  k.kalkan = false;
  EXPECT_EQ(k.sec("ACIL_DUR", true, 0, "").durum, Durum::ACIL_DUR);
  EXPECT_EQ(k.sec("DONUSTE", false, 4, "").durum, Durum::YAYA_DUR);
  k.konumsuz_yaya = false;
  EXPECT_EQ(k.sec("YAYA_DUR", true, 0, "").durum, Durum::YAYA_DUR);
  EXPECT_EQ(k.sec("KACIS_KAPALI", true, 0, "").durum, Durum::ZED_DUR);
  k.zed_yaya = false;
  EXPECT_EQ(k.sec("ZED_DUR", true, 0, "").durum, Durum::ZED_DUR);
  EXPECT_EQ(k.sec("KACIS_KAPALI", true, 0, "").durum, Durum::KACIS_KAPALI);
  EXPECT_EQ(k.sec("KACISTA", false, 4, "").durum, Durum::TABELA_DUR);
  k.tabela = false;
  EXPECT_EQ(k.sec("KACISTA", false, 4, "").durum, Durum::KALKIS_BEKLE);
  k.bekleme = 0;
  EXPECT_EQ(k.sec("KACISTA", false, 4, "soldan").sebep, "soldan");
}

TEST(Kacis, AktifYolVeDuzKoridor)
{
  for (const auto * ad : {"NORMAL", "IZLIYOR", "KACISTA", "DONUSTE"}) {
    KacisKontrol k;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, Durum::GIDIYOR);
    const bool duz = std::string(ad) == "NORMAL" || std::string(ad) == "IZLIYOR";
    k.lidar_dikkat = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, duz ? Durum::DIKKAT : Durum::GIDIYOR);
    k.bekleme = 1.0;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, Durum::KALKIS_BEKLE);
    k.lidar_dur = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, duz ? Durum::DUR : Durum::KALKIS_BEKLE);
    k.bekleme = 0.0;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, duz ? Durum::DUR : Durum::GIDIYOR);
    k.ttc = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, duz ? Durum::ACIL_DUR : Durum::GIDIYOR);
    k.ttc = false;
    k.zed_yaya = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, Durum::ZED_DUR);
    k.konumsuz_yaya = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, Durum::YAYA_DUR);
    k.kalkan = true;
    EXPECT_EQ(k.sec(ad, false, 1, "").durum, Durum::ACIL_DUR);
  }
}
