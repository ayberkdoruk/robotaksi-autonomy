#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <thread>

#include "mutex_node.hpp"

using namespace std::chrono_literals;
using Saat = std::chrono::steady_clock;
using robotaksi_msgs::msg::Tabela;
using std_msgs::msg::String;

class MutexTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void baslat(bool kacis, bool tabela = false, bool aktif = true)
  {
    // Test komutları ve sahte algılama mesajları araç konularına çıkmasın.
    std::vector<std::string> args{"--ros-args"};
    for (const std::string konu : {"/engel/durum", "/nesne/liste", "/zed_alan/durum",
      "/algilama/sinifli_nesneler", "/engel/acil_kalkan", "/rota/komut", "/tabela/liste",
      "/arac/komut", "/mutex_node/durum"})
    {
      args.insert(args.end(), {"-r", konu + ":=/test_mutex" + konu});
    }
    rclcpp::NodeOptions ayar;
    ayar.arguments(args).use_intra_process_comms(true);
    kaynak = std::make_shared<rclcpp::Node>("test_kaynak", ayar);
    ayar.parameter_overrides({
      {"surus_aktif", aktif}, {"kacis_aktif", kacis}, {"zed_kullan", kacis},
      {"yon_tutma", kacis ? "rota" : "kapali"}, {"tabela_kullan", tabela},
      {"tabela_dur_suresi", 0.25}, {"tabela_kalkis_bekleme", 0.3},
      {"kalkis_bekleme", 0.1}, {"veri_zaman_asimi", 0.25}});
    karar = std::make_shared<MutexNode>(ayar);
    engel_pub = kaynak->create_publisher<EngelDurumu>("/engel/durum", 10);
    nesne_pub = kaynak->create_publisher<NesneDizisi>("/nesne/liste", 10);
    if (kacis) {
      rota_pub = kaynak->create_publisher<RotaKomutu>("/rota/komut", 1);
      zed_pub = kaynak->create_publisher<KameraAlanDurumu>("/zed_alan/durum", 10);
      ayrim_pub = kaynak->create_publisher<SinifliNesneDizisi>("/algilama/sinifli_nesneler", 1);
      kalkan_pub = kaynak->create_publisher<AcilKalkan>("/engel/acil_kalkan", 1);
      rota.kacis_durumu = "NORMAL";
      ayrim.kamera_gecerli = true;
      kalkan.gecerli = true;
    }
    if (tabela) {
      tabela_pub = kaynak->create_publisher<TabelaDizisi>("/tabela/liste", 1);
    }
    komut_sub = kaynak->create_subscription<AracKomutu>(
      "/arac/komut", 10, [this](const AracKomutu & m) {
        komut = m;
        ++komut_no;
        if (beklenen_aci) {
          EXPECT_EQ(m.direksiyon, *beklenen_aci);
        }
      });
    durum_sub = kaynak->create_subscription<String>(
      "/mutex_node/durum", 10, [this](const String & m) {
        durum = m.data;
        ++durum_no;
      });
    executor.add_node(karar);
    executor.add_node(kaynak);
  }

  void yayinla()
  {
    engel_pub->publish(engel);
    nesne_pub->publish(nesne);
    if (kalkan_pub) {
      kalkan_pub->publish(kalkan);
      zed_pub->publish(zed);
      ayrim_pub->publish(ayrim);
      rota_pub->publish(rota);
    }
    if (tabela_pub) {
      tabelalar.header.stamp = rclcpp::Time(tabela_ns);
      tabela_pub->publish(tabelalar);
      tabela_ns += 10000000;
    }
    executor.spin_some();
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  // Hem durum hem komut yeniden yayımlanmış olmalı. İstenen süre boyunca tüm turları denetle.
  testing::AssertionResult bekle(
    const std::string & ad, bool fren, std::chrono::milliseconds koru = 0ms,
    std::chrono::milliseconds sinir = 1500ms)
  {
    const auto bitis = Saat::now() + sinir;
    std::optional<Saat::time_point> ilk;
    int onceki_komut = komut_no, onceki_durum = durum_no;
    while (Saat::now() < bitis) {
      yayinla();
      if (komut_no == onceki_komut || durum_no == onceki_durum) {
        continue;
      }
      onceki_komut = komut_no;
      onceki_durum = durum_no;
      if (durum.substr(0, durum.find_first_of(": ")) != ad || komut.fren != fren || komut.gaz == fren) {
        if (ilk) {
          break;
        }
        continue;
      }
      if (!ilk) {
        ilk = Saat::now();
      }
      if (Saat::now() - *ilk >= koru) {
        return testing::AssertionSuccess();
      }
    }
    return testing::AssertionFailure() << "Beklenen " << ad << ", son durum " << durum <<
           " fren=" << komut.fren << " gaz=" << komut.gaz;
  }

  static Tabela levha(uint64_t id, const std::string & sinif, float mesafe = 2.0f)
  {
    Tabela t;
    t.takip_id = id;
    t.sinif = sinif;
    t.mesafe = mesafe;
    return t;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<MutexNode> karar;
  rclcpp::Node::SharedPtr kaynak;
  rclcpp::Publisher<EngelDurumu>::SharedPtr engel_pub;
  rclcpp::Publisher<NesneDizisi>::SharedPtr nesne_pub;
  rclcpp::Publisher<KameraAlanDurumu>::SharedPtr zed_pub;
  rclcpp::Publisher<SinifliNesneDizisi>::SharedPtr ayrim_pub;
  rclcpp::Publisher<AcilKalkan>::SharedPtr kalkan_pub;
  rclcpp::Publisher<RotaKomutu>::SharedPtr rota_pub;
  rclcpp::Publisher<TabelaDizisi>::SharedPtr tabela_pub;
  rclcpp::Subscription<AracKomutu>::SharedPtr komut_sub;
  rclcpp::Subscription<String>::SharedPtr durum_sub;
  EngelDurumu engel;
  NesneDizisi nesne;
  KameraAlanDurumu zed;
  SinifliNesneDizisi ayrim;
  AcilKalkan kalkan;
  RotaKomutu rota;
  TabelaDizisi tabelalar;
  int64_t tabela_ns = 100000000000LL;
  AracKomutu komut;
  std::string durum;
  int komut_no = 0, durum_no = 0;
  std::optional<int> beklenen_aci;
};

TEST_F(MutexTest, ManevradaFrenVeVeriKaybiDireksiyonuDuzlemez)
{
  baslat(true);
  rota.kacis_durumu = "KACISTA";
  rota.direksiyon_derece = 20.0;
  ASSERT_TRUE(bekle("GIDIYOR", false));
  EXPECT_EQ(komut.direksiyon, 36);
  beklenen_aci = 36;
  kalkan.acil_engel_var = true;
  ASSERT_TRUE(bekle("ACIL_DUR", true, 100ms));
  kalkan.acil_engel_var = false;
  ASSERT_TRUE(bekle("KALKIS_BEKLE", true));
  ASSERT_TRUE(bekle("GIDIYOR", false));
  rota.direksiyon_derece = std::numeric_limits<float>::quiet_NaN();
  ASSERT_TRUE(bekle("VERI_YOK", true, 100ms));
  beklenen_aci.reset();
  ASSERT_TRUE(karar->set_parameter(rclcpp::Parameter("surus_aktif", false)).successful);
  ASSERT_TRUE(bekle("BEKLIYOR", true));
  EXPECT_EQ(komut.direksiyon, 82);
}

TEST_F(MutexTest, DuzYoldaLidarManevradaZed)
{
  baslat(true);
  engel.durum = EngelDurumu::DUR;
  engel.mesafe = 1.5;
  ASSERT_TRUE(bekle("DUR", true));
  EXPECT_NE(durum.find("engel 1.5 m"), std::string::npos);
  engel.durum = EngelDurumu::DIKKAT;
  ASSERT_TRUE(bekle("DIKKAT", false));
  engel.durum = EngelDurumu::DUR;
  rota.kacis_durumu = "KACISTA";
  ASSERT_TRUE(bekle("GIDIYOR", false));
  zed.nesne_var = true;
  ASSERT_TRUE(bekle("ZED_DUR", true));
}

TEST_F(MutexTest, FrendeYeniAciSinirlanirVeSaklanir)
{
  baslat(true);
  rota.kacis_durumu = "DONUSTE";
  rota.direksiyon_derece = -10.0;
  ASSERT_TRUE(bekle("GIDIYOR", false));
  EXPECT_EQ(komut.direksiyon, 105);
  kalkan.acil_engel_var = true;
  rota.direksiyon_derece = 30.0;
  ASSERT_TRUE(bekle("ACIL_DUR", true, 60ms));
  EXPECT_EQ(komut.direksiyon, AracKomutu::DIREKSIYON_SOL);
  rota.direksiyon_derece = -31.0;
  ASSERT_TRUE(bekle("VERI_YOK", true));
  EXPECT_EQ(komut.direksiyon, AracKomutu::DIREKSIYON_SOL);
  ASSERT_TRUE(karar->set_parameter(rclcpp::Parameter("azami_surus_suresi", 0.1)).successful);
  ASSERT_TRUE(bekle("SURE_DOLDU", true));
  EXPECT_EQ(komut.direksiyon, 82);
}

TEST_F(MutexTest, IzlerkenNesneMesafesiVeSebebi)
{
  baslat(true);
  rota.kacis_durumu = "IZLIYOR";
  auto & n = nesne.nesneler.emplace_back();
  n.id = 7;
  n.yol_uzerinde = true;
  n.etiket = "engel";
  n.carpisma_suresi = -1.0f;
  n.mesafe = 4.0;
  ASSERT_TRUE(bekle("DIKKAT", false));
  EXPECT_NE(durum.find("nesne #7 engel 4.0 m"), std::string::npos);
  n.mesafe = 2.0;
  ASSERT_TRUE(bekle("DUR", true));
  EXPECT_NE(durum.find("nesne #7 engel 2.0 m"), std::string::npos);

  auto & ikinci = nesne.nesneler.emplace_back();
  ikinci.yol_uzerinde = true;
  ikinci.hareketli = true;
  ikinci.mesafe = 2.5;
  ikinci.carpisma_suresi = 2.5f;
  ASSERT_TRUE(bekle("DUR", true, 100ms));
  EXPECT_NE(durum.find("nesne #7 engel 2.0 m"), std::string::npos);
  ikinci.carpisma_suresi = 0.0f;
  ASSERT_TRUE(bekle("ACIL_DUR", true));
  rota.kacis_durumu = "KACISTA";
  ASSERT_TRUE(bekle("GIDIYOR", false));
}

TEST_F(MutexTest, KacisKapaliykenCarpismaSuresiSinirlari)
{
  baslat(false);
  auto & n = nesne.nesneler.emplace_back();
  n.yol_uzerinde = true;
  n.hareketli = true;
  n.mesafe = 7.0;
  n.carpisma_suresi = -1.0f;
  ASSERT_TRUE(bekle("GIDIYOR", false));
  n.carpisma_suresi = 2.5f;
  ASSERT_TRUE(bekle("GIDIYOR", false, 100ms));
  n.carpisma_suresi = 0.0f;
  ASSERT_TRUE(bekle("DUR", true));
  EXPECT_NE(durum.find("carpisma yakin"), std::string::npos);
}

TEST_F(MutexTest, TabelaSinifiVeBekleme)
{
  baslat(false, true);
  tabelalar.tabelalar = {levha(10, "yesil_isik"), levha(11, "sagadon")};
  ASSERT_TRUE(bekle("GIDIYOR", false));
  tabelalar.tabelalar = {levha(10, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true));
  tabelalar.tabelalar = {levha(10, "yesil_isik")};
  ASSERT_TRUE(bekle("GIDIYOR", false, 0ms, 180ms));

  tabelalar.tabelalar = {levha(20, "dur")};
  const auto baslangic = Saat::now();
  ASSERT_TRUE(bekle("TABELA_DUR", true, 120ms));
  ASSERT_TRUE(bekle("GIDIYOR", false, 0ms, 300ms));
  EXPECT_GE(Saat::now() - baslangic, 250ms);
  ASSERT_TRUE(bekle("GIDIYOR", false, 300ms));
  tabelalar.tabelalar = {levha(20, "tasitgiremez"), levha(30, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true));
  tabelalar.tabelalar = {levha(20, "park"), levha(30, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true, 450ms));
}

TEST_F(MutexTest, TekKareKaybiVeKayitDongusu)
{
  baslat(false, true);
  tabelalar.tabelalar = {levha(40, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true, 100ms));
  // 3 FPS'te bir boş kare, iki gözlem arasında yaklaşık 0,67 sn bırakır.
  std::this_thread::sleep_for(330ms);
  tabelalar.tabelalar.clear();
  yayinla();
  std::this_thread::sleep_for(330ms);
  tabelalar.tabelalar = {levha(40, "kirmizi_isik", 3.5f)};
  ASSERT_TRUE(bekle("TABELA_DUR", true, 400ms));
  EXPECT_NE(durum.find("goruluyor"), std::string::npos);
  tabela_ns = 1000000000LL;
  tabelalar.tabelalar.clear();
  ASSERT_TRUE(bekle("GIDIYOR", false, 0ms, 180ms));
  tabelalar.tabelalar = {levha(40, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true));
  tabelalar.tabelalar.clear();
  ASSERT_TRUE(bekle("TABELA_DUR", true, 150ms));
  ASSERT_TRUE(bekle("GIDIYOR", false));
}

TEST_F(MutexTest, KapaliykenSureBirikmez)
{
  baslat(false, true, false);
  tabelalar.tabelalar = {levha(50, "yayagecidi")};
  ASSERT_TRUE(bekle("BEKLIYOR", true, 350ms));
  ASSERT_TRUE(karar->set_parameter(rclcpp::Parameter("surus_aktif", true)).successful);
  ASSERT_TRUE(bekle("TABELA_DUR", true, 120ms));
  ASSERT_TRUE(bekle("GIDIYOR", false));
  tabelalar.tabelalar = {levha(50, "kirmizi_isik")};
  ASSERT_TRUE(bekle("TABELA_DUR", true, 350ms));
}

TEST_F(MutexTest, DonmusVeSiraDisiDamgaVeriyiTazelemez)
{
  baslat(true);
  ASSERT_TRUE(bekle("GIDIYOR", false));
  engel.header.stamp.sec = 100;
  ASSERT_TRUE(bekle("GIDIYOR", false));
  engel.header.stamp.sec = 99;
  engel.header.stamp.nanosec = 900000000;
  engel.durum = EngelDurumu::DUR;
  ASSERT_TRUE(bekle("GIDIYOR", false, 80ms));
  engel.header.stamp.sec = 100;
  engel.header.stamp.nanosec = 0;
  ASSERT_TRUE(bekle("VERI_YOK", true));
  engel.header.stamp.sec = 1;
  ASSERT_TRUE(bekle("DUR", true));
  engel.header.stamp.sec = 0;
  engel.durum = EngelDurumu::GUVENLI;
  ASSERT_TRUE(bekle("GIDIYOR", false, 300ms));
}

TEST_F(MutexTest, CanliSaatteBayatOlcumReddedilir)
{
  baslat(false);
  engel.header.stamp = kaynak->now();
  ASSERT_TRUE(bekle("GIDIYOR", false));
  ASSERT_TRUE(bekle("VERI_YOK", true));
  engel.header.stamp = kaynak->now() - rclcpp::Duration::from_seconds(2);
  engel.durum = EngelDurumu::DUR;
  ASSERT_TRUE(bekle("VERI_YOK", true, 100ms, 200ms));
  engel.header.stamp = kaynak->now();
  ASSERT_TRUE(bekle("DUR", true));
}

TEST_F(MutexTest, DonanimSaatindeGecikmeVeKayitDongusu)
{
  baslat(false);
  engel.header.stamp.sec = 1483228800;
  ASSERT_TRUE(bekle("GIDIYOR", false));
  ASSERT_TRUE(bekle("VERI_YOK", true, 400ms));
  // Damga ilerlese bile akış artık yarım saniyeden fazla geride.
  engel.header.stamp.nanosec = 50000000;
  engel.durum = EngelDurumu::DUR;
  ASSERT_TRUE(bekle("VERI_YOK", true, 100ms, 220ms));
  engel.header.stamp.sec += 1;
  ASSERT_TRUE(bekle("DUR", true));
  engel.header.stamp.sec -= 10;
  engel.durum = EngelDurumu::GUVENLI;
  ASSERT_TRUE(bekle("GIDIYOR", false));
}

TEST_F(MutexTest, SensorDamgalariBagimsizIzlenir)
{
  baslat(true);
  ASSERT_TRUE(bekle("GIDIYOR", false));
  for (auto * damga : {&nesne.header.stamp, &zed.header.stamp, &ayrim.header.stamp,
    &kalkan.header.stamp})
  {
    damga->sec = 50;
    ASSERT_TRUE(bekle("GIDIYOR", false, 100ms));
    ASSERT_TRUE(bekle("VERI_YOK", true));
    damga->sec = 0;
    ASSERT_TRUE(bekle("GIDIYOR", false));
  }
}
