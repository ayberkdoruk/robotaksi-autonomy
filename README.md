<div align="center">

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/robotaksi.png">
  <img src="docs/images/robotaksi.gif" width="100%" alt="Robotaksi Autonomy">
</picture>

**ZBEÜ OVAT’ın Robotaksi aracı için ROS 2 yazılımı**

LiDAR ile engel takibi · ZED 2 ve YOLO26s ile tabela algılama · Haritalama ve rota takibi

[Kısa tanıtım](docs/kisaca_nedir.md) · [Mimari](docs/MIMARI.md) · [Kurulum](#-kurulum) · [Kullanım](docs/nasil_calisir.md)

[![Build](https://github.com/ayberkdoruk/robotaksi-autonomy/actions/workflows/build.yml/badge.svg)](https://github.com/ayberkdoruk/robotaksi-autonomy/actions/workflows/build.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![PCL](https://img.shields.io/badge/PCL-1.14-4CAF50)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
[![Lisans](https://img.shields.io/badge/lisans-Apache--2.0-blue)](LICENSE)

</div>

---

## ✨ Öne çıkanlar

- **İki sürüş modu** — *Rotasız:* düz gider, engelde durur, yol boşalınca kalkar. *Rota ile:* hazır haritada
  konumunu bulur (NDT), çizilmiş rotayı izler (pure pursuit), engelde durur. İkisinde de gaz / fren kararını
  `mutex_node` verir. Engelden kaçış deneysel bir özelliktir ve varsayılan olarak kapalıdır.
- **LiDAR ile algılama** — RoboSense Helios 32 bulutundan 10 Hz'te DUR / DİKKAT / GÜVENLİ kararı (`engel_node`);
  zemin ayırma, kümeleme, yönlü kutular ve takip ile hareketli nesne ve yol koridoru nesneleri (`nesne_node`).
- **ZED 2 ile alan algılama** (isteğe bağlı) — seçili alanda yaya görünce durur (`zed_alan_node`).
- **Tabela algılama** — [YOLO26s modeli](https://github.com/ayberkdoruk/yolo26-traffic-sign-detection) 25 sınıfı tanır. [`tabela_node`](src/algilama/tabela_algilama/) mesafeyi ZED derinlik haritasından hesaplar.
- **SLAM kaydı ve harita** — araçta yalnız ham kayıt (LiDAR + ZED IMU); harita masada GLIM ile çıkarılır.
- **Kontrol Merkezi** (`kontrol_paneli`) — dört sekmeli arayüz: sistemi başlat, sürüşü yönet, kayıt al, harita
  üzerinde rota çiz, araç ayarlarını değiştir.
- **Gerçek veriyle geliştirme** — her şey sahada alınan kayıtlarla (rosbag2 / MCAP) masada tekrar oynatılıp
  denenir. Sahte ya da sentetik sensör verisiyle test yapılmaz.
- **Ekip için tasarlandı** — ortak zemin (sürücüler, mesajlar, algılama) ile her ekip üyesinin kendi sürüş
  yöntemi ayrı paketlerde.

> Araçta enkoder, GPS ve teker açısı sensörü **yok**. Konum yalnız LiDAR'dan (harita eşleme) bulunur.

---

## 🖼️ Arayüz: Kontrol Merkezi

<div align="center">
<img src="docs/images/panel_otonom_surus.png" alt="Kontrol Merkezi, Otonom Sürüş sekmesi" width="100%">

<sub>Kontrol Merkezi, Otonom Sürüş sekmesi: sürüş hazırlığı, aracın önündeki DUR / DİKKAT bölgeleri ve direksiyon göstergesi.</sub>
</div>

Dört sekme ([`kontrol_paneli`](src/araclar/kontrol_paneli/README.md)):

| Sekme | Ne yapılır |
|---|---|
| **Otonom Sürüş** | Rotasız ya da rota ile sürüş. Bileşen seçimi (ZED, RViz), sistemi başlat / kapat, başlatma adımlarını izle, sürüşü başlat, **Frene al** (onaysız). Karar şeridinde kararın ve direksiyonun sebebi |
| **SLAM Kayıt** | ZED + LiDAR ya da yalnız LiDAR ile ham kayıt (araç kumandayla sürülür). Kayıt bitince diske düzgün yazıldığı doğrulanır |
| **Rota Planlayıcı** | Kayıtların haritaları, haritada rota çizme / kaydetme / silme. Haritası olmayan kayıt için **Haritayı çıkar** (masada, GLIM, ekran kartı) |
| **Araç Ayarları** | Durma / dikkat mesafesi, yol koridoru, yeniden kalkış süresi. Kaydet ve çalışan sisteme uygula ayrı |

<div align="center">
<img src="docs/images/panel_rota_planlayici.png" alt="Rota Planlayıcı sekmesi" width="100%">

<sub><b>Rota Planlayıcı</b> — SLAM kayıtları ve haritaları; sağda yüksekliğe göre renkli kuşbakışı nokta bulutu
haritası. Tıklayarak rota noktası eklenir.</sub>
</div>

Bayat veri gösterilmez, kritik işlemler onay ister, **Frene al** istemez. RViz'de LiDAR nesne kutuları:

<div align="center">
<img src="docs/images/rviz_nesneler.png" alt="RViz: LiDAR ile nesne kutuları, mesafeler, yelpaze ve karar" width="90%">
</div>

---

## 🏗️ Mimari

```mermaid
flowchart LR
    L[RoboSense Helios 32] -->|Ethernet| S[rslidar_sdk]
    S -->|/rslidar_points| E[engel_node]
    S -->|/rslidar_points| N[nesne_node]
    S -->|/rslidar_points| LK[lokalizasyon_node<br/>rota modu]
    Z[ZED 2] --> ZA[zed_alan_node]
    Z --> Y[tabela_node]
    Y -->|/tabela/liste| D
    LK -->|/lokalizasyon/poz| R[rota_takip]
    R -->|/rota/komut| D[mutex_node]
    E -->|/engel/durum| D
    N -->|/nesne/liste<br/>/nesne/odometri| D
    ZA -->|/zed_alan/durum| D
    D -->|/arac/komut| A[eski_seri_node<br/>arac_haberlesme]
    A -->|USB seri| T[Teensy]
    D -->|/mutex_node/durum| K[Kontrol Merkezi]
    K -.->|başlatır, ayarlar| D
```

RC kumandanın **SWA** anahtarı MANUEL / OTONOM seçimini yapar; seçimi bilgisayar değil Teensy yapar.
Algılama düğümleri araca komut vermez, sonuçlarını topic olarak yayınlar. Teensy'ye yazan tek düğüm seri
düğümdür; `/arac/komut` yayıncısı `mutex_node` düğümüdür. Algoritmalar ROS'tan bağımsız C++ modüllerindedir
([`src/nesne/`](src/algilama/lidar_algilama/src/nesne/)).

### Varsayılan karar sırası (`mutex_node`, 20 Hz, kaçış kapalı)

`BEKLIYOR` (`surus_aktif` false, açılışta hep böyle) → `SURE_DOLDU` → `VERI_YOK` (veri 0.5 sn bayat ya da LiDAR kör) →
`ROTA_DUR` → `DUR` → `ZED_DUR` → `TABELA_DUR` → `KALKIS_BEKLE` → `DIKKAT` → `GIDIYOR`. Son ikisi hariç hepsi **fren**.

- LiDAR körse veya seçili ZED körse ya da verisi kesilirse araç frende bekler.
- `DIKKAT` varsayılanda yavaşlatmaz, yalnız bildirir.
- `ROTA_DUR`: rota bitti (LiDAR son noktaya 1 m kalınca, kalıcı), konum kayıp, rotadan 5 m saptı, başlangıçta rotaya 5 m'den uzak.
- Şu an ön tampondan DUR 3.0 m, DİKKAT 5.0 m, LiDAR koridoru 3.00 m, yol boşalınca kalkış beklemesi 2 sn
  ([`arac_olculeri.yaml`](src/ortak/robotaksi_baslat/config/arac_olculeri.yaml)).

### Araç ve Teensy güvenliği

- Araçtaki firmware **eski, tek byte'lıktır** (`seri:=eski` varsayılan): 201 gaz, 202 fren, 25–165 direksiyon,
  204 vites ters çevir. Otonoma her girişte vites geriye sıfırlanır; düğüm bir kez 204 gönderip ileri alır.
- Otonom için iki şart: kumandada **SWA = OTONOM** ve `surus_aktif: true`.
- Sürüş yöntemi 0.3 sn komut göndermezse seri düğüm fren yapar.
- **Firmware'de zaman aşımı yok:** USB koparsa son komut sürer. Acil durumda kumandada **SWA → MANUEL**.
- Aynı Teensy portunu kullanan başka bir sistemle aynı anda açılmaz.

---

## 📊 Durum

Dürüst tablo: "masada" gerçek LiDAR kaydıyla, Teensy'ye yazmadan (kuru) denendi demektir.

| Bileşen | Durum |
|---|---|
| `engel_node`, `nesne_node` — engel kararı, nesne algılama ve takip | ✅ Gerçek LiDAR ve kayıtlarla çalışıyor |
| Rotasız sürüş ve arayüz | 🟡 Masada gerçek kayıtla denendi (kuru). Yeni arayüz araçta **denenmedi** |
| Rota modu (NDT konum + rota takibi) | 🟡 Önceki arayüz sürümüyle masada denendi; yeni yerleşimle denenmedi, araçta denenmedi |
| Lokalizasyon | 🟡 28 Kasım kaydında KAYIP yok, en çok 0.24 m / 0.5° sapma (harita aynı kayıttan); başka gün ve araçta denenmedi |
| SLAM kaydı, "Haritayı çıkar", kayıt silme | 🟡 Arayüzden uçtan uca denenmedi |
| Teensy entegrasyonu (`arac_haberlesme`) | 🟡 Masada (kuru) çalışıyor; araçta denenmedi |
| ZED 2 alan algılama | 🟡 Araçta denenmedi |
| Tabela algılama | 🟡 Kayıtlı görüntüde denendi. Canlı ZED ile saha testi bekliyor |
| LiDAR + ZED ile yaya ve engel ayrımı | 🟡 Yazılım entegre edildi. Canlı sensörlerle saha testi bekliyor |
| Engelden kaçış | 🟡 Varsayılan koridor düz ileri bakar. Deneysel kaçış modu araçta denenmedi |

Ölçülmemiş değerler: `rota_birim_derece`, dingil mesafesi, LiDAR ön / arka tampon mesafeleri, LiDAR takılış
açısı (0 varsayılıyor). Ayrıntılar için [mimari belgesine](docs/MIMARI.md) ve [değişiklik geçmişine](https://github.com/ayberkdoruk/robotaksi-autonomy/commits/main/) bakın.

---

## İçindekiler

- [Fikir: ortak zemin + yarışan sürüş yöntemleri](#-fikir-ortak-zemin--yarışan-sürüş-yöntemleri)
- [Katmanlar ve paketler](#-katmanlar-ve-paketler)
- [Gereksinimler](#-gereksinimler)
- [Kurulum](#-kurulum)
- [LiDAR bağlantısı](#-lidar-bağlantısı)
- [Hızlı başlangıç](#-hızlı-başlangıç)
- [Harita ve rota akışı](#️-harita-ve-rota-akışı)
- [Kendi sürüş yönteminizi ekleme](#-kendi-sürüş-yönteminizi-ekleme)
- [Yapı](#️-yapı)
- [Geliştirici](#-geliştirici)
- [Lisans](#-lisans)

---

## 💡 Fikir: ortak zemin + yarışan sürüş yöntemleri

Ekipte herkes kendi sürüş yöntemini geliştirir — biri LiDAR ile, biri kamerayla
sürer — ve en iyisi yarışmada kullanılır. Bu yüzden çalışma alanı ikiye ayrılır:

- **Ortak zemin** — herkesin kullandığı, kimsenin kendine göre değiştirmediği parçalar: sensör
  sürücüleri, araca komut katmanı, ortak mesajlar, algılama paketleri, geliştirme araçları.
- **Sürüş yöntemleri** — her biri ayrı bir paket. Sensörlerden ve algılamadan istediğini okur ve
  sürüş isteğini karar düğümüne iletir. Araç hangi yöntemin sürdüğünü bilmez; yöntemler aynı kayıt üzerinde
  oynatılıp karşılaştırılabilir.

---

## 🧱 Katmanlar ve paketler

`src/` altındaki klasörler katmanlardır (colcon paketleri alt klasörlerde de bulur). Her klasörde o
katmana ne konacağını anlatan kısa bir README var.

| Paket | Ne yapar |
|---|---|
| [`ortak/robotaksi_msgs`](src/ortak/robotaksi_msgs/) | Ortak mesajlar |
| [`ortak/robotaksi_baslat`](src/ortak/robotaksi_baslat/) | ROS ortamı, Fast DDS ayarı, `arac_olculeri.yaml`, `lidar_surucu.yaml`, `lidar_yon_ayari` |
| [`surucular/`](src/surucular/) | `rslidar_sdk`, `rslidar_msg` (dış depo, git'te yok) + [`yamalar/`](src/surucular/yamalar/) |
| [`algilama/lidar_algilama`](src/algilama/lidar_algilama/README.md) | `engel_node` (DUR / DİKKAT / GÜVENLİ), `nesne_node` (nesneler, odometri) |
| [`algilama/zed_algilama`](src/algilama/zed_algilama/README.md) | `zed_alan_node`: seçili alanda yaya; kör kamera tespiti |
| [`algilama/tabela_algilama`](src/algilama/tabela_algilama/README.md) | `tabela_node` ile tabela sınıfı ve mesafe tahmini |
| [`algilama/fuzyon_algilama`](src/algilama/fuzyon_algilama/) | `engel_ayirici_node` ile LiDAR nesnelerini ZED gözlemleriyle eşleştirme |
| [`arac/arac_haberlesme`](src/arac/arac_haberlesme/README.md) | `eski_seri_node` (varsayılan, tek byte firmware), `serial_comm_node` (5 byte firmware), `gamepad_node` |
| [`surus/lidar_surus`](src/surus/lidar_surus/README.md) | Algılama, karar ve seri sürücü için ortak launch |
| [`surus/surus_karar`](src/surus/surus_karar/README.md) | Nihai otonom direksiyon, gaz ve fren kararı (`mutex_node`) |
| [`surus/rota_surus`](src/surus/rota_surus/README.md) | `lokalizasyon_node` (NDT), `rota_takip` (pure pursuit), `harita_hazirla` |
| [`araclar/slam_kayit`](src/araclar/slam_kayit/README.md) | Ham SLAM kaydı, GLIM ayarları |
| [`araclar/kontrol_paneli`](src/araclar/kontrol_paneli/README.md) | **Güncel arayüz** (Python, PyQt5), 4 sekme |

Launch zinciri: `rota_surus.launch` → `lidar_surus.launch` → rslidar_sdk + `lidar_algilama.launch` + ZED +
`arac.launch` + RViz. ZED wrapper ayrı çalışma alanında (`~/ros2_ws`) kurulur; ortamı robotaksi_ws'ten
**önce** yüklenir.

`ortak/`, `surucular/`, `arac/` herkesi etkiler; `rslidar_sdk` elle değiştirilmez, yama `surucular/yamalar/`
içindedir.

---

## 📋 Gereksinimler

| | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 24.04 |
| ROS 2 | Jazzy (desktop kurulumu — RViz dahil) |
| Derleyici | C++17 destekli GCC |
| LiDAR | RoboSense Helios 32 |

Ek sistem paketleri:

```bash
sudo apt install python3-vcstool ros-jazzy-pcl-conversions libpcl-dev ros-jazzy-python-qt-binding python3-yaml zenity python3-pygame
```

> `zenity` sadece kayıt/oynatma betiklerinin isim sorma ve klasör seçme pencereleri için gerekir.
> LiDAR kaydı oynatmak için ayrıca `ros-jazzy-rosbag2-storage-mcap` gerekir (genelde desktop kurulumuyla gelir).

---

## 🔧 Kurulum

### 1) Depoyu klonlayın

```bash
cd ~
git clone https://github.com/ayberkdoruk/robotaksi-autonomy.git robotaksi_ws
cd ~/robotaksi_ws
```

> Çalışma alanı başka bir klasörde de olabilir: betikler kendi yerlerinden yukarı çıkarak
> çalışma alanını bulur. Aşağıdaki komutlarda `~/robotaksi_ws`'i kendi yolunuzla değiştirin.

### 2) Dış depoları (sürücüleri) çekin ve yamaları uygulayın

Sürücüler bu depoya dahil değildir. [`robotaksi.repos`](robotaksi.repos) hangi depoların hangi
sürümle çekileceğini listeler. Çekme ve yama işini tek betik yapar:

```bash
scripts/dis_depolari_cek.sh
```

Betiği tekrar çalıştırmak güvenlidir. `robotaksi.repos`'taki sabit sürüm değiştiğinde de aynı betiği
bir kez daha çalıştırın: yamayı geri alır, depoyu yeni sürüme getirir, yamayı yeniden uygular.

<details>
<summary>Betiğin yaptığı (elle yapmak isterseniz)</summary>

```bash
vcs import src < robotaksi.repos
git -C src/surucular/rslidar_sdk submodule update --init
git -C src/surucular/rslidar_sdk apply ../yamalar/rslidar_sdk_helios.patch
```

> Son satır **sadece bir kez** çalışır; ikinci kez çalıştırılırsa yama zaten uygulandığı için hata verir.

</details>

Yama, sürücüyü Helios 32'ye ayarlar (`lidar_type: RSHELIOS`, `POINT_TYPE XYZIRT`).
Başka bir RoboSense modeli için `src/surucular/rslidar_sdk/config/config.yaml` içindeki `lidar_type`'ı değiştirin.

### 3) Derleyin

```bash
cd ~/robotaksi_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### 4) Ortam değişkenlerini ayarlayın (önerilir)

Nokta bulutu mesajları ~1.5 MB'tır. Fast DDS'in varsayılan paylaşımlı bellek segmenti (512 KB) bunun
için küçük kalır ve mesajlar kaybolur. [`fastdds_buyuk_mesaj.xml`](src/ortak/robotaksi_baslat/config/fastdds_buyuk_mesaj.xml)
segmenti 16 MB yapar. `~/.bashrc` dosyanızın sonuna ekleyin:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotaksi_ws/install/setup.bash
export ROS_DOMAIN_ID=42                         # ağdaki diğer ROS bilgisayarlarından ayrı
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # sadece bu bilgisayar
export FASTRTPS_DEFAULT_PROFILES_FILE=~/robotaksi_ws/install/robotaksi_baslat/share/robotaksi_baslat/config/fastdds_buyuk_mesaj.xml
```

> `LOCALHOST`, okul / atölye ağındaki başka ROS bilgisayarlarıyla karışmayı önler. Pistte araçtaki
> bilgisayara başka bir laptoptan (ör. RViz ile) bağlanmak isterseniz **iki bilgisayarda da** bu değeri
> `SUBNET` yapın ve `ROS_DOMAIN_ID`'nin aynı olduğundan emin olun.

Masaüstü kısayollarıyla açılan betikler bu ayarları [`ros_ortami.sh`](src/ortak/robotaksi_baslat/scripts/ros_ortami.sh)
üzerinden kendileri verir.

---

## 🔌 LiDAR bağlantısı

1. LiDAR'ı güç kutusuna ve Ethernet kablosuyla bilgisayara bağlayın.
2. Bilgisayarın kablolu ağ arayüzüne LiDAR'ın veri gönderdiği adresi **sabit IP** olarak verin.
   RoboSense cihazlarında fabrika ayarı genelde LiDAR `192.168.1.200`, bilgisayar `192.168.1.102`'dir;
   cihazınızın etiketine / kılavuzuna bakın.
3. Sürücüyü tek başına açıp veri geldiğini kontrol edin:

```bash
ros2 launch rslidar_sdk start.py
```

```bash
ros2 topic hz /rslidar_points
```

Saniyede ~10 mesaj görüyorsanız bağlantı tamamdır.

---

## 🚀 Hızlı başlangıç

Terminal açmadan her şey için **Kontrol Merkezi**:

```bash
ros2 run kontrol_paneli kontrol_paneli
```

Araçta sürüş sırası: **Otonom Sürüş** → Rotasız ya da Rota ile → bileşenler → **Sistemi başlat** → adımlar ✓
olunca kumandada **SWA → OTONOM** → **Sürüşü başlat**. Acil durumda kumandada **SWA → MANUEL**.
Ayrıntılar: [`kontrol_paneli`](src/araclar/kontrol_paneli/README.md), araç başında kullanım:
[`docs/nasil_calisir.md`](docs/nasil_calisir.md).

Terminalden aracı LiDAR ile sürmek (sürücü + algılama + Teensy + `mutex_node`; araç açılışta frende):

```bash
ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false zed:=false
ros2 param set /mutex_node surus_aktif true    # kalk  (false: fren)
```

`kumanda:=false` bu araçta her zaman yazılır; ZED takılı değilse `zed:=false` da yazılır (yoksa araç
`/zed_alan/durum` gelmediği için kalkmaz).

Masada, gerçek kayıtla, Teensy'ye yazmadan:

```bash
ros2 run kontrol_paneli kontrol_paneli --kuru --kayittan
ros2 bag play ~/robotaksi_kayitlar/<kayıt> --topics /rslidar_points --start-offset 8.5   # başka terminalde
```

Ortam: `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, Fast DDS 16 MB profili (yukarıdaki kurulum
adımı). Ayrıntılar: [`lidar_surus`](src/surus/lidar_surus/README.md),
[`arac_haberlesme`](src/arac/arac_haberlesme/README.md), [`rota_surus`](src/surus/rota_surus/README.md).

---

## 🗺️ Harita ve rota akışı

1. **SLAM Kayıt** — araç kumandayla sürülür, ham kayıt alınır (`~/robotaksi_kayitlar/`).
2. **Rota Planlayıcı → Haritayı çıkar** — masada, GLIM ve `harita_hazirla` ile (ekran kartı gerekir).
   Harita ve rotalar `~/robotaksi_haritalar/` altında durur.
3. Haritaya tıklayarak rota çiz, ad ver, **Kaydet**.
4. **Otonom Sürüş → Rota ile** — harita ve rota seçilir. Konum bulunamazsa **Başlangıç yerini göster**:
   haritada aracın yerine tıkla, baktığı yöne sürükle.

Ayrıntılar: [`slam_kayit`](src/araclar/slam_kayit/README.md), [`rota_surus`](src/surus/rota_surus/README.md).

---

## 🧭 Kendi sürüş yönteminizi ekleme

1. `src/surus/` altında yönteminizi anlatan bir adla paket açın (ör. `kamera_surus`):

   ```bash
   cd ~/robotaksi_ws/src/surus
   ros2 pkg create --build-type ament_cmake kamera_surus --dependencies rclcpp robotaksi_msgs
   ```

2. Sensörlerden ve algılama paketlerinden istediğiniz topic'leri okuyun (aşağıdaki tablo).
3. Yöntemin direksiyon ve durma isteğini karar düğümüne bağlayın. Mevcut örnek `rota_takip` → `/rota/komut` → `mutex_node` zinciridir. Etkin girdinin zaman aşımını [surus_karar](src/surus/surus_karar/README.md) denetler.
4. `ortak/`, `surucular/`, `arac/` paketlerinde değişiklik gerekiyorsa ekiple konuşun — bunlar herkesin
   yöntemini etkiler.

Ayrıntılı kurallar: [`src/surus/README.md`](src/surus/README.md).

### Ortak topic'ler

Sürüş yöntemlerinin okuyabileceği / yazacağı topic'ler. Ayrıntılı alanlar mesaj dosyalarında.

| Topic | Mesaj tipi | Yayınlayan | Açıklama |
|---|---|---|---|
| `/rslidar_points` | `sensor_msgs/PointCloud2` | `rslidar_sdk` | Ham LiDAR bulutu, frame `rslidar`, ~10 Hz, SensorData QoS |
| `/engel/durum` | [`robotaksi_msgs/EngelDurumu`](src/ortak/robotaksi_msgs/msg/EngelDurumu.msg) | `engel_node` | En yakın engelin bölgesi (`GUVENLI` / `DIKKAT` / `DUR`), mesafesi, `kor`. **Sürüş komutu değildir** |
| `/nesne/liste` | [`robotaksi_msgs/NesneDizisi`](src/ortak/robotaksi_msgs/msg/NesneDizisi.msg) | `nesne_node` | Hareketli nesneler + yol koridorundaki engeller: kutu, mesafe, etiket, hız, çarpışma süresi |
| `/nesne/odometri` | `nav_msgs/Odometry` | `nesne_node` | Aracın LiDAR taramalarından bulunan hareketi |
| `/zed_alan/durum` | `robotaksi_msgs/KameraAlanDurumu` | `zed_alan_node` | ZED alanında yaya var mı |
| `/lokalizasyon/poz`, `/lokalizasyon/durum` | `PoseStamped` (`harita`), `String` | `lokalizasyon_node` | Haritadaki konum (rota modu). TF `harita → rslidar` |
| `/rota/komut`, `/rota/durum` | `robotaksi_msgs/RotaKomutu` (sola +), `String` | `rota_takip` | Rota takibinden direksiyon isteği |
| `/arac/komut` | [`robotaksi_msgs/AracKomutu`](src/ortak/robotaksi_msgs/msg/AracKomutu.msg) | `mutex_node` | Araca komut: direksiyon (25–165), gaz, fren. ≥ 10 Hz yayınlanmalı, 0.3 sn gelmezse fren |
| `/arac/gonderilen` | `robotaksi_msgs/AracKomutu` | seri düğüm | Teensy'ye gerçekten giden komut |
| `/mutex_node/durum` | `std_msgs/String` | `mutex_node` | `AD` ya da `AD: sebep` biçiminde karar |

Eksenler (LiDAR çerçevesi `rslidar`): **x ileri, y sol, z yukarı**, metre; mesajlardaki açılar radyandır.
Algılama ve `mutex_node` mesafeleri LiDAR'dan, Araç Ayarları ve arayüzdeki engel mesafesi ön tampondan ölçülür.

---

## 🗂️ Yapı

```
robotaksi_ws/
├── .github/workflows/build.yml      # her push'ta ROS 2 Jazzy üzerinde derleme (CI)
├── robotaksi.repos                  # dışarıdan çekilen depolar (sürücüler), sabit sürümle
├── scripts/
│   └── dis_depolari_cek.sh          # dış depoları çeker + yamaları uygular (tekrar çalıştırılabilir)
├── docs/                            # mimari, kullanım, katkı rehberi ve görseller
└── src/
    ├── ortak/                       # robotaksi_msgs, robotaksi_baslat
    ├── surucular/                   # rslidar_sdk, rslidar_msg (dış depo), yamalar/
    ├── arac/                        # arac_haberlesme (Teensy)
    ├── algilama/                    # lidar_algilama, zed_algilama, tabela_algilama, fuzyon_algilama
    ├── surus/                       # surus_karar, lidar_surus, rota_surus
    └── araclar/                     # kontrol_paneli, slam_kayit
```

Belgeler: [`MIMARI.md`](docs/MIMARI.md) (sistem nasıl çalışır), [`nasil_calisir.md`](docs/nasil_calisir.md)
(araç başında), [`kontrol_paneli_mimari.md`](docs/kontrol_paneli_mimari.md) (arayüzün içi).
CI yalnız derler; ROS testi yoktur.

---

## 👤 Geliştirici

**Ayberk Doruk** — [@ayberkdoruk](https://github.com/ayberkdoruk)

Katkı kuralları ve ekip çalışma düzeni için: [CONTRIBUTING.md](docs/CONTRIBUTING.md).

---

## 📄 Lisans

[Apache License 2.0](LICENSE). Dışarıdan çekilen sürücüler (`rslidar_sdk`, `rslidar_msg`) kendi
lisanslarına tabidir.
