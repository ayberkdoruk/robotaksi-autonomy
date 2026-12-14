# MIMARI: sistem nasıl çalışır, ne neye bağlı

Bu dosya, projeyi ilk kez gören birinin kodu taramadan
çalışabilmesi içindir. Son güncelleme: 2026-12-14. Mimari değişince burayı da güncelleyin.
Çelişki olursa **kod ve config dosyaları doğrudur**; buradaki sayılar o günün değerleridir.

Ayrıntı: kurulum [README.md](../README.md), araç başında kullanım [nasil_calisir.md](nasil_calisir.md),
arayüzün içi [kontrol_paneli_mimari.md](kontrol_paneli_mimari.md), her paketin kendi README'si.
[Değişiklik geçmişi](https://github.com/ayberkdoruk/robotaksi-autonomy/commits/main/).

## 1. Özet

ZBEÜ OVAT robotaksi aracı. Ubuntu 24.04, ROS 2 Jazzy, C++17 düğümler, Python (PyQt5) arayüz. Kod Türkçe adlandırılır.
Sensörler: RoboSense Helios 32 LiDAR (Ethernet, 10 Hz), isteğe bağlı ZED 2 (USB 3). Araca komut: USB'den Teensy.
Enkoder, GPS ve teker açısı sensörü **yok**.

Rotalı ve rotasız sürüşte otonom direksiyon, gaz ve fren komutunu `surus_karar` paketindeki `mutex_node` verir. Kaçış kapalıyken rotasız modda düz direksiyon veya seçili yön tutma kaynağı kullanılır. Rotalı modda `rota_takip`, haritadaki konuma göre direksiyon açısı ve gerektiğinde durma isteği gönderir. İki mod da aynı engel ve yaya frenini kullanır.

LiDAR fiziksel engellerin yerini, mesafesini ve yaklaşma hızını ölçer. İnsan boyundaki bir cisim de LiDAR için engeldir. Yaya sınıfını ZED'in görüntü modeli belirler. `zed_alan_node` seçili açı, mesafe ve yol koridoru içinde kalan yayaları bildirir. `zed:=false` seçilirse yalnız LiDAR engel koruması kullanılır. Varsayılan davranış engelin önünde durmaktır.

`lidar_surus.launch.py` içinde `ayrim:=true` seçildiğinde `engel_ayirici_node` her LiDAR turunda ZED gözlemleriyle eşleştirdiği sınıfları yayınlar. RViz kırmızıyla yayayı, turuncuyla engeli, griyle belirsiz nesneyi gösterir. Tek başına bu seçim sürüş kararını değiştirmez. Duran yan nesneleri yayınlayan ek alan LiDAR'dan 12 m ileri ve iki yana 4,5 m uzanır. Fren kararında kullanılan `yol_uzerinde` ölçütü araç ölçülerindeki koridordan hesaplanır.

Ayrım düğümü ve hakem, her sensör akışının alım zamanı ile mesaj damgası arasındaki en küçük farkı izleyerek ek gecikmeyi ölçer. Ayrım düğümü, LiDAR ve ZED damgaları arasında bir günden az fark varsa ayrıca 0,3 sn eşleme sınırını uygular. Daha büyük farklarda donanım ve bilgisayar saatlerini bağımsız kabul eder. ZED nesne kutuları 1280 piksel genişlikten `CameraInfo` genişliğine ölçeklenir. [Ayrım ayarları](../src/algilama/fuzyon_algilama/config/engel_ayirici.yaml)

**Faz 2 kuru önizlemesi** için `rota_surus/kacis_izle.launch.py` mevcut sürüş zincirine `kacis_planlayici` ekler. Planlayıcı rotalı modda haritayı, rotasız modda `lidar_odom` içinde uzatılan bir doğruyu izler. `/nesne/odometri_durum` ICP geçerliliğini ve sıfırlama dönemini taşır. Aynı LiDAR taramasına ait konum, sınıflar, zemin dışı bulut ve engel bilgileri birleştirilir. Planlayıcı S-eğrisini ve Pure Pursuit açısını hesaplayıp 20 Hz'de `/kacis/komut` ve `/kacis/durum` yayınlar. Bu öneriler `mutex_node` tarafından kullanılmaz.

**Faz 3 entegrasyonunda** her iki başlatıcıda `kacis:=true` seçimi ayrımı açar. ZED zorunludur. `kacis_planlayici` tek başına `/rota/komut` yayınlar. Rotalı modda lokalizasyon çalışır ve `rota_takip` açılmaz. Rotasız modda sürüş etkinleştirildiğinde yeni referans oluşturulur. `RotaKomutu.kacis_durumu`, açı ve durma isteği aynı mesajla taşınır. `/kacis/durum` panel içindir. Nihai komutu yalnız `mutex_node` yayınlar.

Ayrım açıkken `engel_node` son direksiyon komutuyla ön tamponun süpürdüğü alanı hesaplar. `/engel/acil_kalkan` çıktısı mevcut `/engel/durum` korumasından bağımsızdır. Önizleme ve kaçışta kalkan ile planlayıcının dingil ölçüleri `rota_params.yaml` dosyasından alınır. Servo sınırlarından hesaplanan iki yönlü açı mevcut ayarlarla 24,8°’dir. Araçta teker açısı geri bildirimi yoktur.

## 2. Veri akışı

```mermaid
flowchart LR
    L[LiDAR sürücüsü] --> E[engel_node]
    L --> N[nesne_node]
    L --> K[lokalizasyon_node]
    K --> R[rota_takip]
    E -->|/engel/durum| M[mutex_node]
    N -->|/nesne/liste ve /nesne/odometri| M
    R -->|/rota/komut| M
    Z[ZED wrapper] --> Y[zed_alan_node]
    Y -->|/zed_alan/durum| M
    Z --> F[engel_ayirici_node]
    N -->|/nesne/liste| F
    Y -->|/zed_alan/durum| F
    F -->|/algilama/sinifli_gorsel| V[RViz]
    F -->|/algilama/sinifli_nesneler| C[kacis_planlayici]
    F --> M
    E -->|/engel/acil_kalkan| M
    E --> C
    N -->|odometri ve zemin dışı bulut| C
    K --> C
    C -->|kaçış seçildiyse /rota/komut| M
    Z --> T[tabela_node]
    T -->|/tabela/liste ve /tabela/gorsel| P[Panel ve RViz]
    T -->|/tabela/liste| M
    M -->|/mutex_node/durum| P
    M -->|/arac/komut| S[Seçili seri düğüm]
    S -->|USB| A[Teensy]
```

| Topic | Tip | Yazan → okuyan |
|---|---|---|
| `/rslidar_points` | PointCloud2 | rslidar_sdk → algılama, lokalizasyon, kayıt |
| `/engel/durum` | EngelDurumu | engel_node → mutex_node, arayüz (GUVENLI / DIKKAT / DUR, `mesafe`, `kor`) |
| `/nesne/liste` | NesneDizisi | nesne_node → mutex_node, arayüz |
| `/algilama/sinifli_nesneler` | SinifliNesneDizisi | engel_ayirici_node → panel, kaçış planlayıcısı ve hakem. Boş listede de `kamera_gecerli` ve `konumsuz_yaya` yayınlanır. |
| `/nesne/odometri` | Odometry | nesne_node → mutex_node (`yon_tutma: lidar`) |
| `/zed_alan/durum` | KameraAlanDurumu | zed_alan_node → mutex_node, arayüz |
| `/tabela/liste`, `/tabela/gorsel` | TabelaDizisi, Image | tabela_node → mutex_node (liste), arayüz ve RViz |
| `/lokalizasyon/poz`, `/lokalizasyon/durum` | PoseStamped (`harita`), String | lokalizasyon_node → rota_takip, arayüz. TF `harita → rslidar` |
| `/initialpose` | PoseWithCovarianceStamped | arayüz / RViz → lokalizasyon_node |
| `/rota/komut` | RotaKomutu | rota_takip veya kacis_planlayici → mutex_node, arayüz (direksiyon açısı, durma isteği, sebep ve kaçış durumu) |
| `/engel/acil_kalkan` | AcilKalkan | engel_node → planlayıcı, mutex_node ve kontrol_paneli |
| `/kacis/durum` | String | kacis_planlayici → panelde kuru önizleme |
| `/kacis/komut` | RotaKomutu | Yalnız kuru önizleme |
| `/rota/durum` | String | rota_takip → arayüz |
| `/arac/komut` | AracKomutu | mutex_node → seri düğüm |
| `/arac/gonderilen` | AracKomutu | seri düğüm → arayüz (Teensy'ye gerçekten giden) |
| `/arac/baglanti`, `/arac/otonom` | Bool (latched) | eski_seri_node → arayüz |
| `/mutex_node/durum` | String `AD` / `AD: sebep` | mutex_node → arayüz, eski_seri_node, zed_alan_node |

LiDAR çerçevesinde (`rslidar`) x ileri, y sol, z yukarıdır. LiDAR mesafeleri sensörden, paneldeki engel mesafesi ön tampondan ölçülür. Aradaki fark `lidar_on_tampon` ayarıyla belirlenir (0,60 m). ZED, yaya koridoru açıkken kameradan ileri yöndeki mesafeyi bildirir.

## 3. Paketler (`src/`)

| Paket | Ne yapar | Bağımlı olduğu |
|---|---|---|
| `ortak/robotaksi_msgs` | Ortak mesajlar | — |
| `ortak/robotaksi_baslat` | ROS ortamı, `arac_olculeri.yaml`, `lidar_surucu.yaml`, `olculer.py` (ölçü → parametre), `lidar_yon_ayari` | — |
| `surucular/rslidar_sdk`, `rslidar_msg` | Dış depo (git'te yok; `robotaksi.repos` + `yamalar/`, `scripts/dis_depolari_cek.sh`) | — |
| `algilama/lidar_algilama` | `engel_node`, `nesne_node` (algoritmalar `src/nesne/`, ROS'tan bağımsız) | msgs, baslat |
| `algilama/zed_algilama` | `zed_alan_node`: seçili alanda yaya; kör kamera | msgs, `zed_msgs` |
| `algilama/tabela_algilama` | `tabela_node`: ZED görüntüsü + derinlikten YOLO (`best.pt`, 25 sınıf) ile tabela algılama | msgs |
| `arac/arac_haberlesme` | `eski_seri_node` (varsayılan), `serial_comm_node` (5 byte firmware), `gamepad_node` | msgs |
| `surus/lidar_surus` | Ortak sürüş launch dosyası | surus_karar, baslat, lidar_algilama, zed_algilama, tabela_algilama, arac_haberlesme |
| `surus/surus_karar` | Ortak otonom karar düğümü (`mutex_node`) | msgs |
| `surus/rota_surus` | `lokalizasyon_node`, `rota_takip`, `kacis_planlayici`, `harita_hazirla` | msgs, lidar_surus |
| `araclar/slam_kayit` | Ham SLAM kaydı, GLIM ayarları | rslidar_sdk, baslat, zed_wrapper (isteğe bağlı) |
| `araclar/kontrol_paneli` | **Güncel arayüz**, 4 sekme (Python, `scripts/panel/`) | baslat, msgs, lidar_surus, rota_surus, slam_kayit |

`lidar_surus.launch.py`, algılamayı, `mutex_node` düğümünü, seri sürücüyü ve seçilen görüntüleme araçlarını başlatır. `rota_surus.launch.py` aynı başlatıcıyı `yon_tutma:=rota` ile kullanır, ayrıca lokalizasyonu ve rota takipçisini açar. ZED seçiliyse wrapper ortamı (`~/ros2_ws`) araç çalışma alanından önce yüklenir.

## 4. Otonom sürüş kararı

Rotalı sürüşte `lokalizasyon_node` ve `rota_takip` aynı `zaman_asimi` değerini kullanır (varsayılan 0,5 sn). Konum hesabı bu süreye ulaşırsa düğüm sonucu sonraki taramanın başlangıç tahmininde kullanır. O turda `ZAYIF` bildirir, poz ve TF yayınlamaz.

LiDAR'ın bildirdiği çarpışma süresi yaklaşma yokken −1, tampon hizasında 0 saniyedir. Hakem ve kaçış planlayıcısı kendi koridorlarında `0 ≤ süre < carpisma_suresi_dur` aralığını tehlike sayar.

Kaçış açıkken ilk dört öncelik korunur. Ardından sırasıyla `ACIL_DUR`, `YAYA_DUR`, `ZED_DUR`, `DUR`, `KACIS_KAPALI`, `TABELA_DUR`, `KALKIS_BEKLE`, `DIKKAT` ve `GIDIYOR` değerlendirilir. `NORMAL` ve `IZLIYOR` sırasında klasik LiDAR `DUR` ve `DIKKAT` kuralları geçerlidir. `KACISTA` ve `DONUSTE` sırasında düz koridorun bu iki uyarısı manevrayı kesmez. Acil kalkan, konumu belirlenemeyen yaya ve ZED koridorundaki yaya (`ZED_DUR`) manevrada da fren yaptırır. [Kaçış kararları](../src/surus/surus_karar/src/kacis_karari.hpp)

Sürüş etkinken fren ve kalkış beklemesi boyunca geçerli direksiyon açısı uygulanır. Kaçış hedefi yaya olarak tanınırsa planlayıcı profili iptal eder ve duruş sürerken ilk fren açısını korur. Rotalı modda konum kaybolduğunda tamamlanmış ve yarım taramalar temizlenir. Konum geri gelince yeni bir tam tarama beklenir. Veri kesilirse veya geçerli yeni rota açısı yoksa son geçerli açı korunur. `BEKLIYOR` ve `SURE_DOLDU` durumlarında direksiyon düz konuma döner.

Kaçış kapalıyken `mutex_node` her 50 ms'de aşağıdaki sırayı değerlendirir. İlk karşılanan koşul kararı ve panelde görünen sebebi belirler. [Karar kodu](../src/surus/surus_karar/src/mutex_node.cpp)

| Öncelik | Durum | Kararı belirleyen koşul |
|---|---|---|
| 1 | `BEKLIYOR` | Sürüş kapalıdır. Açılışta fren uygulanır. |
| 2 | `SURE_DOLDU` | Ayarlanan azami sürüş süresi dolmuştur. |
| 3 | `VERI_YOK` | Gerekli veri eksik veya bayattır (varsayılan zaman aşımı 0,5 sn), etkin sensör kördür, yön kaynağı geçersizdir veya rota direksiyon açısı geçersizdir. |
| 4 | `ROTA_DUR` | Rota takipçisi durma ister. Örnekler arasında rota bitişi, rotadan sapma ve lokalizasyon durumunun kesilmesi vardır. |
| 5 | `DUR` | LiDAR durma bölgesinde engel bildirir veya koridordaki bir nesne durma mesafesi ya da çarpışma süresi eşiğine girer. |
| 6 | `ZED_DUR` | Seçili ZED koridorda yaya bildirir. LiDAR yolu açık görse bile yaya bildirimi boyunca fren tutulur. |
| 7 | `TABELA_DUR` | Konumdan eşlenen `dur`, `yayagecidi`, `kirmizi_isik` veya `tasitgiremez` tabelası son 1 sn içinde en az 5 gözlemle (5 FPS altında 2,5 sn içinde en az 3 gözlemle) doğrulanır ve ölçülen mesafe en fazla 3 m olur. |
| 8 | `KALKIS_BEKLE` | Sürüş etkinleştirildikten veya son durma sebebi kalktıktan sonra kalkış beklemesi sürer. |
| 9 | `DIKKAT` | LiDAR dikkat bölgesinde engel bildirir. Varsayılan ayarda gaz açıktır. |
| 10 | `GIDIYOR` | Önceki koşulların tümü geçilmiştir. Gaz açılır. |

**Tabela freni** her takip kimliği için ayrı tutulur. Sürüş açıkken `dur` ve `yayagecidi` için 3 sn (`tabela_dur_suresi`) beklendikten sonra aynı tabela görünse de kalkılabilir. `kirmizi_isik` ve `tasitgiremez` göründükçe fren sürer. Aynı kimliğin `yesil_isik` olarak bildirilmesi o ışığın frenini hemen kaldırır. Tek karelik kayıpta kimlik 1,5 sn korunur. Bu süre, yayın kesildiğinde uygulanan 0,5 sn veri zaman aşımını değiştirmez. Durdurucu kaybolduğunda kalkış için 2 sn boyunca güncel karelerde hiçbir durdurucu görülmemelidir.

ZED'in varsayılan onay süresi 0,2 sn'dir. Son yaya görüldükten sonra alan 0,5 sn boş kalınca kamera bildirimi kalkar. Başka durma sebebi yoksa `mutex_node` kalkış için ayrıca 2 sn bekler. Kamera bildirimi sürerken bu bekleme süresinin dolması araca hareket izni vermez. [ZED alan ayarları](../src/algilama/zed_algilama/config/zed_alan_params.yaml) · [Karar ayarları](../src/surus/surus_karar/config/mutex_params.yaml)

## 5. Araç / Teensy

- Araçtaki firmware **eski, tek byte** (`seri:=eski` varsayılan): 201 gaz, 202 fren, 25–165 direksiyon, 204 vites **ters çevir**.
- Otonoma her girişte vites geriye sıfırlanır; düğüm bir kez 204 gönderip ileri alır (`ileri_icin_204`).
- Direksiyon yuvarlanmaz; `eski_seri_node` histerezis uygular (son gönderilenden 2 birimden az fark gönderilmez, ~1°). Düz: `duz_direksiyon` 82. (5 byte'lık `serial_comm_node` hâlâ 5'lik bloğa yuvarlar.)
- Firmware'de zaman aşımı yok: USB koparsa **son komut sürer**. Acil durumda kumandada **SWA → MANUEL**.
- Otonom için iki şart: SWA = OTONOM ve `surus_aktif: true`.
- Aynı portu kullanan arkadaş sistemi (`~/lidar_people`) ile aynı anda açılmaz.

## 6. Ayarlar ve dosyalar

| Ne | Nerede |
|---|---|
| Araç ölçüleri, DUR / DİKKAT, koridor, kalkış süresi | `robotaksi_baslat/config/arac_olculeri.yaml` (arayüz: Araç Ayarları) |
| Ölçü → parametre hesabı | `robotaksi_baslat/olculer.py` (launch'lar ve arayüz ortak) |
| Sürüş / rota / Teensy | `mutex_params.yaml`, `rota_params.yaml`, `arac_params.yaml` |
| LiDAR takılış açısı | `robotaksi_baslat/config/lidar_surucu.yaml` (`lidar_yon_ayari` ölçüp yazar) |
| Algılama ayarları | `lidar_algilama/config/*.yaml`, üstüne varsa `~/.ros/kontrol_merkezi/son_ayarlar.yaml` (eski ayar panelinden kalan, artık yazan yok), en üstte ölçülerden hesaplananlar |
| SLAM kayıtları | `~/robotaksi_kayitlar/<TARIH_SAAT>_slam[_ad]/` (MCAP) |
| Haritalar, rotalar | `~/robotaksi_haritalar/<kayıt>_imu` ya da `_lidar`, içinde `harita.pcd`, `rotalar/<ad>.yaml` |
| Arayüz çıktısı | `~/.ros/kontrol_paneli/kontrol_paneli.log` |

Araç ölçülerinden hesaplanan LiDAR koridoru 3,00 m genişliğindedir. DUR eşiği ön tampondan 3,0 m, DİKKAT eşiği 5,0 m’dir. ZED yaya koridoru ayrı ayarlanır. Güncel genişliği 1,95 m, kameradan ileri mesafe aralığı 0,5–6,0 m’dir. [Araç ölçüleri](../src/ortak/robotaksi_baslat/config/arac_olculeri.yaml)
Ondalıklı ROS parametreleri noktalı yazılır (`3.0`).

Harita akışı: SLAM Kayıt (araç kumandayla sürülür) → Rota Planlayıcı > **Haritayı çıkar** (GLIM + `harita_hazirla`, masada, GPU) →
rota çiz → Otonom Sürüş > Rota ile. Kayıt silinse de harita ve rotaları listede kalır.

## 7. Arayüz: `kontrol_paneli`

Sekmeler `panel/moduller/`: `surus`, `slam`, `rota`, `ayarlar`. Ortak işler `panel/cekirdek/` (ROS köprüsü, süreçler, depolar, onay),
görünüm `panel/gorunum/` (tema, karar şeridi, harita ve aracın önü çizimi). Bir modül başka modülü import etmez.
- Aynı anda tek profil çalışır: `surus` | `slam` | `glim`. Sekme değişince süreç kapanmaz.
- Karar şeridi nihai kararı `/mutex_node/durum` üzerinden gösterir. Etkin kaçışta plan ve direksiyon isteği aynı `/rota/komut` mesajından okunur. Acil kalkan ayrı gösterilir.
- Rotasız görünümde düz koridorun renkli eşikleri yalnız etkin kaçışın `KACISTA` ve `DONUSTE` adımlarında gizlenir. Araç Ayarları her zaman düz koridoru gösterir.
- Bayat veri gösterilmez; kritik işlemler onay ister, **Frene al** istemez.
- Yeni sekme: `moduller/<ad>/__init__.py` + `moduller/__init__.py`'de `SIRA`.

## 8. Çalıştırma ve deneme

```bash
colcon build --symlink-install && source install/setup.bash
ros2 run kontrol_paneli kontrol_paneli                           # arayüz (masaüstü kısayolu da var)
ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false               # araçta, ZED yaya algılama açık
ros2 param set /mutex_node surus_aktif true                                 # kalk (false: fren)
# masada, gerçek kayıtla, Teensy'ye yazmadan:
ros2 run kontrol_paneli kontrol_paneli --kuru --kayittan
ros2 bag play ~/robotaksi_kayitlar/<kayıt> --topics /rslidar_points --start-offset 8.5
```
Ortam: `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, Fast DDS 16 MB profili (`robotaksi_baslat/scripts/ros_ortami.sh`).
CI sadece derler; ROS testi yok.

## 9. Çalışma kuralları

- **Sahte / sentetik sensör verisiyle test yok**; gerçek LiDAR ya da gerçek kayıt kullanılır.
- Teensy'ye yazan tek düğüm seri düğümdür; `/arac/komut` yayıncısı mutex_node’dur (≥ 10 Hz, 0.3 sn susarsa fren).
- Algılama araca komut vermez. Yeni sürüş yöntemi = `src/surus/` altında yeni paket.
- `ortak/`, `surucular/`, `arac/` herkesi etkiler; `rslidar_sdk` elle değiştirilmez, yama `surucular/yamalar/` içindedir.
- Genel belgeler `docs/` altında, paketlerin README dosyaları ilgili pakette tutulur.
- `graphify-out/` git'e girmez.

## 10. Doğrulama ve açık konular (2026-12-14)

| Konu | Durum |
|---|---|
| Merkezî karar | 13 paket derlendi. 28 Kasım LiDAR kaydıyla rotalı ve rotasız başlatıcılar kuru modda çalıştırıldı. İki çalıştırmada da `/arac/komut` konusunun tek yayıncısı `mutex_node` idi. |
| Fren davranışı | Kayıtla rotasız sürüşte engel freni, rotalı sürüşte konum bekleme freni ve veri kesildiğinde `VERI_YOK` gözlendi. |
| Sahada doğrulanacaklar | Bu kayıt ZED görüntüsü içermiyor. Canlı yaya algılaması, yeni panel ve karar düğümünün fiziksel araçtaki davranışı saha testi bekliyor. |
| SLAM kaydı, "Haritayı çıkar", kayıt silme | Arayüzden uçtan uca denenmedi |
| Ölçülmemiş değerler | `rota_birim_derece`, dingil mesafesi, LiDAR ön / arka tampon, LiDAR açısı (0 varsayılıyor) |
| Lokalizasyon | `ndt_cozunurluk` 2.0 + mantık denetimi: 28 Kasım kaydında KAYIP yok, en çok 0.24 m / 0.5°. Harita aynı kayıttan; başka gün ve araçta denenmedi |
| Virajda engel algılama | Varsayılan koridor düz ileri bakar. Kaçışta eğrisel kalkan kullanılır. Fiziksel saha testi bekleniyor. |
| LiDAR + ZED füzyonu | `engel_ayirici_node` LiDAR nesnelerini ZED gözlemleriyle eşleştiriyor. Canlı sensörlerle saha testi bekleniyor. |

## 11. Kod haritası (graphify)

İsteğe bağlıdır. Kod haritasını yenilemek (yerel): `graphify update src`, çıktı `src/graphify-out/`.
Topic bağlantıları AST'de görünmez; onlar için 2. bölüme bakın.
