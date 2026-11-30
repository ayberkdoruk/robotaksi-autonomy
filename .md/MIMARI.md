# MIMARI: sistem nasıl çalışır, ne neye bağlı

Bu dosya, projeyi ilk kez gören birinin (ya da yeni bir yapay zeka oturumunun) kodu taramadan
çalışabilmesi içindir. Son güncelleme: 2026-11-30. Mimari değişince burayı da güncelleyin.
Çelişki olursa **kod ve config dosyaları doğrudur**; buradaki sayılar o günün değerleridir.

Ayrıntı: kurulum [README.md](../README.md), araç başında kullanım [nasil_calisir.md](nasil_calisir.md),
arayüzün içi [kontrol_paneli_mimari.md](kontrol_paneli_mimari.md), her paketin kendi README'si.
Son değişiklikler: [en_son_ne_yapildi.md](en_son_ne_yapildi.md).

## 1. Özet

ZBEÜ OVAT robotaksi aracı. Ubuntu 24.04, ROS 2 Jazzy, C++17 düğümler, Python (PyQt5) arayüz. Kod Türkçe adlandırılır.
Sensörler: RoboSense Helios 32 LiDAR (Ethernet, 10 Hz), isteğe bağlı ZED 2 (USB 3). Araca komut: USB'den Teensy.
Enkoder, GPS ve teker açısı sensörü **yok**.

İki sürüş modu var; ikisinde de gaz / fren kararını `lidar_surus` verir:
- **Rotasız:** düz gider, engelde durur, yol boşalınca kalkar.
- **Rota ile:** hazır haritada konumunu bulur (NDT), çizilmiş rotayı izler (pure pursuit), engelde durur.

Engelin etrafından dolanma, geri gitme ve ara hız yok (gaz açık ya da kapalı).

## 2. Veri akışı

```
LiDAR ─► rslidar_sdk ─/rslidar_points─┬─► engel_node ─/engel/durum───────────────┐
                                      ├─► nesne_node ─/nesne/liste, /nesne/odometri┤
                                      └─► lokalizasyon_node (rota modu)           │
                                              │ /lokalizasyon/poz, /durum         │
                                              ▼                                   │
                        rota dosyası ─► rota_takip ─/rota/komut───────────────────┤
ZED 2 ─► zed_wrapper ─► zed_alan_node ─/zed_alan/durum────────────────────────────┤
                                                                                  ▼
        Teensy ◄─USB─ eski_seri_node ◄─/arac/komut─ lidar_surus_node ─/lidar_surus/durum─► arayüz
          ▲            (ROS adı serial_comm_node)
   RC kumanda SWA: MANUEL / OTONOM (seçimi Teensy yapar)
```

| Topic | Tip | Yazan → okuyan |
|---|---|---|
| `/rslidar_points` | PointCloud2 | rslidar_sdk → algılama, lokalizasyon, kayıt |
| `/engel/durum` | EngelDurumu | engel_node → lidar_surus, arayüz (GUVENLI / DIKKAT / DUR, `mesafe`, `kor`) |
| `/nesne/liste` | NesneDizisi | nesne_node → lidar_surus, arayüz |
| `/nesne/odometri` | Odometry | nesne_node → lidar_surus (`yon_tutma: lidar`) |
| `/zed_alan/durum` | KameraAlanDurumu | zed_alan_node → lidar_surus |
| `/lokalizasyon/poz`, `/durum` | PoseStamped (`harita`), String | lokalizasyon_node → rota_takip, arayüz. TF `harita → rslidar` |
| `/initialpose` | PoseWithCovarianceStamped | arayüz / RViz → lokalizasyon_node |
| `/rota/komut`, `/rota/durum` | RotaKomutu (sola +), String | rota_takip → lidar_surus, arayüz |
| `/arac/komut` | AracKomutu | **tek sürüş yöntemi** → seri düğüm |
| `/arac/gonderilen` | AracKomutu | seri düğüm → arayüz (Teensy'ye gerçekten giden) |
| `/arac/baglanti`, `/arac/otonom` | Bool (latched) | eski_seri_node → arayüz |
| `/lidar_surus/durum` | String `AD` / `AD: sebep` | lidar_surus → arayüz, eski_seri_node, zed_alan_node |

Eksenler (LiDAR çerçevesi `rslidar`): x ileri, y sol, z yukarı, metre. Algılama ve `lidar_surus` mesafeleri **LiDAR'dan**,
Araç Ayarları ve arayüzdeki engel mesafesi **ön tampondan** ölçülür (fark `lidar_on_tampon`, 0.60 m).

## 3. Paketler (`src/`)

| Paket | Ne yapar | Bağımlı olduğu |
|---|---|---|
| `ortak/robotaksi_msgs` | Ortak mesajlar | — |
| `ortak/robotaksi_baslat` | ROS ortamı, `arac_olculeri.yaml`, `lidar_surucu.yaml`, `olculer.py` (ölçü → parametre), `lidar_yon_ayari` | — |
| `surucular/rslidar_sdk`, `rslidar_msg` | Dış depo (git'te yok; `robotaksi.repos` + `yamalar/`, `scripts/dis_depolari_cek.sh`) | — |
| `algilama/lidar_algilama` | `engel_node`, `nesne_node` (algoritmalar `src/nesne/`, ROS'tan bağımsız) | msgs, baslat |
| `algilama/zed_algilama` | `zed_alan_node`: seçili alanda yaya / araç; kör kamera | msgs, `zed_msgs` |
| `arac/arac_haberlesme` | `eski_seri_node` (varsayılan), `serial_comm_node` (5 byte firmware), `gamepad_node` | msgs |
| `surus/lidar_surus` | Karar düğümü + ana launch | msgs, baslat, lidar_algilama, zed_algilama, arac_haberlesme |
| `surus/rota_surus` | `lokalizasyon_node`, `rota_takip`, `harita_hazirla` | msgs, lidar_surus |
| `araclar/slam_kayit` | Ham SLAM kaydı, GLIM ayarları | rslidar_sdk, baslat, zed_wrapper (isteğe bağlı) |
| `araclar/kontrol_paneli` | **Güncel arayüz**, 4 sekme (Python, `scripts/panel/`) | baslat, msgs, lidar_surus, rota_surus, slam_kayit |
| `araclar/kontrol_merkezi` | Eski arayüz + `ayar_paneli`. Yenisiyle aynı anda açmayın | lidar_algilama, msgs, baslat |

Launch zinciri (nasıl başlatılır sorusunun tek kaynağı launch'lardır):
`rota_surus.launch` → `lidar_surus.launch` → rslidar_sdk + `lidar_algilama.launch` + ZED + `arac.launch` + RViz.
ZED wrapper ayrı çalışma alanında (`~/ros2_ws`); ortamı robotaksi_ws'ten **önce** yüklenir.

## 4. Karar (`lidar_surus`, 20 Hz; ilk tutan kural)

`BEKLIYOR` (`surus_aktif` false, açılışta hep böyle) → `SURE_DOLDU` → `VERI_YOK` (veri 0.5 sn bayat ya da LiDAR kör) /
`ROTA_DUR` → `DUR` → `ZED_DUR` → `KALKIS_BEKLE` → `DIKKAT` → `GIDIYOR`. Son ikisi hariç hepsi **fren**.
- LiDAR kör = fren. ZED kör = ZED yok sayılır. ZED verisi hiç gelmiyorsa = fren (`zed:=true` iken).
- `DIKKAT` varsayılanda yavaşlatmaz, sadece bildirir (`dikkatte_gaz_kes: false`).
- `ROTA_DUR`: rota bitti (LiDAR son noktaya 1 m; kalıcı, sistem yeniden başlatılana kadar), konum kayıp, rotadan 5 m saptı, başlangıçta rotaya 5 m'den uzak.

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
| Sürüş / rota / Teensy | `lidar_surus_params.yaml`, `rota_params.yaml`, `arac_params.yaml` |
| LiDAR takılış açısı | `robotaksi_baslat/config/lidar_surucu.yaml` (`lidar_yon_ayari` ölçüp yazar) |
| Algılama ayarları (panelden) | `~/.ros/kontrol_merkezi/son_ayarlar.yaml`; ölçülerden hesaplananlar üstüne yazar |
| SLAM kayıtları | `~/robotaksi_kayitlar/<TARIH_SAAT>_slam[_ad]/` (MCAP) |
| Haritalar, rotalar | `~/robotaksi_haritalar/<kayıt>_imu` ya da `_lidar`, içinde `harita.pcd`, `rotalar/<ad>.yaml` |
| Arayüz çıktısı | `~/.ros/kontrol_paneli/kontrol_paneli.log` |

Şu an ön tampondan DUR 3.0 m, DİKKAT 5.0 m, koridor 1.95 m, kalkış beklemesi 2 sn.
Ondalıklı ROS parametreleri noktalı yazılır (`3.0`).

Harita akışı: SLAM Kayıt (araç kumandayla sürülür) → Rota Planlayıcı > **Haritayı çıkar** (GLIM + `harita_hazirla`, masada, GPU) →
rota çiz → Otonom Sürüş > Rota ile. Kayıt silinse de harita ve rotaları listede kalır.

## 7. Arayüz: `kontrol_paneli`

Sekmeler `panel/moduller/`: `surus`, `slam`, `rota`, `ayarlar`. Ortak işler `panel/cekirdek/` (ROS köprüsü, süreçler, depolar, onay),
görünüm `panel/gorunum/` (tema, karar şeridi, harita ve aracın önü çizimi). Bir modül başka modülü import etmez.
- Aynı anda tek profil çalışır: `surus` | `slam` | `glim`. Sekme değişince süreç kapanmaz.
- Karar şeridi: karar, sebebi ve direksiyonun sebebi (`moduller/surus/aciklama.py`; direksiyon sebebini `rota_takip` `/rota/komut` `sebep` alanına yazar).
- Bayat veri gösterilmez; kritik işlemler onay ister, **Frene al** istemez.
- Yeni sekme: `moduller/<ad>/__init__.py` + `moduller/__init__.py`'de `SIRA`.

## 8. Çalıştırma ve deneme

```bash
colcon build --symlink-install && source install/setup.bash
ros2 run kontrol_paneli kontrol_paneli                           # arayüz (masaüstü kısayolu da var)
ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false zed:=false      # terminalden, araçta
ros2 param set /lidar_surus surus_aktif true                                 # kalk (false: fren)
# masada, gerçek kayıtla, Teensy'ye yazmadan:
ros2 run kontrol_paneli kontrol_paneli --kuru --kayittan
ros2 bag play ~/robotaksi_kayitlar/<kayıt> --topics /rslidar_points --start-offset 8.5
```
Ortam: `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, Fast DDS 16 MB profili (`robotaksi_baslat/scripts/ros_ortami.sh`).
CI sadece derler; ROS testi yok.

## 9. Çalışma kuralları

- **Sahte / sentetik sensör verisiyle test yok**; gerçek LiDAR ya da gerçek kayıt kullanılır.
- Teensy'ye yazan tek düğüm seri düğümdür; sürüş yöntemleri yalnız `/arac/komut` yazar (≥ 10 Hz, 0.3 sn susarsa fren).
- Algılama araca komut vermez. Yeni sürüş yöntemi = `src/surus/` altında yeni paket.
- `ortak/`, `surucular/`, `arac/` herkesi etkiler; `rslidar_sdk` elle değiştirilmez, yama `surucular/yamalar/` içindedir.
- Her değişiklik `.md/en_son_ne_yapildi.md`'ye yazılır (en yeni üstte, son 20 kayıt). Yeni belge `.md/` klasörüne konur, README'ler yerinde kalır.
- Commit'lere yapay zeka imzası eklenmez. `docs/superpowers/` ve `graphify-out/` git'e girmez.

## 10. Durum ve bilinen eksikler (2026-11-30)

| Konu | Durum |
|---|---|
| Rotasız sürüş, arayüz | Masada gerçek kayıtla denendi (kuru). Yeni arayüz araçta **denenmedi** |
| Rota modu | Önceki arayüz sürümüyle masada denendi. Yeni yerleşimle çalışır hâli denenmedi |
| SLAM kaydı, "Haritayı çıkar", kayıt silme | Arayüzden uçtan uca denenmedi |
| Ölçülmemiş değerler | `rota_birim_derece`, dingil mesafesi, LiDAR ön / arka tampon, LiDAR açısı (0 varsayılıyor) |
| Lokalizasyon | `ndt_cozunurluk` 2.0 + mantık denetimi: 28 Kasım kaydında KAYIP yok, en çok 0.24 m / 0.5°. Harita aynı kayıttan; başka gün ve araçta denenmedi |
| Virajda engel algılama | Koridor düz ileri bakar, rotanın döndüğü yönü görmez |
| LiDAR + ZED füzyonu | Askıda, `git stash` içinde (yalnız geliştirme bilgisayarında) |

## 11. Kod haritası (graphify)

`/graphify` ile istendiğinde çalışır. Kod haritasını yenilemek (yerel, token harcamaz): `graphify update src`, çıktı `src/graphify-out/`.
Topic bağlantıları AST'de görünmez; onlar için 2. bölüme bakın.
