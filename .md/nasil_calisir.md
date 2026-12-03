# Nasıl çalışır: LiDAR (+ ZED 2) ile sürüş (düz git, engel / yaya görünce dur)

## ▶ ARAÇ BAŞINDA: ÇALIŞTIRMA

### Başlamadan önce
1. Arkadaşın sistemi (`~/lidar_people/arac/arac_baslat.sh`) **kapalı** olsun. İkisi aynı Teensy
   portunu kullanır, aynı anda çalıştırılmaz.
2. Kablolar takılı olsun:
   - LiDAR: güç + Ethernet,
   - Teensy: USB,
   - ZED (varsa): USB 3, mavi port.
3. RC kumanda (RadioLink T8FB) açık, **SWA = MANUEL** olsun.
4. İlk deneme **teker havadayken** yapılmalı. Tekerlerin **ileri** döndüğünü gör.

### Terminal 1: sistemi aç (algılama başlar, araç frende bekler)

```bash
ros2 launch lidar_surus lidar_surus.launch.py zed:=false kumanda:=false    # ZED YOKSA
ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false               # ZED TAKILIYSA
```

Bu tek komut şunları açar: LiDAR sürücüsü, algılama (`engel_node`, `nesne_node`), varsa ZED,
Teensy bağlantısı, karar düğümü (`lidar_surus`) ve RViz. Terminalde şu satırları gör:

| Satır | Anlamı |
|---|---|
| `Arac olculeri uygulandi` ve altındaki liste | Araç ölçüleri okundu |
| `Teensy baglandi (ESKI tek byte protokol): /dev/serial/by-id/...Teensyduino...` | Teensy'ye bağlandı |
| `BEKLIYOR ... [gaz=0 fren=1]` | Sistem hazır, araç frende |

`kumanda:=false` **her zaman** yazılır. RC kumanda Teensy'ye bağlı, bilgisayar onu görmez.
`zed:=false` yazmayı unutursan ve ZED takılı değilse, araç sürekli `VERI_YOK: /zed_alan/durum
gelmiyor` der ve hiç kalkmaz. Ctrl+C ile kapatıp `zed:=false` ile yeniden aç.

### Kumanda: SWA'yı OTONOM'a al

Terminal 1'de şu satır çıkmalı:

```
Teensy OTONOM'a gecti -> FREN + VITES (204): ILERI. 1.5 sn frende bekleniyor
```

Bu satır, aracın ileri vitese alındığını gösterir. Araç hâlâ frendedir, çünkü
`surus_aktif` henüz kapalı.

### Terminal 2: otonom sürüşü başlat

```bash
ros2 param set /lidar_surus surus_aktif true
```

Araç 2 sn bekler. Yol boşsa Terminal 1'de `-> Teensy GAZ (201)` çıkar ve araç **ileri**
gider:
- Önüne engel ya da yaya gelince fren yapar (`DUR: ...`).
- Yol 2 sn boş kalınca yeniden kalkar.
- Sen durdurana kadar devam eder, süre sınırı yok.

### Durdurmak için

| Nasıl | Ne olur |
|---|---|
| Kumandada **SWA → MANUEL** (acil durumda bunu yap) | Araç hemen kumandaya geçer, kumandayla fren yap |
| Terminal 2: `ros2 param set /lidar_surus surus_aktif false` | Bilgisayar fren gönderir, araç durur |
| Terminal 1: Ctrl+C | Sistem kapanır, kapanırken fren + düz direksiyon gönderir |

**Yeniden sürmek için:** SWA → MANUEL → OTONOM, sonra `surus_aktif true`.

### Terminal 1'de neye bakacaksın

| Gördüğün | Anlamı / ne yapacaksın |
|---|---|
| SWA'yı OTONOM'a alınca `Teensy OTONOM'a gecti -> ... 204` çıkıyor | Normal yol. Araç ileri gider |
| Bu satır yok, ama `surus_aktif true` deyince `VITES (204) ... yedek yol` çıkıyor | Teensy otonoma geçtiğini bildirmiyor. Araç yine ileri gider. Ama **her sürüşten önce SWA'yı MANUEL → OTONOM al.** Bunu atlayıp SWA otonomdayken `surus_aktif`'i kapatıp açarsan araç geri kalkar |
| Araç **geri** gidiyor | Hemen SWA → MANUEL. [`arac_params.yaml`](../src/arac/arac_haberlesme/config/arac_params.yaml)'da `ileri_icin_204: false` yap ve yeniden dene (Teensy'de düzeltilmiş firmware olabilir, Bölüm 3) |
| `[TX] ESKI gaz=1 ...` var ama araç gitmiyor | SWA manuelde kalmış olabilir |
| Sürekli `VERI_YOK: ...` | Bir sensörün verisi gelmiyor. Sebebi satırda yazar (Bölüm 7) |
| Önünde kimse yokken `DUR: engel 0.4 m` | LiDAR aracın kendisini görüyor: `lidar_on_tampon` (Bölüm 4.1) |

### Terminal 3 (isteğe bağlı): izle ya da kayıt al

```bash
ros2 topic echo /lidar_surus/durum std_msgs/msg/String           # karar + sebep, satır satır
ros2 topic echo /arac/gonderilen robotaksi_msgs/msg/AracKomutu   # Teensy'ye giden gaz / fren / direksiyon
```

Sürerken kayıt almak için (sonra masada oynatıp ayar yaparız):

```bash
K=~/robotaksi_kayitlar/$(date +%F_%H-%M-%S)_surus
ros2 bag record -s mcap --storage-preset-profile zstd_fast -o $K \
  /rslidar_points /engel/durum /nesne/liste /nesne/odometri \
  /lidar_surus/durum /arac/komut /arac/gonderilen
# ZED açıksa sona ekle: /zed_alan/durum
```

Kaydı bitirmek için Ctrl+C yap ve `Recording stopped` yazana kadar bekle. Sonra, launch hâlâ
açıkken ayarları da kaydet:

```bash
ros2 param dump /lidar_surus > $K/lidar_surus_param.yaml
```

Kayıt dakikada ~450 MB yer tutar. Kısa kayıtlar al, boş yeri `df -h ~` ile kontrol et.

---

## İçindekiler

1. [Sistem nasıl çalışıyor](#1-sistem-nasıl-çalışıyor)
2. [Karar: gaz mı fren mi](#2-karar-gaz-mı-fren-mi)
3. [Teensy'ye ne gidiyor](#3-teensyye-ne-gidiyor)
4. [Ayarlar](#4-ayarlar)
5. [ZED](#5-zed)
6. [Masada deneme (kayıtla)](#6-masada-deneme-kayıtla)
7. [Sorun giderme](#7-sorun-giderme)
8. [Kurulum](#8-kurulum)

---

## 1. Sistem nasıl çalışıyor

Araç **düz gider**. Önündeki yolda engel ya da yaya görünce **fren** yapar. Yol 2 saniye boş
kalınca **yeniden kalkar**. Sen durdurana kadar böyle devam eder.

- Harita, GPS ya da şerit takibi kullanmaz. O an gördüğüne bakarak karar verir.
- Engelin etrafından dolanmaz ve geri gitmez.
- Gaz ya açık ya kapalıdır. Hızı Teensy'nin verdiği sabit gaz belirler.
- Direksiyon sabittir: `duz_direksiyon` 82 (Bölüm 4.2).

```
RoboSense Helios 32 ──Ethernet──► rslidar_sdk ──/rslidar_points──┬─► engel_node ──/engel/durum──┐
                                                                 └─► nesne_node ──/nesne/liste──┤
ZED 2 ──USB 3──► zed_wrapper ──► zed_alan ──/zed_alan/durum (varsa)────────────────────────────┤
                                                                                                ▼
                                                                                           lidar_surus
                                                                                                │ /arac/komut
RadioLink T8FB ~~RC~~► alıcı ──► Teensy ◄──USB, tek byte── serial_comm_node (eski_seri) ◄───────┘
(SWA = manuel / otonom)
```

| Düğüm | Görevi |
|---|---|
| `rslidar_sdk` | LiDAR sürücüsü. Saniyede 10 kez 360° nokta bulutu verir |
| `engel_node` | Önümdeki koridorda bir şey var mı? Kararı GÜVENLİ / DİKKAT / DUR |
| `nesne_node` | Nesneleri tek tek bulur ve takip eder. Yol koridorundaki ve hareket eden nesneleri bildirir |
| `zed_alan` | ZED görüntüsünde, seçilen alanda yaya / araç var mı (sadece ZED takılıysa) |
| `lidar_surus` | Karar düğümü: gaz mı fren mi (Bölüm 2) |
| `serial_comm_node` | Teensy'ye yazan **tek** düğüm (Bölüm 3) |

**Manuel / otonom seçimini bilgisayar değil Teensy yapar.** Teensy kumandanın **SWA (CH7)**
anahtarına bakar:
- **MANUEL:** araç RC kumandayla sürülür, bilgisayarın gönderdikleri yok sayılır.
- **OTONOM:** bilgisayarın komutu uygulanır.

Bilgisayar SWA'nın konumunu bilmez. Bu yüzden otonom için **iki şart** var: SWA = OTONOM ve
`surus_aktif true`.

### Ne neyi görüyor

LiDAR'ın x ekseni aracın önü kabul edilir. Bütün algılama iki alana bakar:

- **`engel_node`:** önde, aracın genişliği + iki yanda 0,35 m'lik bir koridor (1,95 m).
  - Koridordaki en yakın engelin mesafesine bakar ve DUR / DİKKAT / GÜVENLİ der.
  - Gürültü sayılmasın diye en az 10 nokta gerekir.
  - Zemin, kaputun önü ve dal gibi yüksek şeyler hesaba katılmaz.
- **`nesne_node`:** nesneleri kümeler, takip eder, hızını ve çarpışma süresini hesaplar.
  - Yol koridorundaki her şeyi ve hareket eden her şeyi bildirir.
  - "Yaya / engel" etiketi sadece ekranda bilgi içindir. Durma kararını etiket değil mesafe verir.
- **Kör LiDAR:** önde zemin görünmüyorsa (LiDAR'ın önü kapalı ya da LiDAR kaymışsa) araç
  fren yapar. Ekranda `VERI_YOK: LiDAR kor` yazar.

---

## 2. Karar: gaz mı fren mi

`lidar_surus` saniyede 20 kez karar verir. Tabloda yukarıdan aşağı bakılır, ilk tutan kural
geçerli olur:

| Durum | Ne zaman | Araca |
|---|---|---|
| `BEKLIYOR` | `surus_aktif` false (açılışta böyle) | fren |
| `VERI_YOK` | LiDAR / algılama / ZED verisi yarım saniyedir gelmiyor ya da LiDAR kör | fren |
| `DUR` | Engel ya da koridordaki bir nesne çok yakın, ya da ona çarpmaya 2,5 sn'den az kaldı | fren |
| `ZED_DUR` | LiDAR boş ama ZED alanında **yeni** bir yaya / araç var. 2 sn durur, sonra kalkar | fren |
| `KALKIS_BEKLE` | Son DUR'dan ya da `surus_aktif true`'dan beri 2 sn geçmedi | fren |
| `DIKKAT` | Engel DİKKAT mesafesinde | gaz |
| `GIDIYOR` | Yol boş | gaz |

**Şu anki mesafeler (LiDAR'dan):**
- **DUR 3,6 m**, yani ön tampona 3,0 m kala,
- **DİKKAT 5,6 m**, yani ön tampona 5,0 m kala.

Yaya önünde durduğu sürece araç kalkmaz. Yaya çekilince 2 sn bekler, sonra kalkar.

---

## 3. Teensy'ye ne gidiyor

Araçtaki Teensy'de **eski, tek byte'lık firmware** var. Bu yüzden `seri:=eski` varsayılandır,
yazmana gerek yok. Firmware'in anladığı byte'lar:

| Byte | Anlamı |
|---|---|
| `201` | gaz |
| `202` | fren |
| `25–165` | direksiyon (yuvarlanmaz; son gönderilenden 2 birimden az fark gönderilmez) |
| `204` | vitesi **ters çevir** (ileriyse geri, geriyse ileri) |

Düğüm saniyede 10 kez yazar.

**Vites sorunu ve çözümü.** Bu araçtaki firmware otonoma her geçişte vitesi sıfırlıyor, sıfır
da bu araçta **geri** demek. Firmware'de "ileri vites" komutu yok, 204 sadece vitesi ters
çeviriyor. Firmware hangi viteste olduğunu bilgisayara da bildirmiyor. Düğüm bu yüzden şöyle
çalışır:

1. **Normal yol.** SWA otonoma alınınca firmware seri porta `3` yazar. Düğüm bunu görünce:
   - fren gönderir,
   - **bir kez 204** gönderir, vites **ileri** olur,
   - 1,5 sn frende bekler.

   SWA otonomda kaldığı sürece `surus_aktif`'i istediğin kadar kapatıp açabilirsin, 204 tekrar
   gönderilmez. SWA manuele alınıp yeniden otonoma alınınca bu adım bir kez daha yapılır.
2. **Yedek yol.** Teensy `3` yazmazsa, düğüm `surus_aktif true` anında, araç frendeyken bir kez
   204 gönderir.

Bu davranışı [`arac_params.yaml`](../src/arac/arac_haberlesme/config/arac_params.yaml)'daki
`ileri_icin_204: true` satırı açar. Teensy'ye düzeltilmiş firmware
(`teensy_gomulu_duzeltilmis.ino`) yüklenirse bu ayar `false` yapılmalı.

**Güvenlik:**

| Durum | Ne olur |
|---|---|
| `lidar_surus` 0,3 sn komut göndermedi (çöktü, dondu) | Düğüm fren gönderir |
| Terminal 1'de Ctrl+C | Düğüm kapanırken fren + düz direksiyon gönderir |
| USB koptu | **Firmware'de zaman aşımı yok, son komut sürer.** Hemen SWA → MANUEL |

Geri vites istenirse düğüm bunu göndermez, sadece hata yazar.

Yeni (5 byte'lık) firmware yüklenirse launch'a `seri:=5byte` eklenir.

---

## 4. Ayarlar

`.yaml` dosyasını değiştirdikten sonra derlemeye gerek yok. Terminal 1'i Ctrl+C ile kapatıp
yeniden açman yeter.

### 4.1 Araç ölçüleri: [`arac_olculeri.yaml`](../src/ortak/robotaksi_baslat/config/arac_olculeri.yaml)

Ölçüler LiDAR'ın merkezinden alınır.

| Ayar | Şu an | Not |
|---|---|---|
| `lidar_yukseklik` | 1,00 | Yerden LiDAR'ın merkezine |
| `lidar_on_tampon` | **0,60** | Sahada LiDAR 0,20–0,53 m önünde aracın kendisini görüyordu. Metreyle doğrula |
| `lidar_arka_tampon` | 2,05 | Metreyle doğrula |
| `lidar_sol_kenar` / `lidar_sag_kenar` | 0,625 / 0,625 | LiDAR'ın ortada olduğu varsayıldı |
| `durma_boslugu` | 3,0 | Engel **ön tampona** bu kadar yaklaşınca DUR |
| `dikkat_boslugu` | 5,0 | Ön tampona bu kadar yaklaşınca DİKKAT |
| `yan_pay` | 0,35 | Koridor aracın iki yanından bu kadar taşar |
| `zemin_payi` | 0,15 | Yerden bu yüksekliğin altı engel sayılmaz |

DUR mesafesi LiDAR'dan şöyle hesaplanır: `lidar_on_tampon + durma_boslugu` = 0,60 + 3,0 = 3,6 m.

### 4.2 Sürüş: [`lidar_surus_params.yaml`](../src/surus/lidar_surus/config/lidar_surus_params.yaml)

Çalışırken değiştirmek için `ros2 param set /lidar_surus <ad> <değer>` kullan. Bu yöntem
kalıcı değildir. Kalıcı olsun istiyorsan değeri dosyaya yaz.

| Ayar | Şu an | Ne yapar |
|---|---|---|
| `duz_direksiyon` | 82 | Araç sağa çekiyorsa küçült, sola çekiyorsa büyüt. En az 2'şer birim değiştir |
| `kalkis_bekleme` | 2,0 | Yol boşalınca kaç saniye sonra kalkar |
| `carpisma_suresi_dur` | 2,5 | Yaklaşan nesneye bu kadar saniye kalınca durur |
| `nesne_dur_mesafesi` | ölçülerden hesaplanır | Koridordaki nesne için DUR mesafesi |
| `dikkatte_gaz_kes` | false | true yaparsan DİKKAT'te de gaz keser |
| `zed_bekleme` | 2,0 | ZED yaya gördüğünde kaç saniye durur |
| `azami_surus_suresi` | 0 (sınırsız) | İstersen saniye cinsinden süre sınırı koyar |
| `yon_tutma` | `kapali` | `lidar` ya da `imu` (ZED IMU) yapılırsa sapmayı düzeltir. Sahada denenmedi |

### 4.3 Belirtiye göre ne değiştirilir

| Belirti | Değiştir |
|---|---|
| Çok geç duruyor | `durma_boslugu` ↑ |
| Çok erken duruyor | `durma_boslugu` ↓ |
| Yandaki şeyler (duvar, çöp tenekesi) için duruyor | `yan_pay` ↓ |
| Boş yolda duruyor (zemini engel sanıyor) | `zemin_payi` ↑, ya da LiDAR öne eğik (4.4) |
| Önünde kimse yokken çok yakında DUR (aracın kendisi) | `lidar_on_tampon` ↑ |
| Bir yana çekiyor | `duz_direksiyon` |
| Yol boşalınca çok bekliyor / hemen kalkıyor | `kalkis_bekleme` |

Diğer algılama ayarlarını çalışırken denemek için `ros2 param set /engel_node <ad> <değer>`
(ya da `/nesne_node`). Ölçülerden hesaplanan alanlar her açılışta yeniden hesaplanır. Beğendiğin
bir değeri kalıcı yapmak için `lidar_algilama/config/*.yaml` dosyalarına yaz; ama
`~/.ros/kontrol_merkezi/son_ayarlar.yaml` varsa (eski ayar panelinden kalan) oradaki değer önce gelir.

### 4.4 LiDAR yamuk takıldıysa (bir kez ölçülür)

LiDAR sağa / sola dönük ya da öne eğik takılırsa koridor kayar ve zemin engel gibi görünebilir.
Sürücü, ölçülen açıyla bulutu düzeltir. Ölçmek için:
- araç düz zeminde olsun,
- bir kişi aracın **orta çizgisinde**, 5–10 m önde dursun.

```bash
# Terminal 1 (Teensy'ye yazmaz)
ros2 launch lidar_surus lidar_surus.launch.py kuru:=true zed:=false kumanda:=false
# Terminal 2
ros2 run robotaksi_baslat lidar_yon_ayari
```

Program sırayla zemini ve hedefi ölçer, sonra "kaydedilsin mi?" diye sorar. `e` dersen açıyı
[`lidar_surucu.yaml`](../src/ortak/robotaksi_baslat/config/lidar_surucu.yaml)'a yazar.
Kaydettikten sonra Terminal 1'i yeniden başlat ve programı bir kez daha çalıştır. Bu sefer
düzeltme 0'a yakın çıkmalı. LiDAR yerinden oynarsa ölçümü tekrarla.

---

## 5. ZED

ZED takılıysa launch'ı `zed:=false` olmadan aç (en üstteki komut). ZED'in üç hali var:

| ZED | Araç |
|---|---|
| Çalışıyor | LiDAR boşken ZED alanında yeni bir yaya / araç görünce 2 sn durur (`ZED_DUR`) |
| Kör (çok karanlık / parlak, lens kapalı) | ZED yok sayılır, araç sadece LiDAR'la gider (`ZED KOR`) |
| Koptu / sürücüsü çöktü | **Fren** (`VERI_YOK: /zed_alan/durum gelmiyor`). Kablo sorunluysa `zed:=false` ile sür |

**Açılış:**
- Terminal 1'de `zed_alan hazir`, ardından `CAMERA OPENING` ve `Object Detection started`
  satırları çıkar.
- İlk açılış birkaç dakika sürebilir. Bu sırada araç `VERI_YOK` der, bu normaldir.

**Kontrol (araç dururken, `kuru:=true` ile):**
1. Biri aracın tam önünde, 3–4 m ileride dursun. RViz'in sağındaki ZED görüntüsünde kutusu
   **kırmızı** olmalı.
2. `ros2 topic echo /zed_alan/durum` çıktısında `aci` sıfıra yakın olmalı.
3. Açı kaymışsa düzelt: `ros2 param set /zed_alan merkez_aci <aci>`.
4. Kutu gri kalıyorsa `kamera_sol_kayma` ayarını değiştir.
5. Bulduğun değerleri [`zed_alan_params.yaml`](../src/algilama/zed_algilama/config/zed_alan_params.yaml)'a
   yaz. Yazmazsan bir sonraki açılışta kaybolur.

---

## 6. Masada deneme (kayıtla)

Sahada alınan bir kayıt gerçek LiDAR'ın yerine oynatılır. `kuru:=true` olduğu için Teensy'ye
hiçbir şey yazılmaz.

```bash
# Terminal 1
ros2 launch lidar_surus lidar_surus.launch.py surucu:=false zed:=false kuru:=true kumanda:=false
# Terminal 2
ros2 bag play ~/robotaksi_kayitlar/<kayıt> --topics /rslidar_points --loop
# Terminal 3
ros2 param set /lidar_surus surus_aktif true
```

Algılama ve karar kayıttan yeniden hesaplanır. Ayarı masada bul, araçta dene.

### Launch seçenekleri

| Seçenek | Varsayılan | Ne zaman |
|---|---|---|
| `kumanda:=false` | true | **Bu araçta her zaman** (true, USB oyun kumandası içindir) |
| `zed:=false` | true | ZED takılı değilse |
| `kuru:=true` | false | Teensy'ye hiç yazmadan dene |
| `rviz:=false` | true | RViz açılmasın |
| `surucu:=false` | true | Kayıt oynatırken (LiDAR / ZED sürücüsü açılmaz) |
| `seri:=5byte` | eski | Sadece Teensy'ye yeni firmware yüklenirse |

---

## 7. Sorun giderme

| Belirti | Sebep / çözüm |
|---|---|
| Araç geri gidiyor | Bölüm 3. SWA → MANUEL → OTONOM yapıp `204` satırını gör. Yine geri giderse `ileri_icin_204: false` |
| Araç gitmiyor, direksiyon titriyor / ses yapıyor | `seri:=5byte` ile açılmış. Varsayılanı (`eski`) kullan |
| `[TX] ... gaz=1` ama araç gitmiyor | SWA manuelde |
| Sürekli `VERI_YOK: /engel/durum gelmiyor` | LiDAR verisi yok: `ros2 topic hz /rslidar_points` (~10 Hz olmalı). Kablo, IP, güvenlik duvarı: `sudo ufw allow in on enp109s0` |
| Sürekli `VERI_YOK: /zed_alan/durum gelmiyor` | ZED takılı değil: `zed:=false`. Takılıysa USB 3'te mi (`lsusb \| grep -i stereolabs`) |
| `VERI_YOK: LiDAR kor` ama önü açık | LiDAR kaymış ya da yüksekliği değişmiş (`lidar_yukseklik`). Yokuşta `ros2 param set /engel_node zemin_tolerans 0.4` |
| Önünde kimse yokken `DUR` | RViz'de kararı veren noktadaki topa bak: zemin mi, aracın kendisi mi, yandaki bir şey mi (4.3) |
| `Seri port acilamadi` | Teensy takılı mı (`ls /dev/serial/by-id/`), arkadaşın sistemi açık mı, `dialout` grubunda mısın (`groups`) |
| `KUMANDA YOK!` | `kumanda:=false` yazmayı unuttun |
| `ARAC OLCULERI GIRILMEMIS` | `arac_olculeri.yaml` boş (Bölüm 4.1) |
| `ros2 topic echo` tipi bulamıyor | Tipi yaz: `ros2 topic echo /lidar_surus/durum std_msgs/msg/String` |
| Ctrl+C'de kırmızı `process has died ... -2` | Normal kapanış mesajı |
| Kod değişikliği etkisiz | `colcon build --symlink-install`, sonra yeni terminal aç |

---

## 8. Kurulum

### Bu bilgisayarda (bir kez, zaten yapıldı)

```bash
sudo usermod -aG dialout $USER     # Teensy'ye yazma izni (sonra oturumu kapat-aç)
sudo ufw allow in on enp109s0      # LiDAR'ın UDP paketleri kesilmesin
cd ~/robotaksi_ws && colcon build --symlink-install
```

### Başka bir bilgisayarda (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
cd ~ && git clone https://github.com/ayberkdoruk/robotaksi-autonomy.git robotaksi_ws
cd ~/robotaksi_ws
sudo apt install python3-vcstool ros-jazzy-pcl-conversions libpcl-dev ros-jazzy-python-qt-binding python3-yaml zenity python3-pygame
scripts/dis_depolari_cek.sh
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
sudo usermod -aG dialout $USER
```

`~/.bashrc` dosyasının sonuna şunları ekle:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotaksi_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE=~/robotaksi_ws/install/robotaksi_baslat/share/robotaksi_baslat/config/fastdds_buyuk_mesaj.xml
```

Kablolu ağa sabit IP ver. LiDAR genelde `192.168.1.200`, bilgisayar `192.168.1.102` olur.

GitHub'da sadece **push edilmiş** kod var. Bu bilgisayardaki son değişiklikler henüz commit
edilmedi.

ZED sürücüsü `~/ros2_ws`'te derli ve `~/.bashrc` onu robotaksi_ws'ten önce yüklüyor. Yüklü
değilse launch `ZED SURUCUSU (zed_wrapper) BULUNAMADI` diye açılmaz.
