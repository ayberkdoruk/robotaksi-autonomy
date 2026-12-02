# arac_haberlesme

Bilgisayar ile araç (Teensy) arasındaki köprü. Teensy'ye yazan **tek** düğüm buradadır; sürüş
yöntemleri araca doğrudan değil, `/arac/komut` topic'i üzerinden konuşur.

| Düğüm | Ne yapar |
|---|---|
| `eski_seri_node` (**varsayılan**, `seri:=eski`) | Araçtaki eski tek byte firmware için: `/arac/komut`'u Teensy'ye gönderir (201 gaz, 202 fren, 25–165 direksiyon, 204 vites ters çevir). Manuel / otonom seçimini RC kumanda SWA ile Teensy yapar; direksiyonda histerezis uygular. ROS adı `serial_comm_node` |
| `serial_comm_node` (`seri:=5byte`) | `/arac/komut` (otonom) ve `/gamepad/state` (kumanda) birleştirir, 50 Hz'te Teensy'ye 5 byte'lık paket yollar |
| `gamepad_node` | Logitech F710'u okur, `/gamepad/state` yayınlar. Seri porta yazmaz |

Ekibin geçen seneki `serial_comm_node`'undan (2026-08) alındı. Değişenler: otonom girdi tek topic
(`/arac/komut`; eski `/steering_angle_topic` ve `speed_on` / `brake_on` / `reverse_on` / `gear_toggle`
servisleri kaldırıldı), komut zaman aşımında fren, açılışta gaz kapalı, manuelde kumanda kopunca
fren, Teensy yokken masada deneme (`kuru_calisma`).

## Kim sürüyor?

Aşağıdaki tablo `serial_comm_node` (5 byte, `seri:=5byte`) içindir. Varsayılan `eski_seri_node`'da manuel / otonom seçimini RC kumanda SWA yapar.

| Durum | Teensy'ye giden |
|---|---|
| Kumanda bağlı, **LB = MANUEL** | Her şey kumandadan (sağ stick direksiyon, sol stick ileri gaz, RT fren, RB vites) |
| Kumanda bağlı, **LB = OTONOM** | `/arac/komut` |
| Kumanda hiç bağlanmadı | `/arac/komut` |
| Kumanda OTONOM'dayken koptu | `/arac/komut` (`otonomda_kumanda_zorunlu: true` ise fren) |
| Kumanda MANUEL'deyken koptu | **Fren** |
| Otonomda `/arac/komut` 0.3 sn'dir gelmiyor | **Fren** |
| `serial_comm_node` kapandı / USB koptu | 5 byte'lık firmware: Teensy 300 ms paket alamayınca kendisi frenler. Eski firmware'de zaman aşımı yok, son komut sürer; acil durumda kumandada SWA → MANUEL |

Paket: `0xAA | direksiyon(25–165) | bayraklar | (direksiyon ^ bayraklar) | 0x55`, bayraklar
bit0 = gaz, bit1 = fren, bit2 = geri. Otonom direksiyon 5'lik bloklara yuvarlanır (84 → 82); yalnız bu düğümde. `eski_seri_node` yuvarlamaz,
histerezis kullanır (son gönderilenden 2 birimden az farklıysa eskisi kalır).

## Topic'ler

| Topic | Tip | Yön |
|---|---|---|
| `/arac/komut` | `robotaksi_msgs/AracKomutu` | girdi: sürüş yönteminin komutu (≥ 10 Hz) |
| `/gamepad/state` | `std_msgs/Int32MultiArray` | girdi: `[direksiyon, gaz, fren, geri, otonom, acil]` |
| `/arac/gonderilen` | `robotaksi_msgs/AracKomutu` | çıktı: Teensy'ye gerçekten giden (50 Hz), `kaynak` = `manuel` / `otonom` / `fren:<sebep>` |
| `/arac/surus_modu` | `std_msgs/Int32` | çıktı: 0 paket yok, 1 manuel, 2 otonom, 3 güvenlik freni |
| `/arac/baglanti` | `std_msgs/Bool` (latched) | çıktı: Teensy portu açık mı |

## Çalıştırma

```bash
ros2 launch arac_haberlesme arac.launch.py                 # Teensy + kumanda
ros2 launch arac_haberlesme arac.launch.py kumanda:=false  # kumandasız
ros2 launch arac_haberlesme arac.launch.py kuru:=true      # Teensy'ye yazmaz (masada deneme)
```

Parametreler: [`config/arac_params.yaml`](config/arac_params.yaml).

## İlk kurulum (araçtaki bilgisayarda bir kez)

```bash
sudo usermod -aG dialout $USER     # Teensy portuna yazma izni; sonra oturumu kapatıp açın
sudo apt install python3-pygame    # gamepad_node için
```

Teensy takılıyken `ls -l /dev/serial/by-id/` içinde `...Teensyduino...` görünmeli. Kumandanın ön
anahtarı **X** konumunda olmalı.
