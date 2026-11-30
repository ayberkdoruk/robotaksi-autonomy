# slam_kayit: SLAM kaydı

Araçta **sadece ham veri kaydedilir**: LiDAR noktaları + ZED 2 IMU. Harita sonra masada,
kayıttan GLIM ile çıkarılır. Araç başında harita yok, ayar yok, debug yok.
Tasarım: [docs/superpowers/specs/2026-11-28-slam-kayit-design.md](../../../docs/superpowers/specs/2026-11-28-slam-kayit-design.md)

## Araç başında

### Hazırlık
1. Kablolar takılı olsun:
   - LiDAR: güç + Ethernet,
   - ZED: USB 3 (mavi port).

   Teensy gerekmez, bu kayıt ona bağlanmaz.
2. RC kumanda açık, **SWA = MANUEL**.
3. **Kaputu boşalt.** Laptop ve kutu kaputta olmasın, LiDAR'ın görüşünü kapatıyorlar.
   Kimse aracın yanında yürümesin, ya da birkaç metre uzaktan yürüsün.
4. **ZED'in yerini metreyle ölç.** LiDAR'ın ortasından ZED'in ortasına:
   - ileri / geri,
   - sağ / sol,
   - yukarı / aşağı.

   Yandan bir fotoğraf çek. Ölçüleri not al, masada lazım olacak.

### Kayıt
```bash
ros2 launch slam_kayit slam_kayit.launch.py
```
Ekranda 2 saniyede bir şöyle bir satır çıkar:
```
[00:14] LiDAR 10.0 Hz ✓ | IMU 200 Hz ✓ | saat ✓ | disk 24 GB ✓
```
Hepsi ✓ olunca `HER SEY TAMAM, KAYIT ALINIYOR` yazar. Ondan sonra sür:
1. **10 sn kımıldamadan dur.**
2. Düz bir yerde **2–3 kez hafifçe hızlan ve yavaşla.**
3. **Yürüme hızında** tur at. Dönüşlerde daha yavaş, ani gaz ve fren yok.
4. Turu **başladığın yerde, aynı yöne bakarak** bitir. İlk kısmı 10–20 m daha geç.
5. Sonda **10 sn dur**, sonra **Ctrl+C**. Kaydın kapanmasını bekle.

Mümkünse ikinci bir kayıt al, bu sefer tur ters yönde. Ad vermek için:
`ros2 launch slam_kayit slam_kayit.launch.py ad:=ters_tur`

### Bir şey ters giderse (uğraşma, şunu yap)
| Ekranda | Yap |
|---|---|
| `IMU YOK ✗` (ZED 1 dakikada açılmadı) | Ctrl+C, sonra `ros2 launch slam_kayit slam_kayit.launch.py zed:=false`. Kayıt sadece LiDAR'la alınır, harita yine çıkar |
| `LiDAR YOK ✗` | LiDAR'ın gücü ve Ethernet kablosu. Olmazsa `sudo ufw allow in on enp109s0` |
| `saat ✗` | Kayda devam et. Masada düzeltilir |
| `disk ... ✗` | Kaydı bitir. Eski, gereksiz kayıtları sil |

Kaydetmeden sadece sensörlere bakmak için: `kayit:=false`.

Kayıtlar `~/robotaksi_kayitlar/<TARIH_SAAT>_slam[_ad]` altına gider. Kaydedilen konular:
`/rslidar_points`, `/zed/zed_node/imu/data`, `/tf_static`. Dakikada ~0,5 GB tutar.

## Masada (sonra)
Harita çıkarma (GLIM ayarları, kayıt kontrolü, ZED açısı) ayrıca hazırlanacak.
