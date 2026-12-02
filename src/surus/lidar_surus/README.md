# lidar_surus

LiDAR (+ ZED 2) ile sürüş yöntemi: **düz git, önüne engel ya da yaya gelirse dur**, yol
boşalınca 2 sn bekle ve devam et.

```
/engel/durum (engel_node) ─────┐
/nesne/liste (nesne_node) ─────┼─► lidar_surus ──/arac/komut──► serial_comm_node ──► Teensy
/zed_alan/durum (zed_alan_node)┘        └──/lidar_surus/durum (karar + sebep)
```

**LiDAR önceliklidir.** ZED daha çok şeyden etkilenir (ışık, yansıma, yanlış sınıf), LiDAR daha
temizdir:

| LiDAR | ZED alanı | Araç |
|---|---|---|
| görüyor (DUR) | fark etmez | durur; LiDAR boşalınca `kalkis_bekleme` (2 sn) sonra kalkar |
| boş | **yeni** yaya / araç | `zed_bekleme` (2 sn) durur (`ZED_DUR`), ZED hâlâ görse de sonra kalkar |
| boş | aynı algı sürüyor | gider: ZED alanı bir kez boşalana kadar o algı yok sayılır |
| boş | boş | gider |
| fark etmez | **kör** (karanlık, güneş, lens kapalı) | ZED yok sayılır, sadece LiDAR (durum yazısında `ZED KOR`) |
| **kör** (önde zemin yok) | fark etmez | durur (`VERI_YOK`): güvenlik LiDAR'a dayanıyor |

ZED alanı (açı + mesafe) `zed_algilama`'da ayarlanır: [README](../../algilama/zed_algilama/README.md).

## Karar

Her 50 ms'de bir, ilk tutan kazanır:

| Durum | Ne zaman | Araca |
|---|---|---|
| `BEKLIYOR` | `surus_aktif: false` (açılış) | fren |
| `SURE_DOLDU` | `azami_surus_suresi` doldu | fren |
| `VERI_YOK` | `/engel/durum`, `/nesne/liste`, (`zed_kullan` ise) `/zed_alan/durum` ya da (yön tutma açıksa) yön verisi 0.5 sn'dir gelmiyor, **ya da LiDAR kör** (`/engel/durum` `kor`: önde zemin görülmüyor) | fren |
| `ROTA_DUR` | rota modunda: rota bitti, konum kayıp, rotadan saptı (`rota_takip`, bkz. [`rota_surus`](../rota_surus/README.md)) | fren |
| `DUR` | engel_node **DUR** (yelpazede `dur_mesafesi`'nden yakın) ya da yol koridorunda `nesne_dur_mesafesi`'nden yakın / `carpisma_suresi_dur`'dan kısa sürede çarpacak nesne | fren |
| `ZED_DUR` | LiDAR boşken ZED alanında yeni yaya / araç: `zed_bekleme` sn | fren |
| `KALKIS_BEKLE` | son DUR / VERI_YOK'tan (ya da aktif edildiğinden) beri `kalkis_bekleme` geçmedi | fren |
| `DIKKAT` | engel_node **DİKKAT** ya da koridorda `nesne_dikkat_mesafesi`'nden yakın nesne | gaz (`dikkatte_gaz_kes: true` ise gaz kesilir) |
| `GIDIYOR` | yol boş | gaz |

Direksiyon: `yon_tutma: kapali` ise hep `duz_direksiyon` (82). `lidar` / `imu` ise sürüş
başladığı andaki yön hedef alınır ve sapma düzeltilir:
`direksiyon = duz_direksiyon − yon_kazanc × (hedef_yon − yon)` (en fazla ± `yon_siniri`).
Yön `/nesne/odometri`'den (LiDAR) ya da `imu_topic`'ten (ZED 2 IMU) okunur. Seçilen kaynak
0.5 sn gelmezse `VERI_YOK` (fren). Parametreler:
[`config/lidar_surus_params.yaml`](config/lidar_surus_params.yaml); hepsi çalışırken
`ros2 param set /lidar_surus <ad> <değer>` ile değişir.

## Çalıştırma

```bash
ros2 launch lidar_surus lidar_surus.launch.py                  # araçta: LiDAR + ZED + algılama + araç + lidar_surus + RViz
ros2 launch lidar_surus lidar_surus.launch.py kuru:=true       # Teensy'ye yazmadan (masada)
ros2 launch lidar_surus lidar_surus.launch.py zed:=false       # sadece LiDAR
ros2 launch lidar_surus lidar_surus.launch.py rviz:=false      # ekransız
ros2 launch lidar_surus lidar_surus.launch.py algilama:=false  # algılama başka yerden (panel) açıksa
ros2 launch lidar_surus lidar_surus.launch.py surucu:=false    # kayıt oynatırken (LiDAR ve ZED sürücüsü açılmaz)
```

`zed:=true` (varsayılan) ZED wrapper'ını `~/ros2_ws`'ten açar; o çalışma alanı yüklü değilse
launch açılmaz ve ne yapılacağını yazar.

**Tek pencere** (`rviz/lidar_zed.rviz`, `rviz:=true` ile açılır): 3B görünümde LiDAR bulutu,
yelpaze ve nesne kutuları; yanında ZED görüntüsü (`/zed_alan/gorsel`): alan çizgileri,
kutular (kırmızı = alanda, sarı = açı içinde ama mesafe dışında, gri = alan dışında) ve en
üstte `lidar_surus` kararı. Görüntü paneli küçük açılırsa kenarından büyütüp `Ctrl+S` ile
kaydedin.

```bash
ros2 param set /lidar_surus surus_aktif true    # KALK
ros2 param set /lidar_surus surus_aktif false   # DUR
ros2 topic echo /lidar_surus/durum              # karar + sebep
ros2 topic echo /arac/gonderilen                # Teensy'ye giden
```
