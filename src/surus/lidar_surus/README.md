# lidar_surus

Rotalı ve rotasız sürüşün ortak başlatıcısıdır. LiDAR algılamasını, seçili ZED bileşenlerini, [merkezî karar düğümünü](../surus_karar/README.md) ve araç bağlantısını açar.

## Engelden kaçış

`kacis:=true` seçeneği `rota_surus` paketini ve ZED yaya algılamasını gerektirir.
Kayıttan kuru denemede sensör sürücüleri kapalıdır. Sürüş izni başlangıçta kapalıdır.

```bash
ros2 launch lidar_surus lidar_surus.launch.py kuru:=true surucu:=false kumanda:=false tabela:=false kacis:=true
```

`ayrim:=true` tek başına sınıfları gösterir. Varsayılan olarak kaçış kapalıdır.

## Çalıştırma

```bash
ros2 launch lidar_surus lidar_surus.launch.py                  # araçta: LiDAR + ZED + algılama + araç + mutex_node + RViz
ros2 launch lidar_surus lidar_surus.launch.py kuru:=true       # Teensy'ye yazmadan (masada)
ros2 launch lidar_surus lidar_surus.launch.py zed:=false       # sadece LiDAR
ros2 launch lidar_surus lidar_surus.launch.py tabela:=true     # ZED ile tabela algılama (best.pt -> /tabela/liste)
ros2 launch lidar_surus lidar_surus.launch.py rviz:=false      # ekransız
ros2 launch lidar_surus lidar_surus.launch.py algilama:=false  # algılama başka yerden (panel) açıksa
ros2 launch lidar_surus lidar_surus.launch.py surucu:=false    # kayıt oynatırken (LiDAR ve ZED sürücüsü açılmaz)
```

`zed:=true` (varsayılan) ZED wrapper'ını `~/ros2_ws`'ten açar; o çalışma alanı yüklü değilse
launch açılmaz ve ne yapılacağını yazar.

**Tek pencere** (`rviz/lidar_zed.rviz`, `rviz:=true` ile açılır): 3B görünümde LiDAR bulutu,
yelpaze ve nesne kutuları; yanında ZED görüntüsü (`/zed_alan/gorsel`): alan çizgileri,
kutular (kırmızı = alanda, sarı = açı içinde ama mesafe dışında, gri = alan dışında) ve en
üstte `mutex_node` kararı. Görüntü paneli küçük açılırsa kenarından büyütüp `Ctrl+S` ile
kaydedin.

```bash
ros2 param set /mutex_node surus_aktif true    # KALK
ros2 param set /mutex_node surus_aktif false   # DUR
ros2 topic echo /mutex_node/durum              # karar + sebep
ros2 topic echo /arac/gonderilen                # Teensy'ye giden
```
