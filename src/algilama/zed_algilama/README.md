# zed_algilama

ZED 2 ile **seçilen alanda yaya / araç var mı?** Kutuları ZED ROS 2 wrapper'ının nesne algılaması
(ZED SDK, `MULTI_CLASS_BOX_FAST`) bulur. `zed_alan_node` sadece senin seçtiğin açı + mesafe
alanının içindekileri sayar. Alanın dışındakiler (yanlar, uzaklar) karara girmez.

```
ZED 2 ─► zed_wrapper ─/zed/zed_node/obj_det/objects──► zed_alan_node ─► /zed_alan/durum  (KameraAlanDurumu)
             └────────/zed/zed_node/rgb/color/rect/image ──┘     └────► /zed_alan/gorsel (görüntü + çizim)
```

## Alan

Üç şartın kesişimi:

- **Açı:** `merkez_aci` (0 = tam ön, + = sol) etrafında `gorus_genisligi` derece (90). Görüntüde
  iki dikey çizgi, dışı karartılır.
- **Koridor:** aracın önündeki şerit, `koridor_genislik` 1.95 m (aracın genişliği + iki yanda
  0.35, LiDAR'dakiyle aynı). Nesnenin aracın orta çizgisinden yana uzaklığı bunun yarısından
  azsa koridorda. Kamera aracın ortasında değilse `kamera_sol_kayma` (sağdaysa eksi). `0` = kapalı.
- **Mesafe:** `min_mesafe`..`max_mesafe` (0.5–6 m; koridor açıkken ileri mesafe).

Koridor görüntüye çizilmez (kameranın yerden yüksekliği ve eğimi ölçülmedi). Kutuların
etiketindeki `yan+0.4` nesnenin orta çizgiden yana uzaklığıdır, karşılaştırmak için bakın.

| Kutu rengi | Anlamı |
|---|---|
| kırmızı (kalın) | alanda: sayılıyor |
| sarı | açı ve koridor içinde ama `min_mesafe`..`max_mesafe` dışında |
| gri | açının ya da koridorun dışında, ya da mesafesi ölçülemedi (`? m`) |

## Kör kamera

Görüntü küçültülüp griye çevrilir, saniyede 5 kez ortalama parlaklığı ve sapması (kontrast)
ölçülür. `kor_suresi` (1 sn) boyunca çok karanlık (< `kor_karanlik` 25), çok parlak
(> `kor_parlak` 230) ya da düzse (sapma < `kor_kontrast` 8; lens kapalı / buğulu), ya da görüntü
1 sn gelmezse `/zed_alan/durum`'da `kor = true` olur. Görüntünün üstünde `ZED KOR` ve o anki
değerler yazar. `lidar_surus` bu sırada ZED'i yok sayar, sadece LiDAR ile gider. Sınırlar sahada,
gerçek ışıkta ayarlanmalı.

Yanlış alarm süzgeci: alanda nesne `onay_suresi` (0.2 sn) kesintisiz görülmeden `nesne_var`
olmaz. Alan `birakma_suresi` (0.5 sn) boş kalmadan da boş denmez. ZED'in tahminle sürdürdüğü
kutular (`tracking_state` SEARCHING) sayılmaz.

## Ayar

[`config/zed_alan_params.yaml`](config/zed_alan_params.yaml). Hepsi çalışırken değişir, çizgiler
görüntüde hemen kayar:

```bash
ros2 param set /zed_alan gorus_genisligi 40.0   # alanı daralt
ros2 param set /zed_alan merkez_aci 5.0         # kamera sağa bakıyorsa alanı sola kaydır
ros2 param set /zed_alan max_mesafe 8.0         # daha uzaktaki yayaya da dur
ros2 param set /zed_alan arac_kullan false      # sadece yaya
```

Kalıcı olsun diye yaml'a yazın (`--symlink-install` yoksa sonra `colcon build --packages-select zed_algilama`).

Hangi sınıfların algılanacağı ve güven eşikleri wrapper'ın ayarındadır:
`~/ros2_ws/src/zed-ros2-wrapper/zed_wrapper/config/object_detection.yaml` (insan 50, araç 60).

## Çalıştırma

Normalde `lidar_surus.launch.py` açar (`zed:=true`, varsayılan). Tek başına:

```bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2
ros2 run zed_algilama zed_alan_node --ros-args -r __node:=zed_alan \
  --params-file $(ros2 pkg prefix zed_algilama)/share/zed_algilama/config/zed_alan_params.yaml
ros2 run rqt_image_view rqt_image_view /zed_alan/gorsel
```

`zed_msgs` apt'ten gelir (`ros-jazzy-zed-msgs`). Bu paketi derlemek için ZED SDK gerekmez,
wrapper'ı çalıştırmak için gerekir.
