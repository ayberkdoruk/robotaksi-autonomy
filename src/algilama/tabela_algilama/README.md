# tabela_algilama

ZED kameradan YOLO26s (`models/best.pt`, 25 sınıf) ile **trafik tabelalarını algılar**, ZED derinlik haritasından
tabelanın kameradan ileri mesafesini ölçer ve `/tabela/liste` üzerinden sürüş kararına iletir.

```
ZED ─► zed_wrapper ─/zed/zed_node/rgb/color/rect/image───► tabela_node ─► /tabela/liste  (TabelaDizisi)
            ├──────/zed/zed_node/depth/depth_registered──┘      └───────► /tabela/gorsel (kutulu görüntü)
            └──────/zed/zed_node/rgb/color/rect/camera_info
```

## Davranış

- İşlenen her karede `/tabela/liste` (`robotaksi_msgs/TabelaDizisi`) yayınlanır; karede tabela yoksa `tabelalar` boş dizidir (düğüm ve kamera sağlığı buradan izlenir).
- Tabelalar en yakından uzağa (mesafe ölçülemediyse en yüksek güvenden düşüğe) sıralanır.
- Mesafe, ZED `depth_registered` haritasında kutunun orta `%50`'lik bölgesinin ortancasından (median) hesaplanır; arka plan pikselleri elenir.
- `/tabela/gorsel` (`sensor_msgs/Image`, `bgr8`) yalnızca dinleyen (ör. RViz) varsa çizilir.

Rotalı ve rotasız sürüşte ZED açıkken tabela algılama da varsayılan olarak açılır. **Araç Ayarları** sekmesindeki **Tabelayı izlemeye başla** (35 m), **Tabelada fren mesafesi** (3 m) ve **Tabela sonrası bekleme** (2 sn) iki mod için ortaktır. YOLO görüntünün tamamını tarar. Konumdan eşlenen bir iz son 1 saniyede en az 5 işlenmiş karede görülünce, penceredeki baskın sınıfıyla listeye, görüntüye ve panele girer. Geçerli mesafe eşiğe ulaştığında `mutex_node` fren ister. Durduran tabela görünürken ölçüm kaybolsa bile fren sürer. Yeniden kalkmak için durduran tabelalar bekleme süresi boyunca güncel karelerde görünmemeli ve diğer sürüş koşulları sağlanmalıdır. Yayının kesilmesi, tekrarlanan kare ve bayat kamera verisi kalkış izni vermez.

## Python ortamı (`ultralytics` + `torch`)

Sistem Python'unda `ultralytics` kurulu değilse `tabela_node` sırasıyla şu sanal ortamları kontrol edip kendiliğinden o ortamda çalışır:

1. `TABELA_PYTHON` ortam değişkeni
2. `~/tabela_venv/bin/python`
3. `~/Desktop/tabela_model/.venv/bin/python`
4. `~/yolo26/.venv/bin/python`

Yeni bir araç bilgisayarında kurulum:
```bash
python3 -m venv ~/tabela_venv
~/tabela_venv/bin/pip install ultralytics==8.4.226 PyYAML
```

## Parametreler (`config/tabela_params.yaml`)

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `model_yolu` | `""` | Boşsa paketin içindeki `models/best.pt` kullanılır |
| `guven_esigi` | `0.35` | YOLO güven eşiği (`0..1`) |
| `goruntu_boyutu` | `640` | YOLO giriş boyutu (`imgsz`) |
| `maks_hz` | `12.0` | En fazla bu hızda kare işlenir (`0` = her kare) |
| `gorsel_hz` | `12.0` | `/tabela/gorsel` en fazla bu hızda yayınlanır |
| `min_derinlik` | `0.3` | Geçerli derinlik alt sınırı (m) |
| `maks_derinlik` | `35.0` | Geçerli derinlik üst sınırı (m) |
| `goruntu_topic` | `/zed/zed_node/rgb/color/rect/image` | RGB görüntü topic'i |
| `derinlik_topic` | `/zed/zed_node/depth/depth_registered` | Hizalanmış derinlik haritası topic'i |
| `kamera_bilgi_topic` | `/zed/zed_node/rgb/color/rect/camera_info` | Yatay açı hesabı için kamera kalibrasyonu |

İleride tabela için ikinci bir ZED kamera takıldığında yalnız `goruntu_topic`, `derinlik_topic` ve `kamera_bilgi_topic` ikinci kameranın ad alanına çevrilir.

## Çalıştırma

Normalde Kontrol Merkezi > **Otonom Sürüş** > `ZED tabela algılama` ya da `lidar_surus.launch.py tabela:=true` açar. Tek başına:

```bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2
ros2 run tabela_algilama tabela_node --ros-args \
  --params-file $(ros2 pkg prefix tabela_algilama)/share/tabela_algilama/config/tabela_params.yaml
```
