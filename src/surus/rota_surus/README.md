# rota_surus: hazır haritada rotada sürüş

Hazır haritada (GLIM çıktısı) waypoint ile çizilen rotayı takip eder. Gaz, fren ve engelde durma
kararını `mutex_node` verir (`yon_tutma:=rota`), bu paket sadece direksiyonu belirler.

```
LiDAR ─► lokalizasyon_node ─/lokalizasyon/poz─► rota_takip ─/rota/komut─► mutex_node ─/arac/komut─► Teensy
          (NDT, harita.pcd)                     (pure pursuit)            (gaz/fren/engel)
```

## Engelden kaçış (Faz 3)

`kacis:=true` seçildiğinde `kacis_planlayici` tek başına `/rota/komut` yayınlar.
`mutex_node` son kararı verir. Aynı özellik rotasız modda `lidar_surus.launch.py` ile çalışır.
Kayıttan deneme için ZED görüntüsü, nesne listesi ve LiDAR taramaları birlikte gereklidir.

```bash
ros2 launch rota_surus rota_surus.launch.py harita:=/harita/klasoru rota:=/harita/klasoru/rotalar/ad.yaml kacis:=true kuru:=true surucu:=false tabela:=false rviz:=true
```

Varsayılan `kacis:=false` ile mevcut takipçi ve engelde durma kuralları kullanılır.
Kayıtlı direksiyon kalibrasyonuyla kaçış açısı her iki yöne 24,8° ile sınırlıdır.
Saha doğrulaması bekleniyor.

## Engelden kaçış önizlemesi (Faz 2)

Kayıttaki LiDAR ve ZED verilerini incelemek için aşağıdaki iki seçenekten birini başlatın.
Kayıt oynatmayı ayrıca başlatın. Varsayılan olarak sensör sürücüleri kapalıdır ve Teensy'ye yazılmaz.

```bash
ros2 launch rota_surus kacis_izle.launch.py
ros2 launch rota_surus kacis_izle.launch.py harita:=/harita/klasoru rota:=/harita/klasoru/rotalar/ad.yaml
```

RViz'de mavi çizgi referansı, yeşil çizgi kaçış yolunu, gri kutular geçilen engelleri,
kırmızı sınır son direksiyon komutuna göre ön tamponun süpüreceği alanı gösterir.
Kalkan, araç arka dingili 1,5 m ilerlerken bu alana giren zemin dışı noktaları sayar.
Eşik 10 noktadır. Geçilen engeller de bu sayıya dahildir.

Durum ve gerekçe `/kacis/durum`, durma isteği ve teker açısı `/kacis/komut` üzerinden izlenir.
Kamera verisi eksikse geçiş önerilmez. Planlayıcının önerisi araca iletilmez.
Eşikler `config/kacis_params.yaml`, takip ayarları `config/rota_params.yaml` içindedir.

## Kullanım (`kontrol_paneli`: Rota Planlayıcı, Otonom Sürüş)
1. Harita seç. "hazırlanmamış" yazıyorsa **Haritayı çıkar**'a bas (Rota Planlayıcı; kayıttan GLIM, masada). Bu adım
   `harita_hazirla` ile `harita.pcd` dosyasını üretir.
2. Haritaya sol tıkla nokta ekle. Sırayla ve sadece ileri; yeşil başlangıç, kırmızı bitiş.
   Rotanın başı aracın yanında olsun: araç rotaya 5 m'den uzaksa kalkmaz.
3. Rotaya bir ad ver, **Kaydet**. Kayıtlar `<harita>/rotalar/<ad>.yaml` olarak saklanır.
4. Araç kaydın başladığı yerde değilse **Başlangıç yerini göster**: aracın durduğu yere tıkla,
   baktığı yöne sürükle.
5. **Sistemi başlat**. Aşamaları bekle: konum bulundu, frende, SWA OTONOM. Sonra
   **Sürüşü başlat**. Rota bitince araç kendiliğinden frene geçer.

## Terminalden
```bash
ros2 run rota_surus harita_hazirla ~/robotaksi_haritalar/<kayit>_imu
ros2 launch rota_surus rota_surus.launch.py harita:=<klasör> rota:=<rota.yaml> [kuru:=true] [baslangic:=x,y,yaw]
ros2 param set /mutex_node surus_aktif true
```
Kayıtla masada denemek için `surucu:=false kuru:=true` ver ve `ros2 bag play <kayıt> --topics /rslidar_points`
ile kaydı oynat.

## Hareket sırasında konum bulma

İlk konum aranırken ve `KAYIP` sonrasında düğüm, her adayı taramadan seçilen aynı 96 noktayla
harita üzerinde puanlar. En iyi üç adayı seyreltilmiş taramanın tamamıyla NDT'ye verir.
En iyi sonucu takip hassasiyetiyle yeniden doğrular. Hesap süresi `zaman_asimi` değerine
ulaşırsa o tarama için konum ve TF yayımlanmaz.

28 Kasım kaydının 33,57. saniyesinde başlayan 8 saniyelik hareketli bölümün testi için
çalışma alanında şu komutu çalıştırın.

```bash
colcon test --packages-select rota_surus --ctest-args -R lokalizasyon_kayit
```

Test, kayıt ya da eşleşen GLIM haritası yoksa atlanır. Konumları aynı kaydın
`traj_lidar.txt` iziyle karşılaştırır. Bu karşılaştırma bağımsız saha ölçümü sağlamaz.

## Ne zaman durur (`ROTA_DUR`, fren)
- Rota bitti: LiDAR (haritadaki ok) son noktaya 1 m kalınca (`bitis_mesafesi`). Kalıcıdır; yeniden sürmek
  için sistemi kapatıp başlatın.
- Konum yok ya da KAYIP: üst üste 5 taramada harita oturmadı ya da sonuç mantıksız
  (`maks_sicrama`, `maks_donus`, `maks_dikey`, `maks_egim`).
- Araç rotadan 5 m'den fazla saptı.
- Başlarken araç rotaya 5 m'den uzak.
- Engel kuralları da aynen geçerli: `mutex_node` DUR / VERI_YOK.

## Bilinen sınırlar (2026-11-28)
- **Ölçülmedi, tahmin:** `config/rota_params.yaml` içindeki dingil mesafesi ve LiDAR–arka dingil
  mesafesi (1.48 m) ile `mutex_node`'taki `rota_birim_derece` (2.3 Teensy birimi/derece).
  Virajda iç ya da dış tarafa kaçıyorsa bunları düzeltin.
- **Konum:** 28 Kasım kaydında (harita da aynı kayıttan) `ndt_cozunurluk` 2.0 ile hata %95'inde ileri-geri
  0.13 m, yana 0.09 m, yön 0.4°; KAYIP yok. 1.0 iken konum kayboluyor, ±3 m ve 17° sapıyordu. Başka günün
  kaydıyla ve araçta denenmedi.
- Sadece ileri: eski Teensy protokolü bilgisayardan geri vites almıyor.
- Engel algılamanın yelpazesi dümdüz ileri bakar, virajda rotanın gittiği yönü değil.
