# rota_surus: hazır haritada rotada sürüş

Hazır haritada (GLIM çıktısı) waypoint ile çizilen rotayı takip eder. Gaz, fren ve engelde durma
kararını `lidar_surus` verir (`yon_tutma:=rota`), bu paket sadece direksiyonu belirler.

```
LiDAR ─► lokalizasyon_node ─/lokalizasyon/poz─► rota_takip ─/rota/komut─► lidar_surus ─/arac/komut─► Teensy
          (NDT, harita.pcd)                     (pure pursuit)            (gaz/fren/engel)
```

## Kullanım (Kontrol Merkezi > Rota)
1. Harita seç. "hazırlanmamış" yazıyorsa **Haritayı hazırla**'ya bas (~1 dk). Bu adım
   `harita_hazirla` ile `harita.pcd` dosyasını üretir.
2. Haritaya sol tıkla nokta ekle. Sırayla ve sadece ileri; yeşil başlangıç, kırmızı bitiş.
   Rotanın başı aracın yanında olsun: araç rotaya 5 m'den uzaksa kalkmaz.
3. Rotaya bir ad ver, **Kaydet**. Kayıtlar `<harita>/rotalar/<ad>.yaml` olarak saklanır.
4. Araç kaydın başladığı yerde değilse **Aracın yerini göster**: aracın durduğu yere tıkla,
   baktığı yöne sürükle.
5. **Sistemi başlat**. Aşamaları bekle: konum bulundu, frende, SWA OTONOM. Sonra
   **Sürüşü başlat**. Rota bitince araç kendiliğinden frene geçer.

## Terminalden
```bash
ros2 run rota_surus harita_hazirla ~/robotaksi_haritalar/<kayit>_imu
ros2 launch rota_surus rota_surus.launch.py harita:=<klasör> rota:=<rota.yaml> [kuru:=true] [baslangic:=x,y,yaw]
ros2 param set --no-daemon /lidar_surus surus_aktif true
```
Kayıtla masada denemek için `surucu:=false kuru:=true` ver ve `ros2 bag play <kayıt> --topics /rslidar_points`
ile kaydı oynat.

## Ne zaman durur (`ROTA_DUR`, fren)
- Rota bitti: LiDAR (haritadaki ok) son noktaya 1 m kalınca (`bitis_mesafesi`). Kalıcıdır; yeniden sürmek
  için sistemi kapatıp başlatın.
- Konum yok ya da KAYIP: üst üste 5 taramada harita oturmadı.
- Araç rotadan 5 m'den fazla saptı.
- Başlarken araç rotaya 5 m'den uzak.
- Engel kuralları da aynen geçerli: `lidar_surus` DUR / VERI_YOK.

## Bilinen sınırlar (2026-11-28)
- **Ölçülmedi, tahmin:** `config/rota_params.yaml` içindeki dingil mesafesi ve LiDAR–arka dingil
  mesafesi (1.6 m) ile `lidar_surus`'taki `rota_birim_derece` (2.3 Teensy birimi/derece).
  Virajda iç ya da dış tarafa kaçıyorsa bunları düzeltin.
- **Uzun düz koridor:** Duvarları düz, ileri-geri yönde ayırt edici yapı olmayan bölümlerde
  konum ileri-geri ±2 m salınabilir. 2026-11-28 kaydında x≈27–36 m arası. Kaydın ucunda,
  x≈40 m'den sonra konum kaybolabiliyor. Düz rotada direksiyonu az etkiler. Virajlı rotada
  etkisini sahada görmek gerekir.
- Sadece ileri: eski Teensy protokolü bilgisayardan geri vites almıyor.
- Engel algılamanın yelpazesi dümdüz ileri bakar, virajda rotanın gittiği yönü değil.
