# surus_karar

`mutex_node` her iki sürüş modunda da nihai otonom komutu 20 Hz hızla yayınlar. Rota modunda direksiyon ve durma isteği `/rota/komut` üzerinden gelir.

```
/tabela/liste (tabela_node) ───┐
/engel/durum (engel_node) ─────┐
/nesne/liste (nesne_node) ─────┼─► mutex_node ──/arac/komut──► serial_comm_node ──► Teensy
/zed_alan/durum (zed_alan_node)┘        └──/mutex_node/durum (karar + sebep)
```

## İsteğe bağlı engelden kaçış

Başlatıcıdaki `kacis:=true`, `kacis_aktif` ve `yon_tutma:=rota` ayarlarını birlikte seçer.
Koşullar arasında çakışma varsa ilk geçerli durum uygulanır.

1. Kapalı sürüş, süre sonu, veri kaybı veya kör sensör, konum veya rota hatası fren ister.
2. Acil kalkan veya hareketli nesneye çarpışma riski `ACIL_DUR` üretir.
3. Plan üzerindeki yaya ve konumu bulunamayan yaya `YAYA_DUR` üretir. Normal izleme sırasında düz ZED koridoru da denetlenir.
4. Geçiş yoksa `KACIS_KAPALI` uygulanır. Ardından tabela ve kalkış beklemesi denetlenir.
5. Yalnız `NORMAL`, `IZLIYOR`, `KACISTA` ve `DONUSTE` durumlarındaki tutarlı komutlar ilerlemeye izin verir.

Kaçışta kararın durumu, açı ve durma isteği tek bir `RotaKomutu` içindedir.
Sınıflandırma ve kalkan verisi ayrıca denetlenir. Zaman aşımı en fazla 0,5 saniyedir.
Kaçış seçimi açılışta yapılır. Kaçış açıkken direksiyon kalibrasyonu ve çarpışma süresi eşiği
planlayıcı ile tutarlı kalması için çalışma sırasında değiştirilemez.

## Varsayılan sürüş

LiDAR yol üzerindeki cisimleri engel olarak izler. ZED seçiliyse sürüş kararı aşağıdaki gibidir.

| LiDAR | ZED alanı | Araç |
|---|---|---|
| DUR | sağlıklı | Engel kalkana kadar frende kalır |
| DUR yok | Yaya var | Yaya koridorda kaldığı sürece frende kalır |
| DUR yok | Yaya yok | Son duruştan sonra `kalkis_bekleme` dolunca kalkabilir |
| Kör veya veri yok | Herhangi | Frende kalır (`VERI_YOK`) |
| Herhangi | Kör veya veri yok | Frende kalır (`VERI_YOK`) |

ZED alanı (açı + mesafe) `zed_algilama`'da ayarlanır: [README](../../algilama/zed_algilama/README.md).

## Karar

Her 50 ms'de bir, ilk tutan kazanır:

| Durum | Ne zaman | Araca |
|---|---|---|
| `BEKLIYOR` | `surus_aktif: false` (açılış) | fren |
| `SURE_DOLDU` | `azami_surus_suresi` doldu | fren |
| `VERI_YOK` | `/engel/durum`, `/nesne/liste`, (`zed_kullan` ise) `/zed_alan/durum` ya da (yön tutma açıksa) yön verisi 0.5 sn'dir gelmiyor, **ya da seçili kamera veya LiDAR kör** (`/engel/durum` `kor`: önde zemin görülmüyor) | fren |
| `ROTA_DUR` | rota modunda: rota bitti, konum kayıp, rotadan saptı (`rota_takip`, bkz. [`rota_surus`](../rota_surus/README.md)) | fren |
| `DUR` | engel_node **DUR** (yelpazede `dur_mesafesi`'nden yakın) ya da yol koridorunda `nesne_dur_mesafesi`'nden yakın / `carpisma_suresi_dur`'dan kısa sürede çarpacak nesne | fren |
| `ZED_DUR` | ZED alanında yaya algılandığı sürece | fren |
| `TABELA_DUR` | Her sınıfta son 1 saniyede en az 5 karede konumdan eşlenip baskın sınıfıyla doğrulanmış tabela ve geçerli ZED mesafesi ≤ 3 m. Freni tetikleyen tabela görünürken sonradan derinlik kaybolsa bile fren tutulur. Tetikleyen tabelalar kaybolunca 2 saniye güncel kare beklenir. Yayın kesilirse `VERI_YOK` uygulanır. | fren |
| `KALKIS_BEKLE` | son DUR / ZED_DUR / ROTA_DUR / VERI_YOK'tan (ya da aktif edildiğinden) beri `kalkis_bekleme` geçmedi | fren |
| `DIKKAT` | engel_node **DİKKAT** ya da koridorda `nesne_dikkat_mesafesi`'nden yakın nesne | gaz (`dikkatte_gaz_kes: true` ise gaz kesilir) |
| `GIDIYOR` | yol boş | gaz |

Direksiyon: `yon_tutma: kapali` ise hep `duz_direksiyon` (82). `lidar` / `imu` ise sürüş
başladığı andaki yön hedef alınır ve sapma düzeltilir:
`direksiyon = duz_direksiyon − yon_kazanc × (hedef_yon − yon)` (en fazla ± `yon_siniri`).
Yön `/nesne/odometri`'den (LiDAR) ya da `imu_topic`'ten (ZED 2 IMU) okunur. Seçilen kaynak
0.5 sn gelmezse `VERI_YOK` (fren). Parametreler:
[`config/mutex_params.yaml`](config/mutex_params.yaml); sürüş eşikleri çalışırken
`ros2 param set /mutex_node <ad> <değer>` ile değişir.
