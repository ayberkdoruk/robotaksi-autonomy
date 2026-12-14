# kontrol_paneli — Robotaksi Kontrol Merkezi (güncel arayüz)

Aracın sistemlerini tek pencereden, terminal açmadan yönetmek için. Dört sekme:

| Sekme | Ne yapılır |
|---|---|
| **Otonom Sürüş** | Rotasız veya rota ile sürüş, isteğe bağlı engelden kaçış. Bileşen seçimi (ZED yaya, yaya–engel ayrımı, ZED tabela algılama, RViz), sistemi başlat / kapat, başlatma adımlarını izle, sürüşü başlat / frene al, canlı tabela/mesafe, karar ve direksiyon |
| **SLAM Kayıt** | ZED + LiDAR ya da sadece LiDAR ile ham kayıt (araç kumandayla sürülür). Kayıt bitince diske düzgün yazıldığı doğrulanır |
| **Rota Planlayıcı** | Kayıtların haritaları, haritada rota çizme / kaydetme / silme. Haritası olmayan kayıt için "Haritayı çıkar" (masada, GLIM) |
| **Araç Ayarları** | LiDAR koridoru ve kalkış ayarları ile ZED tabela ayarları ayrı gruplardadır. Kaydetme ve çalışan sisteme uygulama ayrı işlemlerdir. |

<p align="center">
  <img src="../../../docs/images/panel_otonom_surus.png" alt="Otonom Sürüş sekmesi: aracın 3B modeli, DUR / DİKKAT bölgeleri" width="100%">
</p>

**Düz LiDAR koridoru** rotasız görünümde ön tampondan ölçülen DUR ve DİKKAT eşiklerini gösterir.
Kaçış açıkken de normal sürüşte ve engel izlenirken bu eşikler geçerlidir. Planlayıcı engeli geçerken
veya ana çizgiye dönerken düz koridor uyarıları manevrayı kesmez. Bu sırada renkli bölgeler gizlenir.
Acil kalkan ve yaya denetimi sürer. Araç Ayarları’ndaki çizim her zaman düz koridorun önizlemesidir.

**Yaya–engel ayrımı (ZED + LiDAR)** iki sürüş modunda da isteğe bağlıdır. ZED yaya algılamayı
açıp ayrımı seçtiğinizde **Ayrım** satırı yaya, engel ve belirsiz nesne sayılarını gösterir.
Konumu belirlenemeyen yayalar, geçersiz kamera verisi ve kamera kesilince hafızada kalan yayalar ayrıca bildirilir. Başlatma adımı
geçerli kamera bilgisi ve son 0,5 saniyede gelen bir sınıflandırma sonucu bekler.
Kuru modda bu seçim kaçış önizlemesini de açar. Panel `/kacis/durum` bilgisini gösterir.
RViz'de mavi çizgi referansı, yeşil çizgi önerilen geçişi gösterir.
Kayıtla incelemek için `ros2 run kontrol_paneli kontrol_paneli --kuru --kayittan` kullanın.
ZED görüntüsü veya nesne listesi eksikse planlayıcı durma isteği verir.
**Engelden kaçış (ZED + LiDAR)** varsayılan olarak kapalıdır. Açıldığında ayrım otomatik seçilir.
Her iki sürüş modunda da plan doğrudan karar düğümüne gider. ZED kapatılınca seçim temizlenir.
Başlatma adımı güncel sınıflar, geçerli acil kalkan ve kaçış komutu bekler.
**Kaçış** satırı planlayıcının önerisini, **Kalkan** satırı dönüş yolundaki engel durumunu gösterir.
Üst şeritte karar düğümünün verdiği son karar yer alır. Örneğin planlayıcı geçiş önerirken yaya nedeniyle fren uygulanabilir.
Kuru modda Teensy'ye yazılmaz. Gerçek ZED ile geçiş ve araç ölçüleri henüz doğrulanmadı.

<p align="center">
  <img src="../../../docs/images/panel_rota_planlayici.png" alt="Rota Planlayıcı: yüksekliğe göre renkli harita" width="100%">
</p>

Rota Planlayıcı'da harita noktaları yüksekliğe göre renklenir (zemin, 0.3–0.7 m, 0.7–3 m, 3 m üstü; beyaz = veri yok).
Zemin, en alçak güçlü katmandan hesaplanır (`cekirdek/harita.py`).

## Açmak

```bash
ros2 run kontrol_paneli kontrol_paneli                 # ortam yüklüyse
~/robotaksi_ws/install/kontrol_paneli/lib/kontrol_paneli/kontrol_paneli_baslat   # ortamı kendisi yükler
```
Çıktı (kısayoldan açılınca): `~/.ros/kontrol_paneli/kontrol_paneli.log`.

Geliştirici bayrakları (arayüzde seçenek olarak yok):
```bash
ros2 run kontrol_paneli kontrol_paneli --kuru --kayittan   # Teensy'ye yazma, sürücüleri açma
ros2 bag play ~/robotaksi_kayitlar/<kayıt> --topics /rslidar_points --start-offset 8.5   # başka terminalde
```

## Araçta sürüş sırası

1. **Otonom Sürüş** → Rotasız ya da Rota ile (harita + rota seç) → bileşenler → **Sistemi başlat** (özet + onay).
2. Adımlar ✓ olunca **HAZIR** yazar; bir adım ✗ ise nedeni ve programın son satırları görünür, sürüş kapalı kalır.
3. Rota modunda konum bulunamazsa **Başlangıç yerini göster**: haritada aracın yerine tıkla, baktığı yöne sürükle.
4. Kumandada **SWA → OTONOM**, sonra **Sürüşü başlat** (özet + onay). **Frene al** anında, onaysız.
5. Acil durumda: kumandada **SWA → MANUEL**.

Direksiyon göstergesi (canlı, 25–165): büyük sayı ve dolu daire Teensy'ye **giden** değer, üçgen **hesaplanan**
komut, dikey çizgi `duz_direksiyon`. Cetvelde rota takipçisi veya kaçış planlayıcısının **istediği** geçerli açı fren sırasında da gösterilir. Tekerin gerçek açısı ölçülmüyor (sensör yok); SWA MANUEL'deyken araç bu değeri uygulamaz.
Not: son gönderilenden 2 birimden az (~1°) farklar Teensy'ye gönderilmez (histerezis); giden ile hesaplanan 1 birim ayrı olabilir.

## SLAM kaydı → harita → rota

1. **SLAM Kayıt**: sensörleri ve adı seç → **Kaydı başlat** (onay penceresinde sürüş talimatları) → sür → **Kaydı durdur**.
   "✓ Kaydedildi" ancak `metadata.yaml` yazılmış ve LiDAR mesajı varsa görünür.
2. **Rota Planlayıcı**: kaydı seç → **Haritayı çıkar** (birkaç dakika, ekran kartı) → harita görünür.
3. Haritaya tıklayarak rota çiz → ad ver → **Kaydet**. Rota Otonom Sürüş'te listelenir.

## Ayarlar nereye yazılır

Araç Ayarları `robotaksi_baslat/config/arac_olculeri.yaml` dosyasının TERCİHLER satırlarını değiştirir
(yorumlar korunur). Launch'lar DUR / DİKKAT mesafelerini ve koridoru bu dosyadan hesaplar
(`robotaksi_baslat/olculer.py`). **Çalışan sisteme uygula** sadece araç frendeyken açıktır.
