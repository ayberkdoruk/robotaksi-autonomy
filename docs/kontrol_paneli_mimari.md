# kontrol_paneli — mimari (`src/araclar/kontrol_paneli`)

Bu belge, yeni bir özellik eklerken uygulamayı yeniden keşfetmemek için. Değişiklik yapınca
burayı da güncelleyin.

## Katmanlar

```
scripts/kontrol_paneli.py            giriş (panel.cekirdek.uygulama.main)
scripts/panel/
  cekirdek/   Qt arayüzü dışındaki ortak işler (servisler)
    uygulama.py   kabuk: pencere, sekme çubuğu, sistem durumu satırı, kapanış
    modul.py      modül sözleşmesi (Modul taban sınıfı)
    servisler.py  modüllere verilen ortak nesneler (Servisler)
    ros_kopru.py  tek rclpy düğümü (arka plan iş parçacığı): abonelik, yayın, parametre
    sistem.py     araç sistemlerinin (launch süreçlerinin) tek sahibi; tek profil kuralı
    surec.py      tek süreç (başlat / SIGINT→SIGTERM→SIGKILL), başka yerden açılmış programlar
    saglik.py     başlatma adımları (Adim, AdimTakip)
    onay.py       ortak onay penceresi (onay_iste)
    depolar.py    kayıt / harita / rota dosyaları
    harita.py     harita.pcd okuma, zemini bulma, yüksekliğe göre ayırma (arka planda, YukleyiciIs)
  gorunum/    tema ve ortak arayüz parçaları
    tema.py         açık tema, renkler (RENK, renkli)
    bilesenler.py   Kart, etiket, dugme, parca, KararSeridi, AdimListesi, DegerTablosu
    on_tuvali.py    aracın önü, ölçekli 3B görünüş: koridor, DUR / DİKKAT, en yakın engel (Sürüş ve Ayarlar ortak)
    arac_modeli.py  aracın 3B modeli (on_tuvali çizer)
    direksiyon_gostergesi.py  canlı direksiyon: düz, hesaplanan, Teensy'ye giden (Sürüş)
    simge/          ZBEÜ OVAT logosu (logo.png), onay kutusu tiki, açılır liste oku (svg)
    harita_tuvali.py  üstten harita + rota çizimi / düzenleme (Rota Planlayıcı ve Sürüş ortak)
  moduller/   sekmeler; SIRA listesi sekme sırasını verir
    surus/    Otonom Sürüş   (komut.py: launch komutu, adimlar.py: başlatma adımları,
              aciklama.py: kararın ve direksiyonun ekrandaki sebebi)
    slam/     SLAM Kayıt     (dogrulama.py: kayıt sonrası kontrol)
    rota/     Rota Planlayıcı (harita_cikar.py: GLIM + harita_hazirla komutu, sil.py: kayıt silme onayı)
    ayarlar/  Araç Ayarları  (tanimlar.py: ayar listesi, dosya.py: okuma / doğrulama / yazma)
```

Bağımlılık yönü: `moduller → cekirdek, gorunum`; `gorunum → cekirdek.saglik`. **Bir modül başka bir
modülü import etmez.** Ortak ihtiyaç (ör. hem Rota hem Sürüş'ün harita çizmesi) `gorunum/` ya da
`cekirdek/`'e konur.

## Modül sözleşmesi

```python
class Modul:
    kimlik, baslik
    def __init__(self, s: Servisler)      # s.ros, s.sistem, s.depo, s.pencere, s.kuru, s.kayittan
    def ekran(self) -> QWidget            # bir kez kurulur
    def girildi(self) / ayrildi(self)     # sekme değişimi (süreçler KAPANMAZ)
    def yenile(self)                      # 10 Hz, sekme görünmezken de çağrılır
    def kapanabilir_mi(self) -> (bool, neden)
    def kapaniyor(self)                   # isteğe bağlı: uygulama kapanırken (ör. önce fren)
```

### Yeni sekme eklemek

1. `scripts/panel/moduller/<ad>/__init__.py` yaz: `Modul`'den türeyen sınıf + `MODUL = Sinif`.
2. `moduller/__init__.py` içindeki `SIRA` listesine `"<ad>"` ekle.
3. Araç sistemi başlatacaksa: `cekirdek/sistem.py` → `PROFIL_ADLARI` ve `CAKISMALAR`'a profil ekle,
   başlatmak için `s.sistem.guvenli_baslat(...)` kullan.
4. Bu belgeyi güncelle. Kabuğa (uygulama.py) dokunmak gerekmez.

## Kurallar

- **Süreçler sekmeden bağımsız.** `Sistem` aynı anda tek profil çalıştırır: `surus`, `slam`, `glim`
  (sürüş ve SLAM aynı LiDAR'ı farklı saat ayarıyla kullanır; GLIM GPU / bellek yoğun).
- **Nasıl başlatılır sorusunun tek kaynağı launch dosyaları.** Uygulama sadece argüman verir
  (`zed:=`, `ayrim:=`, `kacis:=`, `tabela:=`, `rviz:=`, `kuru:=`, `surucu:=`, `harita:=`, `rota:=`, `ad:=`).
- **Durum log yazısından değil topic'ten okunur.** İstisna: SLAM kayıt klasörünün yolu
  (`Kayit: <yol>` satırı; bulunamazsa en yeni klasör).
- **Bayat veri gösterilmez.** Her gösterge `s.ros.taze(anahtar, sure)` ile bakar; süre geçtiyse "—".
  Sistem yeniden başlarken `s.ros.unut(anahtar)` ile önceki açılışın değeri silinir (latched topic'ler).
- **Arayüz bloklanmaz.** ROS ayrı iş parçacığında; parametre eşzamansız (`ParamIstegi.yokla()`);
  harita yükleme `QThread`; başka programları kapatma zamanlayıcıyla.
- **Kritik işlemde onay** (`onay_iste`): sistem başlat / kapat (sürüşte), sürüşü başlat, SLAM başlat /
  durdur, haritayı çıkar, ayar kaydet / uygula, rota sil / üzerine yaz, çıkış. "Frene al" onaysız.
- **Ayarlar tek dosyada**: `robotaksi_baslat/config/arac_olculeri.yaml`; türetilen parametreler
  `robotaksi_baslat/olculer.py` (launch'lar da aynı fonksiyonları kullanır).

## Kullanılan ROS arayüzleri (hepsi mevcut düğümlerde)

| Arayüz | Tür | Kim yayınlar | Nerede kullanılır |
|---|---|---|---|
| `/rslidar_points` | PointCloud2 (çözülmez, sayılır) | rslidar_sdk | Sürüş adımı, SLAM hızı |
| `/engel/durum` | EngelDurumu | engel_node | algılama adımı, kör LiDAR |
| `/nesne/liste` | NesneDizisi | nesne_node | algılama adımı |
| `/zed_alan/durum` | KameraAlanDurumu | zed_alan_node | ZED adımı |
| `/algilama/sinifli_nesneler` | SinifliNesneDizisi | engel_ayirici_node | İsteğe bağlı yaya–engel ayrımı adımı ve canlı sınıf sayıları (0,5 sn) |
| `/kacis/durum` | String | kacis_planlayici | Kuru ayrımda önizleme (0,5 sn). Öneri sürüş kararına katılmaz. |
| `/engel/acil_kalkan` | AcilKalkan | engel_node | Kaçış ve önizlemede geçerlilik, engel ve yay boyunca mesafe. Kaçış seçildiğinde hazır olmak için güncel ve geçerli kalkan gerekir. |
| `/tabela/liste` | TabelaDizisi | tabela_node (`tabela_algilama`) | Tabela algılama adımı ve canlı tabela / mesafe satırı |
| `/zed/zed_node/imu/data` | Imu | ZED wrapper | SLAM IMU hızı |
| `/arac/baglanti` | Bool (latched) | eski_seri_node / serial_comm_node | Teensy adımı |
| `/arac/otonom` | Bool (latched) | eski_seri_node | sürüş onayında SWA uyarısı |
| `/arac/komut` | AracKomutu | mutex_node | hesaplanan direksiyon |
| `/arac/gonderilen` | AracKomutu | eski_seri_node / serial_comm_node | Teensy'ye giden direksiyon |
| `/mutex_node/durum` | String (`AD` / `AD: sebep`) | mutex_node | karar, sürüş aktif mi |
| `/lokalizasyon/durum`, `/lokalizasyon/poz` | String, PoseStamped (`harita`) | lokalizasyon_node | konum adımı, haritada araç |
| `/rota/komut`, `/rota/durum` | RotaKomutu, String | rota_takip veya kacis_planlayici | İstenen açı ve sebep. Etkin kaçışta plan durumu ve gerekçesi aynı `/rota/komut` mesajından okunur. |
| `/initialpose` | PoseWithCovarianceStamped (yayın) | **bu uygulama** | başlangıç yeri |
| `mutex_node` param | `surus_aktif`, `nesne_dur/dikkat_mesafesi`, `kalkis_bekleme`, `tabela_izleme_mesafesi`, `tabela_dur_mesafesi`, `tabela_kalkis_bekleme` | | sürüş, canlı ayar |
| `engel_node` param | `dur_mesafesi`, `dikkat_mesafesi`, `koridor_genislik`, `gorus_genisligi` | | canlı ayar |
| `nesne_node` param | `koridor_genislik`, `koridor_uzunluk` | | canlı ayar |

## Önemli kararlar

- PyQt5 (`python_qt_binding`): mevcut yığın; web / rqt elendi.
- Sürüş başlatma adımları launch'ı bölmeden **bağımlılık sırasıyla doğrulama**dır (launch her şeyi aynı
  anda açar). Bir adım öncekiler tamamlanınca etkinleşir; geçmiş adım bozulursa yeniden ✗ olur.
- Karar şeridinin kaynağı `/mutex_node/durum`. Kaçış planı ve acil kalkan ayrı gösterilir. Etkin kaçışta yalnız güncel `KACISTA` ve `DONUSTE` komutları düz LiDAR koridorunun renkli eşiklerini gizler. Kuru önizleme bu gösterimi değiştirmez.
- Direksiyon: ölçülen açı yok. Rota takipçisi veya kaçış planlayıcısının istediği geçerli açı frende de gösterilir. Hesaplanan ve Teensy'ye giden servo değerleri ayrı gösterilir,
  tahmini derece gösterilmez.
- "Sadece ZED" SLAM yok (kayıtta görüntü yok, GLIM ve lokalizasyon LiDAR'a dayalı) — ayrı proje.
- LiDAR tarama açısı ayarı yok: araçta durmayı koridor belirliyor (`engel_node` koridorda açıyı
  kullanmıyor, `mutex_node` sadece yol koridorundaki nesnelere bakıyor).
- Eski uygulamadan kopyalanıp uyarlanan: süreç yönetimi (`surec.py`), harita okuma / çizimi.
  Eski pakete import bağımlılığı yok; eski paket silinse de bu çalışır.
