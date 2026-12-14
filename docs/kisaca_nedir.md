# Kısaca Nedir? — Bizim Araç Nasıl Kendi Kendine Gidiyor?

Bu yazı, kodu satır satır okumadan **"Bizim robotaksi şu an tam olarak nasıl çalışıyor, neye göre gaz veriyor, neye göre duruyor, direksiyonu nasıl çeviriyor?"** sorusunu günlük konuşma diliyle anlatmak için yazıldı.

---

## 1. Önce Aracı Tanıyalım: Elimizde Ne Var, Ne Yok?

Algoritmanın neden böyle kurulduğunu anlamak için önce aracın fiziksel gerçeğini bilmek gerekiyor:

**Araçta neler var?**
- **LiDAR (RoboSense Helios 32):** Aracın ana gözü. Saniyede 10 kez etrafa lazer gönderip çevrenin 3 boyutlu nokta haritasını çıkarıyor. Işıktan, gölgeden, gece-gündüzden etkilenmez.
- **ZED 2 Stereo Kamera:** İkinci gözümüz. Hem normal görüntü veriyor hem de iki lensi sayesinde karşısındaki nesnenin kaç metre uzakta olduğunu (derinliğini) ölçebiliyor.
- **Teensy Kartı:** Bilgisayardan USB ile gelen emirleri gaz, fren ve direksiyon motorlarına ileten alt kontrol kartı.
- **RC Kumanda (SWA Mandalı):** Son söz sahibi emniyet şalteri. Mandal `MANUEL`'deyken bilgisayar ne derse desin araç sadece kumandayı dinler; otonom sürüş ancak mandal `OTONOM`'a alındığında işler.

**Araçta neler YOK? (İşte bütün mimariyi belirleyen kısım!)**
- Tekerleğin hızını ölçen **enkoder yok**.
- Direksiyonun o an kaç derecede durduğunu söyleyen **açı sensörü yok**.
- **GPS yok**.
- **Ara hız yok:** Gaz pedalı kademeli değil; ya **gaz veriyoruz** ya da **gazı kesip frene basıyoruz**.
- **Geri gitme ve engelin etrafından şerit değiştirip dolanma yok.**

Özetle aracımızın temel felsefesi çok sade ve sağlamdır:
> **"Yolun önü temizse ilerle, önüne bir şey çıkarsa dur, önün açılınca 2 saniye nefes al ve yoluna devam et."**

---

## 2. Büyük Resim: Sistem 4 Katmandan Oluşuyor

Araçtaki yazılımları bir insan vücudu gibi düşünebilirsin:

```
1. GÖZLER (Algılama)  ──►  "Önümde 2.8 metrede engel var", "Sağa dön tabelası var"
         │
         ▼
2. KONUM & ROTA       ──►  "Haritada şuradayım, yolda kalmak için 6° sola kır"
         │
         ▼
3. BEYİN (mutex_node)──►  Saniyede 20 kez tüm raporlara bakıp TEK karar verir: GAZ / FREN + DİREKSİYON
         │
         ▼
4. KASLAR (seri düğüm)──►  Kararı USB'den Teensy'ye gönderir (201 = gaz, 202 = fren, 25..165 = direksiyon)
```

En önemli mimari kuralımız şu: **Gözler (algılama paketleri) asla kaslara doğrudan emir veremez.** Herkes raporunu ortaya koyar, son kararı tek bir hakem (`mutex_node`) verir, Teensy ile de sadece tek bir tercüman (`eski_seri_node`) konuşur.

---

## 3. Gözlerimiz Etrafı Nasıl Görüyor? (Algılama Katmanı)

### a) `engel_node` — Önümüzdeki Şeridin Nöbetçisi (LiDAR)
Aracın tam önünde, tamponun ilerisine doğru aracın genişliğinden biraz daha geniş hayali bir **dikdörtgen koridor (şerit)** uzatır.
- Önce yerdeki asfaltı (zemini) ve aracın kendi kaputunu çöpe atar.
- Kalan noktalara bakar: Ön tampona **3 metreden** yakında en az 10 noktalık bir kütle varsa **`DUR`**, **5 metreden** yakındaysa **`DİKKAT`**, yoksa **`GÜVENLİ`** der.
- **Çok akıllı bir emniyeti vardır (Körlük Kontrolü):** Diyelim ki LiDAR'ın üstüne çamur yapıştı, önüne biri bez örttü ya da LiDAR sarsıntıdan havaya doğru kaydı. O zaman önünde hiç engel noktası görmez ve yolu "bomboş" sanabilir! Bunu önlemek için `engel_node` sürekli *"Önümde normalde görmem gereken asfalt zemini görebiliyor muyum?"* diye kontrol eder. Zemini göremiyorsa **"LiDAR KÖR!"** diye alarm verir ve araç hemen durur.

### b) `nesne_node` — Hareketli Nesne ve Çarpışma Hesaplayıcı (LiDAR)
`engel_node` sadece "önümde bir şey var mı" derken, `nesne_node` işi bir adım ileri taşır:
- Noktaları gruplayıp **3 boyutlu kutulara** böler (uzun duvar benzeri kümeleri yapı, diğerlerini engel olarak işaretler).
- Bu kutulara numara verip kare kare takip eder ve **hızlarını** ölçer.
- Mesela bir yaya henüz 3 metreden uzakta (diyelim 4.5 metrede) ama koşarak araca doğru geliyor. Hızından hesapladığımız **çarpışma süresi 2.5 saniyenin altına düştüyse**, 3 metreye girmesini beklemeden tehlikeyi haber verir.

### c) `zed_alan_node` — Kameradaki Yaya Gözcüsü (ZED)
ZED kameranın kendi yapay zekâsının bulduğu insan kutularını alır; kaldırımdakileri veya çok uzaktakileri eler, sadece bizim ön koridorumuzda (`0.5 – 6 m` arasında) olanları sayar.
- Kamera gece karanlığında kaldıysa, güneş tam lense vurduysa ya da lens kapalıysa görüntünün parlaklık ve kontrastından bunu anlayıp **"ZED KÖR"** der.

### d) `tabela_node` — Trafik Tabelası Okuyucu (ZED + YOLO `best.pt`)
ZED kameradan gelen görüntüyü eğittiğimiz 25 sınıflı YOLO modeline (`best.pt`) verir.
- Tabelayı bulduğunda ZED'in derinlik haritasına gider, arka plan karışmasın diye tabela kutusunun tam orta `%50`'lik kısmındaki piksellerin ortancasını alarak **"Sağa dön tabelası, 4.2 metre uzakta, %94 eminim"** diye `/tabela/liste` üzerinden yayınlar.
- Tabela seçiliyken karar düğümü her sınıfta ZED’den 3 m veya daha yakında fren ister. Panel, `tabela_node` birden fazla karedeki gözlemleri birleştirip tabelayı doğrulayınca sınıf adını gösterir. Fren için geçerli yakın mesafe gerekir. Yeniden kalkış için durduran tabela 2 saniye boyunca güncel karelerde görünmemeli ve diğer sürüş koşulları uygun olmalı.

---

## 4. Direksiyonu Nasıl Yönetiyoruz? (İki Sürüş Modu)

Kontrol Merkezi'nde sürüşü başlatırken iki moddan birini seçiyoruz:

### Mod 1: Rotasız Sürüş ("Dümdüz Git, Engelde Dur")
Harita veya rota yoktur. Direksiyon hep aracın düz gitme değerinde (`82`) tutulur. (İstenirse ayar dosyasında `yon_tutma` açılarak LiDAR odometrisi veya ZED IMU ile aracın ilk baktığı açı hafızaya alınır; araç yolda hafif sağa çekerse sola, sola çekerse sağa küçük düzeltmeler yapılır.)

### Mod 2: Rota ile Sürüş ("Haritadaki Çizgiyi Takip Et")
GPS olmadığı için kendi haritamızı kendimiz yapıp kullanıyoruz:
1. **Önce Harita ve Rota Hazırlığı:** Aracı kumandayla pistte bir kez gezdirip **SLAM Kayıt** sekmesinden LiDAR + IMU kaydı alıyoruz. Sonra **Rota Planlayıcı** sekmesinde bu kayıttan 3 boyutlu harita (`harita.pcd`) çıkarıp, kuşbakışı harita üzerinde tıklayarak aracın gideceği yolu çiziyoruz.
2. **`lokalizasyon_node` ("Ben Şu An Haritanın Neresindeyim?"):** Sürüş başladığında LiDAR'ın o an gördüğü duvarları, direkleri ve binaları önceden çıkardığımız haritanın üstüne yapboz parçası gibi oturtur (**NDT algoritması**).
   - Saçmalamaya karşı **mantık süzgeci** vardır: *"Bu araç 0.1 saniyede 30 santimden fazla zıplayamaz, 3 dereceden fazla dönemez, havaya kalkamaz."* Eşleşme bozulursa ve 5 tur üst üste yerini bulamazsa **`KAYIP`** ilan eder.
3. **`rota_takip` ("Direksiyonu Ne Kadar Çevireyim?"):** Aracın haritadaki konumunu alınca, çizdiğimiz rotanın **2.5 metre ilerisindeki** hedef noktaya bakar (**Pure Pursuit** yöntemi). Tıpkı gerçek bir sürücünün tamponun ucuna değil de biraz ileriye bakarak viraj alması gibi, o noktaya tatlı bir kavisle girecek direksiyon açısını hesaplar.
   - Eğer araç rotadan **2 metreden fazla koptuysa**, **konum kaybolduysa** ya da **yolun bitişine 1 metreden az kaldıysa**, beynimize *"Dur!"* sinyali yollar.

---

## 5. Beyin Nasıl Karar Veriyor? (`mutex_node`)

`mutex_node` saniyede **20 kez** (her 50 milisaniyede bir) çalışır. Önünde yukarıdan aşağıya sıralanmış katı bir kural listesi vardır; **en üstte hangi kural tutarsa o uygulanır:**

1. **`BEKLIYOR` (Fren):** Henüz ekrandan *"Sürüşü başlat"* denmediyse araç kımıldamaz. Sistem ilk açıldığında **her zaman** bu durumda, yani frende başlar.
2. **`SURE_DOLDU` (Fren):** Deneme için bir süre sınırı konduysa (ör. "15 saniye git dur") ve süre bittiyse frene basar.
3. **`VERI_YOK` (Fren):** LiDAR'dan, nesne algılamadan, (açıksa) ZED'den veya rota takipçisinden **0.5 saniyedir** yeni veri gelmiyorsa — ya da **LiDAR veya seçili ZED kör** olduysa — araç anında frene asılır. Yani bir program çökerse veya kablo temassızlık yaparsa araç körlemesine gitmez.
4. **`ROTA_DUR` (Fren):** Rota modundayız ve `rota_takip` *"Rota bitti"*, *"Konumu kaybettim"* ya da *"Rotadan çok saptık"* dedi.
5. **`DUR` (Fren):** LiDAR koridorunda durma mesafesinde engel var **veya** koridordaki bir nesneyle çarpışmaya 2.5 saniyeden az kaldı.
6. **`ZED_DUR` (Fren):** ZED ön koridorda yaya algıladığı sürece araç frende kalır. Yaya çekilince kalkış beklemesi başlar.
7. **`KALKIS_BEKLE` (Fren):** Önümüzdeki engel az önce çekildi! Araç hemen fırlamaz; yolun gerçekten temizlendiğinden emin olmak için **2 saniye** boyunca yol boş kalana kadar frende bekler.
8. **`DIKKAT` (Gaz Açık, Sarı Uyarı):** Engel durma mesafesinde değil ama dikkat bölgesinde (ön tampona 3–5 metre arası). Arayüzde sarı renkli *"Dikkat"* yazar ama araç durmaz (ayar dosyasından istenirse dikkatte gaz kesme açılabilir).
9. **`GIDIYOR` (Gaz Açık!):** Yukarıdaki engellerin hiçbiri yoksa gaz verir ve hesaplanan direksiyon açısıyla ilerler.

---

## 6. Kaslar ve Son Emniyet Katmanı (`eski_seri_node` & Teensy)

Beyin kararını verdiğinde USB portuna kendisi yazmaz; `/arac/komut` mesajını yayınlar. Bunu `eski_seri_node` yakalayıp Teensy'nin anladığı tek sayılık (1 byte) dile çevirir:
- **`201`** → Gaz ver
- **`202`** → Fren yap
- **`25` .. `165`** → Direksiyon açısı (`25` tam sol, `82` düz, `165` tam sağ)
- **`204`** → Vites yönünü tersine çevir

Burada sahada hayat kurtaran **3 küçük ama kritik numara** vardır:
1. **Otomatik İleri Vites (`204` düzeltmesi):** Araçtaki mevcut Teensy yazılımı, kumandadan `OTONOM` moduna her geçildiğinde vitesi varsayılan olarak "geri"de başlatıyor. Seri düğümümüz Teensy'nin otonoma geçtiğini duyduğu an hemen frene basar, **tek bir kez `204` gönderip vitesi ileriye alır** ve motor oturana kadar 1.5 saniye frende bekler.
2. **Direksiyon Titreme Önleyici (Histerezis):** Rota takipçisi 82, 83, 82 diye milimetrik oynadığında direksiyon motoru sürekli zorlanıp titremesin diye, son gönderilen değerden **en az 2 birim (~1 derece)** fark yoksa yeni açı gönderilmez.
3. **Haberleşme Koparsa Otomatik Fren:** Beyin (`mutex_node`) herhangi bir sebeple susarsa, seri düğüm **0.3 saniye** sonra otomatik olarak `202` (fren) basar; program kapatılırken de son iş olarak frene basıp direksiyonu düzler.

---

## 7. Kontrol Merkezi (`kontrol_paneli`) Ne İşe Yarıyor?

Eskiden araç başında 5-6 ayrı terminal açıp komut yazmak gerekiyordu; **Robotaksi Kontrol Merkezi** bunların hepsini tek dokunmatik/görsel ekranda topluyor:
- **Otonom Sürüş:** Rotasız mı rota ile mi gideceğini, ZED yaya ve ZED tabela algılamanın açılıp açılmayacağını seçersin. Sistemi başlattığında tüm adımları (LiDAR geliyor mu, kör mü, ZED hazır mı, tabela modeli yüklendi mi, Teensy bağlı mı, haritada konum bulundu mu) tek tek tikleyerek doğrular. **Hepsi yeşil olmadan "Sürüşü başlat" tuşunu aktif etmez.**
- Üstteki dev renkli **Karar Şeridi**, uzaktan bile okunacak şekilde aracın o anki kararını ve **tam sebebini** yazar (*"Duruyor: engel — LiDAR: ön tampona 2.1 m"*, *"Direksiyon 8° sağa: rota sağa dönüyor"*). Yanındaki kırmızı **"Frene al"** tuşu hiçbir onay sormadan anında aracı frene alır.
- **SLAM Kayıt, Rota Planlayıcı ve Araç Ayarları** sekmeleriyle de kayıt alma, harita çıkarma, rota çizme ve durma/koridor mesafelerini değiştirme işleri aynı pencereden yapılır.
