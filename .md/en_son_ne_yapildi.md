# En son ne yapıldı

Yapılan her değişiklik buraya yazılır. En yeni kayıt en üstte, **en fazla 20 kayıt**: yenisi eklenince en eskisi silinir.
Biçim: `- GG.AA.YYYY SS.DD — kısa özet. 1) ... 2) ... (denendi mi, commit)`

- 30.11.2026 18.00 — Commit ve push kaydı. 1) 17.46 ve 17.56'daki işler 17.58'de commit edilip `main`'e push'landı (cd36dc2, ef515f5) 2) 17.56 kaydına eksik commit numarası yazıldı. (yalnız belge; bu kayıt kendi commit'iyle push'landı)
- 30.11.2026 17.56 — Karar şeridinde canlı sebep. 1) Duruş sebebi: engel / yaya olabilir / duvar, kamera, rota, veri kesilmesi; kalkış beklerken önceki duruş 2) Direksiyon sebebi ayrı satırda: rota dönüyor, araç rotadan kaymış, yönü sapmış (`rota_takip` `/rota/komut` `sebep`'ine yazar; açı hesabı değişmedi) 3) Karar git iken Teensy'ye fren gidiyorsa ya da Teensy bağlı değilse yazılır 4) Yeni dosya `moduller/surus/aciklama.py`. (masada gerçek kayıtla, kuru, iki modda denendi; DİKKAT, ZED, veri kesilmesi, rota bitti, Teensy yazıları görülmedi; araçta denenmedi; ef515f5)
- 30.11.2026 17.46 — Rota sonunda durma yeri düzeltildi. 1) Kalan mesafe arka dingilden değil LiDAR'dan (haritadaki ok) sayılıyor; önceden LiDAR son noktayı ~0.7 m geçince fren geliyordu, şimdi 1 m kala (`bitis_mesafesi`) 2) Bitince kalıcı fren zaten vardı, değişmedi (yeniden sürmek için sistem yeniden başlatılır). (masada gerçek kayıtla, kuru denendi: eski 18.69, yeni 17.09, son nokta 18.0; bitişten sonra 36 sn gaz yok; araçta denenmedi, cd36dc2)
- 30.11.2026 15.31 — Belgeler düzenlendi. 1) README'ler dışındaki belgeler `.md/` klasörüne taşındı (`kontrol_paneli/MIMARI.md` → `.md/kontrol_paneli_mimari.md`) 2) Bu kayıt dosyası açıldı. (bağlantılar denetlendi)
- 30.11.2026 15.26 — Direksiyonda iki düzeltme. 1) Canlı direksiyon verisi Otonom Sürüş sekmesinde gösteriliyor (istenen açı, hesaplanan, Teensy'ye giden) 2) Teensy'ye giden direksiyon 5'lik bloğa yuvarlanmıyor, histerezis var (2 birim); `duz_direksiyon` 84 → 82. (masada gerçek kayıtla denendi, araçta denenmedi; 6d111ed, cc88d0a)
- 30.11.2026 14.26 — Belgelerdeki düz direksiyon ve rota sınırları ayar dosyalarıyla eşitlendi. (6c016ab)
- 30.11.2026 14.25 — Önceki çalışmalar commit edildi. 1) ZED algılama, LiDAR koridor ve kör LiDAR kontrolü 2) Eski tek byte firmware için seri düğüm 3) Rota modu: NDT lokalizasyon ve rota takibi 4) SLAM kaydı 5) Genel mimari belgesi. (3e79948 … 83d3069)
- 30.11.2026 14.16 — Yeni Kontrol Merkezi (`kontrol_paneli`, 4 sekme) commit edildi. (b0c6903)
