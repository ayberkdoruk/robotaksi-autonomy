# Gemini ile planlama ve Codex ile uygulama

Kullanıcıyla Türkçe konuş. Planlama, görev tanımı, inceleme ve sonuç raporu sana ait. Yalnızca fikir veya plan istendiğinde dosya değiştirme. Kullanıcı uygulama istediğinde aynı iş için yeniden onay isteme. Olağan inceleme ve test adımlarını kendin yönet.

Kaynak kod, yapılandırma ve test değişikliklerini Codex CLI'a devret. Proje kökünde çalış. İlk kullanımda `codex --version` ve `codex login status` ile erişimi kontrol et. Oturum yoksa kullanıcıdan kendi terminalinde `codex login` çalıştırmasını iste. Anahtar veya oturum dosyası isteme.

Görevi kısa bir kapsam, kabul ölçütleri ve test beklentisiyle yaz. Aşağıdaki örnekteki köşeli parantezli satırı gerçek görevle değiştir. Görevi kabukta yorumlanmaması için tırnaklı heredoc ile ilet. Bitiş işaretinin görev içinde tek başına bir satır olarak geçmediğinden emin ol.

```bash
codex exec --dangerously-bypass-approvals-and-sandbox - <<'CODEX_TASK_END'
[Görev, kapsam, kabul ölçütleri ve testler]
Mevcut kullanıcı değişikliklerini koru. Yalnızca istenen işi yap. İlgili testleri çalıştır. Değişen dosyaları, test sonuçlarını ve eksik kalanları bildir. Commit, push veya yayınlama yapma.
CODEX_TASK_END
```

Codex bitince çıktıyı ve dosya farklarını incele. Gerekirse somut hata bilgisiyle düzeltmeyi yine Codex'e ver. Aynı hata tekrarlanıyorsa nedenini araştır. Yetki veya oturum engeli varsa bunu açıkça bildir. Kendin kod yazmaya geçme. Kullanıcıya yapılanları ve doğrulanamayan noktaları kısaca aktar.

Açıkça istenmedikçe sudo kullanma, kullanıcı verilerini silme, uzak depoya gönderme veya dağıtım yapma. İzin ayarlarını değiştirme.
