---
name: multi-agent-workflow
description: Use when a substantial coding request arrives in this repo (new feature, multi-file change, bug investigation, refactor, independent review), or when delegating work to sonnet-coder subagents.
---

# Çoklu ajan iş akışı

Opus planlar, yönetir ve denetler; alt ajan olarak yalnız Sonnet (`sonnet-coder`) çalışır. Ajanın "bitti" demesi kanıt değildir.
Küçük işi (tek dosya, birkaç satır, soru) Opus kendisi yapar; delege etmek daha pahalıdır.

## 1. Analiz ve plan (Opus)
- Kodu oku, `git status` al: kullanıcının commit edilmemiş değişiklikleri hangi dosyalarda?
- Kabul kriterlerini denetlenebilir yaz. İşi dosya kümeleri **ayrık** parçalara böl.

## 2. Dağıtım

| İş | Kime |
|---|---|
| Kod + derleme / test çalıştırma gerektiren iş | Sonnet |
| Sınırlı dosyada kod, alternatif çözüm, ikinci göz, hata analizi | Sonnet (salt okunur görev olarak) |
| Mimari karar, güvenlik etkileyen son karar, denetim | Opus |

Her görev metni şu altı başlığı içerir: **Amaç · Değiştirilebilecek dosyalar · Mimari · Kısıtlar · Başarı kriterleri · Teslim biçimi**.
Ajanlar konuşmayı görmez; gereken her şeyi yaz. Gizli dosya (.env, anahtar, token) içeriği yazma.

## 3. Çağrı

**Sonnet:** Agent aracı, `subagent_type: "sonnet-coder"`. `model` parametresi verme (tanımdan gelir). Düzeltme: aynı ajana SendMessage.

Gemini / Antigravity (`agy`) kullanılmaz (2026-12-02'de bırakıldı: salt okunur denetimde yanlış alarm verdi, birçok dosyayı okuyamadı).

## 4. Koordinasyon
- Dosya kümeleri ayrık yazan görevler paralel olabilir; aynı dosyaya dokunan görevler **sırayla**.
- Salt okunur görevler paralel olabilir.
- Paralel yazma gerçekten kazandırıyorsa: `git worktree add <scratchpad>/wt-<ad> --detach`, Sonnet'e o worktree'nin yolunu ver.
  Worktree HEAD'den açılır; **commit edilmemiş kullanıcı değişikliklerini ve git'te olmayan `AGENTS.md`, `rslidar_*` depolarını içermez**.
  Aktarma: worktree'de `git add -N . && git diff --binary > x.patch`, incele, ana ağaçta `git apply --check x.patch` sonra `git apply x.patch`; biten worktree'yi `git worktree remove` ile kaldır.
- Salt okunur görevden önce / sonra parmak izi al, aynı kalmalı: `{ git status --porcelain -uall; git diff; } | sha256sum`.

## 5. Denetim (Opus, zorunlu)
1. `git status` + `git diff`: değişen her dosyayı oku; kapsam dışı ve kullanıcı değişikliğine dokunan satır var mı?
2. Her kabul kriteri için kanıt.
3. Mimari ve `AGENTS.md` / `.md/MIMARI.md` kuralları (tek Teensy yazıcısı, sahte sensör verisi yok, sade kod).
4. Kendin çalıştır: `colcon build --symlink-install --packages-select <paket>`; Python için `python3 -m py_compile`; varsa test; `git diff --check`. ROS testi yok, CI yalnız derler.
   Davranış gerekiyorsa kuru mod + gerçek kayıt; yapılamadıysa "denenmedi" yaz.
5. Eksik varsa aynı ajana somut geri bildirim (dosya:satır, beklenen). 2 turda düzelmezse Opus kendisi yapar. Sonra 1'e dön.

Kontrolü geçmeyen iş tamamlandı diye raporlanmaz.

## 6. Rapor
Kim ne yaptı · değişen dosyalar · çalıştırılan denetim ve gerçek sonucu · denenmeyenler · ajanların ayrıştığı noktalar ve Opus'un kararı.
`.md/en_son_ne_yapildi.md` kaydını Opus ekler (ajanlar değil). Commit / push yalnız kullanıcı isterse.
