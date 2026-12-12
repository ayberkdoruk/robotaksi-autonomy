"""
Araç ayarlarının dosyası: robotaksi_baslat/config/arac_olculeri.yaml (TERCİHLER bölümü).

Bu dosya launch'ların okuduğu tek kaynaktır; DUR / DİKKAT mesafeleri ve koridor oradan
hesaplanır (robotaksi_baslat/olculer.py). Yazarken sadece ilgili satırın DEĞERİ değişir:
yorumlar, sıra ve diğer satırlar aynen kalır. Yazma atomiktir (.tmp + os.replace) ve kaynak
dosyaya yapılır (colcon --symlink-install kurulumundaki bağlantı ezilmesin).
"""

import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory

from .tanimlar import AYARLAR, KORIDOR, alt_sinir


def yol():
    return os.path.realpath(os.path.join(get_package_share_directory("robotaksi_baslat"), "config",
                                         "arac_olculeri.yaml"))


def olculer(dosya):
    """Dosyanın ham içeriği (dict). Okunamazsa OSError / yaml.YAMLError."""
    with open(dosya, encoding="utf-8") as f:
        return {k: float(v) for k, v in (yaml.safe_load(f) or {}).items() if isinstance(v, (int, float))}


def yari_genislik(o):
    return max(o.get("lidar_sol_kenar", 0.0), o.get("lidar_sag_kenar", 0.0))


def degerler(o):
    """Ekranda gösterilen ayarlar (koridor = toplam genişlik)."""
    d = {}
    for a in AYARLAR:
        if a.anahtar == KORIDOR:
            d[a.anahtar] = round(2.0 * (yari_genislik(o) + o.get("yan_pay", 0.35)), 3)
        else:
            d[a.anahtar] = o.get(a.anahtar, a.varsayilan)
    return d


def dosya_alanlari(o, yeni):
    """Ekrandaki değerler → dosyaya yazılacak alanlar (koridor → yan_pay)."""
    alanlar = {}
    for k, v in yeni.items():
        if k == KORIDOR:
            alanlar["yan_pay"] = round(v / 2.0 - yari_genislik(o), 3)
        else:
            alanlar[k] = round(float(v), 3)
    return alanlar


def dogrula(o, yeni):
    """Hata metinleri (boşsa geçerli)."""
    hatalar = []
    for a in AYARLAR:
        v = yeni[a.anahtar]
        alt = alt_sinir(a, o, yeni)
        if not (alt - 1e-9 <= v <= a.ust + 1e-9):
            hatalar.append(f"{a.ad}: {v:g} {a.birim} geçersiz (izin verilen {alt:g} – {a.ust:g} {a.birim})")
    return hatalar


def _sayi(v):
    """3.0 → "3.0" (ROS ondalık ister), 0.35 → "0.35"."""
    s = f"{float(v):g}"
    return s if any(c in s for c in ".e") else s + ".0"


def yaz(dosya, alanlar):
    """alanlar: {anahtar: sayı}. Satır varsa değeri değişir, yoksa dosya sonuna eklenir."""
    with open(dosya, encoding="utf-8") as f:
        metin = f.read()
    for anahtar, deger in alanlar.items():
        desen = re.compile(rf"^({re.escape(anahtar)}:[ \t]*)([-+0-9.eE]+)([ \t]*)", re.M)

        def degistir(m, d=_sayi(deger)):
            bosluk = max(len(m.group(2)) + len(m.group(3)) - len(d), 1 if m.group(3) else 0)
            return f"{m.group(1)}{d}{' ' * bosluk}"     # yorum sütunu kaymasın
        yeni, n = desen.subn(degistir, metin, count=1)
        if n == 0:
            yeni = metin.rstrip("\n") + f"\n{anahtar}: {_sayi(deger)}\n"
        metin = yeni
    yaml.safe_load(metin)   # bozuk dosya yazılmasın
    gecici = dosya + ".tmp"
    with open(gecici, "w", encoding="utf-8") as f:
        f.write(metin)
    os.replace(gecici, dosya)
