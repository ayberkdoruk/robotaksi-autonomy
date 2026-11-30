"""
Sürüş haritasını (rota_surus/harita_hazirla çıktısı) arayüzde çizmek için okur.

  harita.pcd         nokta bulutu (binary, x y z float32)
  iz.txt             kayıttaki sürüşün izi (x y)
  harita_bilgi.yaml  başlangıç konumu vb.

Yükleme (~2-3 M nokta) arka planda YukleyiciIs ile yapılır; arayüz takılmaz.
"""

import os
from dataclasses import dataclass, field

import numpy as np
import yaml
from python_qt_binding.QtCore import QThread, Signal


@dataclass
class HaritaVerisi:
    engel: np.ndarray                 # (N, 2) duvar, direk, araç... (zeminden 0.7–3 m yukarıdaki noktalar)
    zemin: np.ndarray                 # (M, 2)
    iz: np.ndarray                    # (K, 2)
    bilgi: dict = field(default_factory=dict)


def pcd_oku(yol):
    with open(yol, "rb") as f:
        veri = f.read()
    i = veri.index(b"DATA binary\n") + len(b"DATA binary\n")
    return np.frombuffer(veri[i:], dtype=np.float32).reshape(-1, 3)


def _seyrelt(q, boy):
    if len(q) == 0:
        return q
    _, ilk = np.unique(np.floor(q / boy).astype(np.int64), axis=0, return_index=True)
    return q[ilk]


def yukle(klasor):
    """Engel: bulunduğu 2 m'lik hücrenin zemininden 0.7 .. 3 m yukarıdaki noktalar. Hücre zemini,
    hücredeki noktaların alttan %5'i (zeminin altına düşen birkaç hatalı nokta aşağı çekmesin)."""
    p = pcd_oku(os.path.join(klasor, "harita.pcd"))
    hucre = np.floor(p[:, :2] / 2.0).astype(np.int64)
    anahtar = hucre[:, 0] * 1_000_003 + hucre[:, 1]
    sira = np.lexsort((p[:, 2], anahtar))
    a = anahtar[sira]
    sinir = np.r_[0, np.nonzero(np.diff(a))[0] + 1]
    adet = np.diff(np.r_[sinir, len(a)])
    zemin_z = p[sira, 2][sinir + (adet * 0.05).astype(np.int64)]
    yer = np.empty(len(p), dtype=np.float32)
    yer[sira] = np.repeat(zemin_z, adet)
    yukseklik = p[:, 2] - yer
    engel = (yukseklik > 0.7) & (yukseklik < 3.0)
    iz_yolu = os.path.join(klasor, "iz.txt")
    iz = np.loadtxt(iz_yolu, ndmin=2)[:, :2] if os.path.exists(iz_yolu) else np.zeros((0, 2))
    bilgi = {}
    try:
        with open(os.path.join(klasor, "harita_bilgi.yaml"), encoding="utf-8") as f:
            bilgi = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        pass
    return HaritaVerisi(_seyrelt(p[engel, :2], 0.1), _seyrelt(p[~engel, :2], 0.2), iz, bilgi)


class YukleyiciIs(QThread):
    """bitti(klasor, HaritaVerisi | hata metni)"""
    bitti = Signal(str, object)

    def __init__(self, klasor, parent=None):
        super().__init__(parent)
        self.klasor = klasor

    def run(self):
        try:
            self.bitti.emit(self.klasor, yukle(self.klasor))
        except Exception as e:  # noqa: BLE001  (bozuk / eksik dosya ekranda yazar)
            self.bitti.emit(self.klasor, f"Harita okunamadı: {e}")
