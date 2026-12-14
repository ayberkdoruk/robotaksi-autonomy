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
    """Noktalar (N, 2), zeminden yüksekliğe göre ayrılmış (zeminin altındakiler yansımadır, atılır)."""
    zemin: np.ndarray                 # -0.3 .. 0.3 m
    alcak: np.ndarray                 # 0.3 .. 0.7 m
    engel: np.ndarray                 # 0.7 .. 3 m: duvar, direk, araç, insan...
    yuksek: np.ndarray                # 3 m'den yukarı: ağaç, duvar üstü
    iz: np.ndarray                    # (K, 2)
    bilgi: dict = field(default_factory=dict)


def pcd_oku(yol):
    with open(yol, "rb") as f:
        veri = f.read()
    i = veri.index(b"DATA binary\n") + len(b"DATA binary\n")
    return np.frombuffer(veri, dtype=np.float32, offset=i).reshape(-1, 3)


def _seyrelt(q, boy):
    if len(q) == 0:
        return q
    # Tek sayı ile sırala, her (x, y) hücresinin ilk noktasını aynı sırada tut.
    x, y = np.floor(q / boy).astype(np.int64).T
    _, ilk = np.unique(x * (np.ptp(y) + 1) + y, return_index=True)
    return q[ilk]


def _zemin(p, boy=2.0, yari=3):
    """Her noktanın altındaki zeminin z'si. 2 m'lik hücrede zemin, en alçak güçlü yatay katmandır (0.2 m
    kalınlıkta, en dolu katmanın en az %70'i). En alçak nokta alınmaz: zeminin altında yansıma noktaları
    var. Sonra çevredeki 7 x 7 hücrenin ortancası (yanlış çıkan tek hücre kare kare leke yapmasın)."""
    x, y = (np.floor(eksen / boy).astype(np.int64) for eksen in p[:, :2].T)
    x -= x.min()
    y -= y.min()
    nx, ny = x.max() + 1, y.max() + 1
    k = np.floor(p[:, 2] / 0.1).astype(np.int64)
    k0 = k.min()
    hucre, ters = np.unique(x * ny + y, return_inverse=True)
    nk = k.max() - k0 + 2  # en üst katmanın yanına boş bir katman bırak
    sayim = np.bincount(ters * nk + (k - k0), minlength=len(hucre) * nk).reshape(-1, nk)
    katman = sayim[:, :-1] + sayim[:, 1:]
    z = ((katman >= 0.7 * katman.max(axis=1, keepdims=True)).argmax(axis=1) + 1 + k0) * 0.1
    izgara = np.full((nx + 2 * yari, ny + 2 * yari), np.nan)
    i, j = hucre // ny, hucre % ny
    izgara[i + yari, j + yari] = z
    pencere = np.lib.stride_tricks.sliding_window_view(izgara, (2 * yari + 1, 2 * yari + 1))
    return np.nanmedian(pencere[i, j].reshape(len(hucre), -1), axis=1)[ters]


def yukle(klasor):
    p = pcd_oku(os.path.join(klasor, "harita.pcd"))
    h = p[:, 2] - _zemin(p)
    zemin, alcak = (h >= -0.3) & (h < 0.3), (h >= 0.3) & (h < 0.7)
    engel, yuksek = (h >= 0.7) & (h < 3.0), h >= 3.0
    iz_yolu = os.path.join(klasor, "iz.txt")
    iz = np.loadtxt(iz_yolu, ndmin=2)[:, :2] if os.path.exists(iz_yolu) else np.zeros((0, 2))
    bilgi = {}
    try:
        with open(os.path.join(klasor, "harita_bilgi.yaml"), encoding="utf-8") as f:
            bilgi = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        pass
    return HaritaVerisi(_seyrelt(p[zemin, :2], 0.2), _seyrelt(p[alcak, :2], 0.1), _seyrelt(p[engel, :2], 0.1),
                        _seyrelt(p[yuksek, :2], 0.1), iz, bilgi)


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
