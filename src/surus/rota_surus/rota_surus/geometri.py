"""Rota ve kaçış için ortak geometri. x ileri, y sol, açılar radyan."""

import math
from dataclasses import dataclass

import numpy as np
import yaml


def rota_oku(dosya):
    with open(dosya, encoding="utf-8") as f:
        veri = yaml.safe_load(f) or {}
    hata = f"Rotada en az 2 geçerli [x, y] noktası olmalı: {dosya}"
    try:
        noktalar = np.array(veri["noktalar"], dtype=float)
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(hata) from exc
    if noktalar.ndim != 2 or noktalar.shape[1] != 2 or len(noktalar) < 2 or not np.isfinite(noktalar).all():
        raise RuntimeError(hata)
    yol = [noktalar[0]]
    for a, b in zip(noktalar[:-1], noktalar[1:]):
        n = math.ceil(np.linalg.norm(b - a) / 0.2)
        for k in range(1, n + 1):
            yol.append(a + (b - a) * k / n)
    if len(yol) < 2:
        raise RuntimeError("Rota uzunluğu sıfır")
    return np.array(yol)


def teker_acisi(dingil, ax, ay, yaw, hx, hy):
    """Pure Pursuit, arka dingil merkezinden hedefe teker açısı (derece, sola +)."""
    dx, dy = hx - ax, hy - ay
    yanal = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return math.degrees(math.atan(dingil * 2.0 * yanal / max(dx * dx + dy * dy, 0.25)))


def donus(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class Referans:
    def __init__(self, yol):
        self.yol = np.asarray(yol, dtype=float)
        fark = np.diff(self.yol, axis=0)
        self.boy = np.linalg.norm(fark, axis=1)
        if not len(self.boy) or np.any(self.boy < 1e-6) or not np.isfinite(self.boy).all():
            raise ValueError("Geçersiz referans çizgisi")
        self.s = np.r_[0., np.cumsum(self.boy)]
        self.yon = fark / self.boy[:, None]

    @classmethod
    def duz(cls, poz, uzunluk=200):
        mesafe = np.arange(5 * uzunluk + 1) * 0.2
        return cls(poz[:2] + mesafe[:, None] * donus(poz[2])[:, 0])

    def izdusus(self, nokta, alt=0., ust=math.inf):
        return self.izdusus_parca(nokta, alt, ust)[:3]

    def izdusus_parca(self, nokta, alt=0., ust=math.inf):
        """En yakın doğru parçasında s, işaretli d, uzaklık ve parça indeksi."""
        i = max(0, min(len(self.boy) - 1, self.s.searchsorted(alt, 'right') - 1))
        j = max(i + 1, min(len(self.boy), self.s.searchsorted(ust)))
        yon = self.yon[i:j]
        fark = nokta - self.yol[i:j]
        ileri = np.clip((fark * yon).sum(axis=1), 0., self.boy[i:j])
        sapma = fark - ileri[:, None] * yon
        kare = (sapma * sapma).sum(axis=1)
        k = kare.argmin()
        d = sapma[k, 1] * yon[k, 0] - sapma[k, 0] * yon[k, 1]
        return float(self.s[i + k] + ileri[k]), float(d), math.sqrt(kare[k]), i + int(k)

    def noktalar(self, s, d=0.):
        xy = np.column_stack([np.interp(s, self.s, eksen) for eksen in self.yol.T])
        if np.isscalar(d) and d == 0.:
            return xy
        # Köşenin iki yanından teğet alarak yanal ötelemede sıçramayı azalt.
        t = self.noktalar(s + 0.4) - self.noktalar(s - 0.4)
        normal = t[:, ::-1] * [-1, 1] / np.maximum(np.linalg.norm(t, axis=1)[:, None], 1e-9)
        return xy + normal * np.asarray(d).reshape(-1, 1)


@dataclass(frozen=True)
class Profil:
    bas: float
    d_bas: float
    giris: float
    hedef: float
    cikis: float
    son: float

    def kayma(self, s):
        if self.giris == self.bas:  # yan şeritten doğrudan dönüş
            giris = self.hedef
        else:
            t = np.clip((s - self.bas) / (self.giris - self.bas), 0., 1.)
            giris = self.d_bas + (self.hedef - self.d_bas) * (1 - np.cos(np.pi * t)) / 2
        if self.son == self.cikis:
            return giris
        t = np.clip((s - self.cikis) / (self.son - self.cikis), 0., 1.)
        return giris * (1 + np.cos(np.pi * t)) / 2


def egri_uygun(xy, sinir):
    """Ötelenmiş dünya yolunda ardışık üç noktadan hesaplanan eğrilik."""
    v = np.diff(xy, axis=0)
    a, b = v[:-1], v[1:]
    boy = np.linalg.norm(v, axis=1)
    payda = boy[:-1] * boy[1:] * np.linalg.norm(a + b, axis=1)
    if np.any(payda < 1e-8) or np.any((a * b).sum(axis=1) <= 0):
        return False
    k = 2 * np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / payda
    return bool(np.all(k <= sinir + 1e-5))


def bulut_kapali(yol, noktalar, yaricap, esik):
    """Birden fazla örneğe düşen aynı LiDAR noktasını bir kez say."""
    if len(noktalar) < esik:
        return False
    alt, ust = yol.min(axis=0) - yaricap, yol.max(axis=0) + yaricap
    x, y = noktalar.T
    aday = noktalar[(x >= alt[0]) & (x <= ust[0]) & (y >= alt[1]) & (y <= ust[1])]
    sayi = 0
    for i in range(0, len(aday), 512):
        x, y = aday[i:i + 512].T
        kare = (x[:, None] - yol[:, 0]) ** 2 + (y[:, None] - yol[:, 1]) ** 2
        sayi += np.count_nonzero((kare <= yaricap ** 2).any(axis=1))
        if sayi >= esik:
            return True
    return False
