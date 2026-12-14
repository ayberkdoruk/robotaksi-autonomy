"""Aynı LiDAR turuna ait verileri birleştir. Zaman aşımı için alım saatini kullan."""

import math
from collections import OrderedDict

import numpy as np

from .geometri import donus
from .kacis import Cisim


class Taramalar:
    def __init__(self, kaynaklar):
        self.kaynaklar = set(kaynaklar)
        self.bekleyen = OrderedDict()
        self.temizle()

    def temizle(self):
        self.bekleyen.clear()
        self.son = {}
        self.zaman = -math.inf
        self.son_damga_ns = None

    def ekle(self, ad, msg, zaman):
        damga = msg.header.stamp
        damga_ns = int(damga.sec) * 1_000_000_000 + int(damga.nanosec)
        if damga_ns not in self.bekleyen:
            # Bekleyen karenin gecikmiş parçasını bag döngüsüyle karıştırma.
            if self.son_damga_ns is not None and damga_ns < self.son_damga_ns - 500_000_000:
                self.temizle()
            self.bekleyen[damga_ns] = (zaman, {})
            if len(self.bekleyen) > 10:
                self.bekleyen.popitem(last=False)
        ilk, kare = self.bekleyen[damga_ns]
        kare[ad] = msg
        if (self.kaynaklar == kare.keys()
                and (self.son_damga_ns is None or damga_ns > self.son_damga_ns)):
            self.son, self.zaman, self.son_damga_ns = dict(kare), ilk, damga_ns


def poz_oku(poz):
    q = poz.orientation
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not 0.95 < norm < 1.05 or not all(map(math.isfinite, (poz.position.x, poz.position.y))):
        raise ValueError('Geçersiz konum')
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return poz.position.x, poz.position.y, yaw


def kopuk(ayar, onceki, poz, eski_donem, donem):
    if onceki is None:
        return False
    fark = math.remainder(poz[2] - onceki[2], math.tau)
    return (eski_donem != donem or math.dist(onceki[:2], poz[:2]) > ayar.maks_sicrama
            or abs(math.degrees(fark)) > ayar.maks_yon_sicramasi)


def cisimleri_cevir(nesneler, poz):
    sonuc = []
    matris = donus(poz[2])
    for kayit in nesneler:
        n = kayit.nesne
        if (kayit.sinif not in ('yaya', 'engel', 'belirsiz')
                or not all(map(math.isfinite, (n.merkez.x, n.merkez.y, n.boyut.x, n.boyut.y,
                                               n.yon, n.hiz.x, n.hiz.y, n.carpisma_suresi)))
                or min(n.boyut.x, n.boyut.y) < 0):
            raise ValueError('Geçersiz nesne')
        xy = matris @ [n.merkez.x, n.merkez.y] + poz[:2]
        sonuc.append(Cisim(n.id, kayit.sinif, xy, poz[2] + n.yon, np.array([n.boyut.x, n.boyut.y]) / 2,
                            n.merkez.x, n.hareketli, math.hypot(n.hiz.x, n.hiz.y), n.carpisma_suresi))
    return sonuc
