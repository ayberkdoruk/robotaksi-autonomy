"""
Haritayı üstten çizen tuval (Rota Planlayıcı ve Otonom Sürüş ortak kullanır).

  noktalar zeminden yüksekliğe göre renkli (KATMANLAR; beyaz = LiDAR orayı hiç görmedi), kayıttaki sürüşün izi gri kesikli, rota mavi (1. nokta yeşil,
  son nokta kırmızı), aracın yeri dolu mavi ok, gösterilen başlangıç yeri sarı boş ok.

duzenlenebilir=True (Rota Planlayıcı):
  sol tık = sona nokta ekle · noktayı sürükle = taşı · sağ tık (noktada) = sil
Her zaman: tekerlek = yakınlaştır · sağ / orta tuşla sürükle = kaydır
konum_modu(True) (Otonom Sürüş, başlangıç yeri): tıkla = yer, sürükle = baktığı yön → konum_secildi
"""

import math

import numpy as np
from python_qt_binding.QtCore import QPointF, QRectF, Qt, Signal
from python_qt_binding.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

from . import tema

# HaritaVerisi alanı → (renk, nokta boyu (m), açıklama). Sırayla çizilir: engel en üstte.
KATMANLAR = {"yuksek": ((168, 190, 216), 0.1, "3 m'den yüksek"), "zemin": ((206, 212, 219), 0.2, "Zemin"),
             "alcak": ((186, 142, 92), 0.1, "0.3–0.7 m"), "engel": ((52, 60, 70), 0.1, "0.7–3 m")}
YAKIN_PX = 10


class HaritaTuvali(QWidget):
    degisti = Signal()                            # rota noktaları değişti
    konum_secildi = Signal(float, float, float)   # x, y, yaw (radyan)

    def __init__(self, duzenlenebilir=False, parent=None):
        super().__init__(parent)
        self.duzenlenebilir = duzenlenebilir
        self.setMinimumSize(300, 220)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self.katmanlar, self.iz = {}, np.zeros((0, 2))
        self.noktalar = []
        self.arac = None
        self.baslangic = None
        self._konum_modu = False
        self.olcek, self.merkez = 10.0, (0.0, 0.0)
        self.mesaj = "Harita seçilmedi"
        self.ipucu_goster = True
        self._onbellek = self._onbellek_anahtar = None
        self._kaydir = self._surukle = self._konum_bas = self._fare = None

    # ---------------- veri ----------------
    def harita_ayarla(self, veri):
        self.katmanlar, self.iz = {ad: getattr(veri, ad) for ad in KATMANLAR}, veri.iz
        self.mesaj = ""
        self._onbellek = None
        self.sigdir()

    def harita_temizle(self, mesaj):
        self.katmanlar, self.iz = {}, np.zeros((0, 2))
        self.mesaj = mesaj
        self._onbellek = None
        self.update()

    def noktalar_ayarla(self, noktalar):
        self.noktalar = [[float(x), float(y)] for x, y in noktalar]
        self.update()

    def arac_ayarla(self, x=None, y=None, yaw=None):
        self.arac = None if x is None else (x, y, yaw)
        self.update()

    def konum_modu(self, acik):
        self._konum_modu = acik
        self.setCursor(Qt.CrossCursor if acik else Qt.ArrowCursor)
        self.update()

    def sigdir(self):
        tum = [a for a in (*self.katmanlar.values(), self.iz) if len(a)]
        if not tum:
            return
        p = np.vstack(tum)
        lo, hi = np.percentile(p, 1, axis=0), np.percentile(p, 99, axis=0)
        self.merkez = (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2))
        gen, yuk = max(hi[0] - lo[0], 1.0) * 1.15, max(hi[1] - lo[1], 1.0) * 1.15
        self.olcek = float(max(0.5, min(self.width() / gen, self.height() / yuk)))
        self._onbellek = None
        self.update()

    def kucuk_resim(self, w, h):
        """Onay penceresi için ön izleme (görünmeyen ayrı bir tuvalde çizilir; ekrandaki değişmez)."""
        t = HaritaTuvali()
        t.katmanlar, t.iz, t.mesaj = self.katmanlar, self.iz, self.mesaj
        t.noktalar, t.arac, t.ipucu_goster = [list(p) for p in self.noktalar], self.arac, False
        t.resize(w, h)
        t.sigdir()
        if len(t.noktalar) >= 2:       # rotaya sığdır
            n = np.array(t.noktalar)
            lo, hi = n.min(axis=0), n.max(axis=0)
            t.merkez = (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2))
            t.olcek = float(max(0.5, min(w / (max(hi[0] - lo[0], 5.0) * 1.4), h / (max(hi[1] - lo[1], 5.0) * 1.4))))
        resim = QPixmap(w, h)
        t.render(resim)
        return resim

    # ---------------- dönüşümler ----------------
    def ekrana(self, x, y):
        return (self.width() / 2 + (x - self.merkez[0]) * self.olcek,
                self.height() / 2 - (y - self.merkez[1]) * self.olcek)

    def dunyaya(self, px, py):
        return (float(self.merkez[0] + (px - self.width() / 2) / self.olcek),
                float(self.merkez[1] - (py - self.height() / 2) / self.olcek))

    def _yakin_nokta(self, px, py):
        en, en_d = None, YAKIN_PX
        for i, (x, y) in enumerate(self.noktalar):
            sx, sy = self.ekrana(x, y)
            d = math.hypot(sx - px, sy - py)
            if d <= en_d:
                en, en_d = i, d
        return en

    # ---------------- çizim ----------------
    def _arka_plan(self):
        w, h = max(1, self.width()), max(1, self.height())
        anahtar = (w, h, round(self.olcek, 4), round(self.merkez[0], 3), round(self.merkez[1], 3))
        if self._onbellek is not None and self._onbellek_anahtar == anahtar:
            return self._onbellek
        # Kenara taşan kareleri de tek seferde süz, çizimden sonra payı kırp.
        pay = 5  # en büyük nokta 6 × 6 piksel
        tampon = np.full((h + 2 * pay, w + 2 * pay), 0xffffffff, dtype=np.uint32)
        for ad, nokta in self.katmanlar.items():
            if not len(nokta):
                continue
            renk, boy, _ = KATMANLAR[ad]
            kenar = max(1, min(pay + 1, math.ceil(boy * self.olcek)))
            sx = (w / 2 + (nokta[:, 0] - self.merkez[0]) * self.olcek).astype(np.int64)
            sy = (h / 2 - (nokta[:, 1] - self.merkez[1]) * self.olcek).astype(np.int64)
            ic = (sx > -kenar) & (sx < w) & (sy > -kenar) & (sy < h)
            sx, sy = sx[ic] + pay, sy[ic] + pay
            piksel = QColor(*renk).rgb()
            for dx, dy in np.ndindex(kenar, kenar):
                tampon[sy + dy, sx + dx] = piksel
        resim = QImage(tampon.data, tampon.shape[1], tampon.shape[0], QImage.Format_RGB32).copy(pay, pay, w, h)
        self._onbellek, self._onbellek_anahtar = resim, anahtar
        return resim

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.drawImage(0, 0, self._arka_plan())
        p.setPen(QPen(tema.renk("cizgi"), 1))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(0.5, 0.5, self.width() - 1, self.height() - 1))
        if self.mesaj:
            p.setPen(tema.renk("silik"))
            p.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap, self.mesaj)
            p.end()
            return
        if len(self.iz) > 1:
            p.setPen(QPen(QColor(150, 158, 168), 1.2, Qt.DashLine))
            adim = max(1, len(self.iz) // 600)
            p.drawPolyline(QPolygonF([QPointF(*self.ekrana(x, y)) for x, y in self.iz[::adim]]))
        self._rota_ciz(p)
        if self.baslangic is not None:
            self._ok(p, *self.baslangic, tema.renk("uyari"), dolu=False)
        if self._konum_modu and self._konum_bas is not None and self._fare is not None:
            x0, y0 = self._konum_bas
            x1, y1 = self.dunyaya(*self._fare)
            self._ok(p, x0, y0, math.atan2(y1 - y0, x1 - x0), tema.renk("uyari"), dolu=False)
        if self.arac is not None:
            self._ok(p, *self.arac, tema.renk("birincil"), dolu=True)
        metre = next(m for m in (1, 2, 5, 10, 20, 50, 100, 200, 500) if m * self.olcek >= 60)
        x0, y0 = 14, self.height() - 14
        p.setPen(QPen(tema.renk("soluk"), 2))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + metre * self.olcek, y0))
        p.drawText(QPointF(x0, y0 - 6), f"{metre} m")
        if self.ipucu_goster:
            self._aciklama_ciz(p)
            ipucu = ("Başlangıç yeri: tıkla = yer, sürükle = baktığı yön" if self._konum_modu else
                     "Sol tık: nokta ekle · Sürükle: taşı · Sağ tık: sil · Tekerlek: yakınlaştır · "
                     "Sağ tuşla sürükle: kaydır" if self.duzenlenebilir else
                     "Tekerlek: yakınlaştır · Sağ tuşla sürükle: kaydır")
            f = p.font()
            f.setPointSizeF(10.0)
            p.setFont(f)
            o = p.fontMetrics()
            en = min(o.horizontalAdvance(ipucu) + 20, self.width() - 16)
            k = QRectF(self.width() - en - 8, 8, en, o.height() + 8)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(255, 255, 255, 225))
            p.drawRoundedRect(k, 5, 5)
            p.setPen(tema.renk("soluk"))
            p.drawText(k.adjusted(8, 0, -8, 0), Qt.AlignCenter, o.elidedText(ipucu, Qt.ElideRight, int(en) - 16))
        p.end()

    def _aciklama_ciz(self, p):
        """Sağ altta renklerin anlamı."""
        f = p.font()
        f.setPointSizeF(10.0)
        p.setFont(f)
        o = p.fontMetrics()
        satir = o.height() + 2
        adlar = [(renk, yazi) for renk, _, yazi in KATMANLAR.values()] + [((255, 255, 255), "Görülmedi")]
        en = max(o.horizontalAdvance(yazi) for _, yazi in adlar) + 38
        k = QRectF(self.width() - en - 8, self.height() - satir * len(adlar) - 16, en, satir * len(adlar) + 8)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 255, 255, 225))
        p.drawRoundedRect(k, 5, 5)
        for i, (renk, yazi) in enumerate(adlar):
            y = k.top() + 4 + i * satir
            p.setPen(QPen(tema.renk("cizgi_koyu"), 1))
            p.setBrush(QColor(*renk))
            p.drawRect(QRectF(k.left() + 8, y + satir / 2 - 6, 12, 12))
            p.setPen(tema.renk("soluk"))
            p.drawText(QRectF(k.left() + 28, y, en - 32, satir), Qt.AlignLeft | Qt.AlignVCenter, yazi)

    def _rota_ciz(self, p):
        if not self.noktalar:
            return
        mavi = tema.renk("birincil")
        p.setPen(QPen(mavi, 3.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QPolygonF([QPointF(*self.ekrana(x, y)) for x, y in self.noktalar]))
        p.setBrush(mavi)
        p.setPen(Qt.NoPen)
        for (x1, y1), (x2, y2) in zip(self.noktalar[:-1], self.noktalar[1:]):
            a, b = self.ekrana(x1, y1), self.ekrana(x2, y2)
            if math.dist(a, b) < 30:
                continue
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            aci = math.atan2(b[1] - a[1], b[0] - a[0])
            p.drawPolygon(QPolygonF([QPointF(mx + 8 * math.cos(aci), my + 8 * math.sin(aci)),
                                     QPointF(mx + 6 * math.cos(aci + 2.5), my + 6 * math.sin(aci + 2.5)),
                                     QPointF(mx + 6 * math.cos(aci - 2.5), my + 6 * math.sin(aci - 2.5))]))
        son = len(self.noktalar) - 1
        yazilan = []                      # numarası yazılan noktalar: sık noktalarda numaralar üst üste binmesin
        # uçlar en son çizilir (üstte kalsın), numaralarda öncelik onların
        for i in (son, 0):
            yazilan += [i] if all(math.dist(self.ekrana(*self.noktalar[i]), self.ekrana(*self.noktalar[j])) >= 24
                                  for j in yazilan) else []
        for i in range(1, son):
            if all(math.dist(self.ekrana(*self.noktalar[i]), self.ekrana(*self.noktalar[j])) >= 24 for j in yazilan):
                yazilan.append(i)
        sira = list(range(1, son)) + [0] + ([son] if son else [])
        for i in sira:
            x, y = self.noktalar[i]
            sx, sy = self.ekrana(x, y)
            renk = tema.renk("basari") if i == 0 else tema.renk("hata") if i == son else mavi
            p.setPen(QPen(QColor("#ffffff"), 1.5))
            p.setBrush(renk)
            r = 9 if i == self._surukle else 7 if i in yazilan else 4.5
            p.drawEllipse(QPointF(sx, sy), r, r)
            if i not in yazilan:
                continue
            k = QRectF(sx - 13, sy - 28, 26, 18)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(255, 255, 255, 225))
            p.drawRoundedRect(k, 4, 4)
            p.setPen(tema.renk("yazi"))
            p.drawText(k, Qt.AlignCenter, str(i + 1))

    def _ok(self, p, x, y, yaw, renk, dolu):
        sx, sy = self.ekrana(x, y)
        boy = max(12.0, min(30.0, 2.2 * self.olcek))
        uc = [(boy, 0), (-boy * 0.6, boy * 0.5), (-boy * 0.3, 0), (-boy * 0.6, -boy * 0.5)]
        c, s = math.cos(-yaw), math.sin(-yaw)      # ekranda y aşağı: açı işareti ters
        p.setPen(QPen(renk, 2))
        p.setBrush(renk if dolu else Qt.NoBrush)
        p.drawPolygon(QPolygonF([QPointF(sx + c * u - s * v, sy + s * u + c * v) for u, v in uc]))

    # ---------------- fare ----------------
    def wheelEvent(self, olay):
        if self.mesaj:
            return
        k = olay.position() if hasattr(olay, "position") else olay.pos()
        once = self.dunyaya(k.x(), k.y())
        self.olcek = max(0.5, min(400.0, self.olcek * (1.2 if olay.angleDelta().y() > 0 else 1 / 1.2)))
        sonra = self.dunyaya(k.x(), k.y())
        self.merkez = (self.merkez[0] + once[0] - sonra[0], self.merkez[1] + once[1] - sonra[1])
        self.update()

    def mousePressEvent(self, olay):
        if self.mesaj:
            return
        px, py = olay.pos().x(), olay.pos().y()
        if olay.button() in (Qt.RightButton, Qt.MiddleButton):
            i = self._yakin_nokta(px, py) if (olay.button() == Qt.RightButton and self.duzenlenebilir) else None
            if i is not None:
                del self.noktalar[i]
                self.degisti.emit()
                self.update()
            else:
                self._kaydir = ((px, py), self.merkez)
            return
        if olay.button() != Qt.LeftButton:
            return
        if self._konum_modu:
            self._konum_bas = self.dunyaya(px, py)
            return
        if not self.duzenlenebilir:
            return
        i = self._yakin_nokta(px, py)
        if i is None:
            self.noktalar.append(list(self.dunyaya(px, py)))
            i = len(self.noktalar) - 1
            self.degisti.emit()
        self._surukle = i
        self.update()

    def mouseMoveEvent(self, olay):
        px, py = olay.pos().x(), olay.pos().y()
        self._fare = (px, py)
        if self._kaydir is not None:
            (fx, fy), (mx, my) = self._kaydir
            self.merkez = (mx - (px - fx) / self.olcek, my + (py - fy) / self.olcek)
            self.update()
        elif self._surukle is not None:
            self.noktalar[self._surukle] = list(self.dunyaya(px, py))
            self.update()
        elif self._konum_modu and self._konum_bas is not None:
            self.update()

    def mouseReleaseEvent(self, olay):
        px, py = olay.pos().x(), olay.pos().y()
        self._kaydir = None
        if self._surukle is not None:
            self._surukle = None
            self.degisti.emit()
            self.update()
        if self._konum_modu and self._konum_bas is not None and olay.button() == Qt.LeftButton:
            x0, y0 = self._konum_bas
            x1, y1 = self.dunyaya(px, py)
            yaw = math.atan2(y1 - y0, x1 - x0) if math.hypot(x1 - x0, y1 - y0) > 0.3 else (
                self.baslangic[2] if self.baslangic else 0.0)
            self._konum_bas = None
            self.konum_secildi.emit(x0, y0, yaw)
            self.update()

    def resizeEvent(self, _):
        self._onbellek = None
