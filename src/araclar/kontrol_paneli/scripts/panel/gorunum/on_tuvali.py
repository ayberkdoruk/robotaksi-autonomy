"""
Aracın önü, kuşbakışı ve ölçekli: araç, yol koridoru, DUR ve DİKKAT bölgeleri, en yakın engel.
Otonom Sürüş (rotasız mod) ve Araç Ayarları ortak kullanır.

Koordinat: LiDAR (0, 0); x ileri = ekranda sağa, y sol = ekranda yukarı (metre).
Mesafe yazıları ÖN TAMPONDAN ölçülür (Araç Ayarları'ndaki gibi).
"""

from dataclasses import dataclass

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

from . import tema

DUR_RENK, DIKKAT_RENK = QColor("#f3b4b2"), QColor("#fbe3a3")


@dataclass
class Alan:
    """Çizilecek ölçüler (metre)."""
    on: float           # LiDAR → ön tampon
    arka: float         # LiDAR → arka tampon
    sol: float
    sag: float
    durma: float        # ön tampondan DUR
    dikkat: float       # ön tampondan DİKKAT
    koridor: float      # toplam genişlik


class OnTuvali(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(320, 200)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.alan = None
        self.engel = None          # (x, y, "dur" | "dikkat" | "")
        self.mesaj = ""

    def alan_ayarla(self, alan):
        if alan != self.alan:
            self.alan = alan
            self.update()

    def engel_ayarla(self, engel, mesaj=""):
        if (engel, mesaj) != (self.engel, self.mesaj):
            self.engel, self.mesaj = engel, mesaj
            self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f3f5f7"))
        a = self.alan
        if a is None:
            p.setPen(tema.renk("silik"))
            p.drawText(self.rect(), Qt.AlignCenter, "Araç ölçüleri okunamadı")
            p.end()
            return
        kucuk = QFont(self.font())
        kucuk.setPointSizeF(10.5)
        kalin = QFont(self.font())
        kalin.setBold(True)
        dikkat = max(a.dikkat, a.durma + 0.5)
        uzunluk = a.on + max(dikkat + 1.6, 7.4)
        yari = a.koridor / 2
        pay_alt = 64                                          # ölçü çizgileri
        x_min, x_max = -a.arka - 0.5, uzunluk
        olcek = min((self.width() - 24) / (x_max - x_min), (self.height() - pay_alt - 40) / max(a.koridor + 0.6, 2.4))
        kaydir = (self.width() - olcek * (x_max - x_min)) / 2
        orta = (self.height() - pay_alt) / 2 + 8

        def nokta(x, y):
            return QPointF(kaydir + (x - x_min) * olcek, orta - y * olcek)

        def kutu(x0, x1, y0, y1):
            return QRectF(nokta(x0, y1), nokta(x1, y0))

        # koridor ve bölgeler
        bitis = x_max
        p.setPen(Qt.NoPen)
        p.fillRect(kutu(a.on, bitis, -yari, yari), QColor("#ffffff"))
        p.fillRect(kutu(a.on + a.durma, a.on + dikkat, -yari, yari), DIKKAT_RENK)
        p.fillRect(kutu(a.on, a.on + a.durma, -yari, yari), DUR_RENK)
        p.setPen(QPen(tema.renk("cizgi_koyu"), 2, Qt.DashLine))
        for y in (-yari, yari):
            p.drawLine(nokta(a.on, y), nokta(bitis, y))
        p.setFont(kalin)
        if olcek * a.durma > 60:
            p.setPen(QColor("#8f1413"))
            p.drawText(kutu(a.on, a.on + a.durma, -yari, yari).adjusted(8, 4, -8, -4), Qt.AlignLeft | Qt.AlignTop, "DUR")
        if olcek * (dikkat - a.durma) > 80:
            p.setPen(QColor("#6b4300"))
            p.drawText(kutu(a.on + a.durma, a.on + dikkat, -yari, yari).adjusted(8, 4, -8, -4),
                       Qt.AlignLeft | Qt.AlignTop, "DİKKAT")

        self._arac(p, a, nokta, kutu, olcek)

        # ölçüler: ön tampondan mesafeler (altta), koridor genişliği (sağda)
        p.setFont(kucuk)
        taban = nokta(0, -max(yari, a.sol, a.sag)).y()
        self._olcu(p, nokta(a.on, 0).x(), nokta(a.on + a.durma, 0).x(), taban + 14, f"{a.durma:.2f} m", "hata")
        self._olcu(p, nokta(a.on, 0).x(), nokta(a.on + dikkat, 0).x(), taban + 38, f"{dikkat:.2f} m", "uyari")
        p.setPen(tema.renk("soluk"))
        sag = kutu(bitis - 150 / olcek, bitis, -yari, yari).adjusted(0, 4, -8, -4)
        p.drawText(sag, Qt.AlignRight | Qt.AlignVCenter, f"koridor {a.koridor:.2f} m")

        if self.engel is not None:
            x, y, seviye = self.engel
            x_ciz = min(x, bitis - 0.1)
            c = nokta(x_ciz, max(-yari, min(yari, y)))
            renk = tema.renk({"dur": "hata", "dikkat": "uyari"}.get(seviye, "asfalt"))
            p.setPen(QPen(QColor("#ffffff"), 2.5))
            p.setBrush(renk)
            p.drawEllipse(c, 9, 9)
            p.setFont(kalin)
            yazi = f"Engel {max(x - a.on, 0.0):.1f} m"
            en = p.fontMetrics().horizontalAdvance(yazi) + 16
            x0 = min(c.x() + 16, self.width() - en - 6)
            y0 = c.y() - 14 if abs(x0 - (c.x() + 16)) < 1 else c.y() - 44
            k = QRectF(x0, y0, en, 28)
            p.setPen(Qt.NoPen)
            p.drawRoundedRect(k, 5, 5)
            p.setPen(QColor("#ffffff"))
            p.drawText(k, Qt.AlignCenter, yazi)
        p.setFont(kucuk)
        if self.mesaj:
            p.setPen(tema.renk("soluk"))
            p.drawText(QRectF(12, 6, self.width() - 24, 24), Qt.AlignLeft | Qt.AlignVCenter, self.mesaj)
        p.end()

    def _arac(self, p, a, nokta, kutu, olcek):
        """Golf aracı boyutunda gövde (ölçüler dosyadan), tekerler ve LiDAR'ın yeri."""
        boy = a.on + a.arka
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#5b6772"))
        for x in (a.on - boy * 0.2, -a.arka + boy * 0.2):
            for y in (a.sol, -a.sag):
                p.drawRoundedRect(kutu(x - boy * 0.1, x + boy * 0.1, y - 0.09, y + 0.09), 3, 3)
        p.setBrush(tema.renk("asfalt"))
        p.drawRoundedRect(kutu(-a.arka, a.on, -a.sag, a.sol), 0.18 * olcek, 0.18 * olcek)
        p.setBrush(QColor("#8fa3b3"))
        p.drawRoundedRect(kutu(a.on - boy * 0.30, a.on - boy * 0.18, -a.sag * 0.78, a.sol * 0.78), 3, 3)
        p.setBrush(QColor("#ffffff"))
        p.drawEllipse(nokta(0, 0), 4.5, 4.5)

    @staticmethod
    def _olcu(p, x0, x1, y, yazi, renk):
        r = tema.renk(renk)
        p.setPen(QPen(r, 1.6))
        p.drawLine(QPointF(x0, y), QPointF(x1, y))
        for x in (x0, x1):
            p.drawLine(QPointF(x, y - 5), QPointF(x, y + 5))
        en = p.fontMetrics().horizontalAdvance(yazi) + 12
        k = QRectF((x0 + x1) / 2 - en / 2, y - 10, en, 20)
        p.fillRect(k, QColor("#f3f5f7"))
        p.drawText(k, Qt.AlignCenter, yazi)
