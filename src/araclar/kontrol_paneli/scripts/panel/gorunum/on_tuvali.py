"""
Aracın önü, ölçekli 3B görünüş (sağ önden, yukarıdan): araç, yol koridoru, DUR ve DİKKAT bölgeleri, en yakın engel.
Otonom Sürüş (rotasız mod) ve Araç Ayarları ortak kullanır.

Koordinat: LiDAR (0, 0); x ileri = ekranda sağa, y sol = ekranda yukarı, z yerden (metre).
Eğik izdüşüm: x ekranda birebir ölçekli kalır (mesafeler okunabilir), y kısalır ve yana yatar.
Mesafe yazıları ÖN TAMPONDAN ölçülür (Araç Ayarları'ndaki gibi).
"""

from dataclasses import dataclass

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

from . import arac_modeli, tema

EGIK_Y, YATIK_Y, EGIK_Z = 0.52, 0.26, 0.84        # y yukarı, y sağa, z yukarı (ekranda, 1 metre başına)
DUR_RENK, DIKKAT_RENK = QColor("#f3b4b2"), QColor("#fbe3a3")


@dataclass
class Alan:
    """Çizilecek ölçüler (metre)."""
    on: float           # LiDAR → ön tampon
    sol: float
    sag: float
    durma: float        # ön tampondan DUR
    dikkat: float       # ön tampondan DİKKAT
    koridor: float      # toplam genişlik
    lidar_z: float      # yerden LiDAR'ın merkezine
    manevra: bool = False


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
        x_min, x_max = a.on - arac_modeli.BOY - 0.3 - YATIK_Y * yari, uzunluk + YATIK_Y * yari
        y_ust = max(EGIK_Y * yari, EGIK_Z * arac_modeli.YUKSEKLIK) + 0.1                   # ekranda, yol ekseninden
        y_alt = EGIK_Y * max(yari, a.sag) + 0.1
        olcek = min((self.width() - 24) / (x_max - x_min), (self.height() - pay_alt - 40) / (y_ust + y_alt))
        kaydir = (self.width() - olcek * (x_max - x_min)) / 2
        orta = 32 + (self.height() - pay_alt - 40 - olcek * (y_ust + y_alt)) / 2 + olcek * y_ust

        def nokta(x, y, z=0.0):
            return QPointF(kaydir + (x - x_min + YATIK_Y * y) * olcek, orta - (EGIK_Y * y + EGIK_Z * z) * olcek)

        def zemin(x0, x1):
            return QPolygonF([nokta(x0, -yari), nokta(x1, -yari), nokta(x1, yari), nokta(x0, yari)])

        def ust_kenar(x0, x1):                                # bölge yazısının yeri: uzak kenarın hemen altı
            return QRectF(nokta(x0, yari), nokta(x1, -yari)).adjusted(8, 4, -8, -4)

        # koridor ve bölgeler
        bitis = uzunluk
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#ffffff"))
        p.drawPolygon(zemin(a.on, bitis))
        if not a.manevra:
            p.setBrush(DIKKAT_RENK)
            p.drawPolygon(zemin(a.on + a.durma, a.on + dikkat))
            p.setBrush(DUR_RENK)
            p.drawPolygon(zemin(a.on, a.on + a.durma))
        p.setPen(QPen(tema.renk("cizgi_koyu"), 2, Qt.DashLine))
        for y in (-yari, yari):
            p.drawLine(nokta(a.on, y), nokta(bitis, y))
        p.setFont(kalin)
        if not a.manevra and olcek * a.durma > 60:
            p.setPen(QColor("#8f1413"))
            p.drawText(ust_kenar(a.on, a.on + a.durma), Qt.AlignLeft | Qt.AlignTop | Qt.TextDontClip, "DUR")
        if not a.manevra and olcek * (dikkat - a.durma) > 80:
            p.setPen(QColor("#6b4300"))
            p.drawText(ust_kenar(a.on + a.durma, a.on + dikkat), Qt.AlignLeft | Qt.AlignTop | Qt.TextDontClip,
                       "DİKKAT")

        arac_modeli.ciz(p, lambda x, y, z: nokta(x + a.on, y, z), a.sag, a.sol, (-a.on, a.lidar_z))

        # ölçüler: ön tampondan mesafeler (altta), koridor genişliği (sağda)
        p.setFont(kucuk)
        if not a.manevra:
            yakin = -max(yari, a.sag)
            taban = nokta(0, yakin).y()
            x0 = nokta(a.on, yakin).x()
            self._olcu(p, x0, nokta(a.on + a.durma, yakin).x(), taban + 14, f"{a.durma:.2f} m", "hata")
            self._olcu(p, x0, nokta(a.on + dikkat, yakin).x(), taban + 38, f"{dikkat:.2f} m", "uyari")
        p.setPen(tema.renk("soluk"))
        sag = QRectF(nokta(bitis, 0).x() - 160, nokta(bitis, 0).y() - 14, 150, 28)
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
