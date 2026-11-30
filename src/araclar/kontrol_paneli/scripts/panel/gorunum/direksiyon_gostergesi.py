"""
Canlı direksiyon: 25 (tam sol) .. 165 (tam sağ) cetveli, düz çizgisi, Teensy'ye giden değer.
Değerler Teensy servo birimidir; tekerin ölçülen açısı değildir (sensör yok).
"""

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QFont, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QWidget
from robotaksi_msgs.msg import AracKomutu

from . import tema

SOL, SAG = AracKomutu.DIREKSIYON_SOL, AracKomutu.DIREKSIYON_SAG


class DireksiyonGostergesi(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(86)
        self.setMinimumWidth(300)
        self._d = (None, None, None, "")

    def ayarla(self, duz, hesaplanan, giden, yazi=""):
        """None: veri yok / bayat."""
        if (duz, hesaplanan, giden, yazi) != self._d:
            self._d = (duz, hesaplanan, giden, yazi)
            self.update()

    def paintEvent(self, _):
        duz, hesaplanan, giden, yazi = self._d
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        buyuk, kucuk = QFont(self.font()), QFont(self.font())
        buyuk.setPointSizeF(28)
        buyuk.setBold(True)
        kucuk.setPointSizeF(10)

        # solda: Teensy'ye giden değer ve yönü
        p.setFont(buyuk)
        p.setPen(tema.renk("yazi" if giden is not None else "silik"))
        p.drawText(QRectF(0, 0, 90, 52), Qt.AlignCenter, "—" if giden is None else str(giden))
        yon = ""
        if giden is not None and duz is not None:
            fark = giden - duz
            yon = "düz" if fark == 0 else f"{abs(fark)} {'sağa' if fark > 0 else 'sola'}"
        p.setFont(kucuk)
        p.setPen(tema.renk("soluk"))
        p.drawText(QRectF(0, 52, 90, 24), Qt.AlignCenter, yon)

        # sağda: cetvel (sağ = büyük değer)
        x0, x1, y = 112.0, self.width() - 14.0, 48.0

        def yer(d):
            return x0 + (max(SOL, min(SAG, d)) - SOL) / (SAG - SOL) * (x1 - x0)

        p.drawText(QRectF(x0 - 8, 0, self.width() - x0, 22), Qt.AlignLeft | Qt.AlignVCenter, yazi)
        p.setPen(QPen(tema.renk("cizgi"), 8, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(QPointF(x0, y), QPointF(x1, y))
        if duz is not None:
            if giden is not None:
                p.setPen(QPen(tema.renk("birincil"), 8, Qt.SolidLine, Qt.FlatCap))
                p.drawLine(QPointF(yer(duz), y), QPointF(yer(giden), y))
            p.setPen(QPen(tema.renk("cizgi_koyu"), 2))
            p.drawLine(QPointF(yer(duz), y - 14), QPointF(yer(duz), y + 14))
        if hesaplanan is not None:           # üstte içi boş üçgen: histerezisten önceki komut
            h = yer(hesaplanan)
            p.setPen(QPen(tema.renk("birincil"), 2))
            p.setBrush(Qt.NoBrush)
            p.drawPolygon(QPolygonF([QPointF(h - 7, y - 20), QPointF(h + 7, y - 20), QPointF(h, y - 8)]))
        if giden is not None:
            p.setPen(QPen(tema.renk("yuzey"), 2.5))
            p.setBrush(tema.renk("birincil"))
            p.drawEllipse(QPointF(yer(giden), y), 9, 9)
        p.setPen(tema.renk("soluk"))
        p.drawText(QRectF(x0 - 8, 63, 100, 22), Qt.AlignLeft | Qt.AlignVCenter, f"Sol {SOL}")
        p.drawText(QRectF(x1 - 92, 63, 100, 22), Qt.AlignRight | Qt.AlignVCenter, f"Sağ {SAG}")
        if duz is not None:
            p.drawText(QRectF(yer(duz) - 50, 63, 100, 22), Qt.AlignCenter, f"Düz {duz}")
        p.end()
