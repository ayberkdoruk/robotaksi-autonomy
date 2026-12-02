"""
ZBEÜ OVAT aracının 3B modeli (aracın önü çizimi kullanır). Fotoğraflar ve SolidWorks yan görünüşünden.

Koordinat: ön tampon x = 0, geriye eksi; y sol +; z yerden (metre). Çizen taraf `nokta(x, y, z)` verir:
metre → ekran, doğrusal. Kamera aracın sağında, önünde ve yukarısında olmalı (görünen yüzler buna göre sıralı).
Gövdenin şekli sabittir; genişliği ve LiDAR'ın yeri ölçülerden gelir.
"""

import math

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QFont, QPainterPath, QPen, QPolygonF, QTransform

BOY = 2.15                                # ön tampon → arka (CAD ve rapor, Tablo 4)
YUKSEKLIK = 1.54                          # ZED'in tepesi

# Sağ yan görünüş (x, z)
ARKA_ALT, ARKA_UST = (-2.15, 0.19), (-2.15, 1.10)
TAVAN_ARKA, TAVAN_ON, SIPER = (-1.59, 1.35), (-0.90, 1.35), (-0.737, 1.25)
CAM_ALT, KAPUT_ON, BURUN, ON_ALT = (-0.71, 0.82), (-0.165, 0.82), (0.0, 0.62), (0.0, 0.19)
YAN = [ARKA_ALT, ARKA_UST, TAVAN_ARKA, TAVAN_ON, SIPER, CAM_ALT, KAPUT_ON, BURUN, ON_ALT]
PENCERE = [(-1.37, 1.30), (-0.93, 1.30), (-0.78, 1.22), (-0.755, 0.81), (-1.36, 0.80)]
CAMURLUK = [(-0.71, 0.17), (-0.53, 0.55), (-0.11, 0.57), (-0.01, 0.34), (-0.01, 0.19)]
TEKER_ICI = [(-0.65, 0.19), (-0.50, 0.51), (-0.13, 0.53), (-0.04, 0.33), (-0.04, 0.19)]
ON_TEKER, ARKA_TEKER = (-0.356, 0.275, 0.275), (-1.835, 0.22, 0.22)      # x, z, yarıçap (CAD)

GOVDE, CAM, SIYAH, METAL = QColor("#17708f"), QColor("#1d262d"), QColor("#14181b"), QColor("#b9c1c7")
SARI, KIRMIZI, BEYAZ = QColor("#f2d21b"), QColor("#c8201c"), QColor("#f5f8fa")
GOVDE_YAN, GOVDE_ON, GOVDE_UST, GOVDE_EGIK = GOVDE, QColor("#1a7fa1"), QColor("#2f9cbd"), QColor("#258fb1")
KENAR = QColor("#0c4558")


def ciz(p, nokta, sag, sol, lidar):
    """sag / sol: LiDAR'dan yan kenarlar; lidar: (x, z), LiDAR'ın modeldeki yeri (x eksi, ön tamponun gerisi)."""
    ys, yl = -sag, sol                                    # çamurluklar (en geniş yer)
    gs, gl = ys * 0.89, yl * 0.89                         # gövde
    olcek = nokta(1, 0, 0).x() - nokta(0, 0, 0).x()
    kenar = QPen(KENAR, max(0.6, 0.008 * olcek), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)

    def yuz(renk, *uclar, cizgi=kenar):
        p.setPen(cizgi or Qt.NoPen)
        p.setBrush(renk)
        p.drawPolygon(QPolygonF([nokta(*u) for u in uclar]))

    def serit(renk, a, b, pay=0.0, cizgi=kenar):          # aracın bir yanından öbürüne, (x, z) a → b arası yüz
        yuz(renk, (a[0], gs + pay, a[1]), (b[0], gs + pay, b[1]), (b[0], gl - pay, b[1]), (a[0], gl - pay, a[1]),
            cizgi=cizgi)

    def ara(a, b, t):
        return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t

    def duzlem(o, u, v):                                  # o: köşe, u / v: 1 metrelik yönler (v yukarı)
        c = nokta(*o)
        a, b = (nokta(*(o[i] + d[i] for i in range(3))) - c for d in (u, v))
        return QTransform(a.x(), a.y(), -b.x(), -b.y(), c.x(), c.y())

    def yazi(metin, o, u, v, boy):            # o: yazının ortası
        f = QFont(p.font())
        f.setBold(True)
        f.setPixelSize(100)
        yol = QPainterPath()
        yol.addText(0, 0, f, metin)
        k = yol.boundingRect()
        yol.translate(-k.center().x(), -k.center().y())
        t = QTransform.fromScale(boy / k.height(), boy / k.height()) * duzlem(o, u, v)
        p.setPen(Qt.NoPen)
        p.setBrush(BEYAZ)
        p.drawPath(t.map(yol))

    def teker(x, z, r, y, jant):
        t = duzlem((x, y, z), (1, 0, 0), (0, 0, 1))

        def daire(yaricap, renk, w=t):
            yol = QPainterPath()
            yol.addEllipse(QPointF(0, 0), yaricap, yaricap)
            p.setPen(Qt.NoPen)
            p.setBrush(renk)
            p.drawPath(w.map(yol))
        for d in range(7):                                # lastiğin eni (geriden öne)
            daire(r, SIYAH, duzlem((x, y + 0.12 - 0.02 * d, z), (1, 0, 0), (0, 0, 1)))
        daire(r * 0.97, QColor("#23292d"))
        if not jant:
            return
        daire(r * 0.74, METAL)
        daire(r * 0.66, QColor("#30383d"))
        p.setPen(QPen(METAL, r * 0.13 * olcek, Qt.SolidLine, Qt.FlatCap))
        for i in range(5):
            aci = math.pi / 2 + i * 2 * math.pi / 5
            p.drawLine(t.map(QPointF(0, 0)), t.map(QPointF(r * 0.68 * math.cos(aci), -r * 0.68 * math.sin(aci))))
        daire(r * 0.25, SIYAH)

    # gölge
    yuz(QColor(0, 0, 0, 45), (-BOY - 0.03, ys - 0.04, 0), (0.06, ys - 0.04, 0), (0.06, yl, 0), (-BOY - 0.03, yl, 0),
        cizgi=None)
    teker(*ARKA_TEKER, ys * 0.82, False)

    # üst ve ön yüzler
    serit(GOVDE_EGIK, ARKA_UST, TAVAN_ARKA)
    serit(CAM, ara(ARKA_UST, TAVAN_ARKA, 0.06), ara(ARKA_UST, TAVAN_ARKA, 0.94), 0.07)
    serit(GOVDE_UST, TAVAN_ARKA, TAVAN_ON)
    serit(GOVDE_EGIK, TAVAN_ON, SIPER)
    serit(GOVDE_ON, SIPER, CAM_ALT)
    serit(CAM, SIPER, CAM_ALT, 0.05)
    serit(GOVDE_UST, CAM_ALT, KAPUT_ON)
    yazi("BEUN", (-0.56 if lidar[0] > -0.42 else -0.32, 0, 0.82), (0, 1, 0), (-1, 0, 0), 0.15)
    serit(GOVDE_EGIK, KAPUT_ON, BURUN)
    serit(SIYAH, ara(KAPUT_ON, BURUN, 0.15), ara(KAPUT_ON, BURUN, 0.9), 0.06)     # ızgara
    a, b = ara(KAPUT_ON, BURUN, 0.05), ara(KAPUT_ON, BURUN, 0.95)
    yuz(GOVDE_EGIK, (a[0], -0.1, a[1]), (b[0], -0.1, b[1]), (b[0], 0.1, b[1]), (a[0], 0.1, a[1]))
    serit(GOVDE_ON, BURUN, ON_ALT)
    yuz(SIYAH, (0, -0.11, 0.59), (0, 0.11, 0.59), (0, 0.11, 0.55), (0, -0.11, 0.55), cizgi=None)
    for y in (gs + 0.01, gl - 0.12):                      # reflektörler
        yuz(BEYAZ, (0, y, 0.25), (0, y + 0.11, 0.25), (0, y + 0.11, 0.21), (0, y, 0.21), cizgi=None)

    # sağ yan
    yuz(GOVDE_YAN, *((x, gs, z) for x, z in YAN))
    yuz(CAM, *((x, gs, z) for x, z in PENCERE))
    p.setPen(QPen(KENAR, kenar.widthF() * 0.7))
    for x, ust in ((-1.38, 1.34), (-0.71, 0.80)):         # kapı
        p.drawLine(nokta(x, gs, 0.19), nokta(x, gs, ust))
    _amblem(p, duzlem((-1.04, gs, 0.56), (1, 0, 0), (0, 0, 1)), olcek)
    yazi("ZBEÜ OVAT", (-1.04, gs, 0.37), (1, 0, 0), (0, 0, 1), 0.065)
    yuz(SARI, (-2.12, gs, 1.03), (-2.03, gs, 1.03), (-2.03, gs, 0.94), (-2.12, gs, 0.94))      # acil durdurma
    p.setPen(Qt.NoPen)
    p.setBrush(KIRMIZI)
    p.drawEllipse(nokta(-2.075, gs - 0.03, 0.985), 0.03 * olcek, 0.03 * olcek)

    # ön sağ çamurluk ve teker (sol taraf gövdenin arkasında kalır)
    yuz(SIYAH, *((x, gs, z) for x, z in TEKER_ICI), cizgi=None)
    teker(*ON_TEKER, ys + 0.03, True)
    for k0, k1, renk in zip(CAMURLUK[1:], CAMURLUK[2:], (GOVDE_UST, SIYAH, SIYAH)):      # arka yüzü görünmez
        yuz(renk, (k0[0], gs, k0[1]), (k0[0], ys, k0[1]), (k1[0], ys, k1[1]), (k1[0], gs, k1[1]))
    yuz(GOVDE_ON, *((x, ys, z) for x, z in CAMURLUK + TEKER_ICI[::-1]))                    # dış kenarı

    # ZED (tavanda) ve LiDAR (kaputun önünde)
    p.setPen(QPen(SIYAH, 0.03 * olcek))
    p.drawLine(nokta(-0.97, 0, 1.35), nokta(-0.97, 0, 1.46))
    _kutu(yuz, -1.0, -0.93, -0.09, 0.09, 1.46, YUKSEKLIK, SARI.darker(115), SARI, SARI.lighter(125))
    yuz(SIYAH, (-0.93, -0.07, 1.525), (-0.93, 0.07, 1.525), (-0.93, 0.07, 1.475), (-0.93, -0.07, 1.475), cizgi=None)
    lx, lz = lidar
    _kutu(yuz, lx - 0.11, lx + 0.11, -0.13, 0.13, lz - 0.12, lz - 0.06, METAL.darker(130), METAL.darker(115), METAL)
    _silindir(p, nokta, lx, lz - 0.06, lz + 0.035, 0.055, SIYAH, olcek)
    _silindir(p, nokta, lx, lz + 0.035, lz + 0.055, 0.055, METAL, olcek)


def _kutu(yuz, x0, x1, y0, y1, z0, z1, yan, on, ust):
    yuz(yan, (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1))
    yuz(on, (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1))
    yuz(ust, (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1))


def _silindir(p, nokta, x, z0, z1, r, renk, olcek):
    def halka(z):
        return QPolygonF([nokta(x + r * math.cos(t), r * math.sin(t), z)
                          for t in (i * math.pi / 12 for i in range(24))])
    p.setPen(QPen(renk, 1))
    p.setBrush(renk)
    for i in range(13):
        p.drawPolygon(halka(z0 + (z1 - z0) * i / 12))
    p.setBrush(renk.lighter(140))
    p.drawPolygon(halka(z1))


def _amblem(p, t, olcek):
    """ZBEÜ OVAT altıgeni."""
    p.setPen(QPen(BEYAZ, max(0.8, 0.014 * olcek)))
    p.setBrush(Qt.NoBrush)
    for r in (0.10, 0.05):
        p.drawPolygon(t.map(QPolygonF([QPointF(r * math.sin(i * math.pi / 3), r * math.cos(i * math.pi / 3))
                                       for i in range(6)])))
    yol = QPainterPath()
    for i in range(6):
        c = QPointF(0.1 * math.sin(i * math.pi / 3), 0.1 * math.cos(i * math.pi / 3))
        yol.addEllipse(QRectF(c.x() - 0.014, c.y() - 0.014, 0.028, 0.028))
    p.setPen(Qt.NoPen)
    p.setBrush(BEYAZ)
    p.drawPath(t.map(yol))
