"""
Rota bölümü: hazır haritada (GLIM çıktısı + harita.pcd) waypoint ile rota çiz, kaydet, rotada sür.

  - Harita: ~/robotaksi_haritalar/<klasör>. harita.pcd yoksa "Haritayı hazırla" (rota_surus/harita_hazirla).
  - Harita üstten görünür: engeller (duvar, direk...) koyu, zemin soluk, kayıttaki sürüşün izi gri.
      sol tık = sona nokta ekle · noktayı sürükle = taşı · sağ tık (noktada) = sil
      tekerlek = yakınlaştır · sağ / orta tuşla sürükle = kaydır
  - "Aracın yerini göster": tıkla = aracın yeri, sürükle = baktığı yön. Lokalizasyon bu çevreyi arar.
  - Rotada sür: rota_surus.launch.py (lidar_surus yon_tutma:=rota + lokalizasyon + rota_takip).
    Aşamalar, "Sürüşü başlat" / "Frene al" Başlat bölümündekiyle aynı (surus_paneli.py).
"""

import math
import os
import re
import time

import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from python_qt_binding.QtCore import QPointF, QRectF, Qt, Signal
from python_qt_binding.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import (
    QHBoxLayout, QLabel, QLineEdit, QMessageBox, QScrollArea, QSizePolicy, QVBoxLayout, QWidget,
)
from std_msgs.msg import String

from . import komutlar, tema
from .bilesenler import Liste, dugme, etiket, kart
from .bolumler import BolumSayfasi, Gerek
from .surus_paneli import SurusPaneli, paket_var, renkli

HARITA_KOKU = os.path.expanduser("~/robotaksi_haritalar")
DURDURMA_SURESI = 15.0


# =============================================================================
# Harita dosyaları
# =============================================================================
def haritalari_listele():
    """GLIM çıktı klasörleri (traj_lidar.txt içeren), en yeni önce: [(ad, yol, hazir_mi)]"""
    sonuc = []
    try:
        for ad in os.listdir(HARITA_KOKU):
            yol = os.path.join(HARITA_KOKU, ad)
            if os.path.isfile(os.path.join(yol, "traj_lidar.txt")):
                sonuc.append((ad, yol, os.path.isfile(os.path.join(yol, "harita.pcd"))))
    except OSError:
        pass
    return sorted(sonuc, key=lambda x: (x[0].rsplit("_", 1)[0], x[0].endswith("_imu")), reverse=True)


def pcd_oku(yol):
    with open(yol, "rb") as f:
        veri = f.read()
    i = veri.index(b"DATA binary\n") + len(b"DATA binary\n")
    return np.frombuffer(veri[i:], dtype=np.float32).reshape(-1, 3)


def _seyrelt2(q, boy):
    if len(q) == 0:
        return q
    _, ilk = np.unique(np.floor(q / boy).astype(np.int64), axis=0, return_index=True)
    return q[ilk]


def harita_yukle(klasor):
    """(engel_xy, zemin_xy, iz_xy, bilgi). Engel: bulunduğu 2 m'lik hücrenin en alçak noktasından
    0.7 .. 3 m yukarıdaki noktalar (duvar, direk, araç...)."""
    p = pcd_oku(os.path.join(klasor, "harita.pcd"))
    hucre = np.floor(p[:, :2] / 2.0).astype(np.int64)
    anahtar = hucre[:, 0] * 1_000_003 + hucre[:, 1]
    # Hücre zemini: hücredeki noktaların alttan %5'i (zeminin altına düşen birkaç hatalı nokta
    # en alçak değeri aşağı çekiyor, zemin de engel gibi görünüyordu)
    sira = np.lexsort((p[:, 2], anahtar))
    a = anahtar[sira]
    sinir = np.r_[0, np.nonzero(np.diff(a))[0] + 1]
    adet = np.diff(np.r_[sinir, len(a)])
    zemin_z = p[sira, 2][sinir + (adet * 0.05).astype(np.int64)]
    yer = np.empty(len(p), dtype=np.float32)
    yer[sira] = np.repeat(zemin_z, adet)
    yukseklik = p[:, 2] - yer
    engel = (yukseklik > 0.7) & (yukseklik < 3.0)   # zemin ~0.5 m kalın çıkabiliyor (harita z tutarlılığı)
    iz = np.loadtxt(os.path.join(klasor, "iz.txt"), ndmin=2) if os.path.exists(
        os.path.join(klasor, "iz.txt")) else np.zeros((0, 2))
    bilgi = {}
    try:
        with open(os.path.join(klasor, "harita_bilgi.yaml"), encoding="utf-8") as f:
            bilgi = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        pass
    return _seyrelt2(p[engel, :2], 0.1), _seyrelt2(p[~engel, :2], 0.2), iz, bilgi


def rotalari_listele(klasor):
    d = os.path.join(klasor, "rotalar")
    try:
        return sorted((f[:-5] for f in os.listdir(d) if f.endswith(".yaml")), key=str.lower)
    except OSError:
        return []


def rota_oku(klasor, ad):
    with open(os.path.join(klasor, "rotalar", ad + ".yaml"), encoding="utf-8") as f:
        veri = yaml.safe_load(f) or {}
    return [[float(x), float(y)] for x, y in veri.get("noktalar", [])]


def rota_yaz(klasor, ad, noktalar):
    d = os.path.join(klasor, "rotalar")
    os.makedirs(d, exist_ok=True)
    yol = os.path.join(d, ad + ".yaml")
    with open(yol + ".tmp", "w", encoding="utf-8") as f:
        f.write("# Kontrol Merkezi > Rota ile çizildi. Harita çerçevesinde (m), sırayla, sadece ileri.\n")
        yaml.safe_dump({"harita": os.path.basename(klasor),
                        "noktalar": [[round(float(x), 3), round(float(y), 3)] for x, y in noktalar]},
                       f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(yol + ".tmp", yol)
    return yol


def rota_uzunlugu(noktalar):
    return sum(math.dist(a, b) for a, b in zip(noktalar[:-1], noktalar[1:]))


# =============================================================================
# Harita çizimi (üstten)
# =============================================================================
class HaritaCizimi(QWidget):
    degisti = Signal()                       # rota noktaları değişti
    konum_secildi = Signal(float, float, float)   # x, y, yaw (radyan)

    YAKIN_PX = 10

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)
        self.engel = np.zeros((0, 2))
        self.zemin = np.zeros((0, 2))
        self.iz = np.zeros((0, 2))
        self.noktalar = []
        self.arac = None            # (x, y, yaw) lokalizasyondan
        self.baslangic = None       # (x, y, yaw) kullanıcının gösterdiği
        self.konum_modu = False
        self.olcek = 10.0           # px / m
        self.merkez = (0.0, 0.0)
        self.mesaj = "Harita seçin"
        self._onbellek = None
        self._onbellek_anahtar = None
        self._kaydir = None         # (fare, merkez) kaydırma başlangıcı
        self._surukle = None        # sürüklenen nokta indeksi
        self._konum_bas = None      # konum modu: basılan dünya noktası
        self._fare = None

    # ---------------- veri ----------------
    def harita_ayarla(self, engel, zemin, iz):
        self.engel, self.zemin, self.iz = engel, zemin, iz
        self.mesaj = ""
        self._onbellek = None
        self.sigdir()

    def harita_temizle(self, mesaj):
        self.engel = self.zemin = self.iz = np.zeros((0, 2))
        self.mesaj = mesaj
        self._onbellek = None
        self.update()

    def sigdir(self):
        tum = [a for a in (self.engel, self.zemin, self.iz) if len(a)]
        if not tum:
            return
        p = np.vstack(tum)
        lo, hi = np.percentile(p, 1, axis=0), np.percentile(p, 99, axis=0)
        self.merkez = (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2))
        gen = max(hi[0] - lo[0], 1.0) * 1.15
        yuk = max(hi[1] - lo[1], 1.0) * 1.15
        self.olcek = float(max(1.0, min(self.width() / gen, self.height() / yuk)))
        self._onbellek = None
        self.update()

    # ---------------- dönüşümler ----------------
    def ekrana(self, x, y):
        return (self.width() / 2 + (x - self.merkez[0]) * self.olcek,
                self.height() / 2 - (y - self.merkez[1]) * self.olcek)

    def dunyaya(self, px, py):
        return (float(self.merkez[0] + (px - self.width() / 2) / self.olcek),
                float(self.merkez[1] - (py - self.height() / 2) / self.olcek))

    def _yakin_nokta(self, px, py):
        en, en_d = None, self.YAKIN_PX
        for i, (x, y) in enumerate(self.noktalar):
            sx, sy = self.ekrana(x, y)
            d = math.hypot(sx - px, sy - py)
            if d <= en_d:
                en, en_d = i, d
        return en

    # ---------------- çizim ----------------
    def _arka_plan(self):
        w, h = max(1, self.width()), max(1, self.height())
        anahtar = (w, h, round(self.olcek, 4), round(self.merkez[0], 3), round(self.merkez[1], 3),
                   tema.aktif_ad, len(self.engel))
        if self._onbellek is not None and self._onbellek_anahtar == anahtar:
            return self._onbellek
        zemin_renk = QColor(tema.hex_("cizim_zemin"))
        tampon = np.zeros((h, w, 4), dtype=np.uint8)
        tampon[:, :] = (zemin_renk.blue(), zemin_renk.green(), zemin_renk.red(), 255)
        for nokta, renk in ((self.zemin, (70, 64, 58)), (self.engel, (235, 225, 210))):
            if not len(nokta):
                continue
            sx = (w / 2 + (nokta[:, 0] - self.merkez[0]) * self.olcek).astype(np.int64)
            sy = (h / 2 - (nokta[:, 1] - self.merkez[1]) * self.olcek).astype(np.int64)
            ic = (sx >= 0) & (sx < w) & (sy >= 0) & (sy < h)
            tampon[sy[ic], sx[ic]] = (renk[2], renk[1], renk[0], 255)
            if nokta is self.engel and self.olcek > 6:   # yakında noktalar biraz kalın
                for dx, dy in ((1, 0), (0, 1), (1, 1)):
                    ic2 = (sx + dx < w) & (sy + dy < h) & ic
                    tampon[sy[ic2] + dy, sx[ic2] + dx] = (renk[2], renk[1], renk[0], 255)
        resim = QImage(tampon.data, w, h, 4 * w, QImage.Format_RGB32).copy()
        self._onbellek, self._onbellek_anahtar = resim, anahtar
        return resim

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.drawImage(0, 0, self._arka_plan())
        if self.mesaj:
            p.setPen(QColor(tema.hex_("cizim_yazi")))
            p.drawText(self.rect(), Qt.AlignCenter, self.mesaj)
            p.end()
            return

        # kayıttaki sürüşün izi
        if len(self.iz) > 1:
            p.setPen(QPen(QColor(140, 150, 160, 150), 1.2, Qt.DashLine))
            adim = max(1, len(self.iz) // 600)
            p.drawPolyline(QPolygonF([QPointF(*self.ekrana(x, y)) for x, y in self.iz[::adim]]))

        # rota
        if self.noktalar:
            p.setPen(QPen(QColor(tema.hex_("kart_baslat")), 3.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            p.drawPolyline(QPolygonF([QPointF(*self.ekrana(x, y)) for x, y in self.noktalar]))
            # yön okları (her parçanın ortasında)
            p.setBrush(QColor(tema.hex_("kart_baslat")))
            for (x1, y1), (x2, y2) in zip(self.noktalar[:-1], self.noktalar[1:]):
                a, b = self.ekrana(x1, y1), self.ekrana(x2, y2)
                if math.dist(a, b) < 30:
                    continue
                mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
                ang = math.atan2(b[1] - a[1], b[0] - a[0])
                uc = [QPointF(mx + 8 * math.cos(ang), my + 8 * math.sin(ang)),
                      QPointF(mx + 6 * math.cos(ang + 2.5), my + 6 * math.sin(ang + 2.5)),
                      QPointF(mx + 6 * math.cos(ang - 2.5), my + 6 * math.sin(ang - 2.5))]
                p.setPen(Qt.NoPen)
                p.drawPolygon(QPolygonF(uc))
            for i, (x, y) in enumerate(self.noktalar):
                sx, sy = self.ekrana(x, y)
                renk = tema.hex_("guvenli") if i == 0 else tema.hex_("dur") if i == len(self.noktalar) - 1 \
                    else tema.hex_("kart_baslat")
                p.setPen(QPen(QColor("#ffffff"), 1.5))
                p.setBrush(QColor(renk))
                r = 9 if i == self._surukle else 7
                p.drawEllipse(QPointF(sx, sy), r, r)
                p.setPen(QColor("#ffffff"))
                p.drawText(QRectF(sx - 12, sy - 22, 24, 14), Qt.AlignCenter, str(i + 1))

        # kullanıcının gösterdiği başlangıç
        if self.baslangic is not None:
            self._ok(p, *self.baslangic, QColor(tema.hex_("dikkat")), dolu=False)
        if self.konum_modu and self._konum_bas is not None and self._fare is not None:
            x0, y0 = self._konum_bas
            x1, y1 = self.dunyaya(*self._fare)
            self._ok(p, x0, y0, math.atan2(y1 - y0, x1 - x0), QColor(tema.hex_("dikkat")), dolu=False)
        # aracın lokalizasyondaki yeri
        if self.arac is not None:
            self._ok(p, *self.arac, QColor(tema.hex_("bilgi")), dolu=True)

        # ölçek çubuğu
        metre = next(m for m in (1, 2, 5, 10, 20, 50, 100, 200) if m * self.olcek >= 60)
        x0, y0 = 14, self.height() - 16
        p.setPen(QPen(QColor(tema.hex_("cizim_yazi")), 2))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + metre * self.olcek, y0))
        p.drawText(QPointF(x0, y0 - 6), f"{metre} m")
        ipucu = ("Aracın yeri: tıkla = yer, sürükle = baktığı yön" if self.konum_modu else
                 "sol tık: nokta ekle · sürükle: taşı · sağ tık: sil · tekerlek: yakınlaştır · sağ sürükle: kaydır")
        p.drawText(QRectF(0, 6, self.width() - 10, 18), Qt.AlignRight, ipucu)
        p.end()

    def _ok(self, p, x, y, yaw, renk, dolu):
        sx, sy = self.ekrana(x, y)
        boy = max(12.0, min(30.0, 2.2 * self.olcek))
        # ekranda y aşağı: açı işareti ters
        uc = [(boy, 0), (-boy * 0.6, boy * 0.5), (-boy * 0.3, 0), (-boy * 0.6, -boy * 0.5)]
        c, s = math.cos(-yaw), math.sin(-yaw)
        p.setPen(QPen(renk, 2))
        p.setBrush(renk if dolu else Qt.NoBrush)
        p.drawPolygon(QPolygonF([QPointF(sx + c * u - s * v, sy + s * u + c * v) for u, v in uc]))

    # ---------------- fare ----------------
    def wheelEvent(self, olay):
        if self.mesaj:
            return
        konum = olay.position() if hasattr(olay, "position") else olay.pos()
        px, py = konum.x(), konum.y()
        once = self.dunyaya(px, py)
        self.olcek = max(0.5, min(400.0, self.olcek * (1.2 if olay.angleDelta().y() > 0 else 1 / 1.2)))
        sonra = self.dunyaya(px, py)
        self.merkez = (self.merkez[0] + once[0] - sonra[0], self.merkez[1] + once[1] - sonra[1])
        self.update()

    def mousePressEvent(self, olay):
        if self.mesaj:
            return
        px, py = olay.pos().x(), olay.pos().y()
        if olay.button() in (Qt.RightButton, Qt.MiddleButton):
            i = self._yakin_nokta(px, py) if olay.button() == Qt.RightButton else None
            if i is not None:
                del self.noktalar[i]
                self.degisti.emit()
                self.update()
            else:
                self._kaydir = ((px, py), self.merkez)
            return
        if olay.button() != Qt.LeftButton:
            return
        if self.konum_modu:
            self._konum_bas = self.dunyaya(px, py)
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
        elif self.konum_modu and self._konum_bas is not None:
            self.update()

    def mouseReleaseEvent(self, olay):
        px, py = olay.pos().x(), olay.pos().y()
        if self._kaydir is not None:
            self._kaydir = None
        if self._surukle is not None:
            self._surukle = None
            self.degisti.emit()
            self.update()
        if self.konum_modu and self._konum_bas is not None and olay.button() == Qt.LeftButton:
            x0, y0 = self._konum_bas
            x1, y1 = self.dunyaya(px, py)
            yaw = math.atan2(y1 - y0, x1 - x0) if math.hypot(x1 - x0, y1 - y0) > 0.3 else (
                self.baslangic[2] if self.baslangic else 0.0)
            self._konum_bas = None
            self.konum_secildi.emit(x0, y0, yaw)
            self.update()

    def resizeEvent(self, _):
        self._onbellek = None


# =============================================================================
# Rota sayfası
# =============================================================================
class RotaSayfasi(BolumSayfasi):
    anahtar = "rota"
    baslik = "Rota"
    tur = "rota"
    veri_kaynagi = "rota"

    def __init__(self, app):
        super().__init__(app)
        self.mod = None            # None | "hazirla" | "rota"
        self.kimlik = ()
        self.klasor = None         # seçili harita klasörü
        self.rota_yolu = None      # sürüşte kullanılan rota dosyası
        self.bilgi = {}
        self._lok = ("", 0.0)      # (durum, zaman)  ROS iş parçacığı yazar
        self._rota_durum = ("", 0.0)
        self._arac = (None, 0.0)

        n = app.ros.node
        n.create_subscription(PoseStamped, "/lokalizasyon/poz", self._poz_geldi, 10)
        n.create_subscription(String, "/lokalizasyon/durum",
                              lambda m: setattr(self, "_lok", (m.data, time.monotonic())), 10)
        n.create_subscription(String, "/rota/durum",
                              lambda m: setattr(self, "_rota_durum", (m.data, time.monotonic())), 10)
        self.ilk_pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        # ---------------- harita seçimi ----------------
        ust = QHBoxLayout()
        ust.addWidget(etiket("Harita", "altbaslik"))
        self.harita_liste = Liste()
        self.harita_liste.setMinimumWidth(320)
        self.harita_liste.currentIndexChanged.connect(self._harita_secildi)
        ust.addWidget(self.harita_liste)
        ust.addWidget(dugme("Yenile", "yenile", tiklaninca=self._haritalari_doldur,
                            ipucu="~/robotaksi_haritalar klasörünü yeniden tara"))
        self.b_hazirla = dugme("Haritayı hazırla", "ayar", tiklaninca=self._hazirla,
                               ipucu="GLIM çıktısından sürüş haritasını (harita.pcd) üret (~1 dk)")
        ust.addWidget(self.b_hazirla)
        self.harita_bilgi = etiket("", "soluk")
        self.harita_bilgi.setTextFormat(Qt.RichText)
        ust.addWidget(self.harita_bilgi, 1)
        ust.addWidget(dugme("Sığdır", "yukari", tiklaninca=lambda: self.cizim.sigdir(),
                            ipucu="Haritanın tamamını göster"))

        self.cizim = HaritaCizimi()
        self.cizim.degisti.connect(self._rota_degisti)
        self.cizim.konum_secildi.connect(self._konum_secildi)

        sol = QVBoxLayout()
        sol.setSpacing(8)
        sol.addLayout(ust)
        sol.addWidget(self.cizim, 1)

        # ---------------- sağ sütun ----------------
        sag_ic = QWidget()
        sag = QVBoxLayout(sag_ic)
        sag.setContentsMargins(0, 0, 4, 0)
        sag.setSpacing(10)
        sag.addWidget(self._rota_karti())
        self.panel = SurusPaneli(
            app, "rota", "Rotada sür", "",
            baslat_istendi=self._rota_baslat, durdur_istendi=self._durdur,
            engel=self._baslatilamaz,
            ek_asama=("Haritada konum bulundu", self._konum_tamam),
            ek_bilgi=self._ek_bilgi, kompakt=True)
        sag.addWidget(self.panel)
        sag.addStretch()
        kaydirma = QScrollArea()
        kaydirma.setWidgetResizable(True)
        kaydirma.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        kaydirma.setFrameShape(QScrollArea.NoFrame)
        kaydirma.setWidget(sag_ic)
        kaydirma.setFixedWidth(450)

        govde = QHBoxLayout()
        govde.setSpacing(12)
        govde.addLayout(sol, 1)
        govde.addWidget(kaydirma)
        self.govde_duzen.addLayout(govde, 1)
        self._haritalari_doldur()

    # =====================================================================
    # Rota kartı
    # =====================================================================
    def _rota_karti(self):
        k = kart()
        d = QVBoxLayout(k)
        d.setContentsMargins(16, 14, 16, 14)
        d.setSpacing(8)
        d.addWidget(etiket("Rota", "baslik"))
        d.addWidget(etiket("Haritaya sol tıkla nokta ekle (sırayla, sadece ileri). Yeşil = başlangıç, "
                           "kırmızı = bitiş. Araç rotaya 5 m'den yakın olmalı.", "soluk", kaydir=True))

        satir = QHBoxLayout()
        self.rota_ad = QLineEdit()
        self.rota_ad.setPlaceholderText("rota adı (ör. duz_40m)")
        satir.addWidget(self.rota_ad, 1)
        satir.addWidget(dugme("Kaydet", "kaydet", tiklaninca=self._rota_kaydet))
        d.addLayout(satir)

        satir = QHBoxLayout()
        self.rota_liste = Liste()
        satir.addWidget(self.rota_liste, 1)
        satir.addWidget(dugme("Yükle", "yukle", tiklaninca=self._rota_yukle))
        d.addLayout(satir)

        satir = QHBoxLayout()
        satir.addWidget(dugme("Son noktayı sil", "sil", tiklaninca=self._son_sil))
        satir.addWidget(dugme("Temizle", "kapat", tiklaninca=self._temizle))
        d.addLayout(satir)
        self.rota_bilgi = etiket("", "soluk", kaydir=True)
        self.rota_bilgi.setTextFormat(Qt.RichText)
        d.addWidget(self.rota_bilgi)

        d.addWidget(etiket("Aracın yeri", "altbaslik"))
        self.b_konum = dugme("Aracın yerini göster", "goz", isaretlenebilir=True,
                             ipucu="Haritada aracın durduğu yere tıkla, baktığı yöne sürükle. "
                                   "Verilmezse kaydın başladığı yer kullanılır.")
        self.b_konum.toggled.connect(self._konum_modu)
        d.addWidget(self.b_konum)
        self.konum_bilgi = etiket("", "soluk", kaydir=True)
        self.konum_bilgi.setTextFormat(Qt.RichText)
        d.addWidget(self.konum_bilgi)
        return k

    # =====================================================================
    # Harita
    # =====================================================================
    def _haritalari_doldur(self):
        onceki = self.klasor
        self.harita_liste.blockSignals(True)
        self.harita_liste.clear()
        secilecek = 0
        for i, (ad, yol, hazir) in enumerate(haritalari_listele()):
            self.harita_liste.addItem(ad + ("" if hazir else "   (hazırlanmamış)"), yol)
            if yol == onceki:
                secilecek = i
        self.harita_liste.blockSignals(False)
        if self.harita_liste.count():
            self.harita_liste.setCurrentIndex(secilecek)
            self._harita_secildi()
        else:
            self.klasor = None
            self.cizim.harita_temizle(f"{HARITA_KOKU} içinde GLIM haritası yok")
            self._bilgileri_yaz()

    def _harita_secildi(self, *_):
        yol = self.harita_liste.currentData()
        if not yol or self.panel.calisiyor:
            return
        self.klasor = yol
        self.cizim.noktalar = []
        self.cizim.baslangic = None
        self.cizim.arac = None
        self._harita_ac()

    def _harita_ac(self):
        if not self.klasor:
            return
        if not os.path.isfile(os.path.join(self.klasor, "harita.pcd")):
            self.cizim.harita_temizle("Bu harita hazırlanmamış.\n'Haritayı hazırla' düğmesine basın (~1 dk).")
            self.bilgi = {}
        else:
            try:
                engel, zemin, iz, self.bilgi = harita_yukle(self.klasor)
                self.cizim.harita_ayarla(engel, zemin, iz)
            except (OSError, ValueError) as e:
                self.cizim.harita_temizle(f"Harita okunamadı: {e}")
                self.bilgi = {}
        self.rota_liste.clear()
        for ad in rotalari_listele(self.klasor):
            self.rota_liste.addItem(ad)
        self._bilgileri_yaz()

    def _hazir(self):
        return bool(self.klasor and os.path.isfile(os.path.join(self.klasor, "harita.pcd")))

    def _hazirla(self):
        if not self.klasor or self.mod:
            return
        if komutlar.paket_programi("rota_surus", "harita_hazirla") is None:
            QMessageBox.warning(self, "Paket yok", "rota_surus paketi derlenmemiş (colcon build).")
            return
        s = self.app.yonetici.surec("harita", "Harita hazırlama")
        s.durdurma_suresi = 5.0
        self.mod, self.kimlik = "hazirla", ("harita", self.klasor)
        self.app.esitle()

    # =====================================================================
    # Rota düzenleme
    # =====================================================================
    def _rota_degisti(self):
        self._bilgileri_yaz()

    def _son_sil(self):
        if self.cizim.noktalar:
            self.cizim.noktalar.pop()
            self.cizim.update()
            self._bilgileri_yaz()

    def _temizle(self):
        self.cizim.noktalar = []
        self.cizim.update()
        self._bilgileri_yaz()

    def _ad(self):
        return re.sub(r"[^A-Za-z0-9_-]+", "_", self.rota_ad.text().strip()).strip("_")

    def _rota_kaydet(self):
        if not self.klasor or len(self.cizim.noktalar) < 2:
            QMessageBox.information(self, "Rota", "Kaydetmek için haritada en az 2 nokta olmalı.")
            return
        ad = self._ad() or "rota"
        rota_yaz(self.klasor, ad, self.cizim.noktalar)
        self.rota_ad.setText(ad)
        self.rota_liste.clear()
        for r in rotalari_listele(self.klasor):
            self.rota_liste.addItem(r)
        self.rota_liste.setCurrentText(ad)
        self._bilgileri_yaz(renkli(f"'{ad}' kaydedildi ✓", "basari"))

    def _rota_yukle(self):
        ad = self.rota_liste.currentText()
        if not self.klasor or not ad:
            return
        try:
            self.cizim.noktalar = rota_oku(self.klasor, ad)
        except (OSError, yaml.YAMLError, ValueError, TypeError) as e:
            QMessageBox.warning(self, "Rota", f"Okunamadı: {e}")
            return
        self.rota_ad.setText(ad)
        self.cizim.update()
        self._bilgileri_yaz(renkli(f"'{ad}' yüklendi", "basari"))

    # =====================================================================
    # Aracın yeri
    # =====================================================================
    def _konum_modu(self, acik):
        self.cizim.konum_modu = acik
        self.cizim.setCursor(Qt.CrossCursor if acik else Qt.ArrowCursor)
        self.cizim.update()

    def _konum_secildi(self, x, y, yaw):
        self.cizim.baslangic = (x, y, yaw)
        self.b_konum.setChecked(False)
        if self.panel.calisiyor:   # çalışırken: lokalizasyona yeni başlangıç
            m = PoseWithCovarianceStamped()
            m.header.frame_id = "harita"
            m.header.stamp = self.app.ros.node.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.ilk_pub.publish(m)
        self._bilgileri_yaz()

    def _poz_geldi(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._arac = ((m.pose.position.x, m.pose.position.y, yaw), time.monotonic())

    # =====================================================================
    # Rotada sürüş
    # =====================================================================
    def _baslatilamaz(self):
        if self.mod == "hazirla":
            return True, "Harita hazırlanıyor"
        if not self._hazir():
            return True, "Önce haritayı hazırla"
        if len(self.cizim.noktalar) < 2:
            return True, "Haritaya en az 2 nokta koy"
        if not paket_var("rota_surus"):
            return True, "rota_surus paketi derlenmemiş"
        return False, ""

    def _rota_baslat(self, secim):
        engelli, sebep = self._baslatilamaz()
        if engelli:
            QMessageBox.information(self, "Rotada sür", sebep)
            return
        ad = self._ad() or "son_rota"
        self.rota_yolu = rota_yaz(self.klasor, ad, self.cizim.noktalar)
        s = self.app.yonetici.surec("rota", "Rotada sürüş")
        s.durdurma_suresi = DURDURMA_SURESI
        self.panel.sifirla(s.satir_no)
        self._lok = ("", 0.0)
        self._rota_durum = ("", 0.0)
        bas = self.cizim.baslangic
        bas_arg = f"{bas[0]:.3f},{bas[1]:.3f},{bas[2]:.4f}" if bas else ""
        self.mod = "rota"
        self.kimlik = ("rota", self.klasor, self.rota_yolu, bas_arg) + tuple(secim)
        self._bilgileri_yaz()
        self.app.esitle()

    def _durdur(self):
        self.mod, self.kimlik = None, ()
        self.app.esitle()

    def _konum_tamam(self):
        durum, zaman = self._lok
        return durum.startswith("TAMAM") and time.monotonic() - zaman < 1.0

    def _ek_bilgi(self):
        satirlar = []
        durum, zaman = self._lok
        if durum and time.monotonic() - zaman < 2.0:
            renk = "basari" if durum.startswith("TAMAM") and "zayif" not in durum else \
                "uyari" if durum.startswith(("TAMAM", "ARANIYOR")) else "hata"
            satirlar.append(renkli("Konum: " + durum, renk))
        else:
            satirlar.append(renkli("Konum: lokalizasyon bekleniyor (harita yükleniyor / LiDAR?)", "soluk"))
        durum, zaman = self._rota_durum
        if durum and time.monotonic() - zaman < 2.0:
            renk = "basari" if durum.startswith("TAKIP") else "bilgi" if durum.startswith("BITTI") else "uyari"
            satirlar.append(renkli("Rota: " + durum, renk))
        return satirlar

    def gereken_surecler(self):
        if self.mod == "hazirla":
            klasor = self.kimlik[1]
            return {"harita": Gerek(self.kimlik, "Harita hazırlama",
                                    lambda: [komutlar.paket_programi("rota_surus", "harita_hazirla"), klasor])}
        if self.mod == "rota":
            _, klasor, rota, bas_arg, zed, kuru, rviz = self.kimlik
            komut = ["ros2", "launch", "rota_surus", "rota_surus.launch.py", f"harita:={klasor}",
                     f"rota:={rota}", f"zed:={str(zed).lower()}", f"kuru:={str(kuru).lower()}",
                     f"rviz:={str(rviz).lower()}"]
            if bas_arg:
                komut.append(f"baslangic:={bas_arg}")
            return {"rota": Gerek(self.kimlik, "Rotada sürüş", lambda: komut)}
        return {}

    def gosterilen(self):
        return [("rota", "Rotada sürüş"), ("harita", "Harita hazırlama")]

    def ayrilabilir_mi(self):
        if self.panel.calisiyor:
            return QMessageBox.question(
                self, "Çalışıyor", "Rotada sürüş sistemi hâlâ çalışıyor. Çıkarsan kapatılacak "
                                   "(araç frene alınır).\n\nDevam edilsin mi?") == QMessageBox.Yes
        return True

    def ayrildi(self):
        self.mod, self.kimlik = None, ()

    def surec_degisti(self, anahtar):
        super().surec_degisti(anahtar)
        s = self.app.yonetici.surecler.get(anahtar)
        if anahtar == "harita" and s and not s.acik and self.mod == "hazirla":
            self.mod, self.kimlik = None, ()
            self._haritalari_doldur()
            self._harita_ac()
        if anahtar == "rota" and s and not s.acik:
            self.panel.surec_bitti()

    # =====================================================================
    # Ekran (10 Hz)
    # =====================================================================
    def _bilgileri_yaz(self, ek=""):
        if not self.klasor:
            self.harita_bilgi.setText("")
        elif self._hazir():
            n = self.bilgi.get("nokta_sayisi", "?")
            self.harita_bilgi.setText(renkli(f"hazır · {n} nokta", "basari"))
        else:
            self.harita_bilgi.setText(renkli("hazırlanmamış", "uyari"))
        noktalar = self.cizim.noktalar
        metin = f"{len(noktalar)} nokta · {rota_uzunlugu(noktalar):.1f} m" if noktalar else "Rota boş"
        if self.rota_yolu and self.panel.calisiyor:
            metin += f"<br>Sürülen: {os.path.basename(self.rota_yolu)}"
        self.rota_bilgi.setText(metin + (f"<br>{ek}" if ek else ""))
        if self.cizim.baslangic:
            x, y, yaw = self.cizim.baslangic
            self.konum_bilgi.setText(f"Gösterilen: x={x:.1f} y={y:.1f}, yön {math.degrees(yaw):.0f}°")
        else:
            b = self.bilgi.get("baslangic", {})
            self.konum_bilgi.setText(renkli("Gösterilmedi: kaydın başladığı yer kullanılacak"
                                            + (f" (x={b.get('x', 0):.1f} y={b.get('y', 0):.1f})" if b else ""),
                                            "soluk"))

    def yenile(self):
        super().yenile()
        self.panel.yenile()
        hazirlaniyor = self.mod == "hazirla"
        self.b_hazirla.setEnabled(bool(self.klasor) and not hazirlaniyor and not self.panel.calisiyor)
        self.b_hazirla.setText("Hazırlanıyor…" if hazirlaniyor else
                               ("Haritayı yeniden hazırla" if self._hazir() else "Haritayı hazırla"))
        self.harita_liste.setEnabled(not self.panel.calisiyor and not hazirlaniyor)
        if hazirlaniyor:
            s = self.app.yonetici.surecler.get("harita")
            son = next((x for x in reversed(s.son_satirlar(5)) if x.strip()), "") if s else ""
            self.harita_bilgi.setText(renkli("hazırlanıyor: " + son[-80:], "uyari"))
        arac, zaman = self._arac
        yeni = arac if (arac is not None and time.monotonic() - zaman < 1.5) else None
        if yeni != self.cizim.arac:
            self.cizim.arac = yeni
            self.cizim.update()
