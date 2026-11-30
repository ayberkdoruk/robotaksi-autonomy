"""Sekmelerin ortak kullandığı arayüz parçaları (aynı işlev iki kez yazılmasın)."""

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import (QFrame, QGridLayout, QLabel, QPushButton, QRadioButton, QSizePolicy,
                                         QVBoxLayout, QWidget)

from . import tema
from ..cekirdek import saglik

ISARET = {saglik.BEKLIYOR: ("○", "silik"), saglik.CALISIYOR: ("▶", "birincil"), saglik.TAMAM: ("✓", "basari"),
          saglik.HATA: ("✗", "hata"), saglik.ATLANDI: ("–", "silik")}


def etiket(metin="", rol="", kaydir=False, zengin=False, secilebilir=False):
    e = QLabel(metin)
    if rol:
        e.setProperty("rol", rol)
    e.setWordWrap(kaydir)
    if zengin:
        e.setTextFormat(Qt.RichText)
    if secilebilir:
        e.setTextInteractionFlags(Qt.TextSelectableByMouse)
    return e


def dugme(metin, tur="normal", tiklaninca=None, ipucu="", buyuk=False):
    d = QPushButton(metin)
    if buyuk:
        d.setProperty("boy", "buyuk")
    if tur != "normal":
        d.setProperty("tur", tur)
    if tiklaninca:
        d.clicked.connect(lambda _=False: tiklaninca())
    if ipucu:
        d.setToolTip(ipucu)
    d.setCursor(Qt.PointingHandCursor)
    return d


def parca(metin, ipucu=""):
    """Yan yana seçenek düğmesi (QButtonGroup ile kullanılır)."""
    r = QRadioButton(metin)
    r.setProperty("tur", "parca")
    r.setToolTip(ipucu)
    r.setCursor(Qt.PointingHandCursor)
    r.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
    return r


def ayrac():
    f = QFrame()
    f.setObjectName("ayrac")
    return f


class KararSeridi(QFrame):
    """Sürüş kararı: dolu renkli, uzaktan okunur. durum: tema.SERIT anahtarı.
    Altında iki satır: kararın sebebi ve direksiyonun sebebi."""

    YUKSEKLIK = 124

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("karar")
        self.setProperty("durum", "kapali")
        self.setFixedHeight(self.YUKSEKLIK)
        d = QVBoxLayout(self)
        d.setContentsMargins(22, 8, 22, 10)
        d.setSpacing(0)
        self.ad, self.neden, self.yon = QLabel(), QLabel(), QLabel()
        self.ad.setObjectName("karar_ad")
        d.addWidget(self.ad)
        for e in (self.neden, self.yon):
            e.setObjectName("karar_neden")
            e.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)   # uzun yazı pencereyi genişletmesin
            d.addWidget(e)

    def ayarla(self, durum, ad, neden="", yon=""):
        self.ad.setText(ad)
        for e, yazi in ((self.neden, neden), (self.yon, yon)):
            e.setText(yazi)
            e.setToolTip(yazi)
        if durum != self.property("durum"):
            self.setProperty("durum", durum)
            for w in (self, self.ad, self.neden, self.yon):
                w.style().unpolish(w)
                w.style().polish(w)


class Kart(QFrame):
    """Başlıklı beyaz kutu. İçerik .icerik (QVBoxLayout) içine eklenir."""

    def __init__(self, baslik=None, parent=None):
        super().__init__(parent)
        self.setObjectName("kart")
        self.icerik = QVBoxLayout(self)
        self.icerik.setContentsMargins(16, 12, 16, 14)
        self.icerik.setSpacing(8)
        if baslik:
            self.icerik.addWidget(etiket(baslik, "kart_baslik"))


class AdimListesi(QWidget):
    """saglik.AdimTakip.durumlar() listesini gösterir: işaret, adım adı, kısa mesaj."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.duzen = QVBoxLayout(self)
        self.duzen.setContentsMargins(0, 0, 0, 0)
        self.duzen.setSpacing(4)
        self.satirlar = []

    def goster(self, durumlar, bos_metin=""):
        while len(self.satirlar) < max(len(durumlar), 1):
            e = etiket(zengin=True, kaydir=True)
            self.duzen.addWidget(e)
            self.satirlar.append(e)
        if not durumlar:
            self.satirlar[0].setText(tema.renkli(bos_metin, "silik"))
            self.satirlar[0].show()
            for e in self.satirlar[1:]:
                e.hide()
            return
        for i, e in enumerate(self.satirlar):
            if i >= len(durumlar):
                e.hide()
                continue
            ad, durum, mesaj = durumlar[i]
            isaret, renk = ISARET[durum]
            metin = tema.renkli(f"{isaret}  {ad}", renk if durum != saglik.BEKLIYOR else "silik",
                                kalin=durum == saglik.CALISIYOR)
            if mesaj:
                metin += "&nbsp;&nbsp;" + tema.renkli(mesaj, "hata" if durum == saglik.HATA else "soluk")
            e.setText(metin)
            e.show()


class DegerTablosu(QWidget):
    """Etiket → değer satırları (değer zengin metin olabilir)."""

    def __init__(self, etiketler, parent=None):
        super().__init__(parent)
        g = QGridLayout(self)
        g.setContentsMargins(0, 0, 0, 0)
        g.setHorizontalSpacing(14)
        g.setVerticalSpacing(5)
        self.degerler, self.adlar = {}, {}
        for i, ad in enumerate(etiketler):
            self.adlar[ad] = etiket(ad, "soluk")
            g.addWidget(self.adlar[ad], i, 0, Qt.AlignLeft | Qt.AlignTop)
            d = etiket(zengin=True, kaydir=True)
            g.addWidget(d, i, 1)
            self.degerler[ad] = d
        g.setColumnStretch(1, 1)

    def ayarla(self, ad, metin):
        self.degerler[ad].setText(metin)

    def satir_goster(self, ad, goster):
        self.adlar[ad].setVisible(goster)
        self.degerler[ad].setVisible(goster)
