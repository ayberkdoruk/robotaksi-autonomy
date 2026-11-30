"""
Ortak onay penceresi: kritik işlemden önce NE yapılacağının özeti.

  onay_iste(ust, "Sistemi başlat", [("Mod", "Rota ile"), ("Sensörler", "LiDAR, ZED")],
            uyarilar=["ZED seçili değil"], onay_metni="Sistemi başlat")  -> True / False

Sadece gerçekten önemli işlemlerde kullanılır (sistem başlat/kapat, sürüş, kayıt, ayar...).
"""

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import QDialog, QGridLayout, QHBoxLayout, QLabel, QVBoxLayout

from ..gorunum.bilesenler import dugme, etiket


class OnayPenceresi(QDialog):
    def __init__(self, ust, baslik, satirlar, uyarilar=(), onay_metni="Onayla", gorsel=None,
                 tehlikeli=False, aciklama=""):
        super().__init__(ust)
        self.setWindowTitle(baslik)
        self.setModal(True)
        d = QVBoxLayout(self)
        d.setContentsMargins(20, 16, 20, 16)
        d.setSpacing(10)
        d.addWidget(etiket(baslik, "baslik"))
        if aciklama:
            d.addWidget(etiket(aciklama, "soluk", kaydir=True))

        self.degerler = {}
        if satirlar:
            g = QGridLayout()
            g.setHorizontalSpacing(16)
            g.setVerticalSpacing(6)
            for i, (ad, deger) in enumerate(satirlar):
                g.addWidget(etiket(ad, "soluk"), i, 0, Qt.AlignLeft | Qt.AlignTop)
                self.degerler[ad] = etiket(str(deger), kaydir=True, zengin="<" in str(deger))
                g.addWidget(self.degerler[ad], i, 1)
            g.setColumnStretch(1, 1)
            d.addLayout(g)

        if gorsel is not None:
            resim = QLabel()
            resim.setPixmap(gorsel)
            resim.setAlignment(Qt.AlignCenter)
            d.addWidget(resim)

        for u in uyarilar:
            d.addWidget(etiket("⚠  " + u, "uyari_kutu", kaydir=True))

        alt = QHBoxLayout()
        alt.addStretch()
        vazgec = dugme("Vazgeç", tiklaninca=self.reject)
        tamam = dugme(onay_metni, "tehlike" if tehlikeli else "birincil", tiklaninca=self.accept)
        vazgec.setAutoDefault(False)
        vazgec.setDefault(True)     # yanlışlıkla Enter işlemi başlatmasın
        tamam.setAutoDefault(False)
        alt.addWidget(vazgec)
        alt.addWidget(tamam)
        d.addSpacing(4)
        d.addLayout(alt)
        self.setMinimumWidth(460)


def onay_iste(ust, baslik, satirlar, uyarilar=(), onay_metni="Onayla", gorsel=None, tehlikeli=False,
              aciklama=""):
    return OnayPenceresi(ust, baslik, satirlar, uyarilar, onay_metni, gorsel, tehlikeli,
                         aciklama).exec_() == QDialog.Accepted
