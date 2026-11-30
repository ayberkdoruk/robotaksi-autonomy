"""
Kabuk: ana pencere, sekme çubuğu, sistem durumu satırı, kapanış.

Kabuk hiçbir özelliğin ayrıntısını bilmez; sekmeler moduller.SIRA'dan yüklenir. Süreçler
sekmeden bağımsızdır (Sistem): sekme değişince hiçbir şey kapanmaz.
"""

import argparse
import signal
import sys
import time
import traceback

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QIcon, QPixmap
from python_qt_binding.QtWidgets import (QApplication, QFrame, QHBoxLayout, QMainWindow, QStackedWidget,
                                         QTabBar, QVBoxLayout, QWidget)
from rclpy.utilities import remove_ros_args

from .. import moduller
from ..gorunum import tema
from ..gorunum.bilesenler import etiket
from .onay import onay_iste
from .ros_kopru import RosKopru
from .servisler import Servisler
from .sistem import PROFIL_ADLARI, Sistem
from .surec import DURUYOR

BASLIK = "Robotaksi Kontrol Merkezi"


class AnaPencere(QMainWindow):
    def __init__(self, s):
        super().__init__()
        self.s = s
        s.pencere = self
        self.setWindowTitle(BASLIK + (" — GELİŞTİRİCİ: " + ", ".join(
            a for a, v in (("kuru", s.kuru), ("kayıttan", s.kayittan)) if v) if (s.kuru or s.kayittan) else ""))

        self.moduller = moduller.yukle(s)

        bant = QFrame()
        bant.setObjectName("ust_bant")
        b = QHBoxLayout(bant)
        b.setContentsMargins(18, 4, 18, 0)
        logo = etiket()
        logo.setPixmap(QPixmap(tema.LOGO).scaled(40, 40, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        b.addWidget(logo)
        b.addWidget(etiket(BASLIK, "baslik"))
        b.addSpacing(24)
        self.sekmeler = QTabBar()
        self.sekmeler.setDrawBase(False)
        self.sekmeler.setExpanding(False)
        for m in self.moduller:
            self.sekmeler.addTab(m.baslik)
        b.addWidget(self.sekmeler)
        b.addStretch()
        self.durum = etiket(zengin=True)
        b.addWidget(self.durum)

        self.yigin = QStackedWidget()
        for m in self.moduller:
            self.yigin.addWidget(m.ekran())

        govde = QWidget()
        d = QVBoxLayout(govde)
        d.setContentsMargins(0, 0, 0, 0)
        d.setSpacing(0)
        d.addWidget(bant)
        d.addWidget(self.yigin, 1)
        self.setCentralWidget(govde)

        self.aktif = 0
        self.sekmeler.currentChanged.connect(self._sekme)
        if self.moduller:
            self.moduller[0].girildi()

        self._kapaniyor = False
        self._kapanabilir = False
        self.sormadan = False      # Ctrl+C / SIGTERM: onay sorulmaz, sistem yine düzgün kapatılır
        self._kapanma_baslangici = 0.0
        self.tik = QTimer(self)
        self.tik.timeout.connect(self._tik)
        self.tik.start(100)

        alan = QApplication.primaryScreen().availableGeometry()
        if alan.width() <= 1500 or alan.height() <= 900:
            self.showMaximized()
        else:
            self.resize(1400, 880)

    def _sekme(self, i):
        if i < 0 or i == self.aktif:
            return
        self.moduller[self.aktif].ayrildi()
        self.aktif = i
        self.yigin.setCurrentIndex(i)
        self.moduller[i].girildi()

    def _tik(self):
        if self._kapaniyor:
            if self.s.sistem.hepsi_kapali() or time.monotonic() - self._kapanma_baslangici > 40:
                self._kapanabilir = True
                self.close()
            return
        for m in self.moduller:
            try:
                m.yenile()
            except Exception:  # noqa: BLE001  (bir modülün hatası diğerlerini durdurmasın)
                traceback.print_exc()
        self._durum_satiri()

    def _durum_satiri(self):
        a = self.s.sistem.aktif()
        if not a:
            self.durum.setText(tema.renkli("Çalışan sistem yok", "soluk"))
            return
        sr = self.s.sistem.surec(a)
        if sr.durum == DURUYOR:
            self.durum.setText(tema.renkli(f"● {PROFIL_ADLARI[a]} kapanıyor…", "uyari"))
        else:
            self.durum.setText(tema.renkli(f"● {PROFIL_ADLARI[a]} çalışıyor", "basari", kalin=True))

    def sormadan_kapat(self):
        self.sormadan = True
        self.close()

    def closeEvent(self, olay):
        if self._kapanabilir:
            olay.accept()
            return
        olay.ignore()
        if self._kapaniyor:
            return
        for m in self.moduller:
            tamam, neden = m.kapanabilir_mi()
            if not tamam and not self.sormadan:
                if not onay_iste(self, "Çıkılsın mı?", [], uyarilar=[neden], onay_metni="Yine de çık",
                                 tehlikeli=True):
                    return
        a = self.s.sistem.aktif()
        if a and not self.sormadan and not onay_iste(
                self, "Çalışan sistem kapatılacak",
                [("Çalışan", PROFIL_ADLARI[a])],
                uyarilar=["Çıkınca sistem düzgünce kapatılır (sürüşte araç frene alınır, kayıt dosyası "
                          "kapatılır). Bu birkaç saniye sürebilir."],
                onay_metni="Kapat ve çık", tehlikeli=True):
            return
        for m in self.moduller:
            m.ayrildi()
        if self.s.sistem.hepsi_kapali():
            self._kapanabilir = True
            olay.accept()       # closeEvent içinde close() çağrılamaz (Qt iç içe kapanışı yok sayar)
            return
        self._kapaniyor = True
        self._kapanma_baslangici = time.monotonic()
        for m in self.moduller:
            if hasattr(m, "kapaniyor"):
                m.kapaniyor()
        self.s.sistem.hepsini_durdur()
        self.setEnabled(False)
        self.setWindowTitle(BASLIK + " — programlar kapatılıyor…")


def _hata_yakalayici(tur, deger, iz):
    """PyQt5 yakalanmamış hatada programı kapatır; bunun yerine günlüğe yaz ve devam et
    (arka plandaki programlar sahipsiz kalmasın)."""
    print("[kontrol_paneli] Beklenmedik hata:", flush=True)
    traceback.print_exception(tur, deger, iz)
    sys.stdout.flush()


def main():
    sys.excepthook = _hata_yakalayici
    arg = remove_ros_args(sys.argv)
    ayr = argparse.ArgumentParser(prog="kontrol_paneli")
    ayr.add_argument("--kuru", action="store_true", help="geliştirici: Teensy'ye yazma (kuru:=true)")
    ayr.add_argument("--kayittan", action="store_true",
                     help="geliştirici: LiDAR/ZED sürücüsü açılmaz, veri ros2 bag play'den (surucu:=false)")
    secenek = ayr.parse_args(arg[1:])

    uygulama = QApplication(arg[:1])
    uygulama.setApplicationName(BASLIK)
    uygulama.setDesktopFileName("kontrol-paneli")   # masaüstü kısayoluyla eşleşsin (simge, görev çubuğu)
    uygulama.setWindowIcon(QIcon(tema.LOGO))
    tema.uygula(uygulama)
    ros = RosKopru("kontrol_paneli", args=sys.argv)
    try:
        from .depolar import Depolar
        s = Servisler(ros=ros, sistem=Sistem(kayittan=secenek.kayittan), depo=Depolar(),
                      kuru=secenek.kuru, kayittan=secenek.kayittan)
        pencere = AnaPencere(s)
        pencere.show()
        for sg in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sg, lambda *_: QTimer.singleShot(0, pencere.sormadan_kapat))
        nabiz = QTimer()
        nabiz.timeout.connect(lambda: None)   # Python'un sinyalleri işleyebilmesi için
        nabiz.start(250)
        return uygulama.exec_()
    finally:
        ros.kapat()
