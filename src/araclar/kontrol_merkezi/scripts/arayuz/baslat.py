"""
Başlat bölümü: terminalsiz, tek tıkla
  - Aracı otonom sür: lidar_surus.launch.py (LiDAR + algılama + Teensy + karar + RViz),
    aşamalar ekranda; "Sürüşü başlat" / "Frene al" = surus_aktif true / false (surus_paneli.py)
  - SLAM kaydı: slam_kayit.launch.py (LiDAR + ZED IMU ham kayıt)

İkisi aynı LiDAR'ı kullandığı için aynı anda sadece biri çalışır. Programın çıktısı alttaki
"Program çıktıları" çekmecesinde; durum satırları oradan okunup ekrana yazılır.
"""

import html
import os
import re

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QVBoxLayout

from . import tema
from .bilesenler import dugme, etiket, kart
from .bolumler import BolumSayfasi, Gerek
from .surecler import DURUYOR
from .surus_paneli import SurusPaneli, paket_var, renkli
from .yardimci import boyut_metni

DURDURMA_SURESI = 15.0   # s: Ctrl+C'den sonra (kayıt dosyası ve Teensy freni için) beklenen

SLAM_SATIR = re.compile(r"\]:\s*(\[\d\d:\d\d\].*)$")
SLAM_UYARI = re.compile(r"\]:\s*->\s*(.*)$")
SLAM_YOL = re.compile(r"\]:\s*Kayit:\s*(\S+)")


def _klasor_boyutu(yol):
    toplam = 0
    for kok, _, dosyalar in os.walk(yol):
        for d in dosyalar:
            try:
                toplam += os.path.getsize(os.path.join(kok, d))
            except OSError:
                pass
    return toplam


class BaslatSayfasi(BolumSayfasi):
    anahtar = "baslat"
    baslik = "Başlat"
    tur = "baslat"
    veri_kaynagi = "surus"

    def __init__(self, app):
        super().__init__(app)
        self.mod = None          # None | "surus" | "slam"
        self.secim = ()          # başlatılan seçenekler (değişirse program yeniden başlar)
        self._slam_no = 0
        self._slam_sifirla()

        self.surus = SurusPaneli(
            app, "surus", "Aracı otonom sür",
            "LiDAR + algılama + Teensy + karar düğümü + RViz tek tıkla açılır. "
            "Araç açılışta FRENDEDİR; gaz izni 'Sürüşü başlat' ile verilir.",
            baslat_istendi=lambda secim: self._baslat("surus", secim),
            durdur_istendi=self._durdur,
            engel=lambda: (self._calisiyor("slam"), "Önce SLAM kaydını bitir"))

        govde = QHBoxLayout()
        govde.setSpacing(14)
        govde.addWidget(self.surus, 1)
        govde.addWidget(self._slam_karti(), 1)
        self.govde_duzen.addLayout(govde, 1)

    # =====================================================================
    # SLAM kartı
    # =====================================================================
    def _slam_karti(self):
        k = kart()
        d = QVBoxLayout(k)
        d.setContentsMargins(18, 16, 18, 16)
        d.setSpacing(10)
        d.addWidget(etiket("SLAM kaydı", "baslik"))
        d.addWidget(etiket("LiDAR + ZED IMU ham olarak kaydedilir; harita sonra masada çıkarılır. "
                           "Teensy'ye bağlanmaz: araç kumandayla sürülür (SWA = MANUEL).",
                           "soluk", kaydir=True))

        secenek = QHBoxLayout()
        self.k_zed = QCheckBox("ZED IMU'su da kaydedilsin")
        self.k_zed.setChecked(True)
        self.k_zed.setToolTip("ZED açılmazsa işareti kaldır: kayıt sadece LiDAR'la alınır")
        self.k_ad = QLineEdit()
        self.k_ad.setPlaceholderText("kayıt adı (isteğe bağlı, ör. bina_onu)")
        secenek.addWidget(self.k_zed)
        secenek.addWidget(self.k_ad, 1)
        d.addLayout(secenek)

        self.k_baslat = dugme("SLAM kaydını başlat", "kayit", tur="kayit", tiklaninca=self._slam_tikla,
                              ikon_rengi="kart_kayit")
        self.k_baslat.setMinimumHeight(44)
        d.addWidget(self.k_baslat)

        d.addWidget(etiket("Durum", "altbaslik"))
        self.k_durum = QLabel()
        self.k_durum.setTextFormat(Qt.RichText)
        self.k_durum.setWordWrap(True)
        self.k_durum.setStyleSheet("font-size: 13pt; font-weight: 700;")
        d.addWidget(self.k_durum)
        self.k_uyari = QLabel()
        self.k_uyari.setTextFormat(Qt.RichText)
        self.k_uyari.setWordWrap(True)
        d.addWidget(self.k_uyari)
        self.k_zedsiz = dugme("ZED'siz yeniden başlat", "yenile", tiklaninca=self._zedsiz,
                              ipucu="ZED açılmadı: kaydı sadece LiDAR'la yeniden başlat")
        self.k_zedsiz.hide()
        d.addWidget(self.k_zedsiz)
        self.k_yol = etiket("", "soluk", kaydir=True, secilebilir=True)
        self.k_yol.setTextFormat(Qt.RichText)
        d.addWidget(self.k_yol)

        d.addWidget(etiket("Sürüş", "altbaslik"))
        self.k_talimat = QLabel(
            "1) <b>10 sn kımıldamadan dur</b><br>"
            "2) Düz bir yerde 2–3 kez hafifçe hızlan / yavaşla<br>"
            "3) Yürüme hızında tur at, dönüşlerde daha yavaş<br>"
            "4) Turu <b>başladığın yerde</b>, aynı yöne bakarak bitir (+10–20 m daha geç)<br>"
            "5) Sonda 10 sn dur, sonra <b>Kaydı bitir</b>")
        self.k_talimat.setTextFormat(Qt.RichText)
        self.k_talimat.setWordWrap(True)
        d.addWidget(self.k_talimat)
        d.addStretch()
        d.addWidget(etiket("Laptop ve kutu kaputta olmasın. Kimse aracın yanında yürümesin.",
                           "silik", kaydir=True))
        return k

    # =====================================================================
    # Başlat / durdur
    # =====================================================================
    def _surec(self, anahtar):
        return self.app.yonetici.surecler.get(anahtar)

    def _calisiyor(self, anahtar):
        s = self._surec(anahtar)
        return bool(s and s.acik)

    def _baslat(self, mod, secim):
        if mod == "surus" and not paket_var("lidar_surus"):
            QMessageBox.warning(self, "Paket yok", "lidar_surus paketi derlenmemiş (colcon build).")
            return
        ad = "Otonom sürüş" if mod == "surus" else "SLAM kaydı"
        s = self.app.yonetici.surec(mod, ad)
        s.durdurma_suresi = DURDURMA_SURESI
        if mod == "surus":
            self.surus.sifirla(s.satir_no)
        else:
            self._slam_no = s.satir_no
            self._slam_sifirla()
        self.mod, self.secim = mod, secim
        self.veri_kaynagi = mod
        self.app.esitle()

    def _durdur(self):
        self.mod, self.secim = None, ()
        self.app.esitle()

    def _slam_tikla(self):
        if self._calisiyor("slam"):
            self._durdur()
            return
        if not paket_var("slam_kayit"):
            QMessageBox.warning(self, "Paket yok", "slam_kayit paketi derlenmemiş (colcon build).")
            return
        ad = re.sub(r"[^A-Za-z0-9_-]+", "_", self.k_ad.text().strip()).strip("_")
        self._baslat("slam", (self.k_zed.isChecked(), ad))

    def _zedsiz(self):
        self.k_zed.setChecked(False)
        if self.mod == "slam":
            self._baslat("slam", (False, self.secim[1]))   # kimlik değişir → yeniden başlar

    def gereken_surecler(self):
        if self.mod == "surus":
            zed, kuru, rviz = self.secim
            komut = ["ros2", "launch", "lidar_surus", "lidar_surus.launch.py", "kumanda:=false",
                     f"zed:={str(zed).lower()}", f"kuru:={str(kuru).lower()}", f"rviz:={str(rviz).lower()}"]
            return {"surus": Gerek(("surus",) + self.secim, "Otonom sürüş", lambda: komut)}
        if self.mod == "slam":
            zed, ad = self.secim
            komut = ["ros2", "launch", "slam_kayit", "slam_kayit.launch.py", f"zed:={str(zed).lower()}"]
            if ad:
                komut.append(f"ad:={ad}")
            return {"slam": Gerek(("slam",) + self.secim, "SLAM kaydı", lambda: komut)}
        return {}

    def gosterilen(self):
        return [("surus", "Otonom sürüş"), ("slam", "SLAM kaydı")]

    def ayrilabilir_mi(self):
        """Ana pencere bölüm değişmeden / kapanmadan önce sorar."""
        if not (self._calisiyor("surus") or self._calisiyor("slam")):
            return True
        ne = "Otonom sürüş sistemi" if self._calisiyor("surus") else "SLAM kaydı"
        sonuc = "araç frene alınır" if self._calisiyor("surus") else "kayıt düzgünce kapatılır"
        return QMessageBox.question(
            self, "Çalışıyor", f"{ne} hâlâ çalışıyor. Çıkarsan kapatılacak ({sonuc}).\n\n"
                               "Devam edilsin mi?") == QMessageBox.Yes

    def ayrildi(self):
        self.mod, self.secim = None, ()

    # =====================================================================
    # SLAM çıktısını okuma
    # =====================================================================
    def _slam_sifirla(self):
        self.slam_satir = ""
        self.slam_uyari = ""
        self.slam_yol = ""
        self.slam_tamam = False
        self.imu_yok = False
        self.slam_sonuc = ""

    def _slam_oku(self):
        s = self._surec("slam")
        if s is None:
            return
        satirlar, self._slam_no = s.yeni_satirlar(self._slam_no)
        for satir in satirlar:
            m = SLAM_SATIR.search(satir)
            if m:
                self.slam_satir = m.group(1)
                if "✗" not in self.slam_satir and "bekleniyor" not in self.slam_satir:
                    self.slam_uyari = ""
                self.imu_yok = "IMU YOK" in self.slam_satir
                continue
            m = SLAM_UYARI.search(satir)
            if m:
                self.slam_uyari = m.group(1)
                continue
            m = SLAM_YOL.search(satir)
            if m:
                self.slam_yol = m.group(1)
            if "HER SEY TAMAM" in satir:
                self.slam_tamam = True

    # =====================================================================
    # Ekran (10 Hz)
    # =====================================================================
    def surec_degisti(self, anahtar):
        super().surec_degisti(anahtar)
        s = self._surec(anahtar)
        # Kullanıcı durdurunca durum KAPALI, kendiliğinden bitince BITTI / HATA olur
        if anahtar == "slam" and s and not s.acik and self.slam_yol:
            self._slam_oku()
            if os.path.isdir(self.slam_yol):
                self.slam_sonuc = (f"Kayıt kaydedildi: <b>{html.escape(os.path.basename(self.slam_yol))}</b> "
                                   f"({boyut_metni(_klasor_boyutu(self.slam_yol))})")
        if anahtar == "surus" and s and not s.acik:
            self.surus.surec_bitti()

    def yenile(self):
        super().yenile()
        self.surus.yenile()
        self._slam_oku()
        self._slam_ekrani()

    def _slam_ekrani(self):
        s = self._surec("slam")
        calisiyor = bool(s and s.acik)
        duruyor = bool(s and s.durum == DURUYOR)
        diger = self._calisiyor("surus")

        if duruyor:
            self.k_baslat.setText("Kayıt kapatılıyor…")
            self.k_baslat.setEnabled(False)
        elif calisiyor:
            self.k_baslat.setText("Kaydı bitir")
            self.k_baslat.setEnabled(True)
        else:
            self.k_baslat.setText("SLAM kaydını başlat")
            self.k_baslat.setEnabled(not diger)
            self.k_baslat.setToolTip("Önce otonom sürüş sistemini kapat" if diger else "")
        self.k_zed.setEnabled(not calisiyor)
        self.k_ad.setEnabled(not calisiyor)

        if calisiyor and self.slam_satir:
            renk = "hata" if "✗" in self.slam_satir else "uyari" if (
                "bekleniyor" in self.slam_satir or "⚠" in self.slam_satir or "?" in self.slam_satir) else "basari"
            self.k_durum.setText(renkli(self.slam_satir, renk))
        elif calisiyor:
            self.k_durum.setText(renkli("açılıyor…", "silik"))
        else:
            self.k_durum.setText(renkli("kapalı", "silik"))

        self.k_uyari.setText(renkli("→ " + self.slam_uyari, "uyari") if calisiyor and self.slam_uyari else "")
        self.k_zedsiz.setVisible(calisiyor and self.imu_yok and self.mod == "slam" and self.secim[0])

        if calisiyor and self.slam_yol:
            self.k_yol.setText("Kayıt: " + html.escape(self.slam_yol))
        elif not calisiyor and self.slam_sonuc:
            self.k_yol.setText(renkli("✓ ", "basari") + self.slam_sonuc)
        elif not calisiyor:
            self.k_yol.setText("")
        if calisiyor and self.slam_tamam:
            self.k_talimat.setStyleSheet(f"color: {tema.hex_('yazi')};")
        else:
            self.k_talimat.setStyleSheet(f"color: {tema.hex_('soluk')};")
