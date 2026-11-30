"""
SLAM Kayıt: LiDAR (+ ZED IMU) ham kaydı. Araç kumandayla (SWA = MANUEL) sürülür; harita sonra
Rota Planlayıcı > "Haritayı çıkar" ile masada hesaplanır.

  ros2 launch slam_kayit slam_kayit.launch.py zed:=<true|false> [ad:=<ad>]
Durum uygulamanın kendi aboneliklerinden (LiDAR / IMU hızı) ve kayıt klasörünün boyutundan okunur.
Kayıt durdurulunca metadata.yaml ve mesaj sayılarıyla doğrulanır.
"""

import os
import re
import shutil
import time

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import QButtonGroup, QHBoxLayout, QLineEdit, QVBoxLayout, QWidget
from sensor_msgs.msg import Imu, PointCloud2

from ...cekirdek.depolar import IMU_KONU, KAYIT_KOKU, LIDAR_KONU, boyut_metni, klasor_boyutu
from ...cekirdek.modul import Modul
from ...cekirdek.onay import onay_iste
from ...cekirdek.sistem import PROFIL_ADLARI
from ...cekirdek.surec import DURUYOR
from ...gorunum import tema
from ...gorunum.bilesenler import DegerTablosu, Kart, ayrac, dugme, etiket, parca
from . import dogrulama

KAYIT_SATIRI = re.compile(r"Kayit:\s*(\S+)")
AD_DESENI = re.compile(r"[^A-Za-z0-9_-]+")
DISK_UYARI, DISK_EN_AZ = 10 << 30, 3 << 30       # kayıt ~14 MB/sn (~0.85 GB/dk)
IMU_BEKLEME = 60.0                                # sn: ZED IMU bu sürede gelmezse uyarı
TALIMAT = ("1) Başta 10 sn kımıldamadan dur\n"
           "2) Düz bir yerde 2–3 kez hafifçe hızlan / yavaşla\n"
           "3) Yürüme hızında sür, dönüşlerde daha yavaş\n"
           "4) Turu başladığın yerde, aynı yöne bakarak bitir\n"
           "5) Sonda 10 sn dur, sonra 'Kaydı durdur'")


class SlamModulu(Modul):
    kimlik = "slam"
    baslik = "SLAM Kayıt"

    def __init__(self, s):
        super().__init__(s)
        s.ros.abone("lidar", PointCloud2, LIDAR_KONU, "sensor", raw=True)
        s.ros.abone("imu", Imu, IMU_KONU, "sensor")
        self._ekran = None
        self.zed = True            # çalışan kaydın seçimi
        self.ad = ""
        self.yol = ""              # kayıt klasörü (launch çıktısından)
        self.baslama = 0.0         # duvar saati (klasör yedek araması için)
        self._no = 0
        self.sonuc = ""
        self.hata = ""             # başlatılamama nedeni (Yeni kayıt kartında)
        self._disk_zamani = 0.0
        self._boyut, self._boyut_zamani = 0, 0.0
        s.sistem.degisti.connect(self._sistem_degisti)

    # =====================================================================
    # Ekran
    # =====================================================================
    def ekran(self):
        if self._ekran:
            return self._ekran
        w = QWidget()
        dis = QHBoxLayout(w)
        dis.setContentsMargins(16, 14, 16, 14)
        dis.setSpacing(12)

        sol_w = QWidget()
        sol_w.setFixedWidth(430)
        sol = QVBoxLayout(sol_w)
        sol.setContentsMargins(0, 0, 0, 0)
        sol.setSpacing(12)
        k1 = Kart("Yeni kayıt")
        k1.icerik.addWidget(etiket("Sensörler", "soluk"))
        sat = QHBoxLayout()
        self.r_ikisi = parca("ZED + LiDAR", "LiDAR + ZED 2'nin IMU'su (harita daha düzgün çıkar)")
        self.r_lidar = parca("Sadece LiDAR", "ZED takılı değilse ya da açılmıyorsa")
        self.r_ikisi.setChecked(True)
        grup = QButtonGroup(w)
        for r in (self.r_ikisi, self.r_lidar):
            grup.addButton(r)
            sat.addWidget(r, 1)
        k1.icerik.addLayout(sat)
        k1.icerik.addSpacing(4)
        k1.icerik.addWidget(etiket("Kayıt adı", "soluk"))
        self.e_ad = QLineEdit()
        self.e_ad.setPlaceholderText("ör. okul_onu (harf, rakam, _ ve -)")
        self.e_ad.textChanged.connect(lambda _t: self._yer_goster())
        k1.icerik.addWidget(self.e_ad)
        self.e_yer = etiket(rol="silik", kaydir=True, secilebilir=True)
        k1.icerik.addWidget(self.e_yer)
        k1.icerik.addWidget(ayrac())
        self.e_disk = etiket(zengin=True)
        k1.icerik.addWidget(self.e_disk)
        self.b_baslat = dugme("Kaydı başlat", "birincil", tiklaninca=self._baslat, buyuk=True)
        k1.icerik.addWidget(self.b_baslat)
        self.e_hata = etiket(rol="hata_kutu", zengin=True, kaydir=True)
        self.e_hata.hide()
        k1.icerik.addWidget(self.e_hata)
        sol.addWidget(k1)
        k3 = Kart("Son kayıt")
        self.e_sonuc = etiket(zengin=True, kaydir=True, secilebilir=True)
        k3.icerik.addWidget(self.e_sonuc)
        sol.addWidget(k3)
        sol.addStretch()
        dis.addWidget(sol_w)

        k2 = Kart()
        k2.icerik.setContentsMargins(26, 20, 26, 20)
        ust = QHBoxLayout()
        durum = QVBoxLayout()
        durum.setSpacing(0)
        self.e_durum = etiket(rol="buyuk", zengin=True)
        durum.addWidget(self.e_durum)
        self.e_sure = etiket("00:00", "sure", zengin=True)
        durum.addWidget(self.e_sure)
        ust.addLayout(durum, 1)
        self.b_durdur = dugme("Kaydı durdur", "fren", tiklaninca=self._durdur)
        self.b_durdur.setFixedSize(230, 96)
        ust.addWidget(self.b_durdur, 0, Qt.AlignTop)
        k2.icerik.addLayout(ust)
        self.tablo = DegerTablosu(["LiDAR", "ZED IMU", "Boyut", "Klasör"])
        k2.icerik.addWidget(self.tablo)
        self.e_uyari = etiket(rol="uyari_kutu", kaydir=True)
        self.e_uyari.hide()
        k2.icerik.addWidget(self.e_uyari)
        k2.icerik.addSpacing(8)
        k2.icerik.addWidget(ayrac())
        k2.icerik.addSpacing(8)
        k2.icerik.addWidget(etiket("Nasıl sürülür", "kart_baslik"))
        k2.icerik.addWidget(etiket(TALIMAT, kaydir=True))
        k2.icerik.addWidget(etiket("Araç bu kayıtta bilgisayardan sürülmez: kumandada SWA = MANUEL.", "uyari_kutu",
                                   kaydir=True))
        sag = QVBoxLayout()
        sag.addWidget(k2)
        sag.addStretch()
        dis.addLayout(sag, 1)
        self._ekran = w
        self._yer_goster()
        return w

    def _temiz_ad(self):
        return AD_DESENI.sub("_", self.e_ad.text().strip()).strip("_")

    def _yer_goster(self):
        ad = self._temiz_ad()
        self.e_yer.setText(f"Kaydedilecek yer: {KAYIT_KOKU}/<tarih_saat>_slam" + (f"_{ad}" if ad else ""))

    def _bos_alan(self):
        try:
            os.makedirs(KAYIT_KOKU, exist_ok=True)
            return shutil.disk_usage(KAYIT_KOKU).free
        except OSError:
            return None

    # =====================================================================
    # Başlat / durdur
    # =====================================================================
    def _baslat(self):
        bos = self._bos_alan()
        if bos is not None and bos < DISK_EN_AZ:
            self.hata = tema.renkli(f"Diskte yer yok ({boyut_metni(bos)} boş). En az {boyut_metni(DISK_EN_AZ)} gerekli.",
                                    "hata")
            return
        self.hata = ""
        zed, ad = self.r_ikisi.isChecked(), self._temiz_ad()
        uyarilar = ["Araç bu kayıtta bilgisayardan sürülmez: kumandada SWA = MANUEL olmalı.",
                    "Laptop ve kutu kaputta olmasın; kimse aracın yanında yürümesin."]
        if bos is not None and bos < DISK_UYARI:
            uyarilar.append(f"Diskte {boyut_metni(bos)} boş: yaklaşık {bos / (14 << 20) / 60:.0f} dakikalık kayıt sığar.")
        if not onay_iste(self.s.pencere, "SLAM kaydını başlat",
                         [("Sensörler", "ZED + LiDAR (LiDAR + ZED IMU)" if zed else "Sadece LiDAR"),
                          ("Kayıt adı", ad or "(yok)"),
                          ("Kaydedilecek yer", f"{KAYIT_KOKU}/<tarih_saat>_slam" + (f"_{ad}" if ad else "")),
                          ("Kayıt sırasında", TALIMAT.replace("\n", "<br>"))],
                         uyarilar=uyarilar, onay_metni="Kaydı başlat"):
            return
        komut = ["ros2", "launch", "slam_kayit", "slam_kayit.launch.py", f"zed:={str(zed).lower()}"]
        if ad:
            komut.append(f"ad:={ad}")

        def bitti(basladi, neden):
            if basladi:
                self.zed, self.ad, self.yol, self._no = zed, ad, "", 0
                self.baslama = time.time()
                self._boyut = 0
                self.s.ros.unut("lidar")
                self.s.ros.unut("imu")
            else:
                self.hata = tema.renkli(neden, "hata")

        self.s.sistem.guvenli_baslat(self.s.pencere, "slam", komut, bitti, durdurma_suresi=15.0)

    def _durdur(self):
        sr = self.s.sistem.surec("slam")
        if not sr or not sr.acik:
            return
        sure = time.strftime("%M:%S", time.gmtime(sr.calisma_suresi()))
        if not onay_iste(self.s.pencere, "Kaydı durdur",
                         [("Süre", sure), ("Boyut", boyut_metni(self._boyut)), ("Klasör", self.yol or "?")],
                         uyarilar=["Kayıt dosyası kapatılırken birkaç saniye bekle; uygulamayı kapatma."],
                         onay_metni="Kaydı durdur", tehlikeli=True):
            return
        self.s.sistem.durdur("slam")

    def _klasor_bul(self):
        """Launch'ın yazdığı 'Kayit: <yol>' satırı yoksa: başlamadan sonra açılan en yeni _slam klasörü."""
        try:
            adaylar = [os.path.join(KAYIT_KOKU, a) for a in os.listdir(KAYIT_KOKU) if "_slam" in a]
            adaylar = [a for a in adaylar if os.path.getmtime(a) >= self.baslama - 2]
            return max(adaylar, key=os.path.getmtime) if adaylar else ""
        except OSError:
            return ""

    def _sistem_degisti(self, profil):
        if profil != "slam":
            return
        sr = self.s.sistem.surec("slam")
        if sr is None or sr.acik:
            return
        self._oku(sr)
        yol = self.yol or self._klasor_bul()
        durum, metin, ozet = dogrulama.dogrula(yol, self.zed)
        if durum == dogrulama.HATA:
            son = "" if ozet else "<br>" + "<br>".join(tema.renkli(x, "silik") for x in sr.son_satirlar(4))
            self.sonuc = tema.renkli(f"✗ {metin}", "hata", kalin=True) + (f"<br>{yol}" if yol else "") + son
            return
        sayilar = f"LiDAR {ozet.sayilar.get(LIDAR_KONU, 0):,} tarama".replace(",", " ")
        if self.zed:
            sayilar += f" · IMU {ozet.sayilar.get(IMU_KONU, 0):,} ölçüm".replace(",", " ")
        self.sonuc = (tema.renkli(f"✓ Kaydedildi: {os.path.basename(yol)}", "basari", kalin=True) +
                      f"<br>{boyut_metni(ozet.boyut)} · {ozet.sure_s:.0f} sn · {sayilar}<br>"
                      + tema.renkli(yol, "soluk"))
        if durum == dogrulama.UYARI:
            self.sonuc += "<br>" + tema.renkli("⚠ " + metin, "uyari")

    def _oku(self, sr):
        satirlar, self._no = sr.yeni_satirlar(self._no)
        for satir in satirlar:
            m = KAYIT_SATIRI.search(satir)
            if m:
                self.yol = m.group(1)

    # =====================================================================
    # Ekran (10 Hz)
    # =====================================================================
    def yenile(self):
        if not self._ekran:
            return
        sr = self.s.sistem.surec("slam")
        calisiyor = bool(sr and sr.acik)
        duruyor = bool(sr and sr.durum == DURUYOR)
        if calisiyor:
            self._oku(sr)
        aktif = self.s.sistem.aktif()

        # yeni kayıt kartı
        self.b_baslat.setEnabled(aktif is None)
        self.b_baslat.setToolTip(f"{PROFIL_ADLARI[aktif]} çalışıyor" if aktif and aktif != "slam" else "")
        for x in (self.r_ikisi, self.r_lidar, self.e_ad):
            x.setEnabled(not calisiyor)
        simdi = time.monotonic()
        if simdi - self._disk_zamani > 5:
            self._disk_zamani = simdi
            bos = self._bos_alan()
            if bos is None:
                self.e_disk.setText("")
            else:
                renk = "hata" if bos < DISK_EN_AZ else "uyari" if bos < DISK_UYARI else "soluk"
                self.e_disk.setText(tema.renkli(f"Diskte boş: {boyut_metni(bos)} "
                                                f"(~{bos / (14 << 20) / 60:.0f} dk kayıt)", renk))

        # durum kartı
        self.b_durdur.setEnabled(calisiyor and not duruyor)
        if not calisiyor:
            self.e_durum.setText(tema.renkli("Kayıt yok", "soluk"))
            self.e_sure.setText(tema.renkli("00:00", "cizgi"))
            for ad in ("LiDAR", "ZED IMU", "Boyut", "Klasör"):
                self.tablo.ayarla(ad, tema.renkli("—", "silik"))
            self.e_uyari.hide()
        else:
            gecen = time.strftime("%M:%S", time.gmtime(sr.calisma_suresi()))
            lidar_ok = self.s.ros.taze("lidar", 1.0)
            self.e_sure.setText(tema.renkli(gecen, "yazi"))
            if duruyor:
                self.e_durum.setText(tema.renkli("Kayıt kapatılıyor…", "uyari"))
            elif self.yol and lidar_ok:
                self.e_durum.setText(tema.renkli("● Kayıt sürüyor", "hata"))
            else:
                self.e_durum.setText(tema.renkli("Açılıyor…", "uyari"))
            self.tablo.ayarla("LiDAR", tema.renkli(f"✓ {self.s.ros.hz('lidar'):.1f} Hz", "basari") if lidar_ok
                              else tema.renkli("✗ veri yok", "hata"))
            if not self.zed:
                self.tablo.ayarla("ZED IMU", tema.renkli("seçilmedi", "silik"))
            elif self.s.ros.taze("imu", 1.0):
                self.tablo.ayarla("ZED IMU", tema.renkli(f"✓ {self.s.ros.hz('imu'):.0f} Hz", "basari"))
            else:
                self.tablo.ayarla("ZED IMU", tema.renkli("bekleniyor…" if sr.calisma_suresi() < IMU_BEKLEME
                                                         else "✗ veri yok", "uyari"))
            if self.yol and simdi - self._boyut_zamani > 1.0:
                self._boyut_zamani, self._boyut = simdi, klasor_boyutu(self.yol)
            self.tablo.ayarla("Boyut", boyut_metni(self._boyut) if self.yol else "—")
            self.tablo.ayarla("Klasör", self.yol or "—")
            uyari = ""
            if not lidar_ok and sr.calisma_suresi() > 20:
                uyari = "LiDAR verisi gelmiyor: LiDAR'ın gücünü ve Ethernet kablosunu kontrol et."
            elif self.zed and not self.s.ros.taze("imu", 1.0) and sr.calisma_suresi() > IMU_BEKLEME:
                uyari = ("ZED IMU gelmiyor: kayıt sadece LiDAR'la sürüyor. İstersen durdurup 'Sadece LiDAR' "
                         "ile yeniden başlat.")
            self.e_uyari.setText(uyari)
            self.e_uyari.setVisible(bool(uyari))
        self.e_hata.setText(self.hata)
        self.e_hata.setVisible(bool(self.hata))
        self.e_sonuc.setText(self.sonuc or tema.renkli("Bu oturumda henüz kayıt alınmadı.", "soluk"))


MODUL = SlamModulu
