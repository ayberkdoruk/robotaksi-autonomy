"""
Rota Planlayıcı: SLAM kayıtlarının haritalarını görüntüleme, harita üzerinde rota çizme / kaydetme.

Bu sekmede sensör, sürüş ya da araç kontrolü YOK. Tek istisna "Haritayı çıkar": masada, kayıttan
harita hesaplar (GLIM + harita_hazirla; araca ve sensörlere dokunmaz).
"""

import os
import time

from python_qt_binding.QtCore import QSize, Qt
from python_qt_binding.QtWidgets import QHBoxLayout, QLineEdit, QListWidget, QListWidgetItem, QVBoxLayout, QWidget

from ...cekirdek.depolar import ROTA_ADI, bos_alan, boyut_metni, rota_uzunlugu
from ...cekirdek.harita import YukleyiciIs
from ...cekirdek.modul import Modul
from ...cekirdek.onay import onay_iste
from ...cekirdek.sistem import PROFIL_ADLARI
from ...cekirdek.surec import BITTI, KAPALI
from ...gorunum import tema
from ...gorunum.bilesenler import Kart, dugme, etiket
from ...gorunum.harita_tuvali import HaritaTuvali
from . import harita_cikar, sil


class RotaModulu(Modul):
    kimlik = "rota"
    baslik = "Rota Planlayıcı"

    def __init__(self, s):
        super().__init__(s)
        self._ekran = None
        self.kayit = None            # seçili depolar.Kayit
        self.rota_adi = None         # açık rotanın adı (kayıtlıysa)
        self.kayitli_noktalar = []   # açık rotanın dosyadaki hâli (değişiklik takibi)
        self._yukleyici = None
        self._glim_kayit = None      # harita çıkarılan kayıt
        self._glim_no = 0
        self._glim_asama = ""
        self.glim_sonuc = ""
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

        sol = QVBoxLayout()
        sol.setSpacing(12)
        k1 = Kart("Kayıtlar")
        self.l_kayit = QListWidget()
        self.l_kayit.currentItemChanged.connect(lambda *_: self._kayit_secildi())
        k1.icerik.addWidget(self.l_kayit, 1)
        self.b_cikar = dugme("Haritayı çıkar", tiklaninca=self._cikar_tikla,
                             ipucu="Kayıttan sürüş haritası hesaplar (masada, birkaç dakika)")
        self.b_kayit_sil = dugme("Kaydı sil…", tiklaninca=self._kayit_sil)
        satir = QHBoxLayout()
        satir.addWidget(self.b_cikar, 1)
        satir.addWidget(self.b_kayit_sil)
        k1.icerik.addLayout(satir)
        self.e_cikar = etiket(zengin=True, kaydir=True)
        k1.icerik.addWidget(self.e_cikar)
        sol.addWidget(k1, 3)

        k2 = Kart("Bu haritanın rotaları")
        self.l_rota = QListWidget()
        self.l_rota.currentItemChanged.connect(lambda *_: self._rota_secildi())
        k2.icerik.addWidget(self.l_rota, 1)
        satir = QHBoxLayout()
        self.b_yeni = dugme("Yeni rota", tiklaninca=self._yeni_rota)
        self.b_sil = dugme("Sil", tiklaninca=self._rota_sil)
        satir.addWidget(self.b_yeni)
        satir.addStretch()
        satir.addWidget(self.b_sil)
        k2.icerik.addLayout(satir)
        sol.addWidget(k2, 2)
        sol_w = QWidget()
        sol_w.setLayout(sol)
        sol_w.setFixedWidth(370)
        sol.setContentsMargins(0, 0, 0, 0)
        dis.addWidget(sol_w)

        k3 = Kart()
        self.e_baslik = etiket("Harita", "kart_baslik")
        k3.icerik.addWidget(self.e_baslik)
        self.tuval = HaritaTuvali(duzenlenebilir=True)
        self.tuval.degisti.connect(self._noktalar_degisti)
        k3.icerik.addWidget(self.tuval, 1)
        alt = QHBoxLayout()
        alt.addWidget(etiket("Rota adı"))
        self.e_ad = QLineEdit()
        self.e_ad.setPlaceholderText("ör. okul_turu")
        self.e_ad.setMaximumWidth(240)
        self.e_ad.textChanged.connect(lambda _t: self._dugmeler())
        alt.addWidget(self.e_ad)
        self.e_bilgi = etiket(rol="soluk")
        alt.addWidget(self.e_bilgi)
        alt.addStretch()
        self.b_geri = dugme("Son noktayı geri al", tiklaninca=self._geri_al)
        self.b_temizle = dugme("Temizle", tiklaninca=self._temizle)
        self.b_kaydet = dugme("Kaydet", "birincil", tiklaninca=self._kaydet)
        for b in (self.b_geri, self.b_temizle, self.b_kaydet):
            alt.addWidget(b)
        k3.icerik.addLayout(alt)
        self.e_mesaj = etiket(zengin=True, kaydir=True)
        k3.icerik.addWidget(self.e_mesaj)
        dis.addWidget(k3, 1)

        self._ekran = w
        self._kayitlari_doldur()
        return w

    def girildi(self):
        self._kayitlari_doldur()

    # =====================================================================
    # Kayıtlar ve harita
    # =====================================================================
    def _kayitlari_doldur(self):
        secili = self.kayit.ad if self.kayit else None
        self.l_kayit.blockSignals(True)
        self.l_kayit.clear()
        sec = None
        for k in self.s.depo.kayitlar():
            if not k.yol:
                durum = "✓ harita hazır (kayıt silindi)"
            elif k.harita_hazir:
                durum = "✓ harita hazır"
            elif k.imu is None:
                durum = "⚠ kayıt düzgün kapanmamış"
            elif k.lidar == 0:
                durum = "⚠ boş kayıt (LiDAR verisi yok)"
            elif k.harita_var:
                durum = "⚠ sürüş haritası hazırlanmamış"
            else:
                durum = "⚠ harita yok"
            oge = QListWidgetItem(f"{k.ad}\n{durum}, {boyut_metni(k.boyut)}")
            oge.setData(Qt.UserRole, k)
            self.l_kayit.addItem(oge)
            if k.ad == secili:
                sec = oge
        self.l_kayit.blockSignals(False)
        if sec is not None:
            self.l_kayit.setCurrentItem(sec)
            self.kayit = sec.data(Qt.UserRole)
        elif self.l_kayit.count() and self.kayit is None:
            self.l_kayit.setCurrentRow(0)
        elif not self.l_kayit.count():
            self.tuval.harita_temizle("Henüz SLAM kaydı yok (SLAM Kayıt sekmesinden alınır).")
        self._dugmeler()

    def _kayit_secildi(self):
        oge = self.l_kayit.currentItem()
        yeni = oge.data(Qt.UserRole) if oge else None
        if yeni is not None and self.kayit is not None and yeni.ad == self.kayit.ad and self.tuval.mesaj == "":
            return
        if self._kaydedilmemis() and not self._kaybolsun_mu():
            self.l_kayit.blockSignals(True)
            for i in range(self.l_kayit.count()):
                if self.l_kayit.item(i).data(Qt.UserRole).ad == self.kayit.ad:
                    self.l_kayit.setCurrentRow(i)
            self.l_kayit.blockSignals(False)
            return
        self.kayit = yeni
        self._yeni_rota(sor=False)
        self.l_rota.clear()
        if yeni is None:
            return
        self.e_baslik.setText(f"Harita: {yeni.ad}")
        if not yeni.harita_hazir:
            self.tuval.harita_temizle(
                "Bu kayıt düzgün kapanmamış (metadata.yaml yok); haritası çıkarılamaz." if yeni.imu is None else
                "Bu kayıtta LiDAR verisi yok; haritası çıkarılamaz." if yeni.lidar == 0 else
                "Bu kaydın sürüş haritası yok.\n'Haritayı çıkar' ile oluşturabilirsin.")
            self._dugmeler()
            return
        self.tuval.harita_temizle("Harita yükleniyor…")
        self._yukleyici = YukleyiciIs(yeni.harita)
        self._yukleyici.bitti.connect(self._harita_geldi)
        self._yukleyici.start()
        self._rotalari_doldur()
        self._dugmeler()

    def _harita_geldi(self, klasor, veri):
        if not self.kayit or klasor != self.kayit.harita:
            return
        if isinstance(veri, str):
            self.tuval.harita_temizle(veri)
        else:
            self.tuval.harita_ayarla(veri)
        self._dugmeler()

    # =====================================================================
    # Rotalar
    # =====================================================================
    def _rotalari_doldur(self, sec=None):
        self.l_rota.blockSignals(True)
        self.l_rota.clear()
        if self.kayit and self.kayit.harita_hazir:
            for ad, uzunluk in self.s.depo.rotalar(self.kayit.harita):
                oge = QListWidgetItem(f"{ad}  ({uzunluk:.0f} m)")
                oge.setSizeHint(QSize(0, 38))
                oge.setData(Qt.UserRole, ad)
                self.l_rota.addItem(oge)
                if ad == sec:
                    self.l_rota.setCurrentItem(oge)
        self.l_rota.blockSignals(False)

    def _kaydedilmemis(self):
        return self._ekran is not None and self.tuval.noktalar != self.kayitli_noktalar

    def _kaybolsun_mu(self):
        return onay_iste(self.s.pencere, "Kaydedilmemiş rota", [],
                         uyarilar=["Çizdiğin rota kaydedilmedi; devam edersen kaybolur."],
                         onay_metni="Kaydetmeden devam et", tehlikeli=True)

    def _rota_secildi(self):
        oge = self.l_rota.currentItem()
        if oge is None:
            return
        ad = oge.data(Qt.UserRole)
        if ad == self.rota_adi:
            return
        if self._kaydedilmemis() and not self._kaybolsun_mu():
            self._rotalari_doldur(sec=self.rota_adi)
            return
        try:
            n = self.s.depo.rota_oku(self.kayit.harita, ad).tolist()
        except Exception as e:  # noqa: BLE001
            self.e_mesaj.setText(tema.renkli(f"Rota okunamadı: {e}", "hata"))
            return
        self.rota_adi, self.kayitli_noktalar = ad, n
        self.tuval.noktalar_ayarla(n)
        self.e_ad.setText(ad)
        self.e_mesaj.setText("")
        self._noktalar_degisti()

    def _yeni_rota(self, sor=True):
        if sor and self._kaydedilmemis() and not self._kaybolsun_mu():
            return
        self.rota_adi, self.kayitli_noktalar = None, []
        if self._ekran:
            self.tuval.noktalar_ayarla([])
            self.e_ad.setText("")
            self.e_mesaj.setText("")
            self.l_rota.clearSelection()
            self._noktalar_degisti()

    def _noktalar_degisti(self):
        n = self.tuval.noktalar
        self.e_bilgi.setText(f"{len(n)} nokta, {rota_uzunlugu(n):.0f} m" if n else "Haritaya tıklayarak nokta ekle")
        self._dugmeler()

    def _geri_al(self):
        if self.tuval.noktalar:
            self.tuval.noktalar_ayarla(self.tuval.noktalar[:-1])
            self._noktalar_degisti()

    def _temizle(self):
        self.tuval.noktalar_ayarla([])
        self._noktalar_degisti()

    def _kaydet(self):
        ad = self.e_ad.text().strip()
        if not ROTA_ADI.match(ad):
            self.e_mesaj.setText(tema.renkli("Rota adında sadece harf, rakam, _ ve - olabilir (Türkçe karakter ve "
                                             "boşluk yok).", "hata"))
            return
        if len(self.tuval.noktalar) < 2:
            self.e_mesaj.setText(tema.renkli("Rota için en az 2 nokta gerekli.", "hata"))
            return
        var = os.path.exists(self.s.depo.rota_yolu(self.kayit.harita, ad))
        if var and ad != self.rota_adi and not onay_iste(
                self.s.pencere, "Rotanın üzerine yazılsın mı?", [("Rota", ad)],
                uyarilar=["Bu adla kayıtlı bir rota var; kaydedersen eskisi silinir."],
                onay_metni="Üzerine yaz", tehlikeli=True):
            return
        try:
            yol = self.s.depo.rota_yaz(self.kayit.harita, ad, self.tuval.noktalar)
        except Exception as e:  # noqa: BLE001
            self.e_mesaj.setText(tema.renkli(f"Kaydedilemedi: {e}", "hata"))
            return
        self.rota_adi, self.kayitli_noktalar = ad, [list(p) for p in self.tuval.noktalar]
        self._rotalari_doldur(sec=ad)
        self.e_mesaj.setText(tema.renkli(f"✓ Kaydedildi: {yol}", "basari"))
        self._dugmeler()

    def _rota_sil(self):
        oge = self.l_rota.currentItem()
        if oge is None:
            return
        ad = oge.data(Qt.UserRole)
        if not onay_iste(self.s.pencere, "Rota silinsin mi?", [("Rota", ad), ("Harita", self.kayit.ad)],
                         uyarilar=["Silinen rota geri getirilemez."], onay_metni="Sil", tehlikeli=True):
            return
        try:
            self.s.depo.rota_sil(self.kayit.harita, ad)
        except OSError as e:
            self.e_mesaj.setText(tema.renkli(f"Silinemedi: {e}", "hata"))
            return
        if ad == self.rota_adi:
            self._yeni_rota(sor=False)
        self._rotalari_doldur()
        self.e_mesaj.setText(tema.renkli(f"Silindi: {ad}", "soluk"))

    # =====================================================================
    # Kaydı sil
    # =====================================================================
    def _kayit_sil(self):
        k = self.kayit
        if k is None or self.s.sistem.aktif():
            return
        silinecek = sil.sor(self.s.pencere, k, self.s.depo.rotalar(k.harita))
        if not silinecek:
            return
        if k.harita in silinecek and self._kaydedilmemis() and not self._kaybolsun_mu():
            return
        hata = ""
        for yol in silinecek:
            try:
                self.s.depo.klasor_sil(yol)
            except OSError as e:
                hata = f"Silinemedi: {e}"
                break
        if k.harita in silinecek and not os.path.isdir(k.harita):
            self._yeni_rota(sor=False)
        if not any(x.ad == k.ad for x in self.s.depo.kayitlar()):
            self.kayit = None
            self.l_rota.clear()
            self.e_baslik.setText("Harita")
        elif k.harita in silinecek:
            self.kayit = None          # harita durumu değişti: yeniden yüklensin
        self._kayitlari_doldur()
        bos = bos_alan()
        self.glim_sonuc = tema.renkli(hata, "hata") if hata else tema.renkli(
            f"✓ Silindi: {k.ad}" + ("" if bos is None else f". Boş yer: {boyut_metni(bos)}"), "basari")

    # =====================================================================
    # Haritayı çıkar
    # =====================================================================
    def _harita_cikar(self):
        k = self.kayit
        if k is None or k.harita_hazir or k.imu is None or k.lidar == 0:
            return
        sorun = harita_cikar.eksik()
        if sorun:
            self.glim_sonuc = tema.renkli(sorun, "hata")
            return
        satirlar = [("Kayıt", k.ad), ("Sensörler", "LiDAR + ZED IMU" if k.imu else "Sadece LiDAR"),
                    ("Yapılacak", "sadece sürüş haritası (GLIM çıktısı var)" if k.harita_var
                     else "GLIM ile harita, ardından sürüş haritası"),
                    ("Kaydedilecek yer", k.harita)]
        if not onay_iste(self.s.pencere, "Haritayı çıkar", satirlar,
                         uyarilar=["Birkaç dakika sürer; ekran kartı ve bellek yoğun kullanılır. Bu sırada sürüş "
                                   "sistemi ve SLAM kaydı başlatılamaz.",
                                   "Araca ve sensörlere dokunmaz (masada, kayıttan hesaplanır)."],
                         onay_metni="Haritayı çıkar"):
            return

        def bitti(basladi, neden):
            if basladi:
                self._glim_kayit = k
                self._glim_no = 0
                self._glim_asama = "başlıyor…"
                self.glim_sonuc = ""
            else:
                self.glim_sonuc = tema.renkli(neden, "hata")
            self._dugmeler()

        self.s.sistem.guvenli_baslat(self.s.pencere, "glim", harita_cikar.komut(k), bitti, durdurma_suresi=10.0)

    def _sistem_degisti(self, profil):
        if profil != "glim" or self._glim_kayit is None:
            return
        sr = self.s.sistem.surec("glim")
        if sr is None or sr.acik:
            return
        k = self._glim_kayit
        self._glim_kayit = None
        if sr.durum == BITTI and os.path.isfile(os.path.join(k.harita, "harita.pcd")):
            self.glim_sonuc = tema.renkli(f"✓ Harita hazır: {k.ad}", "basari")
        elif sr.durum == KAPALI:
            self.glim_sonuc = tema.renkli("Harita çıkarma durduruldu.", "uyari")
        else:
            son = "<br>".join(tema.renkli(s, "soluk") for s in sr.son_satirlar(6))
            self.glim_sonuc = tema.renkli(f"✗ Harita çıkarılamadı (çıkış kodu {sr.cikis_kodu}).", "hata") + "<br>" + son
        if self._ekran:
            self.kayit = None if (self.kayit and self.kayit.ad == k.ad) else self.kayit
            self._kayitlari_doldur()
            if self.kayit is None:
                for i in range(self.l_kayit.count()):
                    if self.l_kayit.item(i).data(Qt.UserRole).ad == k.ad:
                        self.l_kayit.setCurrentRow(i)

    def _dugmeler(self):
        if not self._ekran:
            return
        k = self.kayit
        aktif = self.s.sistem.aktif()
        glim = aktif == "glim"
        self.b_cikar.setText("Durdur" if glim else "Haritayı çıkar")
        uygun = k is not None and not k.harita_hazir and k.imu is not None and k.lidar > 0
        self.b_cikar.setEnabled(glim or (uygun and aktif is None))
        self.b_cikar.setToolTip(f"{PROFIL_ADLARI[aktif]} çalışıyor" if aktif and not glim else "")
        self.b_kayit_sil.setEnabled(k is not None and aktif is None)
        self.b_kayit_sil.setToolTip(f"{PROFIL_ADLARI[aktif]} çalışıyor" if aktif else "")
        hazir = k is not None and k.harita_hazir and not self.tuval.mesaj
        n = len(self.tuval.noktalar)
        self.tuval.setEnabled(hazir)
        self.b_geri.setEnabled(hazir and n > 0)
        self.b_temizle.setEnabled(hazir and n > 0)
        ad = self.e_ad.text().strip()
        self.b_kaydet.setEnabled(hazir and n >= 2 and bool(ad) and (self._kaydedilmemis() or ad != self.rota_adi))
        self.b_yeni.setEnabled(hazir)
        self.b_sil.setEnabled(hazir and self.l_rota.currentItem() is not None)
        self.e_ad.setEnabled(hazir)

    def _cikar_tikla(self):
        if self.s.sistem.aktif() == "glim":
            self._glim_durdur()
        else:
            self._harita_cikar()

    def _glim_durdur(self):
        if onay_iste(self.s.pencere, "Harita çıkarma durdurulsun mu?", [],
                     uyarilar=["Yarım kalan harita kullanılamaz; sonra baştan çıkarılır."],
                     onay_metni="Durdur", tehlikeli=True):
            self.s.sistem.durdur("glim")

    def yenile(self):
        if not self._ekran:
            return
        sr = self.s.sistem.surec("glim")
        if self._glim_kayit is not None and sr is not None and sr.acik:
            satirlar, self._glim_no = sr.yeni_satirlar(self._glim_no)
            for satir in satirlar:
                if harita_cikar.ASAMA in satir:
                    self._glim_asama = satir.split(harita_cikar.ASAMA, 1)[1]
            gecen = time.strftime("%M:%S", time.gmtime(sr.calisma_suresi()))
            self.e_cikar.setText(tema.renkli(f"● {self._glim_kayit.ad}", "birincil") + "<br>" +
                                 tema.renkli(f"Aşama {self._glim_asama} · {gecen}", "soluk"))
        else:
            self.e_cikar.setText(self.glim_sonuc)
        self._dugmeler()

    def kapanabilir_mi(self):
        if self._kaydedilmemis():
            return False, "Rota Planlayıcı'da kaydedilmemiş bir rota var; çıkarsan kaybolur."
        return True, ""


MODUL = RotaModulu
