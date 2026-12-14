"""
Otonom Sürüş: sistemi başlat / durdur, başlatma adımlarını izle, rotasız ya da rota ile sürüşü yönet.

Her iki modda da kaçış seçilebilir. Seçildiğinde direksiyon isteğini kaçış planlayıcısı verir.
Araç açılışta FRENDEDİR. "Sürüşü başlat" = mutex_node surus_aktif:=true (onaylı),
"Frene al" = surus_aktif:=false (onaysız, anında). Asıl acil durdurma: kumandada SWA → MANUEL.

Direksiyon: ölçülen teker açısı YOK (sensör yok). Gösterilen: takipçi veya kaçış planlayıcısının
İSTEDİĞİ açı (/rota/komut), HESAPLANAN servo değeri (/arac/komut) ve Teensy'ye
GİDEN değer (/arac/gonderilen; seri düğüm 2 birimden az farkı göndermez).
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import (QButtonGroup, QCheckBox, QComboBox, QFrame, QGridLayout, QHBoxLayout,
                                         QScrollArea, QStackedWidget, QVBoxLayout, QWidget)
from robotaksi_baslat import olculer as olcu_hesabi
from robotaksi_msgs.msg import (AcilKalkan, AracKomutu, EngelDurumu, KameraAlanDurumu, NesneDizisi, RotaKomutu,
                                SinifliNesneDizisi, TabelaDizisi)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from ...cekirdek.depolar import LIDAR_KONU
from ...cekirdek.harita import YukleyiciIs
from ...cekirdek.modul import Modul
from ...cekirdek.onay import onay_iste
from ...cekirdek.saglik import AdimTakip
from ...cekirdek.sistem import PROFIL_ADLARI
from ...cekirdek.surec import DURUYOR
from ...gorunum import tema
from ...gorunum.bilesenler import AdimListesi, DegerTablosu, KararSeridi, Kart, ayrac, dugme, etiket, parca
from ...gorunum.direksiyon_gostergesi import DireksiyonGostergesi
from ...gorunum.harita_tuvali import HaritaTuvali
from ...gorunum.on_tuvali import Alan, OnTuvali
from . import aciklama, adimlar, komut

DIREKSIYON_NOTU = "Direksiyon: istenen ve Teensy'ye gönderilen değer; tekerin gerçek açısı ölçülmüyor (sensör yok)."


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SurusModulu(Modul):
    kimlik = "surus"
    baslik = "Otonom Sürüş"

    def __init__(self, s):
        super().__init__(s)
        r = s.ros
        r.abone("lidar", PointCloud2, LIDAR_KONU, "sensor", raw=True)
        r.abone("engel", EngelDurumu, "/engel/durum")
        r.abone("kalkan", AcilKalkan, "/engel/acil_kalkan")
        r.abone("nesne", NesneDizisi, "/nesne/liste")
        r.abone("zed", KameraAlanDurumu, "/zed_alan/durum")
        r.abone("ayrim", SinifliNesneDizisi, "/algilama/sinifli_nesneler")
        r.abone("kacis", String, "/kacis/durum")
        r.abone("tabela", TabelaDizisi, "/tabela/liste")
        r.abone("baglanti", Bool, "/arac/baglanti", "kalici")
        r.abone("otonom", Bool, "/arac/otonom", "kalici")
        r.abone("surus_durum", String, "/mutex_node/durum")
        r.abone("lok_durum", String, "/lokalizasyon/durum")
        r.abone("lok_poz", PoseStamped, "/lokalizasyon/poz")
        r.abone("rota_komut", RotaKomutu, "/rota/komut")
        r.abone("rota_durum", String, "/rota/durum")
        r.abone("arac_komut", AracKomutu, "/arac/komut")
        r.abone("gonderilen", AracKomutu, "/arac/gonderilen")
        self.takip = AdimTakip()
        self.secim = None          # çalışan sistemin seçimi
        self.istek = None          # bekleyen surus_aktif isteği: (ParamIstegi, değer)
        self.mesaj = ""
        self.cokme = ""            # sistem beklenmedik kapandıysa son satırlar
        self._ekran = None
        self._yukleyici = None
        self._harita_yuklu = None
        self._sistem_turu = "birincil"
        self._olculer = None       # arac_olculeri.yaml (aracın önü çizimi)
        self._son_durus = ""       # son duruşun kısa sebebi (kalkış beklerken gösterilir)
        self._gitmiyor = 0         # karar "git" iken Teensy'ye kaç turdur fren gidiyor
        self._duz = None           # mutex_params.yaml: duz_direksiyon
        s.sistem.degisti.connect(self._sistem_degisti)

    # =====================================================================
    # Ekran
    # =====================================================================
    def ekran(self):
        if self._ekran:
            return self._ekran
        w = QWidget()
        dis = QVBoxLayout(w)
        dis.setContentsMargins(16, 14, 16, 14)
        dis.setSpacing(12)

        # --- karar şeridi + fren (hep aynı yerde) ---
        ust = QHBoxLayout()
        ust.setSpacing(12)
        self.serit = KararSeridi()
        ust.addWidget(self.serit, 1)
        self.b_fren = dugme("Frene al", "fren", tiklaninca=self._frene_al)
        self.b_fren.setFixedSize(230, KararSeridi.YUKSEKLIK)
        ust.addWidget(self.b_fren)
        dis.addLayout(ust)

        govde = QHBoxLayout()
        govde.setSpacing(12)
        dis.addLayout(govde, 1)

        # --- sol: hazırlık ---
        sol_w = QWidget()
        sol_w.setFixedWidth(390)
        sol = QVBoxLayout(sol_w)
        sol.setContentsMargins(0, 0, 0, 0)
        sol.setSpacing(12)
        govde.addWidget(sol_w)

        k1 = Kart("Sürüş hazırlığı")
        self.hazirlik = QWidget()               # sistem kapalıyken: seçimler
        h = QVBoxLayout(self.hazirlik)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(6)
        sat = QHBoxLayout()
        self.r_rotasiz = parca("Rotasız", "Kalkış doğrultusunu izle")
        self.r_rota = parca("Rota ile", "Kayıtlı haritada çizilmiş rotayı izle")
        self.r_rotasiz.setChecked(True)
        grup = QButtonGroup(w)
        for x in (self.r_rotasiz, self.r_rota):
            grup.addButton(x)
            sat.addWidget(x, 1)
            x.toggled.connect(lambda _a: self._mod_degisti())
        h.addLayout(sat)
        self.e_mod = etiket(rol="soluk", kaydir=True)
        h.addWidget(self.e_mod)
        self.rota_alani = QWidget()
        ra = QGridLayout(self.rota_alani)
        ra.setContentsMargins(0, 0, 0, 0)
        ra.setVerticalSpacing(3)
        ra.addWidget(etiket("Harita", "soluk"), 0, 0)
        self.c_harita = QComboBox()
        self.c_harita.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.c_harita.currentIndexChanged.connect(lambda _i: self._harita_secildi())
        ra.addWidget(self.c_harita, 0, 1)
        ra.addWidget(etiket("Rota", "soluk"), 1, 0)
        self.c_rota = QComboBox()
        self.c_rota.currentIndexChanged.connect(lambda _i: self._rota_secildi())
        ra.addWidget(self.c_rota, 1, 1)
        ra.setColumnStretch(1, 1)
        h.addWidget(self.rota_alani)
        h.addWidget(ayrac())
        self.c_lidar = QCheckBox("LiDAR + algılama (zorunlu)")
        self.c_arac = QCheckBox("Kuru deneme · Teensy’ye yazılmaz" if self.s.kuru else "Araç bağlantısı / Teensy (zorunlu)")
        for c in (self.c_lidar, self.c_arac):
            c.setChecked(True)
            c.setEnabled(False)
        self.c_zed = QCheckBox("ZED yaya algılama")
        self.c_zed.setChecked(True)
        self.c_zed.setToolTip("ZED takılı değilken seçersen ZED adımı geçmez ve sistem hazır olmaz")
        self.c_ayrim = QCheckBox("Yaya–engel ayrımı (ZED + LiDAR)")
        self.c_ayrim.setToolTip("ZED yaya algılama gerektirir. Sınıfları panelde ve RViz’de gösterir. "
                                "Kaçış seçilmezse araç engelin önünde durur.")
        self.c_kacis = QCheckBox("Engelden kaçış (ZED + LiDAR)")
        self.c_kacis.setToolTip("ZED yaya algılama gerektirir. Ayrımı açar ve uygun engelde "
                               "direksiyon önerisini karar düğümüne gönderir. Saha testi bekleniyor.")
        self.c_kacis.toggled.connect(self._kacis_degisti)
        self.c_ayrim.toggled.connect(self._mod_degisti)
        self.c_zed.toggled.connect(self._zed_degisti)
        self.c_tabela = QCheckBox("ZED tabela algılama (YOLO)")
        self.c_tabela.setChecked(True)
        self.c_tabela.setToolTip("Dur, Yaya geçidi, Kırmızı ışık ve Taşıt giremez fren isteyebilir.\n"
                                 "Yeşil ışık, yön ve park tabelaları fren istemez.")
        self.c_rviz = QCheckBox("RViz")
        self.c_rviz.setChecked(True)
        for c in (self.c_lidar, self.c_arac, self.c_zed, self.c_ayrim, self.c_kacis, self.c_tabela, self.c_rviz):
            h.addWidget(c)
        k1.icerik.addWidget(self.hazirlik)
        self.ozet = DegerTablosu(["Mod", "Rota", "Harita", "Takip", "Konum", "Sensörler"])
        self.ozet.hide()
        k1.icerik.addWidget(self.ozet)
        self.e_eksik = etiket(rol="hata_kutu", kaydir=True)
        self.e_eksik.hide()
        k1.icerik.addWidget(self.e_eksik)
        self.b_sistem = dugme("Sistemi başlat", "birincil", tiklaninca=self._sistem_tikla, buyuk=True)
        k1.icerik.addWidget(self.b_sistem)
        sol.addWidget(k1)

        self.k_adim = Kart("Başlatma adımları")
        self.k_adim.hide()
        ic = QWidget()
        icd = QVBoxLayout(ic)
        icd.setContentsMargins(0, 0, 6, 0)
        self.adim_listesi = AdimListesi()
        icd.addWidget(self.adim_listesi)
        self.e_ayrinti = etiket(zengin=True, kaydir=True, secilebilir=True)
        icd.addWidget(self.e_ayrinti)
        icd.addStretch()
        kaydirma = QScrollArea()
        kaydirma.setWidget(ic)
        kaydirma.setWidgetResizable(True)
        kaydirma.setFrameShape(QFrame.NoFrame)
        kaydirma.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.e_hazir = etiket(zengin=True)
        self.k_adim.icerik.addWidget(kaydirma, 1)
        self.k_adim.icerik.addWidget(self.e_hazir)
        sol.addWidget(self.k_adim, 1)
        sol.addStretch()

        # --- sağ: görünüm (harita / aracın önü) ve sürüş ---
        k2 = Kart()
        k2.icerik.setSpacing(6)
        bas = QHBoxLayout()
        self.e_gorunum = etiket("", "kart_baslik")
        bas.addWidget(self.e_gorunum)
        bas.addStretch()
        self.b_konum = dugme("Başlangıç yerini göster", tiklaninca=self._konum_modu,
                             ipucu="Konum bulunamazsa: haritada aracın yerine tıkla, baktığı yöne sürükle")
        self.b_konum.setCheckable(True)
        bas.addWidget(self.b_konum)
        k2.icerik.addLayout(bas)
        self.tuval = HaritaTuvali()
        self.tuval.setMinimumHeight(150)
        self.tuval.konum_secildi.connect(self._baslangic_secildi)
        self.gorunum = QStackedWidget()
        self.gorunum.addWidget(self.tuval)
        self.on = OnTuvali()
        self.on.setMinimumHeight(150)
        self.gorunum.addWidget(self.on)
        k2.icerik.addWidget(self.gorunum, 1)
        self.tablo = DegerTablosu(["Kaçış", "Önizleme", "Kalkan", "Ayrım", "Tabela"])
        for ad in ("Kaçış", "Önizleme", "Kalkan", "Ayrım"):
            self.tablo.satir_goster(ad, False)
        self.direksiyon = DireksiyonGostergesi()
        self.direksiyon.setToolTip("Kuru denemede gösterilen çıkış Teensy’ye gönderilmez." if self.s.kuru else
                                   "Dolu daire Teensy’ye giden değeri, üçgen hesaplanan komutu gösterir.\n"
                                   + DIREKSIYON_NOTU)
        k2.icerik.addWidget(self.direksiyon)
        alt = QHBoxLayout()
        alt.setSpacing(16)
        alt.addWidget(self.tablo, 1)
        self.b_gaz = dugme("Sürüşü başlat", "birincil", tiklaninca=self._surusu_baslat, buyuk=True)
        self.b_gaz.setFixedWidth(214)
        alt.addWidget(self.b_gaz, 0, Qt.AlignBottom)
        k2.icerik.addLayout(alt)
        self.e_mesaj = etiket(zengin=True, kaydir=True)
        k2.icerik.addWidget(self.e_mesaj)
        k2.icerik.addWidget(etiket("Acil durumda: kumandada SWA → MANUEL", "uyari_kutu"))
        govde.addWidget(k2, 1)

        self._ekran = w
        self._haritalari_doldur()
        self._olculeri_oku()
        self._mod_degisti()
        return w

    def girildi(self):
        if not self.s.sistem.calisiyor("surus"):
            self._haritalari_doldur()
        self._olculeri_oku()

    def _olculeri_oku(self):
        try:
            self._olculer = olcu_hesabi.olculeri_oku(os.path.join(
                get_package_share_directory("robotaksi_baslat"), "config", "arac_olculeri.yaml"))
        except Exception:  # noqa: BLE001  (çizilemez; başlatma kontrolü ayrıca söyler)
            self._olculer = None
        try:
            with open(os.path.join(get_package_share_directory("surus_karar"), "config", "mutex_params.yaml"),
                      encoding="utf-8") as f:
                self._duz = int(yaml.safe_load(f)["mutex_node"]["ros__parameters"]["duz_direksiyon"])
        except Exception:  # noqa: BLE001  (gösterge düz çizgisi olmadan çizilir)
            self._duz = None

    # =====================================================================
    # Seçimler
    # =====================================================================
    def _rota_modu(self):
        return self.r_rota.isChecked()

    def _mod_degisti(self):
        rota = self._rota_modu()
        for x in (self.rota_alani, self.b_konum):
            x.setVisible(rota)
        self.gorunum.setCurrentWidget(self.tuval if rota else self.on)
        kacis = self.c_kacis.isChecked()
        self.ozet.satir_goster("Takip", rota and not kacis)
        self.ozet.satir_goster("Konum", rota)
        baslik = "Düz LiDAR koridoru" + (" · eşikler normal sürüşte ve engel izlemede" if kacis else "")
        self.e_gorunum.setText("Harita ve rota" if rota else baslik)
        yol = "Rotayı izler" if rota else "Düz gider"
        if kacis:
            self.e_mod.setText(yol + ", uygunsa engeli geçer. Yaya için durur.")
        elif self.s.kuru and self.c_ayrim.isChecked():
            self.e_mod.setText("Engelde durur. Kaçış planı yalnızca önizlenir.")
        else:
            self.e_mod.setText(yol + ", engelde durur.")

    def _haritalari_doldur(self):
        onceki = self.c_harita.currentData()
        self.c_harita.blockSignals(True)
        self.c_harita.clear()
        for ad, yol in self.s.depo.hazir_haritalar():
            self.c_harita.addItem(ad, yol)
        i = self.c_harita.findData(onceki)
        self.c_harita.setCurrentIndex(max(i, 0))
        self.c_harita.blockSignals(False)
        if not self.c_harita.count():
            self.tuval.harita_temizle("Sürüşe hazır harita yok (Rota Planlayıcı > Haritayı çıkar).")
        self._harita_secildi()

    def _harita_secildi(self):
        harita = self.c_harita.currentData()
        onceki = self.c_rota.currentData()
        self.c_rota.blockSignals(True)
        self.c_rota.clear()
        if harita:
            for ad, uzunluk in self.s.depo.rotalar(harita):
                self.c_rota.addItem(f"{ad}  ({uzunluk:.0f} m)", ad)
        i = self.c_rota.findData(onceki)
        self.c_rota.setCurrentIndex(max(i, 0))
        self.c_rota.blockSignals(False)
        if harita and harita != self._harita_yuklu:
            self._harita_yuklu = harita
            self.tuval.harita_temizle("Harita yükleniyor…")
            self._yukleyici = YukleyiciIs(harita)
            self._yukleyici.bitti.connect(self._harita_geldi)
            self._yukleyici.start()
        self._rota_secildi()

    def _harita_geldi(self, klasor, veri):
        if klasor != self.c_harita.currentData():
            return
        if isinstance(veri, str):
            self.tuval.harita_temizle(veri)
        else:
            self.tuval.harita_ayarla(veri)

    def _rota_secildi(self):
        harita, ad = self.c_harita.currentData(), self.c_rota.currentData()
        if harita and ad:
            try:
                self.tuval.noktalar_ayarla(self.s.depo.rota_oku(harita, ad).tolist())
                return
            except Exception:  # noqa: BLE001
                pass
        self.tuval.noktalar_ayarla([])

    def _zed_degisti(self, acik):
        if not acik:
            self.c_kacis.setChecked(False)
            self.c_ayrim.setChecked(False)
        self.c_kacis.setEnabled(acik)
        self.c_ayrim.setEnabled(acik and not self.c_kacis.isChecked())

    def _kacis_degisti(self, acik):
        if acik:
            self._onceki_ayrim = self.c_ayrim.isChecked()
            self.c_ayrim.setChecked(True)
        else:
            self.c_ayrim.setChecked(self._onceki_ayrim)
        self.c_ayrim.setEnabled(self.c_zed.isChecked() and not acik)
        self._mod_degisti()

    def _secim(self):
        rota = self._rota_modu()
        harita, ad = self.c_harita.currentData(), self.c_rota.currentData()
        return {"rota": self.s.depo.rota_yolu(harita, ad) if rota and harita and ad else (None if not rota else ""),
                "rota_adi": ad if rota else None, "harita": harita if rota else None,
                "nokta": len(self.tuval.noktalar), "zed": self.c_zed.isChecked(),
                "ayrim": self.c_ayrim.isChecked(), "kacis": self.c_kacis.isChecked(),
                "tabela": self.c_tabela.isChecked(), "rviz": self.c_rviz.isChecked()}

    def _secim_metni(self, secim):
        mod = "Rota ile" if secim["rota"] is not None else "Rotasız"
        return mod + (" · Engelden kaçış" if secim["kacis"] else " · Engelde dur")

    # =====================================================================
    # Sistem
    # =====================================================================
    def _sistem_tikla(self):
        if self.s.sistem.calisiyor("surus"):
            self._sistem_kapat()
        else:
            self._sistem_baslat()

    def _sistem_baslat(self):
        secim = self._secim()
        if secim["rota"] == "":
            self.e_eksik.setText("Rota seçilmedi (Rota Planlayıcı'da rota oluşturabilirsin).")
            self.e_eksik.show()
            return
        eksik = adimlar.yapilandirma(self.s, secim)
        self.e_eksik.setText("\n".join(eksik))
        self.e_eksik.setVisible(bool(eksik))
        if eksik:
            return
        sensorler = ["LiDAR + algılama", "Teensy" + (" (kuru: yazılmaz)" if self.s.kuru else "")]
        if secim["zed"]:
            sensorler.append("ZED yaya algılama")
        if secim["kacis"]:
            sensorler.append("Engel ayrımı ve kaçış planlayıcısı")
        elif secim["ayrim"]:
            sensorler.append("Yaya–engel ayrımı ve kaçış önizlemesi" if self.s.kuru else "Yaya–engel ayrımı (izleme)")
        if secim["tabela"]:
            sensorler.append("ZED tabela algılama")
        satirlar = [("Mod", self._secim_metni(secim))]
        if secim["rota"]:
            satirlar.append(("Rota", f"{secim['rota_adi']} · {os.path.basename(secim['harita'])}"))
        satirlar += [("Başlatılacak", ", ".join(sensorler + (["RViz"] if secim["rviz"] else []))),
                     ("Kontrol edildi", "paketler, araç ölçüleri" + (", tabela modeli" if secim["tabela"] else "")
                      + (", harita ve rota" if secim["rota"] else ""))]
        uyarilar = ["Araç açılışta FRENDEDİR; hareket için ayrıca 'Sürüşü başlat' gerekir."]
        if secim["kacis"] and not self.s.kuru:
            uyarilar.append("Deneysel kaçış açık. Araç engelin çevresinden dönebilir. "
                            "Kamera ile saha doğrulaması ve tampon ölçüleri henüz tamamlanmadı.")
        if not secim["zed"]:
            uyarilar.append("ZED yaya algılama kapalı. LiDAR yol üzerindeki cisimleri engel olarak izler.")
        if self.s.kayittan:
            uyarilar.append("GELİŞTİRİCİ (kayıttan): LiDAR / ZED sürücüsü açılmaz; veri 'ros2 bag play' ile verilmeli.")
        if not onay_iste(self.s.pencere, "Sistemi başlat", satirlar, uyarilar=uyarilar, onay_metni="Sistemi başlat"):
            return
        cmd = komut.olustur(
            secim["rota"], secim["harita"], secim["zed"], secim["tabela"], secim["rviz"],
            self.s.kuru, self.s.kayittan, ayrim=secim["ayrim"], kacis=secim["kacis"])

        def bitti(basladi, neden):
            if not basladi:
                self.e_eksik.setText(neden)
                self.e_eksik.show()
                return
            self.secim, self.mesaj, self.cokme, self.istek = secim, "", "", None
            self._son_durus, self._gitmiyor = "", 0
            for k in ("lidar", "engel", "kalkan", "nesne", "zed", "ayrim", "kacis", "tabela", "baglanti", "otonom",
                      "surus_durum", "lok_durum", "lok_poz", "rota_komut", "rota_durum", "arac_komut", "gonderilen"):
                self.s.ros.unut(k)     # önceki açılışın değerleri karışmasın
            self.takip.baslat(adimlar.olustur(self.s, self.s.sistem.surec("surus"), secim))

        self.s.sistem.guvenli_baslat(self.s.pencere, "surus", cmd, bitti, durdurma_suresi=15.0)

    def _sistem_kapat(self):
        if self._surus_aktif() and not onay_iste(
                self.s.pencere, "Sistemi kapat", [("Durum", "Sürüş aktif")],
                uyarilar=["Sistem kapatılırken araç önce frene alınır."], onay_metni="Frene al ve kapat",
                tehlikeli=True):
            return
        self.kapaniyor()

    def kapaniyor(self):
        """Kabuk kapanırken de çağırır: önce fren, sonra sistemi kapat (eski_seri_node kapanışta da fren basar)."""
        if self.s.sistem.calisiyor("surus"):
            self.s.ros.param_gonder("mutex_node", {"surus_aktif": False})
            self.s.sistem.durdur("surus")

    def _sistem_degisti(self, profil):
        if profil != "surus":
            return
        sr = self.s.sistem.surec("surus")
        if sr is None or sr.acik:
            return
        self.takip.guncelle()
        self.takip.durdur()
        self.istek = None
        self.mesaj = ""
        if self._ekran:
            self.b_konum.setChecked(False)
            self.tuval.konum_modu(False)
        if not sr.durdurma_istendi:          # kullanıcı kapatmadı: kendiliğinden bitti / çöktü
            satirlar = "<br>".join(tema.renkli(x, "silik") for x in sr.son_satirlar(12))
            self.cokme = (tema.renkli(f"✗ Sistem beklenmedik şekilde kapandı (çıkış kodu {sr.cikis_kodu}).", "hata",
                                      kalin=True) + "<br>" + satirlar)

    # =====================================================================
    # Sürüş
    # =====================================================================
    def _surus_aktif(self):
        m = self.s.ros.son("surus_durum")
        return bool(self.s.ros.taze("surus_durum", 1.0) and m and not m.data.startswith("BEKLIYOR"))

    def _surusu_baslat(self):
        if not self.takip.hazir() or self.istek:
            return
        secim = self.secim
        satirlar = [("Mod", self._secim_metni(secim))]
        gorsel = None
        if secim["rota"]:
            satirlar.append(("Rota", f"{secim['rota_adi']} ({secim['nokta']} nokta)"))
            gorsel = self.tuval.kucuk_resim(380, 220)
        sensorler = ["LiDAR"] + (["ZED"] if secim["zed"] else []) + (["Tabela"] if secim["tabela"] else [])
        satirlar += [("Aktif sensörler", ", ".join(sensorler)),
                     ("Sistem", f"{sum(1 for _, d, _ in self.takip.durumlar() if d in ('tamam', 'atlandi'))}/"
                                f"{len(self.takip.durumlar())} adım hazır")]
        uyarilar = []
        otonom = self.s.ros.son("otonom")
        if self.s.kuru:
            uyarilar.append("Kuru deneme: Teensy'ye yazılmıyor, araç hareket etmez.")
        elif not (otonom and otonom.data):
            uyarilar.append("Teensy bu açılışta OTONOM'a geçtiğini bildirmedi: kumandada SWA OTONOM'da mı?")
        uyarilar.append("Aracın önü boş mu? Yol boşsa araç birkaç saniye içinde hareket eder.")
        if not onay_iste(self.s.pencere, "Sürüşü başlat", satirlar, uyarilar=uyarilar, onay_metni="Sürüşü başlat",
                         gorsel=gorsel):
            return
        self.istek = (self.s.ros.param_gonder("mutex_node", {"surus_aktif": True}), True)
        self.mesaj = tema.renkli("gönderiliyor…", "soluk")

    def _frene_al(self):
        self.istek = (self.s.ros.param_gonder("mutex_node", {"surus_aktif": False}), False)
        self.mesaj = tema.renkli("fren gönderiliyor…", "soluk")

    # =====================================================================
    # Başlangıç yeri (rota)
    # =====================================================================
    def _konum_modu(self):
        self.tuval.konum_modu(self.b_konum.isChecked())

    def _baslangic_secildi(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "harita"
        m.header.stamp = self.s.ros.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.s.ros.yayinci("/initialpose", PoseWithCovarianceStamped).publish(m)
        self.tuval.baslangic = (x, y, yaw)
        self.b_konum.setChecked(False)
        self.tuval.konum_modu(False)
        self.mesaj = tema.renkli(f"Başlangıç yeri gönderildi (x {x:.1f}, y {y:.1f}, yön {math.degrees(yaw):.0f}°).",
                                 "soluk")

    # =====================================================================
    # Ekran (10 Hz)
    # =====================================================================
    def yenile(self):
        self.takip.guncelle()
        if not self._ekran:
            return
        ros = self.s.ros
        sr = self.s.sistem.surec("surus")
        calisiyor = bool(sr and sr.acik)
        duruyor = bool(sr and sr.durum == DURUYOR)
        aktif = self.s.sistem.aktif()
        rota_calisiyor = calisiyor and self.secim and self.secim["rota"] is not None

        # seçimler ve sistem düğmesi
        for x in (self.r_rotasiz, self.r_rota, self.c_harita, self.c_rota, self.c_zed, self.c_tabela, self.c_rviz):
            x.setEnabled(not calisiyor)
        if duruyor:
            self.b_sistem.setText("Kapanıyor… (araç frene alınıyor)")
            self.b_sistem.setEnabled(False)
        elif calisiyor:
            self.b_sistem.setText("Sistemi kapat")
            self.b_sistem.setEnabled(True)
        else:
            self.b_sistem.setText("Sistemi başlat")
            self.b_sistem.setEnabled(aktif is None)
            self.b_sistem.setToolTip(f"{PROFIL_ADLARI[aktif]} çalışıyor" if aktif else "")
        self.b_konum.setEnabled(bool(rota_calisiyor) and not duruyor)
        self.hazirlik.setVisible(not calisiyor)
        self.ozet.setVisible(calisiyor and self.secim is not None)
        if calisiyor and self.secim:
            rota = self.secim["rota"] is not None
            self.ozet.ayarla("Mod", self._secim_metni(self.secim))
            for ad, deger in (("Rota", self.secim["rota_adi"]), ("Harita", os.path.basename(self.secim["harita"] or ""))):
                self.ozet.satir_goster(ad, rota)
                self.ozet.ayarla(ad, deger or "")
            ek_sensor = (["ZED"] if self.secim["zed"] else []) + (["Tabela"] if self.secim["tabela"] else [])
            self.ozet.ayarla("Sensörler", " + ".join(["LiDAR"] + ek_sensor))
        self.b_sistem.setProperty("tur", "normal" if calisiyor else "birincil")
        if self.b_sistem.property("tur") != self._sistem_turu:
            self._sistem_turu = self.b_sistem.property("tur")
            self.b_sistem.style().unpolish(self.b_sistem)
            self.b_sistem.style().polish(self.b_sistem)

        # adımlar
        self.k_adim.setVisible(calisiyor or bool(self.cokme))
        self.adim_listesi.goster(self.takip.durumlar(), "Sistem kapalı.")
        if calisiyor and not duruyor:
            if self.takip.hazir():
                self.e_hazir.setText(tema.renkli("● HAZIR", "basari", kalin=True))
            elif self.takip.hatali():
                self.e_hazir.setText(tema.renkli("● HAZIR DEĞİL", "hata", kalin=True))
            else:
                self.e_hazir.setText(tema.renkli("Kontrol ediliyor…", "soluk"))
        else:
            self.e_hazir.setText("")
        if calisiyor and self.takip.hatali():
            self.e_ayrinti.setText("<br>".join(tema.renkli(x, "silik") for x in sr.son_satirlar(6)))
        elif not calisiyor and self.cokme:
            self.e_ayrinti.setText(self.cokme)
        else:
            self.e_ayrinti.setText("")

        # karar şeridi ve aracın önü
        engel = ros.son("engel") if calisiyor and ros.taze("engel", 0.5) else None
        self._karar_goster(ros, calisiyor, duruyor, engel)
        manevra = self._plan_goster(ros, calisiyor)
        self._on_goster(calisiyor, engel, manevra)
        self._direksiyon_goster(ros, calisiyor)
        self._ayrim_goster(ros, calisiyor)
        self._tabela_goster(ros, calisiyor)
        if rota_calisiyor and not self.secim["kacis"]:
            rd = ros.son("rota_durum") if ros.taze("rota_durum", 0.5) else None
            self.ozet.ayarla("Takip", rd.data if rd else tema.renkli("—", "silik"))
        if rota_calisiyor:
            ld = ros.son("lok_durum") if ros.taze("lok_durum", 0.5) else None
            self.ozet.ayarla("Konum", ld.data[:80] if ld else tema.renkli("—", "silik"))
            poz = ros.son("lok_poz")
            if ld and ld.data.startswith("TAMAM") and poz and ros.taze("lok_poz", 0.5):
                self.tuval.arac_ayarla(poz.pose.position.x, poz.pose.position.y, _yaw(poz.pose.orientation))
            else:
                self.tuval.arac_ayarla()
        elif self.tuval.arac is not None:
            self.tuval.arac_ayarla()

        if self.istek and self.istek[0].yokla():
            istek, deger = self.istek
            self.istek = None
            if istek.basarili:
                self.mesaj = tema.renkli("✓ Sürüş izni verildi: yol boşsa araç kalkar." if deger else "✓ Frene alındı.",
                                         "basari")
            else:
                self.mesaj = tema.renkli(f"Gönderilemedi: {istek.mesaj}. Acil durumda: kumandada SWA → MANUEL.", "hata")
        bekliyor = self.istek is not None
        self.b_gaz.setEnabled(calisiyor and not duruyor and self.takip.hazir() and not self._surus_aktif()
                              and not bekliyor)
        self.b_fren.setEnabled(calisiyor and not duruyor and not bekliyor)
        not_metni = "Kuru deneme · Komutlar Teensy’ye gönderilmez." if self.s.kuru else DIREKSIYON_NOTU
        self.e_mesaj.setText(self.mesaj or tema.renkli(not_metni, "soluk"))

    def _plan_goster(self, ros, calisiyor):
        kacis = bool(calisiyor and self.secim and self.secim["kacis"])
        onizleme = bool(calisiyor and self.secim and self.s.kuru and self.secim["ayrim"] and not kacis)
        self.tablo.satir_goster("Kaçış", kacis)
        self.tablo.satir_goster("Önizleme", onizleme)
        self.tablo.satir_goster("Kalkan", kacis or onizleme)
        if not (kacis or onizleme):
            return False

        ad, sebep = "", ""
        if kacis:
            rk = ros.son("rota_komut") if ros.taze("rota_komut", 0.5) else None
            if rk:
                ad, sebep = rk.kacis_durumu, rk.sebep
        elif ros.taze("kacis", 0.5):
            durum = ros.son("kacis")
            if durum:
                ad, _, sebep = durum.data.partition(" ")
        metin = aciklama.PLAN.get(ad, "Plan geçersiz" if ad else "Veri bekleniyor")
        if sebep:
            metin += " · " + sebep
        if onizleme:
            metin = "Öneri kararı etkilemez · " + metin
        self.tablo.ayarla("Kaçış" if kacis else "Önizleme", tema.renkli(metin, "yazi"))

        manevra = kacis and ad in ("KACISTA", "DONUSTE")
        metin, renk = aciklama.kalkan(ros.son("kalkan") if ros.taze("kalkan", 0.5) else None)
        if manevra:
            metin += " · Manevrada kalkan ve yaya denetimi"
        self.tablo.ayarla("Kalkan", tema.renkli(metin, renk, kalin=renk == "hata"))
        return manevra

    def _karar_goster(self, ros, calisiyor, duruyor, engel):
        m = ros.son("surus_durum")
        if not calisiyor:
            self.serit.ayarla("kapali", "Sistem kapalı", "Modu seç, sonra Sistemi başlat.")
            return
        if duruyor:
            self.serit.ayarla("frende", "Kapanıyor", "Araç frene alınıyor.")
            return
        if not (m and m.data and ros.taze("surus_durum", 0.5)):
            self.serit.ayarla("kapali", "Karar bekleniyor", "Sürüş düğümünden veri gelmiyor.")
            return
        def taze(anahtar, sure=0.5):
            return ros.son(anahtar) if ros.taze(anahtar, sure) else None

        ad, sebep, yon_eki = aciklama.ayir(m.data)
        nesne, komut_, giden, bagli = taze("nesne"), taze("arac_komut"), taze("gonderilen"), ros.son("baglanti")
        renk, yazi, neden, kisa = aciklama.karar(
            ad, sebep, engel, nesne.nesneler if nesne else (), taze("zed"),
            self._olculer["lidar_on_tampon"] if self._olculer else None, komut_.gaz if komut_ else None,
            self._son_durus, self.takip.hazir())
        if ad in aciklama.DURUS:
            self._son_durus = kisa
        elif ad != "KALKIS_BEKLE":
            self._son_durus = ""
        # Karar "git" ama Teensy'ye fren gidiyor (vites değişimi, komut kesilmesi): araç yine de durur
        self._gitmiyor = self._gitmiyor + 1 if komut_ and komut_.gaz and giden and giden.fren else 0
        if self._gitmiyor >= 3:
            renk, yazi = "frende", "Frende"
            neden = ("Karar git, ama sürüş komutu seri düğüme ulaşmıyor." if giden.kaynak.startswith("fren") else
                     "Karar git, vites değişimi için frende bekleniyor.")
        elif bagli and not bagli.data and not self.s.kuru:
            neden = "Teensy bağlı değil, komut araca gitmiyor. " + neden
        rota = self.secim is not None and (self.secim["rota"] is not None or self.secim["kacis"])
        self.serit.ayarla(renk, yazi, neden, aciklama.direksiyon(ad, yon_eki, taze("rota_komut"), rota))

    def _on_goster(self, calisiyor, engel, manevra):
        o = self._olculer
        if not o:
            self.on.alan_ayarla(None)
            return
        c = self.s.calisan_ayar if calisiyor and self.s.calisan_ayar else {
            "durma_boslugu": o.get("durma_boslugu", 2.0), "dikkat_boslugu": o.get("dikkat_boslugu", 4.0),
            "koridor": 2.0 * (max(o["lidar_sol_kenar"], o["lidar_sag_kenar"]) + o.get("yan_pay", 0.35))}
        self.on.alan_ayarla(Alan(o["lidar_on_tampon"], o["lidar_sol_kenar"], o["lidar_sag_kenar"],
                                 c["durma_boslugu"], c["dikkat_boslugu"], c["koridor"], o["lidar_yukseklik"], manevra))
        if not calisiyor:
            self.on.engel_ayarla(None)
        elif engel is None:
            self.on.engel_ayarla(None, "Engel verisi gelmiyor")
        elif engel.kor:
            self.on.engel_ayarla(None, "LiDAR kör: önde zemin görülmüyor")
        elif engel.engel_var:
            seviye = "" if manevra else {EngelDurumu.DUR: "dur", EngelDurumu.DIKKAT: "dikkat"}.get(engel.durum, "")
            self.on.engel_ayarla((engel.engel_noktasi.x, engel.engel_noktasi.y, seviye))
        else:
            self.on.engel_ayarla(None, "Koridorda engel yok")

    def _direksiyon_goster(self, ros, calisiyor):
        def deger(ad):
            m = ros.son(ad) if calisiyor and ros.taze(ad, 0.5) else None
            return m.direksiyon if m else None

        hesaplanan, giden = deger("arac_komut"), deger("gonderilen")
        parca = []
        if calisiyor and self.secim and (self.secim["rota"] is not None or self.secim["kacis"]):
            rk = ros.son("rota_komut") if ros.taze("rota_komut", 0.5) else None
            kaynak = "Kaçış" if self.secim["kacis"] else "Rota"
            gecerli = rk and rk.kacis_durumu not in ("VERI_YOK", "BEKLIYOR")
            yon = aciklama.aci(rk.direksiyon_derece if gecerli else None)
            parca.append(f"{kaynak} isteği: {yon}")
        for yazi, v in (("hesaplanan", hesaplanan), ("kuru çıkış" if self.s.kuru else "Teensy'ye giden", giden)):
            parca.append(f"{yazi}: {'—' if v is None else v}")
        metin = "  ·  ".join(parca)
        self.direksiyon.ayarla(self._duz, hesaplanan, giden, metin[0].upper() + metin[1:])

    def _ayrim_goster(self, ros, calisiyor):
        goster = bool(calisiyor and self.secim and self.secim["ayrim"])
        self.tablo.satir_goster("Ayrım", goster)
        if not goster:
            return
        liste = adimlar.ayrim_listesi(ros)
        if liste is None:
            metin = tema.renkli("Güncel ayrım verisi bekleniyor", "soluk")
        else:
            parcalar = []
            if not liste.kamera_gecerli:
                parcalar.append(tema.renkli("Kamera verisi geçersiz", "uyari", kalin=True))
            elif liste.konumsuz_yaya:
                parcalar.append(tema.renkli("Yaya konumu belirlenemedi", "hata", kalin=True))
            for sinif, renk in (("yaya", "hata"), ("engel", "uyari"), ("belirsiz", "soluk")):
                sayi = sum(k.sinif == sinif for k in liste.nesneler)
                if sayi:
                    ek = " (hafızada)" if sinif == "yaya" and not liste.kamera_gecerli else ""
                    parcalar.append(tema.renkli(f"{sayi} {sinif}{ek}", renk, kalin=True))
            metin = "  ·  ".join(parcalar) or tema.renkli("Nesne algılanmadı", "soluk")
        self.tablo.ayarla("Ayrım", metin)

    def _tabela_goster(self, ros, calisiyor):
        if not calisiyor or not self.secim:
            self.tablo.ayarla("Tabela", tema.renkli("—", "silik"))
            return
        if not self.secim["tabela"]:
            self.tablo.ayarla("Tabela", tema.renkli("seçilmedi", "silik"))
            return
        if not ros.taze("tabela", 0.5):
            self.tablo.ayarla("Tabela", tema.renkli("veri bekleniyor…", "soluk"))
            return
        m = ros.son("tabela")
        if not m or not m.tabelalar:
            self.tablo.ayarla("Tabela", tema.renkli("görünmüyor", "soluk"))
            return
        ogeler, kalan = aciklama.tabela_ozeti(m.tabelalar)
        metin = "  ·  ".join(
            f"{tema.renkli(ad, 'birincil', kalin=True)} {tema.renkli(f'({ayrinti})', 'soluk')}"
            for ad, ayrinti in ogeler
        )
        if kalan:
            metin += "  " + tema.renkli(f"+{kalan}", "silik")
        self.tablo.ayarla("Tabela", metin)

    def kapanabilir_mi(self):
        return True, ""


MODUL = SurusModulu
