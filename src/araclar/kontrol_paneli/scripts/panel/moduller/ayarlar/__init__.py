"""
Araç Ayarları: düz LiDAR koridoru, kalkış beklemesi ve ZED tabelaları.

  Kaydet                 → arac_olculeri.yaml (bir sonraki sistem başlatmada geçerli)
  Çalışan sisteme uygula → dosyadaki değerler çalışan engel_node / nesne_node / mutex_node'a
                           canlı gönderilir (sadece sürüş sistemi açık ve araç FRENDEYKEN)
İkisi de önce eski → yeni değerleri ve etkisini gösterip onay ister.
"""

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import QDoubleSpinBox, QGridLayout, QHBoxLayout, QScrollArea, QVBoxLayout, QWidget
from robotaksi_baslat import olculer as olcu_hesabi
from std_msgs.msg import String

from ...cekirdek.modul import Modul
from ...cekirdek.onay import onay_iste
from ...gorunum import tema
from ...gorunum.bilesenler import Kart, ayrac, dugme, etiket
from ...gorunum.on_tuvali import Alan, OnTuvali
from . import dosya
from .tanimlar import AYARLAR, KORIDOR, SURUS_AYARLARI, TABELA_AYARLARI, alt_sinir

CANLI_HEDEFLER = ("engel_node", "nesne_node", "mutex_node")


class AyarlarModulu(Modul):
    kimlik = "ayarlar"
    baslik = "Araç Ayarları"

    def __init__(self, s):
        super().__init__(s)
        s.ros.abone("surus_durum", String, "/mutex_node/durum")
        self.dosya = dosya.yol()
        self.o = {}               # dosyadaki ölçüler (ham)
        self.kayitli = {}         # dosyadaki değerler
        self.calisan = None       # çalışan sistemin açılıştaki / son uygulanan değerleri
        self.istekler = []        # bekleyen canlı uygulama: [(düğüm, ParamIstegi)]
        self.mesaj = ""
        self._ekran = None
        s.sistem.degisti.connect(self._sistem_degisti)

    # ---------------- ekran ----------------
    def _alanlar(self, ayarlar):
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(4)
        for i, a in enumerate(ayarlar):
            s = 4 * i
            g.addWidget(etiket(a.ad, "ad"), s, 0)
            kutu = QDoubleSpinBox()
            kutu.setProperty("rol", "ayar")
            kutu.setDecimals(a.ondalik)
            kutu.setSingleStep(a.adim)
            kutu.setRange(a.alt, a.ust)
            kutu.setKeyboardTracking(False)
            kutu.setSuffix(f" {a.birim}")
            kutu.setFixedWidth(130)
            kutu.setAlignment(Qt.AlignRight)
            kutu.setButtonSymbols(QDoubleSpinBox.NoButtons)   # ok tuşları / tekerlek ile de değişir
            kutu.valueChanged.connect(lambda _v: self._degisti())
            self.kutular[a.anahtar] = kutu
            g.addWidget(kutu, s, 1, 2, 1, Qt.AlignTop)
            g.addWidget(etiket(a.aciklama, "soluk", kaydir=True), s + 1, 0)
            self.simdiki[a.anahtar] = etiket(rol="silik")
            g.addWidget(self.simdiki[a.anahtar], s + 2, 0)
            if a is not ayarlar[-1]:
                g.addWidget(ayrac(), s + 3, 0, 1, 2)
                g.setRowMinimumHeight(s + 3, 8)
        g.setColumnStretch(0, 1)
        return g

    def ekran(self):
        if self._ekran:
            return self._ekran
        w = QWidget()
        dis = QVBoxLayout(w)
        dis.setContentsMargins(16, 14, 16, 14)
        dis.setSpacing(12)
        self.kutular, self.simdiki = {}, {}
        govde = QWidget()
        sutunlar = QHBoxLayout(govde)
        sutunlar.setContentsMargins(0, 0, 0, 0)
        sutunlar.setSpacing(12)
        k = Kart("LiDAR ve kalkış")
        k.icerik.addLayout(self._alanlar(SURUS_AYARLARI), 1)
        k.icerik.addWidget(ayrac())
        k.icerik.addWidget(etiket("Engelden kaçış", "ad"))
        k.icerik.addWidget(etiket(
            "Düz koridorun DUR ve DİKKAT eşikleri normal sürüşte ve engeli izlerken geçerlidir. "
            "Araç engelin yanından geçerken ve rotaya dönerken bu eşikleri kullanmaz. "
            "Acil kalkan ve yaya denetimi çalışmaya devam eder.", "soluk", kaydir=True))
        sutunlar.addWidget(k, 4)

        sag = QVBoxLayout()
        onizleme = Kart("Düz LiDAR koridoru")
        self.on = OnTuvali()
        onizleme.icerik.addWidget(self.on, 1)
        self.hesap = etiket(rol="silik", kaydir=True)
        onizleme.icerik.addWidget(self.hesap)
        sag.addWidget(onizleme, 1)
        tabela = Kart("ZED tabelaları")
        tabela.icerik.addLayout(self._alanlar(TABELA_AYARLARI))
        sag.addWidget(tabela)
        sutunlar.addLayout(sag, 5)
        kaydirma = QScrollArea()
        kaydirma.setWidgetResizable(True)
        kaydirma.setWidget(govde)
        dis.addWidget(kaydirma, 1)

        self.hata = etiket(rol="hata_kutu", kaydir=True)
        self.hata.hide()
        dis.addWidget(self.hata)

        alt = QHBoxLayout()
        e = etiket("robotaksi_baslat/config/arac_olculeri.yaml", "silik")
        e.setToolTip(self.dosya)
        alt.addWidget(e)
        self.durum = etiket(zengin=True, kaydir=True)
        alt.addWidget(self.durum, 1)
        self.b_geri = dugme("Değişiklikleri geri al", tiklaninca=self._geri_al)
        self.b_kaydet = dugme("Kaydet", "birincil", tiklaninca=self._kaydet)
        self.b_uygula = dugme("Çalışan sisteme uygula", tiklaninca=self._uygula)
        alt.addWidget(self.b_geri)
        alt.addWidget(self.b_kaydet)
        alt.addWidget(self.b_uygula)
        dis.addLayout(alt)
        self._ekran = w
        self._dosyadan_yukle()
        return w

    def girildi(self):
        if not self._bekleyen_degisiklik():
            self._dosyadan_yukle()

    def _dosyadan_yukle(self):
        try:
            self.o = dosya.olculer(self.dosya)
        except Exception as e:  # noqa: BLE001
            self.mesaj = tema.renkli(f"Dosya okunamadı: {e}", "hata")
            return
        self.kayitli = dosya.degerler(self.o)
        for a in AYARLAR:
            self.simdiki[a.anahtar].setText(f"Kayıtlı değer {self.kayitli[a.anahtar]:.{a.ondalik}f} {a.birim}")
            k = self.kutular[a.anahtar]
            k.blockSignals(True)
            k.setValue(self.kayitli[a.anahtar])
            k.blockSignals(False)
        self._degisti()

    # ---------------- değerler ----------------
    def _yeni(self):
        return {a.anahtar: round(self.kutular[a.anahtar].value(), a.ondalik) for a in AYARLAR}

    def _farklar(self):
        yeni = self._yeni()
        return [(a, self.kayitli.get(a.anahtar), yeni[a.anahtar]) for a in AYARLAR
                if abs(yeni[a.anahtar] - self.kayitli.get(a.anahtar, -1e9)) > 1e-9]

    def _bekleyen_degisiklik(self):
        return bool(self.kutular) and bool(self._farklar()) if self._ekran else False

    def _degisti(self):
        yeni = self._yeni()
        hatalar = dosya.dogrula(self.o, yeni)
        self.hata.setText("\n".join(hatalar))
        self.hata.setVisible(bool(hatalar))
        on = self.o.get("lidar_on_tampon", 0.0)
        dur = on + yeni["durma_boslugu"]
        dikkat = max(on + yeni["dikkat_boslugu"], dur + 0.5)
        self.hesap.setText(f"LiDAR’dan ön tampona {on:.2f} m, DUR eşiğine {dur:.2f} m, "
                           f"DİKKAT eşiğine {dikkat:.2f} m. Koridor boyu {max(8.0, dikkat + 1.0):.1f} m.")
        if "lidar_on_tampon" in self.o:
            self.on.alan_ayarla(Alan(on, self.o.get("lidar_sol_kenar", 0.0), self.o.get("lidar_sag_kenar", 0.0),
                                     yeni["durma_boslugu"], yeni["dikkat_boslugu"], yeni[KORIDOR],
                                     self.o.get("lidar_yukseklik", 0.0)))
        for a in AYARLAR:
            self.kutular[a.anahtar].setToolTip(f"{alt_sinir(a, self.o, yeni):g} – {a.ust:g} {a.birim}. {a.etki}")
        self._dugmeler()

    def _surus_frende(self):
        m = self.s.ros.son("surus_durum")
        return (self.s.sistem.calisiyor("surus") and self.s.ros.taze("surus_durum", 0.5)
                and m is not None and m.data.startswith("BEKLIYOR"))

    def _dugmeler(self):
        if not self._ekran:
            return
        fark = bool(self._farklar())
        gecerli = not dosya.dogrula(self.o, self._yeni())
        bekliyor = bool(self.istekler)
        self.b_geri.setEnabled(fark and not bekliyor)
        self.b_kaydet.setEnabled(fark and gecerli and not bekliyor)
        calisan_farkli = self.calisan is not None and self.calisan != self.kayitli
        uygula = self._surus_frende() and not fark and not bekliyor and calisan_farkli
        self.b_uygula.setEnabled(uygula)
        if fark:
            ipucu = "Önce kaydet: uygulanan, dosyada kayıtlı değerlerdir."
        elif not self.s.sistem.calisiyor("surus"):
            ipucu = "Sürüş sistemi çalışmıyor: kaydedilen değerler bir sonraki başlatmada geçerli."
        elif not self._surus_frende():
            ipucu = "Sadece araç frendeyken (sürüş başlatılmamışken) uygulanabilir."
        elif not calisan_farkli:
            ipucu = "Çalışan sistem zaten bu değerlerle çalışıyor."
        else:
            ipucu = ""
        self.b_uygula.setToolTip(ipucu)

    def _geri_al(self):
        self._dosyadan_yukle()
        self.mesaj = ""

    # ---------------- kaydet ----------------
    def _kaydet(self):
        farklar = self._farklar()
        if not farklar or dosya.dogrula(self.o, self._yeni()):
            return
        satirlar = [(a.ad, f"{eski:.{a.ondalik}f} → <b>{yeni:.{a.ondalik}f}</b> {a.birim}<br>"
                           f"<span style='color:{tema.RENK['soluk']}'>{a.etki}</span>") for a, eski, yeni in farklar]
        uyari = ["Sürüş sistemi çalışıyor: kaydedilen değerler çalışan sisteme kendiliğinden geçmez. "
                 "Araç frendeyken 'Çalışan sisteme uygula' ile gönderebilir ya da sistemi yeniden başlatabilirsin."] \
            if self.s.sistem.calisiyor("surus") else ["Değerler bir sonraki sistem başlatmada geçerli olur."]
        if not onay_iste(self.s.pencere, "Ayarları kaydet", satirlar, uyarilar=uyari, onay_metni="Kaydet"):
            return
        try:
            dosya.yaz(self.dosya, dosya.dosya_alanlari(self.o, {a.anahtar: y for a, _, y in farklar}))
        except Exception as e:  # noqa: BLE001
            self.mesaj = tema.renkli(f"Kaydedilemedi: {e}", "hata")
            return
        self._dosyadan_yukle()
        self.mesaj = tema.renkli("✓ Kaydedildi.", "basari")

    # ---------------- canlı uygula ----------------
    def _sistem_degisti(self, profil):
        if profil != "surus":
            return
        if self.s.sistem.calisiyor("surus"):
            if self.calisan is None:          # launch açılışta dosyayı okudu
                self.calisan = dict(self.kayitli) if self.kayitli else None
        else:
            self.calisan = None

    def _uygula(self):
        if not self._surus_frende() or self._farklar():
            return
        try:
            o = olcu_hesabi.olculeri_oku(self.dosya)
        except Exception as e:  # noqa: BLE001
            self.mesaj = tema.renkli(f"Dosya okunamadı: {e}", "hata")
            return
        engel, nesne = olcu_hesabi.olculerden_parametreler(o)
        gonderilecek = {
            "engel_node": {k: float(engel[k]) for k in olcu_hesabi.CANLI_ENGEL},
            "nesne_node": {k: float(nesne[k]) for k in olcu_hesabi.CANLI_NESNE},
            "mutex_node": {k: float(v) for k, v in olcu_hesabi.surus_parametreleri(o).items()},
        }
        satirlar = [(a.ad, f"{self.calisan[a.anahtar]:.{a.ondalik}f} → <b>{self.kayitli[a.anahtar]:.{a.ondalik}f}</b> "
                           f"{a.birim}") for a in AYARLAR if self.calisan and
                    abs(self.calisan[a.anahtar] - self.kayitli[a.anahtar]) > 1e-9]
        satirlar.append(("Gönderilecek", ", ".join(f"{d}: {len(p)} parametre" for d, p in gonderilecek.items())))
        if not onay_iste(self.s.pencere, "Çalışan sisteme uygula", satirlar,
                         uyarilar=["Değerler çalışan algılama ve sürüş düğümlerine hemen geçer. "
                                   "Araç frende; bir sonraki 'Sürüşü başlat'tan itibaren yeni değerlerle sürer."],
                         onay_metni="Uygula"):
            return
        self.istekler = [(d, self.s.ros.param_gonder(d, p)) for d, p in gonderilecek.items()]
        self.mesaj = tema.renkli("gönderiliyor…", "soluk")

    def yenile(self):
        self.s.calisan_ayar = self.calisan
        if not self._ekran:
            return
        if self.istekler and all(i.yokla() for _, i in self.istekler):
            kotu = [f"{d}: {i.mesaj}" for d, i in self.istekler if not i.basarili]
            if kotu:
                self.mesaj = tema.renkli("Uygulanamadı → " + " · ".join(kotu), "hata")
            else:
                self.calisan = dict(self.kayitli)
                self.mesaj = tema.renkli("✓ Çalışan sisteme uygulandı.", "basari")
            self.istekler = []
        self._dugmeler()
        durum = self.mesaj
        if self.s.sistem.calisiyor("surus") and self.calisan is not None and self.calisan != self.kayitli \
                and not self._farklar():
            durum = (durum + "<br>" if durum else "") + tema.renkli(
                "Çalışan sistem hâlâ eski değerlerle çalışıyor.", "uyari")
        self.durum.setText(durum)

    def kapanabilir_mi(self):
        if self._bekleyen_degisiklik():
            return False, "Araç Ayarları'nda kaydedilmemiş değişiklikler var; çıkarsan kaybolur."
        return True, ""


MODUL = AyarlarModulu
