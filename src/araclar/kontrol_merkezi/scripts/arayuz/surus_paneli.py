"""
Otonom sürüş paneli: Başlat ve Rota bölümlerinin ortak parçası.

Seçenekler (ZED / kuru / RViz), düz direksiyon, "Sistemi başlat", aşamalar, "Sürüşü başlat" /
"Frene al" (surus_aktif) ve karar. Programı panel değil, sahibi olan sayfa başlatır
(gereken_surecler): panel sadece baslat_istendi / durdur_istendi geri çağrılarını çağırır ve
programın çıktısını okuyup ekrana yazar.
"""

import html
import os
import re
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QMessageBox, QVBoxLayout, QWidget
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

from . import tema
from .bilesenler import TamKutu, dugme, etiket, kart
from .surecler import DURUYOR

# lidar_surus kararları ve renkleri
KARAR = re.compile(r"\]:\s*((BEKLIYOR|VERI_YOK|ROTA_DUR|ZED_DUR|DUR|KALKIS_BEKLE|DIKKAT|GIDIYOR)\b.*?)"
                   r"(\s+\[gaz=\d+ fren=\d+\])?\s*$")
KARAR_RENGI = {"GIDIYOR": "guvenli", "DIKKAT": "dikkat", "DUR": "dur", "ZED_DUR": "dur", "ROTA_DUR": "dur",
               "VERI_YOK": "uyari", "BEKLIYOR": "bilgi", "KALKIS_BEKLE": "bilgi"}
DUZ_SATIRI = re.compile(r"^(\s*duz_direksiyon:\s*)(\d+)([^\n]*)$", re.M)


def renkli(metin, renk):
    return f"<span style='color:{tema.hex_(renk)}'>{html.escape(metin)}</span>"


def paket_var(paket):
    try:
        get_package_share_directory(paket)
        return True
    except PackageNotFoundError:
        return False


def teensy_acisi(d):
    """eski_seri_node / serial_comm_node ile aynı: 5'lik blok (80..84 -> 82), 25..165."""
    return 25 if d <= 25 else 165 if d >= 165 else d // 5 * 5 + 2


def _surus_ayar_dosyasi():
    """lidar_surus_params.yaml'ın gerçek yolu (kurulumdaki symlink'in kaynağı)."""
    try:
        return os.path.realpath(os.path.join(get_package_share_directory("lidar_surus"), "config",
                                             "lidar_surus_params.yaml"))
    except PackageNotFoundError:
        return None


def duz_oku():
    yol = _surus_ayar_dosyasi()
    try:
        with open(yol, encoding="utf-8") as f:
            m = DUZ_SATIRI.search(f.read())
        return int(m.group(2)) if m else None
    except (OSError, TypeError):
        return None


def duz_yaz(deger):
    """Sürüş ayar dosyasındaki duz_direksiyon satırını yazar; terminalden açılan sürüş de bunu kullanır."""
    yol = _surus_ayar_dosyasi()
    try:
        with open(yol, encoding="utf-8") as f:
            metin = f.read()
        yeni, n = DUZ_SATIRI.subn(
            lambda m: f"{m.group(1)}{deger}        # Kontrol Merkezi'nden ayarlandı "
                      f"(Teensy'ye {teensy_acisi(deger)} gider)", metin, count=1)
        if n != 1:
            return False
        gecici = yol + ".tmp"
        with open(gecici, "w", encoding="utf-8") as f:
            f.write(yeni)
        os.replace(gecici, yol)
        return True
    except (OSError, TypeError):
        return False


class SurusPaneli(QWidget):
    """
    anahtar         : programın süreç anahtarı ("surus", "rota")
    baslat_istendi  : fn(secim) -> sayfa programı başlatır; secim = (zed, kuru, rviz)
    durdur_istendi  : fn() -> sayfa programı kapatır
    engel           : fn() -> (bool, ipucu)  başlatılamaz mı (ör. başka program çalışıyor)
    ek_asama        : (metin, fn() -> bool)  1. aşamadan sonra eklenen aşama (ör. konum bulundu)
    ek_bilgi        : fn() -> [html, ...]    karar altında gösterilecek ek satırlar
    """

    def __init__(self, app, anahtar, baslik, aciklama, baslat_istendi, durdur_istendi,
                 engel=None, ek_asama=None, ek_bilgi=None, kompakt=False):
        super().__init__()
        self.app = app
        self.anahtar = anahtar
        self.baslat_istendi = baslat_istendi
        self.durdur_istendi = durdur_istendi
        self.engel = engel or (lambda: (False, ""))
        self.ek_asama = ek_asama
        self.ek_bilgi = ek_bilgi or (lambda: [])
        self.secim = (False, False, True)
        self._son_no = 0
        self._param = None       # bekleyen surus_aktif isteği: (gelecek, değer, zaman)
        self.param_istemci = AsyncParameterClient(app.ros.node, "lidar_surus")
        self.sifirla(0)

        k = kart()
        d = QVBoxLayout(k)
        d.setContentsMargins(16, 14, 16, 14)
        d.setSpacing(8 if kompakt else 10)
        d.addWidget(etiket(baslik, "altbaslik" if kompakt else "baslik"))
        if aciklama:
            d.addWidget(etiket(aciklama, "soluk", kaydir=True))

        secenek = QHBoxLayout()
        self.c_zed = QCheckBox("ZED kamera ile")
        self.c_zed.setToolTip("ZED takılı ve çalışıyorsa yaya için ZED de kullanılır. "
                              "ZED yokken işaretlersen araç VERI_YOK der ve hiç kalkmaz.")
        self.c_kuru = QCheckBox("Kuru deneme (Teensy'ye yazma)")
        self.c_kuru.setToolTip("Masada denemek için: Teensy'ye hiçbir şey gönderilmez")
        self.c_rviz = QCheckBox("RViz")
        self.c_rviz.setChecked(not kompakt)
        for c in (self.c_zed, self.c_kuru, self.c_rviz):
            secenek.addWidget(c)
        secenek.addStretch()
        d.addLayout(secenek)

        # Düz direksiyon: lidar_surus_params.yaml'a yazılır, sistem açıksa anında gönderilir
        direksiyon = QHBoxLayout()
        direksiyon.addWidget(etiket("Düz direksiyon"))
        self.duz = TamKutu()
        self.duz.setRange(25, 165)
        self.duz.setKeyboardTracking(False)   # yazarken her rakamda değil, Enter / ok tuşunda
        self.duz.setToolTip("Araç düz giderken direksiyon (25 sol .. 165 sağ). Araç sağa çekiyorsa "
                            "küçült, sola çekiyorsa büyüt (5'er adım). Çalışırken de değiştirilebilir.")
        self.duz.setValue(duz_oku() or 84)
        self.duz.valueChanged.connect(self._duz_degisti)
        direksiyon.addWidget(self.duz)
        self.duz_bilgi = etiket("", "soluk")
        self.duz_bilgi.setTextFormat(Qt.RichText)
        direksiyon.addWidget(self.duz_bilgi, 1)
        d.addLayout(direksiyon)
        self._duz_bilgi()

        self.b_baslat = dugme("Sistemi başlat", "oynat", tur="birincil", tiklaninca=self._baslat_tikla)
        self.b_baslat.setMinimumHeight(42)
        d.addWidget(self.b_baslat)

        d.addWidget(etiket("Aşamalar", "altbaslik"))
        metinler = ["Sistem açılıyor (LiDAR, algılama, Teensy)"]
        if ek_asama:
            metinler.append(ek_asama[0])
        metinler += ["Hazır: araç frende bekliyor", "Kumandada SWA'yı OTONOM'a al", "Sürüşü başlat (gaz izni)"]
        self.asamalar = []
        for metin in metinler:
            e = QLabel()
            e.setTextFormat(Qt.RichText)
            e.setProperty("_metin", metin)
            d.addWidget(e)
            self.asamalar.append(e)

        dugmeler = QHBoxLayout()
        self.b_gaz = dugme("Sürüşü başlat", "ileri", tur="birincil", tiklaninca=lambda: self._surus_aktif(True),
                           ipucu="surus_aktif = true (gaz izni)")
        self.b_gaz.setMinimumHeight(40)
        self.b_fren = dugme("Frene al", "duraklat", tur="kayit", tiklaninca=lambda: self._surus_aktif(False),
                            ipucu="surus_aktif = false (acil durumda: kumandada SWA → MANUEL)")
        self.b_fren.setMinimumHeight(40)
        dugmeler.addWidget(self.b_gaz, 1)
        dugmeler.addWidget(self.b_fren, 1)
        d.addLayout(dugmeler)

        d.addWidget(etiket("Karar", "altbaslik"))
        self.l_karar = QLabel()
        self.l_karar.setTextFormat(Qt.RichText)
        self.l_karar.setWordWrap(True)
        if kompakt:
            self.l_karar.setStyleSheet("font-size: 14pt; font-weight: 800;")
        else:
            self.l_karar.setProperty("rol", "buyuk_deger")
        d.addWidget(self.l_karar)
        self.l_bilgi = etiket("", "soluk", kaydir=True)
        self.l_bilgi.setTextFormat(Qt.RichText)
        d.addWidget(self.l_bilgi)
        d.addStretch()
        d.addWidget(etiket("Acil durumda: kumandada SWA → MANUEL. Yeniden sürmek için: "
                           "SWA → MANUEL → OTONOM, sonra 'Sürüşü başlat'.", "silik", kaydir=True))
        duzen = QVBoxLayout(self)
        duzen.setContentsMargins(0, 0, 0, 0)
        duzen.addWidget(k)

    # ---------------- durum ----------------
    def sifirla(self, son_no):
        """Program yeniden başlatılırken: çıktının bu satırından sonrası okunur."""
        self._son_no = son_no
        self.teensy_ok = False
        self.otonom_goruldu = False
        self.surus_aktif = False
        self.karar = None
        self.karar_tur = None
        self.param_mesaj = ""
        self.teensy_hata = ""

    def _surec(self):
        return self.app.yonetici.surecler.get(self.anahtar)

    @property
    def calisiyor(self):
        s = self._surec()
        return bool(s and s.acik)

    def secenekler(self):
        return (self.c_zed.isChecked(), self.c_kuru.isChecked(), self.c_rviz.isChecked())

    def _baslat_tikla(self):
        if self.calisiyor:
            if self.surus_aktif and QMessageBox.question(
                    self, "Sistemi kapat", "Sürüş aktif. Sistem kapatılırken araç frene alınır.\n\n"
                                           "Kapatılsın mı?") != QMessageBox.Yes:
                return
            self.durdur_istendi()
            return
        self.secim = self.secenekler()
        self.baslat_istendi(self.secim)

    def surec_bitti(self):
        self.surus_aktif = False

    # ---------------- surus_aktif / düz direksiyon ----------------
    def _surus_aktif(self, deger):
        # 'ros2 param set' yerine arayüzün kendi ROS bağlantısı: ros2 daemon bayatsa
        # 'Node not found' diyordu, --no-daemon ise ~5 sn sürüyordu (fren için çok yavaş).
        if self._param is not None:
            return
        if deger and not self.otonom_goruldu and not self.secim[1]:
            if QMessageBox.question(
                    self, "Sürüşü başlat",
                    "Teensy OTONOM'a geçtiğini henüz bildirmedi.\n\nKumandada SWA OTONOM'da mı ve "
                    "aracın önü boş mu? Araç ileri gidecek.") != QMessageBox.Yes:
                return
        if not self.param_istemci.services_are_ready():
            self.param_mesaj = renkli("lidar_surus düğümüne ulaşılamadı (henüz açılmadı mı?). "
                                      "Acil durumda: kumandada SWA → MANUEL.", "hata")
            return
        gelecek = self.param_istemci.set_parameters([Parameter("surus_aktif", Parameter.Type.BOOL, deger)])
        self._param = (gelecek, deger, time.monotonic())
        self.param_mesaj = renkli("gönderiliyor…", "soluk")

    def _param_yokla(self):
        if self._param is None:
            return
        gelecek, deger, zaman = self._param
        if not gelecek.done():
            if time.monotonic() - zaman > 3.0:
                self._param = None
                self.param_mesaj = renkli("Cevap gelmedi (3 sn). Acil durumda: kumandada SWA → MANUEL.", "hata")
            return
        self._param = None
        try:
            sonuclar = gelecek.result().results
            basarili, sebep = sonuclar[0].successful, sonuclar[0].reason
        except Exception as e:   # noqa: BLE001  (servis hatası: ekrana yaz, çökme)
            basarili, sebep = False, str(e)
        if basarili:
            self.surus_aktif = deger
            if deger:
                self.param_mesaj = renkli("Gaz izni verildi: yol boşsa araç 2 sn sonra kalkar.", "basari")
            else:
                self.param_mesaj = renkli("Frene alındı.", "basari")
                self.otonom_goruldu = False   # yeniden sürmek için SWA MANUEL → OTONOM
        else:
            self.param_mesaj = renkli(f"Gönderilemedi: {sebep[:160]}", "hata")

    def _duz_bilgi(self, ek=""):
        v = self.duz.value()
        self.duz_bilgi.setText(f"→ Teensy'ye giden: <b>{teensy_acisi(v)}</b>" + (f"&nbsp;&nbsp;{ek}" if ek else ""))

    def _duz_degisti(self, deger):
        parcalar = [renkli("kaydedildi ✓", "basari") if duz_yaz(deger)
                    else renkli("ayar dosyasına yazılamadı", "hata")]
        if self.calisiyor:
            if self.param_istemci.services_are_ready():
                self.param_istemci.set_parameters([Parameter("duz_direksiyon", Parameter.Type.INTEGER, int(deger))])
                parcalar.append(renkli("çalışan sisteme gönderildi", "basari"))
            else:
                parcalar.append(renkli("sistem açılınca geçerli", "soluk"))
        self._duz_bilgi(" · ".join(parcalar))

    # ---------------- çıktı okuma ----------------
    def _oku(self):
        s = self._surec()
        if s is None:
            return
        satirlar, self._son_no = s.yeni_satirlar(self._son_no)
        for satir in satirlar:
            if "Teensy baglandi" in satir or "KURU CALISMA" in satir:
                self.teensy_ok, self.teensy_hata = True, ""
            elif "Teensy" in satir and ("bulunamadi" in satir or "acilamadi" in satir or "BULUNAMADI" in satir):
                self.teensy_hata = satir.split("]: ", 1)[-1][:160]
            if "OTONOM'a gecti" in satir or "yedek yol" in satir:
                self.otonom_goruldu = True
            m = KARAR.search(satir)
            if m:
                self.karar, self.karar_tur = m.group(1).strip(), m.group(2)

    # ---------------- ekran (10 Hz, sayfa çağırır) ----------------
    def yenile(self):
        self._oku()
        self._param_yokla()
        s = self._surec()
        calisiyor = bool(s and s.acik)
        duruyor = bool(s and s.durum == DURUYOR)
        engelli, ipucu = self.engel()

        if duruyor:
            self.b_baslat.setText("Kapanıyor… (araç frene alınıyor)")
            self.b_baslat.setEnabled(False)
        elif calisiyor:
            self.b_baslat.setText("Sistemi kapat")
            self.b_baslat.setEnabled(True)
            self.b_baslat.setToolTip("")
        else:
            self.b_baslat.setText("Sistemi başlat")
            self.b_baslat.setEnabled(not engelli)
            self.b_baslat.setToolTip(ipucu if engelli else "")
        for c in (self.c_zed, self.c_kuru, self.c_rviz):
            c.setEnabled(not calisiyor)

        lidar_ok = self.app.ros.lidar_sayac.yas() < 1.5
        kuru = self.secim[1] if calisiyor else self.c_kuru.isChecked()
        bitti = [calisiyor and self.teensy_ok and lidar_ok]
        if self.ek_asama:
            bitti.append(calisiyor and self.ek_asama[1]())
        bitti += [calisiyor and self.karar is not None,
                  calisiyor and (self.otonom_goruldu or kuru),
                  calisiyor and self.surus_aktif]
        sira = next((i for i, b in enumerate(bitti) if not b), len(bitti))
        swa = len(bitti) - 2
        for i, e in enumerate(self.asamalar):
            metin = e.property("_metin")
            if i == swa and kuru:
                metin += " (kuru denemede gerekmez)"
            if not calisiyor:
                e.setText(renkli(f"○  {i + 1}. {metin}", "silik"))
            elif bitti[i]:
                e.setText(renkli(f"✓  {i + 1}. {metin}", "basari"))
            elif i == sira:
                e.setText(f"<b>{renkli(f'▶  {i + 1}. {metin}', 'bilgi')}</b>")
            else:
                e.setText(renkli(f"○  {i + 1}. {metin}", "soluk"))

        bekleyen = self._param is not None
        self.b_gaz.setEnabled(calisiyor and not duruyor and self.karar is not None and not bekleyen)
        self.b_fren.setEnabled(calisiyor and not duruyor and not bekleyen)

        if calisiyor and self.karar:
            self.l_karar.setText(renkli(self.karar, KARAR_RENGI.get(self.karar_tur, "yazi")))
        elif calisiyor:
            self.l_karar.setText(renkli("açılıyor…", "silik"))
        else:
            self.l_karar.setText(renkli("kapalı", "silik"))

        bilgi = []
        if calisiyor and self.teensy_hata:
            bilgi.append(renkli("Teensy: " + self.teensy_hata, "hata"))
        elif calisiyor and not self.teensy_ok and s.calisma_suresi() > 8:
            bilgi.append(renkli("Teensy bağlantısı bekleniyor (USB takılı mı? arkadaşın sistemi kapalı mı?)",
                                "uyari"))
        if calisiyor and not lidar_ok and s.calisma_suresi() > 8:
            bilgi.append(renkli("LiDAR verisi gelmiyor: güç ve Ethernet kablosu", "uyari"))
        if calisiyor:
            bilgi += self.ek_bilgi()
        if self.param_mesaj:
            bilgi.append(self.param_mesaj)
        self.l_bilgi.setText("<br>".join(bilgi))
