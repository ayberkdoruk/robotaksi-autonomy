"""
Sistem yöneticisi: araç sistemlerinin (launch süreçlerinin) tek sahibi.

Aynı anda tek bir PROFİL çalışır:
  surus : otonom sürüş (lidar_surus.launch / rota_surus.launch)
  slam  : SLAM kaydı (slam_kayit.launch) — aynı LiDAR'ı farklı saat ayarıyla kullanır
  glim  : kayıttan harita çıkarma (masada; GPU ve bellek yoğun)
Süreçler sekmeden bağımsızdır: sekme değişince hiçbir şey kapanmaz.
"""

from python_qt_binding.QtCore import QObject, QTimer, Signal

from . import surec as surec_modulu
from .onay import onay_iste
from .surec import HATA, Surec

PROFIL_ADLARI = {"surus": "Sürüş sistemi", "slam": "SLAM kaydı", "glim": "Harita çıkarma"}

# Başlamadan önce başka yerden açılmış olup olmadığına bakılan program türleri
CAKISMALAR = {
    "surus": ["surucu", "engel", "nesne", "tabela", "karar", "oynatici", "seri", "launch"],
    "slam": ["surucu", "oynatici", "launch"],
    "glim": [],
}


class Sistem(QObject):
    degisti = Signal(str)   # durumu değişen profil

    def __init__(self, kayittan=False, parent=None):
        super().__init__(parent)
        self.kayittan = kayittan
        self.surecler = {}
        self._kapatici = None
        self._zamanlayici = QTimer(self)
        self._zamanlayici.timeout.connect(self._yokla)
        self._zamanlayici.start(200)

    def _yokla(self):
        for profil, s in list(self.surecler.items()):
            if s.guncelle():
                self.degisti.emit(profil)

    # ---------------- sorgu ----------------
    def surec(self, profil):
        return self.surecler.get(profil)

    def calisiyor(self, profil):
        s = self.surecler.get(profil)
        return bool(s and s.acik)

    def aktif(self):
        return next((p for p, s in self.surecler.items() if s.acik), None)

    def hepsi_kapali(self):
        return self.aktif() is None

    # ---------------- başlat / durdur ----------------
    def baslat(self, profil, komut, durdurma_suresi=15.0):
        """(başladı mı, neden). Başka profil açıksa başlatılmaz."""
        a = self.aktif()
        if a:
            return False, f"{PROFIL_ADLARI[a]} çalışıyor; önce onu kapat."
        s = Surec(profil, PROFIL_ADLARI[profil])
        s.durdurma_suresi = durdurma_suresi
        self.surecler[profil] = s
        s.baslat(komut)
        self.degisti.emit(profil)
        if s.durum == HATA:
            return False, (s.son_satirlar(1) or ["başlatılamadı"])[-1]
        return True, ""

    def guvenli_baslat(self, ust, profil, komut, bitince, durdurma_suresi=15.0):
        """Başka yerden açılmış çakışan programları sorar / kapatır, sonra başlatır.
        bitince(başladı: bool, neden: str) — arayüzü dondurmadan, iş bitince çağrılır."""
        a = self.aktif()
        if a:
            bitince(False, f"{PROFIL_ADLARI[a]} çalışıyor; önce onu kapat.")
            return
        turler = [t for t in CAKISMALAR[profil] if not (self.kayittan and t == "oynatici")]
        dis = surec_modulu.disaridaki(turler)
        if not dis:
            bitince(*self.baslat(profil, komut, durdurma_suresi))
            return
        if not onay_iste(
                ust, "Başka yerden açılmış programlar var",
                [(ad, f"pid {pid}") for pid, ad in dis],
                uyarilar=["Bunlar açıkken veriler karışır (iki sürücü aynı LiDAR'ı kullanamaz, "
                          "iki program aynı anda Teensy'ye yazamaz).",
                          "Devam edilirse bu programlar kapatılır."],
                onay_metni="Kapat ve devam et", tehlikeli=True):
            bitince(False, "Vazgeçildi: başka yerden açılmış programlar çalışıyor.")
            return

        def kapandi(tamam):
            self._kapatici = None
            if not tamam:
                bitince(False, "Başka yerden açılmış programlar kapatılamadı.")
            else:
                bitince(*self.baslat(profil, komut, durdurma_suresi))

        self._kapatici = surec_modulu.pid_kapat_async([pid for pid, _ in dis], kapandi)

    def durdur(self, profil):
        s = self.surecler.get(profil)
        if s:
            s.durdur()
            self.degisti.emit(profil)

    def hepsini_durdur(self):
        for profil in list(self.surecler):
            self.durdur(profil)
