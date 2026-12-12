"""
Arka planda çalışan tek bir program (ör. 'ros2 launch ...') ve başka yerden açılmış
programları bulma / kapatma.

Her program kendi süreç grubunda açılır; çıktısı yakalanıp halka tamponda tutulur (hata
ayrıntısı ve launch'ın yazdığı satırlar için). Kapatırken önce Ctrl+C (SIGINT) gönderilir
(kayıt dosyası düzgün kapansın, araç frene alınsın); kapanmazsa SIGTERM, en son SIGKILL.
Arayüz çökerse programlar da kapanır ("setpriv --pdeathsig TERM").
"""

import collections
import os
import re
import shutil
import signal
import subprocess
import threading
import time

from python_qt_binding.QtCore import QTimer

SETPRIV = shutil.which("setpriv")
STDBUF = shutil.which("stdbuf")
RENK_KODU = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

KAPALI, BASLIYOR, CALISIYOR, DURUYOR, HATA, BITTI = (
    "kapali", "basliyor", "calisiyor", "duruyor", "hata", "bitti")


class Surec:
    def __init__(self, anahtar, ad):
        self.anahtar, self.ad = anahtar, ad
        self.proc = None
        self.durum = KAPALI
        self.komut = None
        self.cikis_kodu = None
        self.baslama = 0.0
        self.durdurma_suresi = 6.0        # SIGINT'ten sonra bu kadar beklenir
        self.durdurma_istendi = False
        self._durdurma_zamani = 0.0
        self._asama = 0
        self._kilit = threading.Lock()
        self.satirlar = collections.deque(maxlen=4000)
        self.satir_no = 0                 # şimdiye kadar gelen toplam satır

    # ---------------- çıktı ----------------
    def _satir_ekle(self, s):
        with self._kilit:
            self.satirlar.append(s)
            self.satir_no += 1

    def yeni_satirlar(self, son_no):
        """son_no'dan sonra gelen satırlar ve yeni son_no."""
        with self._kilit:
            fark = min(self.satir_no - son_no, len(self.satirlar))
            if fark <= 0:
                return [], self.satir_no
            return list(self.satirlar)[-fark:], self.satir_no

    def son_satirlar(self, n=15):
        with self._kilit:
            return [s for s in list(self.satirlar) if s.strip()][-n:]

    def _oku(self, proc):
        try:
            for satir in iter(proc.stdout.readline, b""):
                self._satir_ekle(RENK_KODU.sub("", satir.decode("utf-8", "replace").rstrip("\r\n")))
        except (OSError, ValueError):
            pass
        finally:
            try:
                proc.stdout.close()
            except OSError:
                pass

    # ---------------- başlat / durdur ----------------
    @property
    def acik(self):
        """Süreç hâlâ yaşıyor mu (çalışıyor ya da kapanıyor)?"""
        return self.proc is not None

    @property
    def pid(self):
        return self.proc.pid if self.proc else None

    def baslat(self, komut):
        if self.acik:
            return
        self.komut = list(komut)
        tam = list(komut)
        if STDBUF:   # çıktı borudan satır satır gelsin
            tam = [STDBUF, "-oL", "-eL"] + tam
        if SETPRIV:  # arayüz çökerse program da kapansın
            tam = [SETPRIV, "--pdeathsig", "TERM", "--"] + tam
        ortam = dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0", PYTHONUNBUFFERED="1")
        self._satir_ekle(f"──── {time.strftime('%H:%M:%S')}  başlatılıyor: {' '.join(komut)}")
        self.durdurma_istendi, self._asama, self.cikis_kodu = False, 0, None
        try:
            self.proc = subprocess.Popen(
                tam, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                start_new_session=True, env=ortam)
        except OSError as e:
            self.proc = None
            self.durum = HATA
            self._satir_ekle(f"Başlatılamadı: {e}")
            return
        self.durum = BASLIYOR
        self.baslama = time.monotonic()
        threading.Thread(target=self._oku, args=(self.proc,), daemon=True).start()

    def durdur(self):
        if not self.acik or self.durdurma_istendi:
            return
        self.durdurma_istendi = True
        self.durum = DURUYOR
        self._durdurma_zamani = time.monotonic()
        self._sinyal(signal.SIGINT)

    def _sinyal(self, s):
        try:
            os.killpg(self.proc.pid, s)
        except (ProcessLookupError, PermissionError, OSError):
            try:
                self.proc.send_signal(s)
            except (ProcessLookupError, OSError):
                pass

    def calisma_suresi(self):
        return time.monotonic() - self.baslama if self.acik else 0.0

    def guncelle(self):
        """Zamanlayıcıdan çağrılır. Durum değiştiyse True."""
        if self.proc is None:
            return False
        eski = self.durum
        kod = self.proc.poll()
        if kod is not None:
            self.cikis_kodu = kod
            self.proc = None
            if self.durdurma_istendi:
                self.durum = KAPALI
                self._satir_ekle(f"──── {time.strftime('%H:%M:%S')}  kapatıldı")
            elif kod == 0:
                self.durum = BITTI
                self._satir_ekle(f"──── {time.strftime('%H:%M:%S')}  kendiliğinden kapandı")
            else:
                self.durum = HATA
                self._satir_ekle(f"──── {time.strftime('%H:%M:%S')}  beklenmedik şekilde kapandı "
                                 f"(çıkış kodu {kod})")
        elif self.durum == BASLIYOR and time.monotonic() - self.baslama > 2.0:
            self.durum = CALISIYOR
        elif self.durum == DURUYOR:
            gecen = time.monotonic() - self._durdurma_zamani
            if gecen > self.durdurma_suresi and self._asama == 0:
                self._asama = 1
                self._satir_ekle("(Ctrl+C ile kapanmadı, SIGTERM gönderiliyor)")
                self._sinyal(signal.SIGTERM)
            elif gecen > self.durdurma_suresi + 3.0 and self._asama == 1:
                self._asama = 2
                self._satir_ekle("(SIGTERM ile de kapanmadı, zorla kapatılıyor)")
                self._sinyal(signal.SIGKILL)
        return self.durum != eski


# -----------------------------------------------------------------------------
# Başka bir yerden (terminal, arkadaşın arac_baslat.sh'ı) açılmış programlar
# -----------------------------------------------------------------------------
LAUNCH_PAKETLERI = ("lidar_algilama", "lidar_surus", "slam_kayit", "rota_surus")


def _ros2_alt_komut(arg, *beklenen):
    """['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'bag', 'play', ...] → ros2'den sonrası beklenen mi?"""
    for i, a in enumerate(arg[:3]):
        if os.path.basename(a) == "ros2":
            return tuple(arg[i + 1:i + 1 + len(beklenen)]) == beklenen
    return False


def _launch_mi(arg):
    return any(_ros2_alt_komut(arg, "launch", p) for p in LAUNCH_PAKETLERI)


# tür → (görünen ad, pgrep ön eleme deseni, programın kendisi mi?)
DESENLER = {
    "surucu": ("LiDAR sürücüsü", "rslidar_sdk_node",
               lambda arg: os.path.basename(arg[0]) == "rslidar_sdk_node"),
    "karar": ("Otonom karar düğümü", "mutex_node", lambda arg: os.path.basename(arg[0]) == "mutex_node"),
    "engel": ("engel_node", "engel_node", lambda arg: arg[0].endswith("/engel_node")),
    "nesne": ("nesne_node", "nesne_node", lambda arg: arg[0].endswith("/nesne_node")),
    "tabela": ("tabela_node", "tabela_node",
               lambda arg: any(os.path.basename(a) in ("tabela_node", "tabela_node.py") for a in arg[:2])),
    "oynatici": ("kayıt oynatıcı (ros2 bag play)", "bag play", lambda arg: _ros2_alt_komut(arg, "bag", "play")),
    "seri": ("Teensy seri düğümü", "serial_comm_node|eski_seri_node",
             lambda arg: any(os.path.basename(a) in ("serial_comm_node", "eski_seri_node", "eski_seri_node.py")
                             for a in arg[:2])),
    "launch": ("ros2 launch (" + " / ".join(LAUNCH_PAKETLERI) + ")", "launch", _launch_mi),
}


def _argv(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return [a.decode("utf-8", "replace") for a in f.read().split(b"\0") if a]
    except OSError:
        return []


def disaridaki(turler, haric=()):
    """Verilen türlerde, bu arayüzün açmadığı çalışan programlar: [(pid, ad), ...]"""
    haric = set(haric) | {os.getpid()}
    bulunan, gorulen = [], set()
    for tur in turler:
        ad, desen, kendisi_mi = DESENLER[tur]
        try:
            cikti = subprocess.run(["pgrep", "-f", desen], capture_output=True, text=True, timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            continue
        for satir in cikti.split():
            try:
                pid = int(satir)
            except ValueError:
                continue
            if pid in haric or pid in gorulen:
                continue
            arg = _argv(pid)
            if not arg or not kendisi_mi(arg):
                continue
            gorulen.add(pid)
            bulunan.append((pid, ad))
    return bulunan


def _yasiyor(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def pid_kapat_async(pidler, bitince, bekle=6.0):
    """Programları Ctrl+C ile kapatmayı dener, bekle sn sonra kapanmayanı zorla kapatır.
    Arayüzü dondurmaz: bitince(hepsi_kapandi: bool) zamanlayıcıdan çağrılır."""
    for pid in pidler:
        try:
            os.kill(pid, signal.SIGINT)
        except (ProcessLookupError, PermissionError):
            pass
    son = time.monotonic() + bekle
    zamanlayici = QTimer()
    durum = {"zorla": False}

    def yokla():
        yasayan = [p for p in pidler if _yasiyor(p)]
        if not yasayan:
            zamanlayici.stop()
            bitince(True)
        elif time.monotonic() > son and not durum["zorla"]:
            durum["zorla"] = True
            for p in yasayan:
                try:
                    os.kill(p, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
        elif time.monotonic() > son + 2.0:
            zamanlayici.stop()
            bitince(False)

    zamanlayici.timeout.connect(yokla)
    zamanlayici.start(100)
    return zamanlayici   # çağıran referansı tutmalı (yoksa zamanlayıcı silinir)
