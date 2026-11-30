"""
Arayüzün ROS bağlantısı: tek bir rclpy düğümü, arka plandaki bir iş parçacığında döner.

Abonelikler sadece "son değer + geldiği an + hız sayacı" saklar; Qt tarafı bunları kendi
zamanlayıcısıyla okur. Böylece saniyede yüzlerce mesaj gelse de pencere takılmaz.

Bayat veri kuralı: bir değeri gösteren her yer taze(anahtar, sure) ile bakar; süre geçtiyse
son değeri değil "veri yok" göstermelidir.

Parametre göndermek eşzamansızdır: param_gonder() hemen bir ParamIstegi döndürür, sonucu
zamanlayıcıdan yokla() ile okunur (3 sn'de cevap yoksa başarısız sayılır).
"""

import collections
import math
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

QOS = {
    "varsayilan": QoSProfile(depth=10),
    "sensor": qos_profile_sensor_data,
    "kalici": QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),   # latched
}
PARAM_ZAMAN_ASIMI = 3.0


class HizSayaci:
    def __init__(self):
        self.zamanlar = collections.deque(maxlen=400)
        self.son = 0.0
        self.toplam = 0

    def isaretle(self):
        t = time.monotonic()
        self.son = t
        self.zamanlar.append(t)
        self.toplam += 1

    def hz(self):
        t = time.monotonic()
        z = [x for x in list(self.zamanlar) if t - x < 2.0]
        if len(z) < 2 or z[-1] <= z[0]:
            return 0.0
        return (len(z) - 1) / (z[-1] - z[0])


class ParamIstegi:
    """Bir param_gonder() çağrısının sonucu. bitti False iken yokla() çağrılmalı."""

    def __init__(self, gelecek=None, hata=""):
        self._gelecek = gelecek
        self._zaman = time.monotonic()
        self.bitti = gelecek is None
        self.basarili = False
        self.mesaj = hata

    def yokla(self):
        if self.bitti:
            return True
        if not self._gelecek.done():
            if time.monotonic() - self._zaman > PARAM_ZAMAN_ASIMI:
                self.bitti, self.mesaj = True, f"{PARAM_ZAMAN_ASIMI:.0f} sn içinde cevap gelmedi"
            return self.bitti
        self.bitti = True
        try:
            sonuclar = self._gelecek.result().results
            kotu = [s.reason for s in sonuclar if not s.successful]
            self.basarili = not kotu
            self.mesaj = "; ".join(r for r in kotu if r) or ("" if self.basarili else "reddedildi")
        except Exception as e:  # noqa: BLE001  (servis hatası ekrana yazılır)
            self.mesaj = str(e)
        return True


def _parametre(ad, deger):
    if isinstance(deger, bool):
        return Parameter(ad, Parameter.Type.BOOL, deger)
    if isinstance(deger, int):
        return Parameter(ad, Parameter.Type.INTEGER, deger)
    if isinstance(deger, float):
        return Parameter(ad, Parameter.Type.DOUBLE, deger)
    return Parameter(ad, Parameter.Type.STRING, str(deger))


class RosKopru:
    def __init__(self, ad="kontrol_paneli", args=None):
        if not rclpy.ok():
            # Ctrl+C'yi rclpy değil pencere karşılasın: önce programlar düzgün kapatılsın.
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node(ad)
        self._kilit = threading.Lock()
        self._son = {}
        self._sayac = {}
        self._abonelikler = {}
        self._param = {}
        self._yayincilar = {}
        self._calisiyor = True
        self._yurutucu = SingleThreadedExecutor()
        self._yurutucu.add_node(self.node)
        self._is = threading.Thread(target=self._dongu, name="ros", daemon=True)
        self._is.start()

    def _dongu(self):
        while self._calisiyor and rclpy.ok():
            try:
                self._yurutucu.spin_once(timeout_sec=0.05)
            except Exception as e:  # noqa: BLE001  (kapanırken gelen hatalar)
                if self._calisiyor and rclpy.ok():
                    print(f"[kontrol_paneli] ROS döngüsünde hata: {e}", flush=True)
                    time.sleep(0.1)

    def kapat(self):
        self._calisiyor = False
        self._is.join(timeout=1.0)
        try:
            self._yurutucu.remove_node(self.node)
            self.node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        rclpy.try_shutdown()

    # ---------------- abonelikler ----------------
    def abone(self, anahtar, tip, topic, qos="varsayilan", raw=False):
        """Aynı anahtarla ikinci çağrı bir şey yapmaz. raw=True: mesaj çözülmez (sadece sayılır)."""
        if anahtar in self._abonelikler:
            return
        sayac = HizSayaci()
        self._sayac[anahtar] = sayac

        def geldi(m):
            with self._kilit:
                self._son[anahtar] = m
            sayac.isaretle()

        self._abonelikler[anahtar] = self.node.create_subscription(tip, topic, geldi, QOS[qos], raw=raw)

    def son(self, anahtar):
        with self._kilit:
            return self._son.get(anahtar)

    def yas(self, anahtar):
        """Son mesajdan bu yana geçen süre (sn). Hiç gelmediyse sonsuz."""
        s = self._sayac.get(anahtar)
        return time.monotonic() - s.son if s and s.son else math.inf

    def taze(self, anahtar, sure):
        return self.yas(anahtar) < sure

    def hz(self, anahtar):
        s = self._sayac.get(anahtar)
        return s.hz() if s else 0.0

    def sayac(self, anahtar):
        s = self._sayac.get(anahtar)
        return s.toplam if s else 0

    def unut(self, anahtar):
        """Saklanan son değeri siler (ör. sistem yeniden başlatılırken eski açılışın değeri kalmasın)."""
        with self._kilit:
            self._son.pop(anahtar, None)
        s = self._sayac.get(anahtar)
        if s:
            s.son, s.toplam = 0.0, 0
            s.zamanlar.clear()

    # ---------------- yayın ----------------
    def yayinci(self, topic, tip, qos="varsayilan"):
        if topic not in self._yayincilar:
            self._yayincilar[topic] = self.node.create_publisher(tip, topic, QOS[qos])
        return self._yayincilar[topic]

    # ---------------- parametre ----------------
    def param_gonder(self, dugum, degerler):
        """degerler: {ad: değer}. Tip Python değerinden çıkarılır (float → DOUBLE)."""
        if dugum not in self._param:
            self._param[dugum] = AsyncParameterClient(self.node, dugum)
        istemci = self._param[dugum]
        if not istemci.services_are_ready():
            return ParamIstegi(hata=f"{dugum} düğümüne ulaşılamadı (açık değil mi?)")
        return ParamIstegi(istemci.set_parameters([_parametre(a, d) for a, d in degerler.items()]))

    # ---------------- graf ----------------
    def dugum_var(self, ad):
        try:
            return any(n == ad for n, _ in self.node.get_node_names_and_namespaces())
        except Exception:  # noqa: BLE001
            return False
