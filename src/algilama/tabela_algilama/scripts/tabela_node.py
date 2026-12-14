#!/usr/bin/env python3
"""ZED kameradan trafik tabelası algılama düğümü (YOLO best.pt).

Girdi : /zed/zed_node/rgb/color/rect/image        sensor_msgs/Image
        /zed/zed_node/depth/depth_registered      sensor_msgs/Image (32FC1 / 16UC1, isteğe bağlı)
        /zed/zed_node/rgb/color/rect/camera_info  sensor_msgs/CameraInfo (yatay açı için)
Çıktı : /tabela/liste   robotaksi_msgs/TabelaDizisi  işlenen her karede (boş da olsa) yayınlanır
        /tabela/gorsel  sensor_msgs/Image (bgr8)     kutulu görüntü, yalnız abone varsa

Araca komut VERMEZ; yalnız algılar ve yayınlar.
Sistem Python'unda ultralytics yoksa sanal ortamı (TABELA_PYTHON ya da bilinen .venv) kendisi seçer.
"""

import importlib.util
import math
import os
import signal
import sys
import time
from collections import Counter, deque


def _ortam_hazirla():
    """Sistem Python'unda ultralytics yoksa uygun .venv yorumlayıcısına geçer (aynı PID)."""
    if importlib.util.find_spec("ultralytics") is not None:
        if "/usr/lib/python3/dist-packages" not in sys.path and os.path.isdir("/usr/lib/python3/dist-packages"):
            sys.path.append("/usr/lib/python3/dist-packages")
        return
    if os.environ.get("_TABELA_VENV_SECILDI") == "1":
        sys.stderr.write(
            f"[tabela_algilama] HATA: Secilen Python ortaminda ({sys.executable}) 'ultralytics' yok.\n"
        )
        sys.exit(1)

    adaylar = [
        os.environ.get("TABELA_PYTHON", ""),
        os.path.expanduser("~/tabela_venv/bin/python"),
        os.path.expanduser("~/Desktop/tabela_model/.venv/bin/python"),
        os.path.expanduser("~/yolo26/.venv/bin/python"),
    ]
    for aday in adaylar:
        if aday and os.path.isfile(aday):
            os.environ["_TABELA_VENV_SECILDI"] = "1"
            os.execv(aday, [aday] + sys.argv)

    sys.stderr.write(
        "[tabela_algilama] HATA: 'ultralytics' paketi bulunamadi.\n"
        "Cozum: ~/Desktop/tabela_model/.venv veya ~/tabela_venv ortamina ultralytics kurun "
        "ya da TABELA_PYTHON=/yol/venv/bin/python verin.\n"
    )
    sys.exit(1)


if __name__ == "__main__":
    # Sanal ortama geçiş ROS ve NumPy yüklenmeden önce yapılmalı.
    _ortam_hazirla()

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from robotaksi_msgs.msg import Tabela, TabelaDizisi  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402


class TabelaOnayi:
    """Konuma göre eşlenen izleri işlenen karelerin hızına göre doğrular."""

    GERI_SICRAMA_NS = 500_000_000

    def __init__(self):
        self.onceki = []
        self.son_damga = 0
        self.son_zaman = None
        self.araliklar_ns = deque(maxlen=5)
        self.son_id = time.time_ns()

    def damga_uygun_mu(self, damga):
        return damga > 0 and (
            damga > self.son_damga or self.son_damga - damga > self.GERI_SICRAMA_NS)

    @staticmethod
    def _sinif_sec(oylar, son_sinif, esik, yavas):
        ardisik = len(oylar) >= 2 and oylar[-1][2] == oylar[-2][2]
        if son_sinif is not None and ardisik:
            return oylar[-1][2]
        if len(oylar) < esik:
            return None
        # Eşit sayıda oyda pencerede önce görülen sınıf kazanır.
        baskin, sayi = Counter(oy[2] for oy in oylar).most_common(1)[0]
        if yavas and sayi < esik:
            return None
        if ardisik:
            return oylar[-1][2]
        # Geçişten hemen sonraki tek sapma geçişi geri almamalı.
        return son_sinif if son_sinif == oylar[-2][2] else baskin

    def guncelle(self, bulunanlar, damga, zaman):
        if not self.damga_uygun_mu(damga):
            return None
        if damga < self.son_damga:
            self.onceki.clear()
            self.son_damga = 0
            self.son_zaman = None
            self.araliklar_ns.clear()
        if self.son_zaman is not None:
            self.araliklar_ns.append(round((zaman - self.son_zaman) * 1_000_000_000))
        self.son_zaman = zaman
        self.son_damga = damga
        yavas = sum(self.araliklar_ns) > 200_000_000 * len(self.araliklar_ns)
        esik, pencere_ns = (3, 2_500_000_000) if yavas else (5, 1_000_000_000)
        pencere = pencere_ns / 1_000_000_000
        for _, oylar, _ in self.onceki:
            while oylar and (zaman > oylar[0][0] + pencere or damga - oylar[0][1] > pencere_ns):
                oylar.popleft()
        self.onceki = [iz for iz in self.onceki if iz[1]]
        adaylar = []
        for i, yeni in enumerate(bulunanlar):
            for j, (eski, _, _) in enumerate(self.onceki):
                en = max(0, min(eski.x2, yeni.x2) - max(eski.x1, yeni.x1))
                boy = max(0, min(eski.y2, yeni.y2) - max(eski.y1, yeni.y1))
                ortak = en * boy
                alan = ((eski.x2 - eski.x1) * (eski.y2 - eski.y1)
                        + (yeni.x2 - yeni.x1) * (yeni.y2 - yeni.y1) - ortak)
                if alan > 0 and ortak / alan >= 0.2:
                    adaylar.append((ortak / alan, i, j))
        # Bir eski kutu bir karede en fazla bir yeni kutuyu doğrulayabilir.
        eslesen, kullanilan = {}, set()
        for _, i, j in sorted(adaylar, reverse=True):
            if i not in eslesen and j not in kullanilan:
                eslesen[i] = self.onceki[j]
                kullanilan.add(j)
        # Görülmeyen iz eşleştirme için bellekte kalır, bu karenin listesine girmez.
        self.onceki = [iz for j, iz in enumerate(self.onceki) if j not in kullanilan]
        onayli = []
        for i, t in enumerate(bulunanlar):
            if i in eslesen:
                eski, oylar, son_sinif = eslesen[i]
                t.takip_id = eski.takip_id
            else:
                self.son_id += 1
                t.takip_id = self.son_id
                oylar = deque()
                son_sinif = None
            oylar.append((zaman, damga, t.sinif, t.guven))
            sinif = self._sinif_sec(oylar, son_sinif, esik, yavas)
            if sinif is not None:
                son_sinif = t.sinif = sinif
                t.guven = next(oy[3] for oy in reversed(oylar) if oy[2] == sinif)
                onayli.append(t)
            self.onceki.append((t, oylar, son_sinif))
        return onayli

# Kutu renkleri (BGR): durdurucu/uyarı kırmızı, yeşil ışık/serbest yeşil, yön/bilgi mavi-turuncu
KIRMIZI_SINIFLAR = {"dur", "durak", "kirmizi_isik", "tasitgiremez", "sagnot", "solnot", "parkedilemez", "parknot"}
YESIL_SINIFLAR = {"yesil_isik"}

# OpenCV putText Türkçe karakter çizemediği için görüntü üstü ASCII etiketler
GORSEL_AD = {
    "dur": "DUR",
    "durak": "DURAK",
    "engelli_park": "ENGELLI PARK",
    "ileri_ve_sag": "ILERI VE SAG",
    "ileri_ve_sol": "ILERI VE SOL",
    "kavsak": "KAVSAK",
    "kirmizi_isik": "KIRMIZI ISIK",
    "park": "PARK",
    "parkedilemez": "PARK YASAK",
    "parknot": "DURAKLAMAK YASAK",
    "sag": "SAG",
    "sagadon": "SAGA DON",
    "sagnot": "SAGA DONULMEZ",
    "sol": "SOL",
    "soladon": "SOLA DON",
    "solnot": "SOLA DONULMEZ",
    "tasitgiremez": "TASIT GIREMEZ",
    "yayagecidi": "YAYA GECIDI",
    "yesil_isik": "YESIL ISIK",
    "zduba": "DUBA",
    "zikiyon": "IKI YON",
    "zileri": "ILERI",
    "zilerivemelih": "ILERI MECBURI",
    "zsagcapraz": "SAGDAN GIDINIZ",
    "ztunel": "TUNEL",
}


def _piksel_baytlari(m, piksel_bayt):
    """Satır sonundaki dolgu baytlarını atarak pikselleri ayırır."""
    try:
        h, w, step = int(m.height), int(m.width), int(m.step)
        if h <= 0 or w <= 0 or step < w * piksel_bayt or len(m.data) < h * step:
            return None
        ham = np.frombuffer(m.data, dtype=np.uint8, count=h * step)
        return ham.reshape(h, step)[:, :w * piksel_bayt].reshape(h, w, piksel_bayt)
    except (ValueError, TypeError, BufferError):
        return None


def _bgr_coz(m: Image):
    """sensor_msgs/Image -> BGR uint8 numpy dizisi (cv_bridge gerektirmez)."""
    enc = m.encoding.lower()
    if enc not in ("bgr8", "rgb8", "bgra8", "rgba8"):
        return None
    pikseller = _piksel_baytlari(m, 4 if "a" in enc else 3)
    if pikseller is None:
        return None
    renkler = pikseller[:, :, :3]
    if enc.startswith("rgb"):
        renkler = renkler[:, :, ::-1]
    return renkler.copy()


def _derinlik_coz(m: Image):
    """sensor_msgs/Image -> metre cinsinden float32 2B dizi."""
    enc = m.encoding.lower()
    if enc not in ("32fc1", "16uc1"):
        return None
    dt = np.dtype((">" if m.is_bigendian else "<") + ("f4" if enc == "32fc1" else "u2"))
    pikseller = _piksel_baytlari(m, dt.itemsize)
    if pikseller is None:
        return None
    dizi = pikseller.view(dt)[:, :, 0]
    if enc == "16uc1":
        dizi = dizi.astype(np.float32) * 0.001
        dizi[dizi <= 0.0] = np.nan
    return dizi


def _etiket_yaz(img, metin, x, y, zemin, yazi_rengi=(255, 255, 255), boy=0.52):
    import cv2

    (gw, gh), _ = cv2.getTextSize(metin, cv2.FONT_HERSHEY_SIMPLEX, boy, 1)
    x = max(0, min(x, max(0, img.shape[1] - gw - 8)))
    y = max(0, min(y, max(0, img.shape[0] - gh - 8)))
    cv2.rectangle(img, (x, y), (x + gw + 8, y + gh + 8), zemin, cv2.FILLED)
    cv2.putText(img, metin, (x + 4, y + gh + 3), cv2.FONT_HERSHEY_SIMPLEX, boy, yazi_rengi, 1, cv2.LINE_AA)


class TabelaNode(Node):
    def __init__(self):
        import torch
        from ultralytics import YOLO

        super().__init__("tabela_algilama")
        varsayilan_model = os.path.join(
            get_package_share_directory("tabela_algilama"), "models", "best.pt"
        )
        model_yolu = self.declare_parameter("model_yolu", "").value or varsayilan_model
        model_yolu = os.path.expanduser(model_yolu)
        if not os.path.isfile(model_yolu):
            raise RuntimeError(f"Tabela modeli bulunamadi: {model_yolu}")

        self.declare_parameter("guven_esigi", 0.35)
        self.declare_parameter("goruntu_boyutu", 640)
        self.declare_parameter("maks_hz", 12.0)
        self.declare_parameter("gorsel_hz", 12.0)
        self.declare_parameter("min_derinlik", 0.3)
        self.declare_parameter("maks_derinlik", 35.0)
        self.canli_kamera = self.declare_parameter("canli_kamera", True).value
        goruntu_topic = self.declare_parameter("goruntu_topic", "/zed/zed_node/rgb/color/rect/image").value
        derinlik_topic = self.declare_parameter("derinlik_topic", "/zed/zed_node/depth/depth_registered").value
        bilgi_topic = self.declare_parameter("kamera_bilgi_topic", "/zed/zed_node/rgb/color/rect/camera_info").value

        self.cihaz = "cuda:0" if torch.cuda.is_available() else "cpu"
        self.get_logger().info(f"Tabela modeli yukleniyor: {model_yolu} ({self.cihaz})")
        self.model = YOLO(model_yolu)
        # İlk karede gecikme olmasın diye tek boş kareyle ısıt
        boyut = max(320, int(self.get_parameter("goruntu_boyutu").value))
        self.model.predict(np.zeros((boyut, boyut, 3), dtype=np.uint8), imgsz=boyut, device=self.cihaz, verbose=False)

        self.derinlik = None
        self.derinlik_damgasi = 0
        self.derinlik_zamani = 0.0
        self.fx = 0.0
        self.cx = 0.0
        self.bilgi_genislik = 0
        self.son_isleme = 0.0
        self.son_gorsel = 0.0
        self.onay = TabelaOnayi()

        self.liste_pub = self.create_publisher(TabelaDizisi, "/tabela/liste", 10)
        self.gorsel_pub = self.create_publisher(Image, "/tabela/gorsel", 1)

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.goruntu_sub = self.create_subscription(Image, goruntu_topic, self._goruntu_geldi, qos)
        self.derinlik_sub = self.create_subscription(Image, derinlik_topic, self._derinlik_geldi, qos)
        self.bilgi_sub = self.create_subscription(CameraInfo, bilgi_topic, self._bilgi_geldi, qos)

        self.get_logger().info(
            f"tabela_algilama hazir ({len(self.model.names)} sinif, {self.cihaz}): "
            f"{goruntu_topic} -> /tabela/liste, /tabela/gorsel"
        )

    def _bilgi_geldi(self, m: CameraInfo):
        self.fx = float(m.k[0])
        self.cx = float(m.k[2])
        self.bilgi_genislik = int(m.width)

    def _derinlik_geldi(self, m: Image):
        self.derinlik = _derinlik_coz(m)
        self.derinlik_damgasi = Time.from_msg(m.header.stamp).nanoseconds
        self.derinlik_zamani = time.monotonic()

    def _aci_hesapla(self, u: float, genislik: int) -> float:
        if self.fx <= 0.0 or self.bilgi_genislik <= 0:
            return 0.0
        o = float(genislik) / float(self.bilgi_genislik)
        return math.degrees(math.atan2(o * self.cx - u, o * self.fx))

    def _mesafe_olc(self, x1: int, y1: int, x2: int, y2: int, img_w: int, img_h: int, damga: int) -> float:
        if (self.derinlik is None or time.monotonic() - self.derinlik_zamani > 0.5
                or abs(damga - self.derinlik_damgasi) > 150_000_000):
            return float("inf")
        dh, dw = self.derinlik.shape[:2]
        ox, oy = dw / float(img_w), dh / float(img_h)
        bx1, by1 = x1 * ox, y1 * oy
        bx2, by2 = x2 * ox, y2 * oy
        bw, bh = max(1.0, bx2 - bx1), max(1.0, by2 - by1)
        # Tabela kenarındaki arka planı almamak için kutunun orta %50'si
        ix1 = max(0, min(dw - 1, int(round(bx1 + 0.25 * bw))))
        iy1 = max(0, min(dh - 1, int(round(by1 + 0.25 * bh))))
        ix2 = max(ix1 + 1, min(dw, int(round(bx2 - 0.25 * bw))))
        iy2 = max(iy1 + 1, min(dh, int(round(by2 - 0.25 * bh))))
        parca = self.derinlik[iy1:iy2, ix1:ix2]
        alt = float(self.get_parameter("min_derinlik").value)
        ust = float(self.get_parameter("maks_derinlik").value)
        gecerli = parca[np.isfinite(parca) & (parca >= alt) & (parca <= ust)]
        if gecerli.size == 0:
            return float("inf")
        return float(np.median(gecerli))

    def _goruntu_geldi(self, m: Image):
        simdi = time.monotonic()
        maks_hz = float(self.get_parameter("maks_hz").value)
        if maks_hz > 0.0 and (simdi - self.son_isleme) < (1.0 / maks_hz):
            return
        damga = Time.from_msg(m.header.stamp).nanoseconds
        if not self.onay.damga_uygun_mu(damga):
            return
        if self.canli_kamera and not -50_000_000 <= self.get_clock().now().nanoseconds - damga <= 800_000_000:
            self.get_logger().warn("Kamera karesi güncel değil, tabela sonucu yayınlanmadı.", throttle_duration_sec=3)
            return
        kare = _bgr_coz(m)
        if kare is None:
            self.get_logger().error(f"Bozuk veya desteklenmeyen görüntü: {m.encoding}", throttle_duration_sec=5.0)
            return
        self.son_isleme = simdi

        esik = float(self.get_parameter("guven_esigi").value)
        boyut = max(320, int(self.get_parameter("goruntu_boyutu").value))
        sonuc = self.model.predict(kare, conf=esik, imgsz=boyut, device=self.cihaz, verbose=False)[0]

        h, w = kare.shape[:2]
        bulunanlar = []
        if sonuc.boxes is not None and len(sonuc.boxes) > 0:
            for (fx1, fy1, fx2, fy2), sinif_no, guven in zip(
                sonuc.boxes.xyxy.tolist(), sonuc.boxes.cls.tolist(), sonuc.boxes.conf.tolist()
            ):
                x1 = max(0, min(w - 1, int(round(fx1))))
                y1 = max(0, min(h - 1, int(round(fy1))))
                x2 = max(x1 + 1, min(w, int(round(fx2))))
                y2 = max(y1 + 1, min(h, int(round(fy2))))
                sinif = str(self.model.names[int(sinif_no)])
                t = Tabela()
                t.sinif = sinif
                t.guven = float(guven)
                t.mesafe = self._mesafe_olc(x1, y1, x2, y2, w, h, damga)
                t.aci = float(self._aci_hesapla(0.5 * (x1 + x2), w))
                t.x1, t.y1, t.x2, t.y2 = x1, y1, x2, y2
                bulunanlar.append(t)

        bulunanlar = self.onay.guncelle(bulunanlar, damga, simdi)
        if bulunanlar is None:
            return
        # Önce en yakındaki (mesafe yoksa en yüksek güvenli) tabela
        bulunanlar.sort(key=lambda t: (t.mesafe if math.isfinite(t.mesafe) else 1e9, -t.guven))

        dizi = TabelaDizisi()
        dizi.header = m.header
        dizi.tabelalar = bulunanlar
        self.liste_pub.publish(dizi)

        if self.gorsel_pub.get_subscription_count() == 0:
            return
        gorsel_hz = float(self.get_parameter("gorsel_hz").value)
        if gorsel_hz > 0.0 and (simdi - self.son_gorsel) < (1.0 / gorsel_hz):
            return
        self.son_gorsel = simdi
        self._gorsel_yayinla(m.header, kare, bulunanlar)

    def _gorsel_yayinla(self, header, kare, bulunanlar):
        import cv2

        cizim = kare
        for t in bulunanlar:
            if t.sinif in KIRMIZI_SINIFLAR:
                renk, yazi_rengi = (0, 0, 230), (255, 255, 255)
            elif t.sinif in YESIL_SINIFLAR:
                renk, yazi_rengi = (0, 185, 0), (0, 0, 0)
            else:
                renk, yazi_rengi = (230, 140, 0), (255, 255, 255)
            cv2.rectangle(cizim, (t.x1, t.y1), (t.x2, t.y2), renk, 2)
            ad = GORSEL_AD.get(t.sinif, t.sinif.upper())
            uzak = f"{t.mesafe:.1f}m" if math.isfinite(t.mesafe) else "?m"
            etiket = f"{ad} {uzak} %{t.guven * 100.0:.0f}"
            _etiket_yaz(cizim, etiket, t.x1, max(0, t.y1 - 24), renk, yazi_rengi, boy=0.48)

        if bulunanlar:
            ilk = bulunanlar[0]
            ilk_ad = GORSEL_AD.get(ilk.sinif, ilk.sinif.upper())
            ilk_uzak = f"{ilk.mesafe:.1f} m" if math.isfinite(ilk.mesafe) else "? m"
            ust = f"TABELA ({len(bulunanlar)}): {ilk_ad} {ilk_uzak}"
            ust_renk, ust_yazi = (210, 110, 0), (255, 255, 255)
        else:
            ust = "TABELA: YOK"
            ust_renk, ust_yazi = (70, 70, 70), (240, 240, 240)
        _etiket_yaz(cizim, ust, 8, 8, ust_renk, ust_yazi, boy=0.58)

        cikti = Image()
        cikti.header = header
        cikti.height = int(cizim.shape[0])
        cikti.width = int(cizim.shape[1])
        cikti.encoding = "bgr8"
        cikti.is_bigendian = 0
        cikti.step = int(cizim.shape[1] * 3)
        cikti.data = cizim.tobytes()
        self.gorsel_pub.publish(cikti)


def main():
    rclpy.init()
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    dugum = None
    try:
        dugum = TabelaNode()
        rclpy.spin(dugum)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(f"[tabela_algilama] HATA: {e}", flush=True)
        sys.exit(1)
    finally:
        if dugum is not None:
            dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
