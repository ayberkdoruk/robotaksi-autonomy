"""
Dosya depoları: SLAM kayıtları, haritalar ve rotalar. Sekmeler dosya yollarını burada bulur;
biçimler eski Kontrol Merkezi ve rota_surus ile aynıdır (aynı dosyalar iki uygulamada da açılır).

  ~/robotaksi_kayitlar/<TARIH_SAAT>_slam[_ad]/        rosbag (MCAP) + metadata.yaml
  ~/robotaksi_haritalar/<kayıt>_imu | <kayıt>_lidar/   GLIM çıktısı (+ harita.pcd = sürüşe hazır)
  <harita>/rotalar/<ad>.yaml                          noktalar: [[x, y], ...] (harita çerçevesi, m)
"""

import math
import os
import re
import shutil
from dataclasses import dataclass, field

import numpy as np
import yaml

KAYIT_KOKU = os.path.expanduser("~/robotaksi_kayitlar")
HARITA_KOKU = os.path.expanduser("~/robotaksi_haritalar")
LIDAR_KONU = "/rslidar_points"
IMU_KONU = "/zed/zed_node/imu/data"
ROTA_ADI = re.compile(r"^[A-Za-z0-9_-]{1,60}$")


@dataclass
class KayitOzeti:
    sure_s: float
    sayilar: dict = field(default_factory=dict)   # topic → mesaj sayısı
    boyut: int = 0


@dataclass
class Kayit:
    ad: str
    yol: str             # "" : kayıt silinmiş, haritası duruyor
    boyut: int
    harita: str          # harita klasörü (var olan ya da çıkarılacak yer)
    harita_var: bool     # GLIM çıktısı var (traj_lidar.txt)
    harita_hazir: bool   # harita.pcd var: rota çizilebilir / sürülebilir
    imu: object          # True / False; metadata okunamazsa None
    lidar: int = 0       # LiDAR tarama sayısı (0: boş kayıt ya da metadata yok)


def klasor_boyutu(yol):
    toplam = 0
    for kok, _, dosyalar in os.walk(yol):
        for d in dosyalar:
            try:
                toplam += os.path.getsize(os.path.join(kok, d))
            except OSError:
                pass
    return toplam


def boyut_metni(b):
    for birim, bolen in (("GB", 1 << 30), ("MB", 1 << 20), ("KB", 1 << 10)):
        if b >= bolen:
            return f"{b / bolen:.1f} {birim}"
    return f"{b} B"


def bos_alan():
    """Kayıtların diskinde boş yer (bayt); okunamazsa None."""
    try:
        os.makedirs(KAYIT_KOKU, exist_ok=True)
        return shutil.disk_usage(KAYIT_KOKU).free
    except OSError:
        return None


def kayit_ozeti(yol):
    """metadata.yaml'dan süre ve mesaj sayıları. Dosya yoksa (kayıt düzgün kapanmadı) None."""
    try:
        with open(os.path.join(yol, "metadata.yaml"), encoding="utf-8") as f:
            b = (yaml.safe_load(f) or {})["rosbag2_bagfile_information"]
        sayilar = {t["topic_metadata"]["name"]: int(t["message_count"]) for t in b.get("topics_with_message_count", [])}
        return KayitOzeti(sure_s=b["duration"]["nanoseconds"] / 1e9, sayilar=sayilar, boyut=klasor_boyutu(yol))
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return None


def rota_uzunlugu(noktalar):
    return sum(math.dist(a, b) for a, b in zip(noktalar[:-1], noktalar[1:]))


class Depolar:
    # ---------------- kayıtlar ve haritaları ----------------
    def kayitlar(self):
        """SLAM kayıtları, en yeni önce."""
        sonuc = []
        try:
            adlar = sorted((a for a in os.listdir(KAYIT_KOKU) if "_slam" in a), reverse=True)
        except OSError:
            return sonuc
        for ad in adlar:
            yol = os.path.join(KAYIT_KOKU, ad)
            if not os.path.isdir(yol):
                continue
            ozet = kayit_ozeti(yol)
            imu = None if ozet is None else ozet.sayilar.get(IMU_KONU, 0) > 0
            harita = self.harita_yeri(ad, imu)
            sonuc.append(Kayit(ad=ad, yol=yol, boyut=ozet.boyut if ozet else klasor_boyutu(yol), harita=harita,
                               harita_var=os.path.isfile(os.path.join(harita, "traj_lidar.txt")),
                               harita_hazir=os.path.isfile(os.path.join(harita, "harita.pcd")), imu=imu,
                               lidar=ozet.sayilar.get(LIDAR_KONU, 0) if ozet else 0))
        return sonuc + self._kayitsiz_haritalar({k.ad for k in sonuc})

    @staticmethod
    def _kayitsiz_haritalar(adlar):
        """Kaydı silinmiş ama sürüşe hazır haritası duranlar (rotaları kullanılmaya devam eder)."""
        sonuc = []
        try:
            klasorler = sorted(os.listdir(HARITA_KOKU), reverse=True)
        except OSError:
            return sonuc
        for k in klasorler:
            ad, _, tur = k.rpartition("_")
            yol = os.path.join(HARITA_KOKU, k)
            if tur not in ("imu", "lidar") or "_slam" not in ad or ad in adlar \
                    or not os.path.isfile(os.path.join(yol, "harita.pcd")):
                continue
            adlar.add(ad)
            sonuc.append(Kayit(ad=ad, yol="", boyut=klasor_boyutu(yol), harita=yol, harita_var=True,
                               harita_hazir=True, imu=tur == "imu"))
        return sonuc

    @staticmethod
    def klasor_sil(yol):
        """Kalıcı siler. Sadece kayıt / harita kökünün hemen altındaki gerçek bir klasör silinebilir."""
        if os.path.islink(yol) or os.path.dirname(os.path.abspath(yol)) not in (KAYIT_KOKU, HARITA_KOKU):
            raise OSError(f"silinemez: {yol}")
        shutil.rmtree(yol)

    @staticmethod
    def harita_yeri(kayit_adi, imu):
        """Kaydın haritası: var olan _imu, yoksa var olan _lidar; hiçbiri yoksa çıkarılacak yer."""
        imu_yolu = os.path.join(HARITA_KOKU, kayit_adi + "_imu")
        lidar_yolu = os.path.join(HARITA_KOKU, kayit_adi + "_lidar")
        for y in (imu_yolu, lidar_yolu):
            if os.path.isfile(os.path.join(y, "traj_lidar.txt")):
                return y
        return imu_yolu if imu else lidar_yolu

    def hazir_haritalar(self):
        """Sürüşe hazır (harita.pcd olan) haritalar: [(görünen ad, klasör)], en yeni önce."""
        return [(k.ad, k.harita) for k in self.kayitlar() if k.harita_hazir]

    # ---------------- rotalar ----------------
    @staticmethod
    def rota_yolu(harita, ad):
        return os.path.join(harita, "rotalar", ad + ".yaml")

    def rotalar(self, harita):
        """[(ad, uzunluk_m)], ada göre."""
        d = os.path.join(harita, "rotalar")
        try:
            adlar = sorted((f[:-5] for f in os.listdir(d) if f.endswith(".yaml")), key=str.lower)
        except OSError:
            return []
        sonuc = []
        for ad in adlar:
            try:
                n = self.rota_oku(harita, ad)
            except (OSError, ValueError, TypeError, yaml.YAMLError):
                continue
            sonuc.append((ad, rota_uzunlugu(n.tolist())))
        return sonuc

    def rota_oku(self, harita, ad):
        with open(self.rota_yolu(harita, ad), encoding="utf-8") as f:
            veri = yaml.safe_load(f) or {}
        return np.array([[float(x), float(y)] for x, y in veri.get("noktalar", [])], dtype=float).reshape(-1, 2)

    def rota_yaz(self, harita, ad, noktalar):
        if not ROTA_ADI.match(ad):
            raise ValueError("Rota adında sadece harf, rakam, _ ve - olabilir")
        d = os.path.join(harita, "rotalar")
        os.makedirs(d, exist_ok=True)
        yol = self.rota_yolu(harita, ad)
        with open(yol + ".tmp", "w", encoding="utf-8") as f:
            f.write("# Kontrol Merkezi > Rota Planlayıcı ile çizildi. Harita çerçevesinde (m), sırayla, sadece ileri.\n")
            yaml.safe_dump({"harita": os.path.basename(harita),
                            "noktalar": [[round(float(x), 3), round(float(y), 3)] for x, y in noktalar]},
                           f, allow_unicode=True, sort_keys=False, default_flow_style=None)
        os.replace(yol + ".tmp", yol)
        return yol

    def rota_sil(self, harita, ad):
        os.remove(self.rota_yolu(harita, ad))
