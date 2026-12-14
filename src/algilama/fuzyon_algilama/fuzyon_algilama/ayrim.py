"""ZED kamera eksenlerinde eşleştirme. Tüm yaşlar monoton alım saatine göredir."""

import math
from dataclasses import dataclass, fields

from robotaksi_msgs.msg import Nesne, SinifliNesne, SinifliNesneDizisi


@dataclass(frozen=True)
class Ayarlar:
    zed_x_offset: float = -0.87
    zed_y_offset: float = 0.0
    zed_z_offset: float = 0.64
    zed_yaw_offset: float = 0.0
    zed_guvenilir_yari_aci: float = 45.0
    min_menzil: float = 0.5
    maks_menzil: float = 12.0
    esleme_mesafesi: float = 1.2
    acisal_esik: float = 6.0
    yaya_hafizasi: float = 0.8
    esleme_suresi: float = 0.3
    kamera_zaman_asimi: float = 0.5
    od_image_width: int = 1280
    yakin_esleme_mesafesi: float = 2.0

    def __post_init__(self):
        if (not all(math.isfinite(getattr(self, f.name)) for f in fields(self))
                or not 0 < self.min_menzil < self.maks_menzil
                or not 0 < self.zed_guvenilir_yari_aci < 90
                or not 0 < self.acisal_esik < 90 or self.esleme_mesafesi <= 0
                or not 0 < self.esleme_suresi <= self.kamera_zaman_asimi
                or self.yakin_esleme_mesafesi <= 0
                or self.yaya_hafizasi < 0 or self.od_image_width < 0):
            raise ValueError('Geçersiz kamera geometrisi veya eşleme eşiği')


def kutu_acisi(kutu, bilgi, yakalama_genisligi=0):
    if bilgi is None or bilgi.width <= 0:
        return None
    fx, cx = bilgi.k[0], bilgi.k[2]
    if not math.isfinite(fx) or fx <= 0 or not 0 < cx < bilgi.width:
        return None
    xs = [k.kp[0] for k in kutu.corners]
    if not xs or not all(math.isfinite(x) for x in xs):
        return None
    sol, sag = min(xs), max(xs)
    genislik = yakalama_genisligi
    if genislik <= 0 or genislik < sag <= bilgi.width:
        genislik = bilgi.width
    if not 0 <= sol < sag <= genislik:
        return None
    u = (sol + sag) * 0.5 * bilgi.width / genislik
    return math.degrees(math.atan2(cx - u, fx))


@dataclass
class _SensorSaati:
    son: int = 0
    en_az_fark: int | None = None

    def taze(self, damga, alim, simdi, sure):
        if damga < self.son:
            if self.son - damga <= 500_000_000:
                return False
            self.en_az_fark = None  # kaydın yeni turu
        self.son = damga
        fark = round(alim * 1_000_000_000) - damga
        if self.en_az_fark is None or fark < self.en_az_fark:
            self.en_az_fark = fark
        return round(simdi * 1_000_000_000) - (damga + self.en_az_fark) <= sure


class Ayirici:
    def __init__(self, ayar):
        self.a = ayar
        yaw = math.radians(ayar.zed_yaw_offset)
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        self.hafiza = {}  # LiDAR id -> (son ZED alım zamanı, güven)
        self.lidar_saati, self.zed_saati = _SensorSaati(), _SensorSaati()

    def _damgalar_uyumlu(self, lidar, zed, zed_zamani, simdi):
        lidar_ns = lidar.sec * 1_000_000_000 + lidar.nanosec
        zed_ns = zed.sec * 1_000_000_000 + zed.nanosec
        if lidar_ns < 0 or zed_ns < 0:
            return False
        if not lidar_ns or not zed_ns:
            return True  # damgasız veride yalnız alım zamanı
        sure = round(self.a.esleme_suresi * 1_000_000_000)
        lidar_taze = self.lidar_saati.taze(lidar_ns, simdi, simdi, sure)
        zed_taze = self.zed_saati.taze(zed_ns, zed_zamani, simdi, sure)
        # Bir gün veya daha büyük farkta donanım ve PC saatleri ayrı kabul edilir.
        fark = abs(lidar_ns - zed_ns)
        return lidar_taze and zed_taze and (fark <= sure or fark >= 86_400_000_000_000)

    def kamerada(self, nokta):
        x, y = nokta.x - self.a.zed_x_offset, nokta.y - self.a.zed_y_offset
        return self.c * x + self.s * y, -self.s * x + self.c * y

    def yalniz_zed(self, kisi):
        x, y, z = map(float, kisi.position)
        n = Nesne()
        n.merkez.x = self.a.zed_x_offset + self.c * x - self.s * y
        n.merkez.y = self.a.zed_y_offset + self.s * x + self.c * y
        n.merkez.z = self.a.zed_z_offset + z if math.isfinite(z) else 0.0
        n.boyut.x, n.boyut.y, n.boyut.z = 0.6, 0.6, 1.7
        n.en_yakin_nokta = n.merkez
        n.mesafe = math.hypot(n.merkez.x, n.merkez.y)
        n.carpisma_suresi = -1.0
        return SinifliNesne(nesne=n, sinif='yaya', sinif_guveni=self.guven(kisi))

    @staticmethod
    def guven(kisi):
        puan = float(kisi.confidence)
        return min(1.0, max(0.0, puan / 100)) if math.isfinite(puan) else 0.0

    def siniflandir(self, lidar, zed, zed_zamani, durum, durum_zamani, bilgi, simdi):
        sonuc = SinifliNesneDizisi(header=lidar.header)
        sonuc.nesneler = [SinifliNesne(nesne=n, sinif='belirsiz') for n in lidar.nesneler]
        self.hafiza = {i: kayit for i, kayit in self.hafiza.items()
                       if simdi <= kayit[0] + self.a.yaya_hafizasi}
        sonuc.kamera_gecerli = (
            zed is not None and durum is not None and not durum.kor
            and zed.header.frame_id == 'zed_left_camera_frame'
            and durum.header.frame_id == zed.header.frame_id
            and lidar.header.frame_id == 'rslidar'
            and 0 <= simdi - zed_zamani <= self.a.esleme_suresi
            and 0 <= simdi - durum_zamani <= self.a.kamera_zaman_asimi
            and self._damgalar_uyumlu(lidar.header.stamp, zed.header.stamp, zed_zamani, simdi))
        if not sonuc.kamera_gecerli:
            for kayit in sonuc.nesneler:
                iz = kayit.nesne.id
                if iz in self.hafiza:
                    kayit.sinif = 'yaya'
                    kayit.sinif_guveni = self.hafiza[iz][1]
            return sonuc

        konumlar = [self.kamerada(n.merkez) for n in lidar.nesneler]
        acilar = [math.degrees(math.atan2(y, x)) for x, y in konumlar]
        kisiler = [o for o in zed.objects if o.tracking_state in (0, 1)
                   and {o.label.upper(), o.sublabel.upper()} & {'PERSON', 'PEOPLE'}]
        ciftler = []
        konumlu = set()
        dogrudan = {}  # LiDAR dizi indisi -> ZED yaya güveni
        for j, kisi in enumerate(kisiler):
            x, y = kisi.position[:2]
            if math.isfinite(x) and math.isfinite(y):
                konumlu.add(j)
                for i, (kx, ky) in enumerate(konumlar):
                    uzaklik = math.hypot(kx - x, ky - y)
                    if uzaklik <= self.a.esleme_mesafesi:
                        ciftler.append((uzaklik, i, j))
            else:
                aci = kutu_acisi(kisi.bounding_box_2d, bilgi, self.a.od_image_width)
                eslesen = [i for i, (kx, ky) in enumerate(konumlar)
                           if aci is not None and kx > 0.0
                           and 0.0 < math.hypot(kx, ky) <= self.a.yakin_esleme_mesafesi
                           and abs(acilar[i] - aci) <= self.a.acisal_esik]
                if not eslesen:
                    sonuc.konumsuz_yaya = True
                for i in eslesen:
                    dogrudan[i] = max(dogrudan.get(i, 0.0), self.guven(kisi))

        lidar_eslesen = set()
        for _, i, j in sorted(ciftler):
            if i not in lidar_eslesen and j in konumlu:
                lidar_eslesen.add(i)
                konumlu.remove(j)
                dogrudan[i] = max(dogrudan.get(i, 0.0), self.guven(kisiler[j]))

        for i, kayit in enumerate(sonuc.nesneler):
            iz = kayit.nesne.id
            if i in dogrudan:
                kayit.zed_eslesti = True
                self.hafiza[iz] = (zed_zamani, dogrudan[i])
            if i in dogrudan or iz in self.hafiza:
                kayit.sinif = 'yaya'
                kayit.sinif_guveni = self.hafiza[iz][1]
            elif (not sonuc.konumsuz_yaya and abs(acilar[i]) <= self.a.zed_guvenilir_yari_aci
                  and self.a.min_menzil <= math.hypot(*konumlar[i]) <= self.a.maks_menzil):
                kayit.sinif = 'engel'
        for j in sorted(konumlu):
            sonuc.nesneler.append(self.yalniz_zed(kisiler[j]))
        return sonuc
