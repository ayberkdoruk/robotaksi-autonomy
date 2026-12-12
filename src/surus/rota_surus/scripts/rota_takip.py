#!/usr/bin/env python3
"""Rota takipçisi: haritadaki konuma göre rotanın üzerinde kalmak için direksiyon açısı hesaplar.

Girdi : /lokalizasyon/poz, /lokalizasyon/durum   (lokalizasyon_node)
Çıktı : /rota/komut  (robotaksi_msgs/RotaKomutu, 20 Hz) -> mutex_node (yon_tutma:=rota)
        /rota/durum  (std_msgs/String)  "TAKIP kalan 12.3 m sapma 0.2 m" | "BITTI" | ...
        /rota/yol    (nav_msgs/Path, RViz için)

Yöntem (pure pursuit): arka dingilden rotanın ileri_bakis metre ilerisindeki noktaya giden çemberin
eğriliği -> teker açısı = atan(dingil_mesafesi * eğrilik). Gaz / fren sürüş düğümünde (engel kuralları).
Durma sebepleri (dur=true): rota bitti, konum yok / kayıp, rotadan sapma > sapma_siniri,
araç rotanın başına çok uzak.

Rota dosyası (YAML):  noktalar: [[x, y], [x, y], ...]   (harita çerçevesinde, sırayla, sadece ileri)
"""

import math
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robotaksi_msgs.msg import RotaKomutu
from std_msgs.msg import String

DUZ_DERECE = 1.0   # bundan küçük açı ekranda "düz" sayılır
ARALIK = 0.2   # m: rota bu sıklıkta noktalara bölünür


class RotaTakip(Node):
    def __init__(self):
        super().__init__("rota_takip")
        self.rota_dosyasi = self.declare_parameter("rota_dosyasi", "").value
        self.ileri_bakis = self.declare_parameter("ileri_bakis", 2.5).value          # m
        self.dingil = self.declare_parameter("dingil_mesafesi", 1.6).value          # m (ön-arka dingil)
        self.lidar_arka_dingil = self.declare_parameter("lidar_arka_dingil", 1.6).value  # m: LiDAR'dan arka dingile (geriye)
        self.maks_derece = self.declare_parameter("maks_direksiyon_derece", 30.0).value
        self.bitis = self.declare_parameter("bitis_mesafesi", 1.0).value            # m
        self.sapma_siniri = self.declare_parameter("sapma_siniri", 2.0).value       # m
        self.baslangic_siniri = self.declare_parameter("baslangic_siniri", 3.0).value  # m
        self.zaman_asimi = self.declare_parameter("zaman_asimi", 0.5).value         # s

        self.yol = self._rota_oku(self.rota_dosyasi)
        self.kumulatif = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(self.yol, axis=0), axis=1))]
        self.ilerleme = None      # rotada nerede olduğumuz (indeks); sadece ileri gider
        self.poz = None
        self.poz_zamani = 0.0
        self.lok_durum = ""
        self.lok_zamani = 0.0

        self.komut_pub = self.create_publisher(RotaKomutu, "/rota/komut", 10)
        self.durum_pub = self.create_publisher(String, "/rota/durum", 10)
        yol_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.yol_pub = self.create_publisher(Path, "/rota/yol", yol_qos)
        self.create_subscription(PoseStamped, "/lokalizasyon/poz", self._poz, 10)
        self.create_subscription(String, "/lokalizasyon/durum", self._lok, 10)
        self.create_timer(0.05, self._tur)
        self._yol_yayinla()
        self.get_logger().info(f"Rota: {len(self.yol)} nokta, {self.kumulatif[-1]:.1f} m <- {self.rota_dosyasi}")

    def _rota_oku(self, dosya):
        with open(dosya, encoding="utf-8") as f:
            veri = yaml.safe_load(f) or {}
        noktalar = np.array(veri.get("noktalar", []), dtype=float).reshape(-1, 2)
        if len(noktalar) < 2:
            raise RuntimeError(f"Rotada en az 2 nokta olmalı: {dosya}")
        yol = [noktalar[0]]
        for a, b in zip(noktalar[:-1], noktalar[1:]):
            n = max(1, int(math.ceil(np.linalg.norm(b - a) / ARALIK)))
            for k in range(1, n + 1):
                yol.append(a + (b - a) * k / n)
        return np.array(yol)

    def _yol_yayinla(self):
        p = Path()
        p.header.frame_id = "harita"
        p.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.yol:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.yol_pub.publish(p)

    def _poz(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.poz = (m.pose.position.x, m.pose.position.y, yaw)
        self.poz_zamani = time.monotonic()

    def _lok(self, m):
        self.lok_durum = m.data
        self.lok_zamani = time.monotonic()

    def _yayinla(self, derece, dur, sebep, durum):
        k = RotaKomutu()
        k.header.stamp = self.get_clock().now().to_msg()
        k.direksiyon_derece = float(derece)
        k.dur = bool(dur)
        k.sebep = sebep
        self.komut_pub.publish(k)
        s = String()
        s.data = durum
        self.durum_pub.publish(s)

    def _tur(self):
        simdi = time.monotonic()
        taze = self.poz is not None and simdi - self.poz_zamani < self.zaman_asimi
        if self.lok_durum and simdi - self.lok_zamani >= self.zaman_asimi:
            self._yayinla(0.0, True, "lokalizasyon durumu gelmiyor", "KONUM_YOK durum bayat")
            return
        if not taze or not self.lok_durum.startswith("TAMAM"):
            sebep = "konum yok: " + (self.lok_durum.split(" uygunluk")[0] if self.lok_durum else "lokalizasyon bekleniyor")
            self._yayinla(0.0, True, sebep, "KONUM_YOK " + sebep)
            return
        x, y, yaw = self.poz
        # Arka dingil: LiDAR'ın lidar_arka_dingil metre gerisi
        ax, ay = x - self.lidar_arka_dingil * math.cos(yaw), y - self.lidar_arka_dingil * math.sin(yaw)
        uz = np.hypot(self.yol[:, 0] - ax, self.yol[:, 1] - ay)

        if self.ilerleme is None:            # ilk konum: rotanın en yakın yeri (başına yakın olmalı)
            i = int(np.argmin(uz))
            if uz[i] > self.baslangic_siniri:
                self._yayinla(0.0, True, f"arac rotaya {uz[i]:.1f} m uzak", f"UZAK rotaya {uz[i]:.1f} m")
                return
            self.ilerleme = i
        # İlerleme sadece ileri: şu anki yerden 5 m ileriye kadar en yakın nokta
        bitis_i = int(np.searchsorted(self.kumulatif, self.kumulatif[self.ilerleme] + 5.0))
        pencere = uz[self.ilerleme:max(bitis_i, self.ilerleme + 1)]
        self.ilerleme += int(np.argmin(pencere))
        sapma = float(uz[self.ilerleme])
        # Kalan yol LiDAR'dan sayılır (haritadaki ok); izlenen nokta arka dingil, o geride kalır.
        # İlerleme geri gitmediği için BITTI kalıcıdır: yeniden sürüş için sistem yeniden başlatılır.
        kalan = max(0.0, float(self.kumulatif[-1] - self.kumulatif[self.ilerleme]) - self.lidar_arka_dingil)

        if kalan < self.bitis:
            self._yayinla(0.0, True, "rota bitti", "BITTI rota tamamlandi")
            return
        if sapma > self.sapma_siniri:
            self._yayinla(0.0, True, f"rotadan sapti {sapma:.1f} m", f"SAPMA {sapma:.1f} m")
            return

        # İleri bakış noktası (rota sonunu geçmez)
        hedef_i = int(np.searchsorted(self.kumulatif, self.kumulatif[self.ilerleme] + self.ileri_bakis))
        hx, hy = self.yol[min(hedef_i, len(self.yol) - 1)]
        ham = self._aci(ax, ay, yaw, hx, hy)
        derece = max(-self.maks_derece, min(self.maks_derece, ham))
        self._yayinla(derece, False, self._sebep(ax, ay, yaw, hx, hy, ham),
                      f"TAKIP kalan {kalan:.1f} m sapma {sapma:.2f} m direksiyon {derece:+.1f} derece")

    def _aci(self, ax, ay, yaw, hx, hy):
        """Arka dingil (ax, ay, yaw) iken (hx, hy) noktasına giden çemberin teker açısı (derece, sola +)."""
        dx, dy = hx - ax, hy - ay
        # araç çerçevesine çevir (x ileri, y sol)
        yx = math.cos(yaw) * dx + math.sin(yaw) * dy
        yy = -math.sin(yaw) * dx + math.cos(yaw) * dy
        L = max(math.hypot(yx, yy), 0.5)
        egrilik = 2.0 * yy / (L * L)
        return math.degrees(math.atan(self.dingil * egrilik))

    def _sebep(self, ax, ay, yaw, hx, hy, derece):
        """Direksiyon neden çevrildi (sadece ekranda gösterilir). Açı üç paya ayrılır, en büyüğü yazılır:
        rotanın dönüşü (araç tam rotada olsaydı), aracın yana kayması, aracın yönünün sapması."""
        if abs(derece) < DUZ_DERECE:
            return ""
        i = self.ilerleme
        px, py = self.yol[i]
        tx, ty = self.yol[min(i + 2, len(self.yol) - 1)] - self.yol[max(i - 2, 0)]
        rota_yon = math.atan2(ty, tx)
        yan = math.cos(rota_yon) * (ay - py) - math.sin(rota_yon) * (ax - px)   # + = araç rotanın solunda
        rota_payi = self._aci(px, py, rota_yon, hx, hy)
        kayma_payi = self._aci(ax, ay, rota_yon, hx, hy) - rota_payi
        yon_payi = derece - rota_payi - kayma_payi
        return max(
            (rota_payi, f"rota {'sola' if derece > 0 else 'sağa'} dönüyor"),
            (kayma_payi, f"araç rotanın {abs(yan):.1f} m {'solunda' if yan > 0 else 'sağında'}, rotaya dönüyor"),
            (yon_payi, "aracın yönü rotadan sapmış, düzeltiyor"),
            key=lambda x: x[0] * derece)[1]


def main():
    rclpy.init()
    dugum = None
    try:
        dugum = RotaTakip()
        rclpy.spin(dugum)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(f"[rota_takip] HATA: {e}", flush=True)
    finally:
        if dugum is not None:
            dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
