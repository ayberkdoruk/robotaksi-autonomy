#!/usr/bin/env python3
"""SLAM kaydı sırasında 2 saniyede bir tek satır durum basar.

  [01:42] LiDAR 10.0 Hz ✓ | IMU 200 Hz ✓ | saat ✓ | disk 24 GB ✓

Sadece gösterir, hiçbir şeyi kapatmaz. Saat: mesajın zaman damgası ile bilgisayar saati
arasındaki fark (LiDAR iç saatini kullanırsa 2017 görünür, IMU ile eşleşmez).
"""

import shutil
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2

LIDAR_KONU = '/rslidar_points'
IMU_KONU = '/zed/zed_node/imu/data'
ARALIK = 2.0          # s: satır aralığı
ZED_BEKLEME = 60.0    # s: ZED'in açılması için beklenen süre
SAAT_SINIRI = 1.0     # s: damga ile bilgisayar saati arasındaki izin verilen fark
MIN_DISK_GB = 5.0


class KayitDurum(Node):
    def __init__(self):
        super().__init__('slam_kayit_durum')
        self.zed = self.declare_parameter('zed', True).value
        klasor = self.declare_parameter('kayit_klasoru', '').value
        self.disk_yolu = klasor.rsplit('/', 1)[0] if klasor else '/'
        self.kayit = bool(klasor)

        self.lidar_sayi = 0
        self.imu_sayi = 0
        self.lidar_fark = None
        self.imu_fark = None
        self.tamam_dendi = False
        self.baslangic = time.monotonic()
        self.onceki = self.baslangic

        # Nokta bulutu çözülmeden (raw) alınır: sadece başlıktaki zaman lazım.
        self.create_subscription(PointCloud2, LIDAR_KONU, self._lidar, qos_profile_sensor_data,
                                 raw=True)
        if self.zed:
            self.create_subscription(Imu, IMU_KONU, self._imu, qos_profile_sensor_data)
        self.create_timer(ARALIK, self._yaz)
        if self.kayit:
            self.get_logger().info(f'Kayit: {klasor}')
        else:
            self.get_logger().info('KAYIT KAPALI (kayit:=false): sadece durum gosteriliyor')

    def _simdi(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _lidar(self, veri):
        # CDR: 4 bayt başlık, sonra header.stamp (int32 sn, uint32 ns), little-endian
        sn, ns = struct.unpack_from('<iI', veri, 4)
        self.lidar_fark = self._simdi() - (sn + ns * 1e-9)
        self.lidar_sayi += 1

    def _imu(self, m):
        self.imu_fark = self._simdi() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        self.imu_sayi += 1

    def _yaz(self):
        simdi = time.monotonic()
        dt = simdi - self.onceki
        self.onceki = simdi
        gecen = simdi - self.baslangic
        lidar_hz, self.lidar_sayi = self.lidar_sayi / dt, 0
        imu_hz, self.imu_sayi = self.imu_sayi / dt, 0
        parcalar, sorun, uyarilar = [], False, []

        if lidar_hz > 0:
            parcalar.append(f'LiDAR {lidar_hz:4.1f} Hz ✓')
        else:
            parcalar.append('LiDAR YOK ✗')
            sorun = True
            if gecen > 10:
                uyarilar.append('LiDAR verisi yok: guc ve ethernet kablosu? '
                                '(sudo ufw allow in on enp109s0)')

        if self.zed:
            if imu_hz >= 150:
                parcalar.append(f'IMU {imu_hz:3.0f} Hz ✓')
            elif imu_hz > 0:
                parcalar.append(f'IMU {imu_hz:3.0f} Hz ⚠ dusuk')
            elif gecen < ZED_BEKLEME:
                parcalar.append(f'IMU bekleniyor ({ZED_BEKLEME - gecen:.0f} sn)')
                sorun = True
            else:
                parcalar.append('IMU YOK ✗')
                sorun = True
                uyarilar.append('ZED acilmadi: Ctrl+C yap, zed:=false ile yeniden ac '
                                '(kayit LiDAR ile alinir, ugrasma)')
        else:
            parcalar.append('IMU kapali (zed:=false)')

        farklar = [f for f in (self.lidar_fark, self.imu_fark if self.zed else None)
                   if f is not None]
        if not farklar:
            parcalar.append('saat ?')
        elif all(abs(f) < SAAT_SINIRI for f in farklar):
            parcalar.append('saat ✓')
        else:
            parcalar.append('saat ✗')
            sorun = True
            if self.lidar_fark is not None and abs(self.lidar_fark) >= SAAT_SINIRI:
                uyarilar.append(f'LiDAR zamani bilgisayardan {self.lidar_fark / 86400:.0f} gun '
                                'farkli. Kayda devam et, masada duzeltilir.')
            if self.zed and self.imu_fark is not None and abs(self.imu_fark) >= SAAT_SINIRI:
                uyarilar.append(f'IMU zamani bilgisayardan {self.imu_fark:.1f} sn farkli.')

        bos_gb = shutil.disk_usage(self.disk_yolu).free / 1e9
        if bos_gb >= MIN_DISK_GB:
            parcalar.append(f'disk {bos_gb:.0f} GB ✓')
        else:
            parcalar.append(f'disk {bos_gb:.1f} GB ✗')
            uyarilar.append('Diskte 5 GB\'tan az yer kaldi: kaydi bitir.')

        satir = f'[{int(gecen) // 60:02d}:{int(gecen) % 60:02d}] ' + ' | '.join(parcalar)
        if sorun or uyarilar:
            self.get_logger().warn(satir)
        else:
            self.get_logger().info(satir)
        for u in uyarilar:
            self.get_logger().warn('  -> ' + u)

        if not sorun and not self.tamam_dendi:
            self.tamam_dendi = True
            if self.kayit:
                self.get_logger().info(
                    '\n\n  ===== HER SEY TAMAM, KAYIT ALINIYOR =====\n'
                    '  1) 10 sn KIMILDAMADAN dur\n'
                    '  2) Duz bir yerde 2-3 kez hafifce hizlan / yavasla\n'
                    '  3) Yurume hizinda tur at, donuslerde daha yavas\n'
                    '  4) Turu BASLADIGIN YERDE, ayni yone bakarak bitir (+10-20 m daha gec)\n'
                    '  5) Sonda 10 sn dur, sonra Ctrl+C\n')


def main():
    rclpy.init()
    dugum = KayitDurum()
    try:
        rclpy.spin(dugum)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
