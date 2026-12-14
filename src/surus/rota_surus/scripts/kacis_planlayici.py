#!/usr/bin/env python3
"""20 Hz kaçış önerisi. Önizleme yalnız /kacis/komut yayınlar."""

import math
import time
from dataclasses import fields
from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from robotaksi_msgs.msg import (AcilKalkan, EngelDurumu, KameraAlanDurumu, OdometriDurumu,
                                RotaKomutu, SinifliNesneDizisi)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from rota_surus.geometri import Referans, donus, rota_oku
from rota_surus.kacis import Ayarlar, Karar, Planlayici
from rota_surus.veri import Taramalar, cisimleri_cevir, kopuk, poz_oku


class KacisPlanlayici(Node):
    def __init__(self):
        super().__init__('kacis_planlayici')

        def ayar(ad, deger):
            return self.declare_parameter(ad, deger, ParameterDescriptor(read_only=True)).value

        self.a = Ayarlar(**{f.name: ayar(f.name, f.default) for f in fields(Ayarlar)})
        self.onizleme = ayar('onizleme', True)
        mod = ayar('mod', 'duz')
        if mod not in ('duz', 'rota'):
            raise ValueError('mod duz veya rota olmalı')
        self.rota = Referans(rota_oku(ayar('rota_dosyasi', ''))) if mod == 'rota' else None
        self.aktif = False
        self.son = {}
        kaynaklar = {
            'liste': (SinifliNesneDizisi, '/algilama/sinifli_nesneler'),
            'bulut': (PointCloud2, '/nesne/zemin_disi'),
            'kalkan': (AcilKalkan, '/engel/acil_kalkan'),
            'engel': (EngelDurumu, '/engel/durum'),
        }
        if self.rota:
            kaynaklar['poz'] = (PoseStamped, '/lokalizasyon/poz')
            self.create_subscription(String, '/lokalizasyon/durum', partial(self._al, 'lok'), 1)
        else:
            kaynaklar['poz'] = (Odometry, '/nesne/odometri')
            kaynaklar['icp'] = (OdometriDurumu, '/nesne/odometri_durum')
        self.kareler = Taramalar(kaynaklar)
        self._sifirla()
        for ad, (tip, konu) in kaynaklar.items():
            self.create_subscription(tip, konu, partial(self._al, ad), 2)
        self.create_subscription(KameraAlanDurumu, '/zed_alan/durum', partial(self._al, 'zed'), 1)
        self.create_subscription(String, '/mutex_node/durum', self._mutex, 1)
        konu = '/kacis/komut' if self.onizleme else '/rota/komut'
        self.komut_pub = self.create_publisher(RotaKomutu, konu, 1)
        self.durum_pub = self.create_publisher(String, '/kacis/durum', 1)
        self.yol_pub = self.create_publisher(Path, '/kacis/yol', 1)
        self.ref_pub = self.create_publisher(Path, '/kacis/referans', 1)
        self.kutu_pub = self.create_publisher(MarkerArray, '/kacis/gecilen', 1)
        self.create_timer(0.05, self._tur)
        self.get_logger().info(f'Kaçış planlayıcı ({mod}) → {konu}')

    def _sifirla(self):
        self.motor = Planlayici(self.a, self.rota)
        self._geometri = None
        self.donem = None
        self.onceki = None
        self.kesildi = False
        self.lok_tamam = False
        self.referans_var = False

    def _al(self, ad, msg):
        t = time.monotonic()
        self.son[ad] = (msg, t)
        # KAYIP ve TAMAM iki karar turu arasında peş peşe gelebilir.
        if ad == 'lok' and not msg.data.startswith('TAMAM'):
            self.kareler.temizle()
            self._geometri = None
            if self.lok_tamam:
                self.motor = Planlayici(self.a, self.rota)
                self.onceki = None
                self.lok_tamam = False
        if ad in self.kareler.kaynaklar:
            self.kareler.ekle(ad, msg, t)

    def _mutex(self, msg):
        aktif = not msg.data.startswith('BEKLIYOR')
        if aktif != self.aktif:
            self._sifirla()
            self.aktif = aktif
        self._al('mutex', msg)

    def _karar(self, simdi):
        self.referans_var = False
        if self.kesildi:
            return Karar('KACIS_DUR', 'Konum kesildi, sürüş izni sıfırlanmalı')
        if self.rota and 'lok' in self.son and not self.son['lok'][0].data.startswith('TAMAM'):
            return Karar('ROTA_DUR', 'konum yok: ' + self.son['lok'][0].data)
        for ad in ['mutex', 'engel', 'kalkan', 'liste', 'bulut', 'poz', 'lok' if self.rota else 'icp']:
            if ad not in self.son or simdi - self.son[ad][1] > self.a.zaman_asimi:
                return Karar('VERI_YOK', f'{ad} bekleniyor')
        if simdi - self.kareler.zaman > self.a.zaman_asimi:
            return Karar('VERI_YOK', 'Aynı taramaya ait veriler bekleniyor')
        k = self.kareler.son
        if any(k[ad].header.frame_id != 'rslidar' for ad in ('liste', 'bulut', 'engel', 'kalkan')):
            return Karar('VERI_YOK', 'LiDAR çerçevesi uyuşmuyor')
        if self.rota:
            if k['poz'].header.frame_id != 'harita':
                return Karar('ROTA_DUR', 'Harita çerçevesi uyuşmuyor')
            poz = poz_oku(k['poz'].pose)
            self.lok_tamam = True
            donem = 0
        else:
            odom = k['poz']
            if (not k['icp'].gecerli or not self.son['icp'][0].gecerli
                    or odom.header.frame_id != 'lidar_odom' or odom.child_frame_id != 'rslidar'):
                return Karar('VERI_YOK', 'Odometri geçersiz')
            poz = poz_oku(odom.pose.pose)
            donem = k['icp'].donem
        sicrama = kopuk(self.a, self.onceki, poz, 0 if self.rota else self.donem, donem)
        self.donem = donem
        self.onceki = poz
        if sicrama:
            self.motor = Planlayici(self.a, self.rota)
            self.kesildi = self.aktif and not self.onizleme
            if self.onizleme or self.kesildi:
                sebep = 'Harita konumu sıçradı' if self.rota else 'Odometri sıfırlandı veya sıçradı'
                return Karar('KACIS_DUR', sebep)
        if not self.rota and self.son['icp'][0].donem != donem:
            return Karar('KACIS_DUR', 'Odometri sıfırlandı veya sıçradı')
        if k['engel'].kor or self.son['engel'][0].kor:
            return Karar('VERI_YOK', 'LiDAR kör')
        if not k['kalkan'].gecerli or not self.son['kalkan'][0].gecerli:
            return Karar('VERI_YOK', 'Direksiyon verisi geçersiz')
        self.referans_var = self.onizleme
        if ('zed' not in self.son or simdi - self.son['zed'][1] > self.a.zaman_asimi
                or self.son['zed'][0].kor or not k['liste'].kamera_gecerli
                or not self.son['liste'][0].kamera_gecerli):
            if self.onizleme:
                self.motor.konum(poz)
            return Karar('VERI_YOK', 'ZED kör veya veri eksik')
        # 20 Hz karar döngüsünde aynı 10 Hz taramanın yalnız geometrisi sabit.
        if self._geometri is not None and self._geometri[0] is k:
            _, cisimler, noktalar = self._geometri
        else:
            cisimler = cisimleri_cevir(k['liste'].nesneler, poz)
            bulut = read_points_numpy(k['bulut'], field_names=['x', 'y']).reshape(-1, 2)
            if not np.isfinite(bulut).all():
                return Karar('VERI_YOK', 'Geçersiz LiDAR noktaları')
            noktalar = bulut @ donus(poz[2]).T + poz[:2]
            self._geometri = k, cisimler, noktalar
        if not self.onizleme and not self.aktif:
            return Karar('BEKLIYOR', 'Sürüş izni bekleniyor')
        return self.motor.tur(
            poz, cisimler, noktalar, simdi,
            acil=k['kalkan'].acil_engel_var or self.son['kalkan'][0].acil_engel_var,
            konumsuz_yaya=k['liste'].konumsuz_yaya or self.son['liste'][0].konumsuz_yaya,
            zed_dur=self.son['zed'][0].nesne_var,
            tabela=self.son['mutex'][0].data.startswith('TABELA_DUR'))

    def _tur(self):
        try:
            karar = self._karar(time.monotonic())
        except (ValueError, IndexError, AssertionError, TypeError, ArithmeticError) as exc:
            self.referans_var = False
            karar = Karar('VERI_YOK', f'Geçersiz ölçüm: {exc}')
        header = Header(frame_id='rslidar', stamp=self.get_clock().now().to_msg())
        self.komut_pub.publish(RotaKomutu(header=header, direksiyon_derece=float(karar.derece),
                                         dur=karar.dur, sebep=karar.sebep,
                                         kacis_durumu=karar.durum))
        self.durum_pub.publish(String(data=f'{karar.durum} {karar.sebep}'.strip()))
        self._gorsel(header, karar)

    def _gorsel(self, header, karar):
        # RViz'in sabit çerçevesi rslidar. Dünya profilini yalnız çizim için geri döndür.
        motor = self.motor
        gecerli = self.onceki is not None and karar.durum not in ('VERI_YOK', 'KACIS_DUR', 'ROTA_DUR', 'BEKLIYOR')
        referans_var = gecerli or self.referans_var
        if referans_var:
            poz = self.onceki
            matris = donus(poz[2])
        for pub, profil in ((self.ref_pub, None), (self.yol_pub, motor.profil)):
            if not pub.get_subscription_count():
                continue
            yol = Path(header=header)
            if referans_var and motor.ref is not None and (pub == self.ref_pub or (gecerli and profil)):
                son = max(motor.s + 20., profil.son if profil else 0.)
                xy = (motor.yol(son, profil) - poz[:2]) @ matris
                for x, y in xy:
                    ps = PoseStamped(header=header)
                    ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                    ps.pose.orientation.w = 1.
                    yol.poses.append(ps)
            pub.publish(yol)
        if not self.kutu_pub.get_subscription_count():
            return
        kutular = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
        if gecerli:
            for i, (c, _) in enumerate(motor.gecilen):
                x, y = (c.xy - poz[:2]) @ matris
                if math.hypot(x, y) > 20:
                    continue
                m = Marker(header=header, ns='gecilen', id=i, type=Marker.CUBE)
                m.pose.position.x, m.pose.position.y = float(x), float(y)
                m.pose.orientation.z = math.sin((c.yon - poz[2]) / 2)
                m.pose.orientation.w = math.cos((c.yon - poz[2]) / 2)
                m.scale.x, m.scale.y = map(float, 2 * c.yari_boy)
                m.scale.z = 0.4
                m.color.r = m.color.g = m.color.b = 0.5
                m.color.a = 0.65
                m.lifetime.nanosec = 500000000
                kutular.markers.append(m)
        self.kutu_pub.publish(kutular)


def main():
    rclpy.init()
    node = KacisPlanlayici()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
