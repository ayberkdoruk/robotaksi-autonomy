"""28 Kasım kaydında araç hareket ederken konum bulma ve izleme."""

import math
from pathlib import Path
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
import rclpy
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import yaml


def test_hareketli_baslangic(tmp_path):
    ad = '2026-11-28_16-58-53_slam_ikinci-kayit'
    kayit = Path.home() / 'robotaksi_kayitlar' / ad
    harita = Path.home() / 'robotaksi_haritalar' / (ad + '_imu')
    if not (any(kayit.glob('*.mcap')) and (harita / 'harita.pcd').is_file()
            and (harita / 'traj_lidar.txt').is_file()):
        pytest.skip('28 Kasım LiDAR kaydı veya GLIM haritası yok')

    iz = np.loadtxt(harita / 'traj_lidar.txt')
    oku = rosbag2_py.SequentialReader()
    oku.open(rosbag2_py.StorageOptions(uri=str(kayit), storage_id='mcap'),
             rosbag2_py.ConverterOptions('', ''))
    oku.set_filter(rosbag2_py.StorageFilter(topics=['/rslidar_points']))
    bas = oku.get_metadata().starting_time.nanoseconds + 33_570_000_000
    oku.seek(bas)

    # Araç konularından ve çalışan diğer düğümlerden yalıt.
    alan = '/test_' + uuid4().hex
    paket = Path(get_package_share_directory('rota_surus'))
    ayar = yaml.safe_load((paket / 'config/rota_params.yaml').read_text())['lokalizasyon']
    ayar['ros__parameters'].update(harita_dosyasi=str(harita / 'harita.pcd'),
                                  baslangic_x=10.644, baslangic_y=0.333,
                                  baslangic_z=-0.628, baslangic_yaw=-0.0209)
    dosya = tmp_path / 'ayar.yaml'
    dosya.write_text(yaml.safe_dump({alan + '/lokalizasyon': ayar}))
    komut = [str(Path(get_package_prefix('rota_surus')) / 'lib/rota_surus/lokalizasyon_node'),
             '--ros-args', '--params-file', str(dosya), '-r', '__ns:=' + alan]
    for konu in ('rslidar_points', 'initialpose', 'tf', 'lokalizasyon/poz',
                 'lokalizasyon/durum', 'lokalizasyon/harita'):
        komut += ['-r', f'/{konu}:={alan}/{konu}']

    pozlar, durumlar = [], []
    rclpy.init(args=[])
    n = rclpy.create_node('kayit', namespace=alan)

    def bekle(son):
        while (kalan := son - time.monotonic()) > 0:
            rclpy.spin_once(n, timeout_sec=kalan)

    try:
        lidar = n.create_publisher(PointCloud2, 'rslidar_points', 2)
        poz = n.create_subscription(PoseStamped, 'lokalizasyon/poz',
                                    lambda p: pozlar.append((time.monotonic(), p)), 100)
        durum = n.create_subscription(String, 'lokalizasyon/durum', lambda m: durumlar.append(m.data), 100)
        with subprocess.Popen(komut) as surec:
            try:
                son = time.monotonic() + 10
                while not (lidar.get_subscription_count() and poz.get_publisher_count()
                           and durum.get_publisher_count()):
                    assert surec.poll() is None and time.monotonic() < son, 'Düğüm hazır değil'
                    bekle(time.monotonic() + 0.05)

                _, veri, t0 = oku.read_next()
                ilk = time.monotonic()
                lidar.publish(veri)
                sayi = 1
                while oku.has_next():
                    _, veri, t = oku.read_next()
                    if t >= bas + 8_000_000_000:
                        break
                    bekle(ilk + (t - t0) * 1e-9)
                    lidar.publish(veri)
                    sayi += 1
                bekle(ilk + 8.5)
                assert surec.poll() is None
            finally:
                surec.terminate()
    finally:
        n.destroy_node()
        rclpy.shutdown()

    assert sayi == 80
    assert durumlar and all(d.startswith('TAMAM') for d in durumlar), durumlar
    assert len(pozlar) >= 0.9 * sayi
    assert pozlar[0][0] - ilk < 0.5
    for _, p in pozlar:
        t = p.header.stamp.sec + p.header.stamp.nanosec * 1e-9
        damga, x, y = iz[np.argmin(abs(iz[:, 0] - t)), :3]
        assert abs(damga - t) < 0.02
        assert math.hypot(p.pose.position.x - x, p.pose.position.y - y) < 0.30
