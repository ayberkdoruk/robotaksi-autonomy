#!/usr/bin/env python3
"""GLIM çıktısından sürüşte kullanılacak haritayı hazırlar.

  ros2 run rota_surus harita_hazirla ~/robotaksi_haritalar/<kayit>_imu [--kayit <rosbag klasoru>]

Kayıttaki her LiDAR taramasını GLIM'in bulduğu konumla (traj_lidar.txt) haritaya yerleştirir,
aracın kendi gövdesini keser, seyreltir. Harita klasörüne yazar:
  harita.pcd          : nokta bulutu (harita çerçevesi = GLIM dünyası, z yukarı)
  harita_bilgi.yaml   : başlangıç konumu (kaydın ilk konumu), zemin yüksekliği, nokta sayısı
  iz.txt              : kayıttaki sürüşün izi (x y), arayüzde gösterilir

Kayıt klasörü verilmezse harita klasörünün adından bulunur: <kayit>_imu -> ~/robotaksi_kayitlar/<kayit>
"""

import argparse
import math
import os
import re
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, PointField

KAYIT_KLASORU = os.path.expanduser("~/robotaksi_kayitlar")
# Aracın kendi gövdesi (LiDAR çerçevesi, x ileri): GLIM ayarındaki kesme kutusuyla aynı
GOVDE_MIN = np.array([-2.2, -0.75, -1.05])
GOVDE_MAX = np.array([0.7, 0.75, 1.0])
MIN_MESAFE, MAKS_MESAFE = 1.0, 40.0
VOKSEL = 0.15          # m: harita çözünürlüğü
ESLESME = 0.02         # s: tarama zamanı ile iz zamanı arasındaki izin verilen fark


def dondurme(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def seyrelt(p, voksel):
    if len(p) == 0:
        return p
    # Tek sayı ile sıralarken x, y, z önceliğini ve hücredeki ilk noktayı koru.
    hucre = np.floor(p.T / voksel).astype(np.int64, order="C")
    hucre -= hucre.min(axis=1, keepdims=True)
    anahtar = np.ravel_multi_index(hucre, hucre.max(axis=1) + 1)
    _, ilk = np.unique(anahtar, return_index=True)
    return p[ilk]


def bulut_xyz(m):
    alan = {f.name: f.offset for f in m.fields if f.datatype == PointField.FLOAT32 and f.count == 1}
    if not all(ad in alan and alan[ad] + 4 <= m.point_step for ad in "xyz"):
        raise ValueError("Nokta bulutunda geçerli FLOAT32 x, y, z alanları yok")
    if m.row_step < m.width * m.point_step or len(m.data) != m.row_step * m.height:
        raise ValueError("Geçersiz nokta bulutu satır boyutu")
    if not m.width or not m.height:
        return np.empty((0, 3), dtype=np.float32)
    # Satır sonunda dolgu olabilir. Yalnız sonlu noktaları seçerken kopyala.
    x, y, z = (np.ndarray((m.height, m.width), dtype=">f4" if m.is_bigendian else "<f4",
                          buffer=m.data, offset=alan[ad], strides=(m.row_step, m.point_step)) for ad in "xyz")
    tut = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    return np.column_stack((x[tut], y[tut], z[tut]))


def pcd_yaz(yol, p):
    p = p.astype(np.float32)
    baslik = ("# .PCD v0.7 - robotaksi harita\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
              f"COUNT 1 1 1\nWIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(p)}\n"
              "DATA binary\n")
    gecici = yol + ".tmp"
    with open(gecici, "wb") as f:
        f.write(baslik.encode("ascii"))
        f.write(p.tobytes())
    os.replace(gecici, yol)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("harita", help="GLIM çıktı klasörü (traj_lidar.txt içeren)")
    ap.add_argument("--kayit", help="rosbag klasörü (verilmezse addan bulunur)")
    a = ap.parse_args()

    harita = os.path.abspath(os.path.expanduser(a.harita))
    iz_dosyasi = os.path.join(harita, "traj_lidar.txt")
    if not os.path.exists(iz_dosyasi):
        sys.exit(f"HATA: {iz_dosyasi} yok (GLIM çıktısı değil mi?)")
    kayit = a.kayit or os.path.join(KAYIT_KLASORU, re.sub(r"_(imu|lidar)$", "", os.path.basename(harita)))
    if not os.path.isdir(kayit):
        sys.exit(f"HATA: kayıt bulunamadı: {kayit}  (--kayit ile verin)")

    iz = np.loadtxt(iz_dosyasi)
    if iz.ndim != 2 or iz.shape[1] < 8:
        sys.exit("HATA: traj_lidar.txt boş ya da bozuk")
    print(f"İz: {len(iz)} konum | Kayıt: {kayit}", flush=True)

    okuyucu = rosbag2_py.SequentialReader()
    okuyucu.open(rosbag2_py.StorageOptions(uri=kayit), rosbag2_py.ConverterOptions("", ""))
    okuyucu.set_filter(rosbag2_py.StorageFilter(topics=["/rslidar_points"]))

    birikim, parcalar, kullanilan, toplam = None, [], 0, 0
    while okuyucu.has_next():
        _, veri, _ = okuyucu.read_next()
        m = deserialize_message(veri, PointCloud2)
        toplam += 1
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        i = int(np.searchsorted(iz[:, 0], t))
        aday = [j for j in (i - 1, i) if 0 <= j < len(iz)]
        j = min(aday, key=lambda k: abs(iz[k, 0] - t))
        if abs(iz[j, 0] - t) > ESLESME:
            continue
        p = bulut_xyz(m)
        x, y = p[:, 0], p[:, 1]
        r = np.sqrt(x * x + y * y)
        x, y, z = p.T.astype(np.float64, order="C")
        govde = ((x > GOVDE_MIN[0]) & (x < GOVDE_MAX[0]) &
                 (y > GOVDE_MIN[1]) & (y < GOVDE_MAX[1]) &
                 (z > GOVDE_MIN[2]) & (z < GOVDE_MAX[2]))
        p = p[~govde & (r > MIN_MESAFE) & (r < MAKS_MESAFE)]
        p = seyrelt(p, VOKSEL)
        R = dondurme(*iz[j, 4:8])
        parcalar.append(p @ R.T + iz[j, 1:4])
        kullanilan += 1
        if len(parcalar) >= 40:          # bellek şişmesin: arada seyrelt
            birikim = seyrelt(np.vstack(([birikim] if birikim is not None else []) + parcalar), VOKSEL)
            parcalar = []
            print(f"  {kullanilan}/{toplam} tarama, harita {len(birikim)} nokta", flush=True)
    if parcalar:
        birikim = seyrelt(np.vstack(([birikim] if birikim is not None else []) + parcalar), VOKSEL)
    if birikim is None or len(birikim) == 0:
        sys.exit("HATA: hiç tarama eşleşmedi (iz ile kayıt aynı mı?)")

    pcd_yaz(os.path.join(harita, "harita.pcd"), birikim)

    # Zemin: başlangıçtaki LiDAR'ın altında, en alçak noktaların yoğunlaştığı yükseklik
    x0, y0, z0 = iz[0, 1:4]
    yakin = birikim[np.hypot(birikim[:, 0] - x0, birikim[:, 1] - y0) < 8.0]
    zemin_z = float(np.percentile(yakin[:, 2], 10)) if len(yakin) else float(z0 - 1.0)
    qx, qy, qz, qw = iz[0, 4:8]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    with open(os.path.join(harita, "harita_bilgi.yaml"), "w", encoding="utf-8") as f:
        f.write("# harita_hazirla.py yazdı\n")
        f.write(f"kayit: {kayit}\n")
        f.write(f"nokta_sayisi: {len(birikim)}\n")
        f.write(f"zemin_z: {zemin_z:.3f}\n")
        f.write(f"baslangic: {{x: {x0:.3f}, y: {y0:.3f}, z: {z0:.3f}, yaw: {yaw:.4f}}}\n")
    np.savetxt(os.path.join(harita, "iz.txt"), iz[:, 1:3], fmt="%.3f")
    print(f"TAMAM: {len(birikim)} nokta, {kullanilan}/{toplam} tarama -> {harita}/harita.pcd", flush=True)


if __name__ == "__main__":
    main()
