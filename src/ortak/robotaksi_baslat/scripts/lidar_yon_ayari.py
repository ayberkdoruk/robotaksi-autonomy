#!/usr/bin/env python3
"""LiDAR'ın takılış açısını ölçer ve sürücü ayarına (config/lidar_surucu.yaml) kaydeder.

  ros2 run robotaksi_baslat lidar_yon_ayari

LiDAR sürücüsü robotaksi başlatıcılarından biriyle açık olmalı (lidar_surus.launch.py,
lidar_sistem.launch.py ya da Kontrol Merkezi). İki ölçüm yapar:
  1) Zemin: araç düz zeminde, önü ~10 m boş -> öne / yana eğiklik (pitch / roll)
  2) Hedef: bir kişi / koni aracın ORTA ÇİZGİSİNDE 5-10 m önde -> sağa / sola dönüklük (yaw)
Bulunan düzeltme sürücünün şu an kullandığı açıların üstüne eklenir. Kaydettikten sonra
sürücü yeniden başlatılmalı. Yeniden çalıştırınca düzeltme ~0 çıkmalı.
"""

import math
import os
import re
import subprocess
import sys
import time

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

PAKET = get_package_share_directory('robotaksi_baslat')
AYAR = os.path.realpath(os.path.join(PAKET, 'config', 'lidar_surucu.yaml'))
OLCULER = os.path.join(PAKET, 'config', 'arac_olculeri.yaml')
TOPIC = '/rslidar_points'


# ---------- dönüş matrisleri (rs_driver ile aynı sıra: R = Rz(yaw) Ry(pitch) Rx(roll)) ----------
def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def matris(roll, pitch, yaw):
    return _rz(yaw) @ _ry(pitch) @ _rx(roll)


def acilar(r):
    """R = Rz Ry Rx -> (roll, pitch, yaw) radyan"""
    pitch = -math.asin(max(-1.0, min(1.0, r[2, 0])))
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def hizala(n):
    """n birim vektörünü +z'ye çeviren en küçük dönüş (Rodrigues)"""
    z = np.array([0.0, 0.0, 1.0])
    eksen = np.cross(n, z)
    s = np.linalg.norm(eksen)
    if s < 1e-9:
        return np.eye(3)
    k = eksen / s
    a = math.atan2(s, float(n @ z))
    km = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * km + (1 - math.cos(a)) * km @ km


# ---------- ayar dosyası ----------
def ayar_oku():
    with open(AYAR) as f:
        d = yaml.safe_load(f)['lidar'][0]['driver']
    return tuple(float(d.get(k, 0.0)) for k in ('roll', 'pitch', 'yaw'))


def ayar_yaz(roll, pitch, yaw):
    with open(AYAR) as f:
        metin = f.read()
    for ad, deger in (('roll', roll), ('pitch', pitch), ('yaw', yaw)):
        metin, n = re.subn(rf'^(\s*){ad}:.*$',
                           lambda m: f'{m.group(1)}{ad}: {deger:.5f}'.ljust(22) +
                           f'# derece: {math.degrees(deger):.2f}',
                           metin, count=1, flags=re.M)
        if n != 1:
            sys.exit(f'HATA: {AYAR} icinde "{ad}:" satiri bulunamadi.')
    with open(AYAR, 'w') as f:
        f.write(metin)


def _program(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return f.read().split(b'\0')[0].decode(errors='replace')
    except OSError:
        return ''


def surucunun_acilari():
    """Çalışan sürücünün kullandığı açılar. Sürücü bizim ayar dosyamızla açılmadıysa 0."""
    try:
        pid = subprocess.run(['pgrep', '-f', 'rslidar_sdk_node'], capture_output=True,
                             text=True).stdout.split()
    except FileNotFoundError:
        pid = []
    pid = [p for p in pid if _program(p).endswith('rslidar_sdk_node')]
    if not pid:
        print('UYARI: rslidar_sdk_node bu bilgisayarda calismiyor gibi. Olcum, bulutun\n'
              '       donmemis oldugu varsayilarak yapilacak.')
        return (0.0, 0.0, 0.0)
    with open(f'/proc/{pid[0]}/cmdline', 'rb') as f:
        komut = f.read().replace(b'\0', b' ').decode(errors='replace')
    if 'lidar_surucu.yaml' not in komut:
        print('UYARI: surucu robotaksi ayariyla (lidar_surucu.yaml) acilmamis, bulut donmuyor.\n'
              '       Kaydettikten sonra surucuyu lidar_surus.launch.py / Kontrol Merkezi ile acin.')
        return (0.0, 0.0, 0.0)
    # Dosya sürücü açıldıktan sonra değiştiyse sürücü eski açılarla çalışıyordur
    with open(f'/proc/{pid[0]}/stat') as f:
        baslangic_tik = int(f.read().rsplit(')', 1)[1].split()[19])
    with open('/proc/stat') as f:
        acilis = next(int(s.split()[1]) for s in f if s.startswith('btime'))
    baslangic = acilis + baslangic_tik / os.sysconf('SC_CLK_TCK')
    if os.path.getmtime(AYAR) > baslangic + 1.0:
        sys.exit('HATA: lidar_surucu.yaml surucu acildiktan SONRA degismis; surucu eski acilarla\n'
                 '      calisiyor. Launch\'i (ya da Kontrol Merkezi\'nde surucuyu) yeniden baslatin,\n'
                 '      sonra bunu tekrar calistirin.')
    return ayar_oku()


# ---------- ölçüm ----------
def bulut_topla(sure):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    rclpy.init()
    node = rclpy.create_node('lidar_yon_ayari')
    parcalar = []

    def geldi(m):
        p = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True)
        parcalar.append(np.asarray(p, dtype=np.float64))

    node.create_subscription(PointCloud2, TOPIC, geldi, qos_profile_sensor_data)
    bitis = time.monotonic() + sure
    while time.monotonic() < bitis:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not parcalar:
        sys.exit(f'HATA: {sure:.0f} sn icinde {TOPIC} gelmedi. LiDAR / surucu acik mi?\n'
                 f'      ros2 topic hz {TOPIC}')
    return np.vstack(parcalar), len(parcalar)


def zemin_bul(p):
    """Aracın önündeki zemin düzlemi: (birim normal n (n_z > 0), d) ile n·p + d = 0"""
    a = p[(p[:, 0] > 1.0) & (p[:, 0] < 12.0) & (np.abs(p[:, 1]) < 5.0) & (p[:, 2] < 0.3)]
    if len(a) < 500:
        sys.exit('HATA: aracin onunde yeterince zemin noktasi yok (onu bos, duz bir yer mi?).')
    rng = np.random.default_rng(0)
    ornek = a[rng.choice(len(a), min(len(a), 30000), replace=False)]
    en_iyi, en_cok = None, 0
    for _ in range(400):
        u = ornek[rng.choice(len(ornek), 3, replace=False)]
        n = np.cross(u[1] - u[0], u[2] - u[0])
        uz = np.linalg.norm(n)
        if uz < 1e-6:
            continue
        n /= uz
        if abs(n[2]) < math.cos(math.radians(25)):   # duvar değil, yer
            continue
        sayi = int(np.count_nonzero(np.abs((ornek - u[0]) @ n) < 0.05))
        if sayi > en_cok:
            en_iyi, en_cok = (n, u[0]), sayi
    if en_iyi is None:
        sys.exit('HATA: zemin duzlemi bulunamadi.')
    n, nokta = en_iyi
    ic = a[np.abs((a - nokta) @ n) < 0.05]
    merkez = ic.mean(axis=0)
    n = np.linalg.svd(ic - merkez, full_matrices=False)[2][2]   # en küçük kareler
    if n[2] < 0:
        n = -n
    return n, -float(n @ merkez), len(ic), len(a)


def hedef_bul(p, yukseklik):
    """Düzeltilmiş bulutta önde, yerden 0.3-2.2 m yüksekliğindeki en yakın nesne."""
    h = p[:, 2] + yukseklik
    aci = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    a = p[(h > 0.3) & (h < 2.2) & (p[:, 0] > 1.5) & (p[:, 0] < 15.0) & (np.abs(aci) < 35.0)]
    if len(a) < 30:
        return None
    xy = a[:, :2]
    sira = np.argsort(np.hypot(xy[:, 0], xy[:, 1]))
    for i in sira[:: max(1, len(sira) // 500)]:
        yakin = np.linalg.norm(xy - xy[i], axis=1) < 0.5
        if np.count_nonzero(yakin) >= 30:
            merkez = xy[yakin].mean(axis=0)
            kume = xy[np.linalg.norm(xy - merkez, axis=1) < 0.6]
            return kume.mean(axis=0), len(kume), float(np.ptp(kume[:, 1]))
    return None


def evet(soru):
    return input(f'{soru} [e/h] ').strip().lower() in ('e', 'evet', 'y')


def main():
    with open(OLCULER) as f:
        o = yaml.safe_load(f) or {}
    lidar_h = float(o.get('lidar_yukseklik', 0.0))
    # Aracın orta çizgisi LiDAR'ın bu kadar solunda (sağdaysa eksi)
    orta = (float(o.get('lidar_sol_kenar', 0.0)) - float(o.get('lidar_sag_kenar', 0.0))) / 2.0

    print(f'Ayar dosyasi: {AYAR}')
    simdiki = surucunun_acilari()
    print('Surucunun su an kullandigi duzeltme (derece): roll %.2f  pitch %.2f  yaw %.2f\n'
          % tuple(math.degrees(a) for a in simdiki))

    # 1) Zemin -> roll / pitch
    input('1) ZEMIN: araci DUZ bir zemine koyun, onundeki ~10 m bos olsun. Hazirsa Enter...')
    p, tur = bulut_topla(2.0)
    n, d, ic, top = zemin_bul(p)
    burun = math.degrees(math.atan2(-n[0], n[2]))
    yan = math.degrees(math.atan2(-n[1], n[2]))
    print(f'   {tur} tarama, zemin noktasi {ic}/{top}')
    print(f'   LiDAR on tarafi {abs(burun):.2f} derece {"ASAGI" if burun > 0 else "YUKARI"} egik')
    print(f'   LiDAR {abs(yan):.2f} derece {"SOLA" if yan > 0 else "SAGA"} yatik')
    print(f'   LiDAR yerden {d:.2f} m yuksekte (arac_olculeri.yaml: {lidar_h:.2f} m)')
    if lidar_h > 0 and abs(d - lidar_h) > 0.10:
        print('   UYARI: olculen yukseklik arac_olculeri.yaml\'dakinden 10 cm\'den fazla farkli.\n'
              '          Zemin egik olabilir ya da lidar_yukseklik yanlis yazilmis.')
    duzelt = hizala(n)

    # 2) Hedef -> yaw
    print()
    yaw_duzelt = 0.0
    while True:
        if not evet('2) HEDEF: bir kisi / koni aracin ORTA CIZGISINDE 5-10 m onde duruyor mu?\n'
                    '   (h = sag / sol donuklugu olcmeden gec)'):
            print('   Sag / sol donukluk olculmedi, simdiki deger korunuyor.')
            break
        p, _ = bulut_topla(1.0)
        q = p @ duzelt.T
        sonuc = hedef_bul(q, d)
        if sonuc is None:
            print('   Onde 0.3-2.2 m yuksekliginde nesne bulunamadi. Tekrar deneyin.')
            continue
        (x, y), sayi, genislik = sonuc
        r = math.hypot(x, y)
        olculen = math.atan2(y, x)
        istenen = math.atan2(orta, math.sqrt(max(r * r - orta * orta, 1e-6)))
        print(f'   Bulunan nesne: {r:.1f} m ileride, {math.degrees(olculen):+.1f} derece '
              f'(+ sol), {sayi} nokta, {genislik:.2f} m genis')
        if r < 4.0:
            print('   UYARI: hedef yakin; 5-10 m daha dogru olcer.')
        if not evet('   Bu sizin hedefiniz mi?'):
            print('   Hedefin onundeki / yakinindaki baska nesneleri kaldirip tekrar deneyin.')
            continue
        yaw_duzelt = istenen - olculen
        print(f'   LiDAR {abs(math.degrees(yaw_duzelt)):.2f} derece '
              f'{"SAGA" if yaw_duzelt < 0 else "SOLA"} donuk')
        break

    # Sonuç: yeni = düzeltme · şimdiki
    yeni = acilar(_rz(yaw_duzelt) @ duzelt @ matris(*simdiki))
    print('\nYeni duzeltme (derece): roll %.2f  pitch %.2f  yaw %.2f'
          % tuple(math.degrees(a) for a in yeni))
    fark = max(abs(math.degrees(a - b)) for a, b in zip(yeni, simdiki))
    if fark < 0.3:
        print('Fark 0.3 dereceden kucuk: LiDAR zaten duz goruluyor, kaydetmeye gerek yok.')
        if not evet('Yine de kaydedilsin mi?'):
            return
    elif not evet(f'{AYAR} dosyasina kaydedilsin mi?'):
        print('Kaydedilmedi.')
        return
    ayar_yaz(*yeni)
    print('Kaydedildi. Simdi launch\'i (ya da Kontrol Merkezi\'nde LiDAR surucusunu) yeniden\n'
          'baslatin ve bunu bir kez daha calistirin: duzeltme 0\'a yakin cikmali.\n'
          'Kalici olmasi icin dosyayi git\'e commit edin.')


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print('\nIptal edildi.')
