#!/usr/bin/env python3
"""ESKİ (tek byte) Teensy firmware'i için seri yazıcı: serial_comm_node'un yerine (seri:=eski).

Araçta RC kumanda (RadioLink T8FB) Teensy'ye bağlı ve firmware eski tek byte protokolü kullanıyor
(teensy_gomulu_duzeltilmis.ino). Manuel / otonom seçimini Teensy, kumandanın SWA (CH7)
anahtarından yapar; bilgisayarın byte'ları yalnızca OTONOM'da uygulanır:
    201 = gaz   202 = fren   25..165 = direksiyon   204 = vites durumunu ters çevir

VİTES: araçtaki firmware, .ino'daki "POLARITE FIX"ten ÖNCEKİ sürüm (2026-11-26 sahada: 204
gönderilmeden araç otonomda GERİ gitti). Otonoma her girişte vites durumu sıfırlanır ve bu araçta
sıfır = GERİ. Firmware'de "ileri" komutu YOK, 204 sadece durumu TERS ÇEVİRİR. Bu yüzden:
  1) Asıl yol: firmware otonoma girişte seri porta "3" satırları basar. Düğüm bunu görünce
     FREN + TEK BİR 204 (-> İLERİ) gönderir ve 1.5 sn frende bekler. Her SWA otonoma alınışında
     bir kez; SWA otonomdayken surus_aktif'i kaç kez açıp kapatsan da tekrar gönderilmez.
  2) Yedek: Teensy hiç "3" basmadıysa (o firmware basmıyorsa) surus_aktif true anında (araç
     KALKIS_BEKLE'de frendeyken) bir kez 204. Bu durumda kural: her sürüşten önce SWA manuel ->
     otonom, sonra surus_aktif true (yoksa ikinci 204 vitesi yeniden GERİ yapar).
ileri_icin_204:=false ile kapatılır (düzeltilmiş firmware yüklenirse).

Girdi /arac/komut (robotaksi_msgs/AracKomutu), serial_comm_node ile aynı. Çıktı /arac/gonderilen.
Durum (kalıcı / latched, Kontrol Merkezi okur): /arac/baglanti (Bool: seri port açıldı mı; kuru = false),
/arac/otonom (Bool: Teensy bu açılışta OTONOM'a geçtiğini bildirdi mi; SWA'nın MANUEL'e alınışı
firmware'den gelmediği için bir kez true olunca öyle kalır).
Firmware'de zaman aşımı YOK, son komut sürer. Bu yüzden:
  - /arac/komut komut_zaman_asimi sn gelmezse 202 (fren)
  - kapanırken 202 + düz direksiyon
  - Teensy döngü başına 1 byte okur: az byte yazılır (~12 byte/sn), frene geçişte bekleyen
    kuyruk atılır (fren eski byte'ların arkasında kalmasın).
Mantık ~/lidar_people/arac/eski_seri_node.py'den alındı.
"""
import fcntl
import glob
import os
import struct
import termios
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from robotaksi_msgs.msg import AracKomutu
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

GAZ, FREN, VITES = 201, 202, 204
DUZ = 82
HISTEREZIS = 2          # direksiyon birimi


def histerezis(d: int, son: int) -> int:
    """25..165. Son gönderilenden HISTEREZIS'ten az farklıysa eskisi kalır (motor küçük oynamada titremesin)."""
    d = max(25, min(165, d))
    return d if abs(d - son) >= HISTEREZIS else son


def main() -> None:
    rclpy.init()
    n = rclpy.create_node('serial_comm_node')
    port = n.declare_parameter('port', '/dev/ttyACM0').value
    zaman_asimi = float(n.declare_parameter('komut_zaman_asimi', 0.3).value)
    kuru = bool(n.declare_parameter('kuru_calisma', False).value)
    ileri_icin_204 = bool(n.declare_parameter('ileri_icin_204', True).value)
    for ad in ('require_gamepad', 'otonomda_kumanda_zorunlu'):   # arac_params.yaml'da var
        n.declare_parameter(ad, False)
    log = n.get_logger()
    pub = n.create_publisher(AracKomutu, '/arac/gonderilen', 10)
    kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    baglanti_pub = n.create_publisher(Bool, '/arac/baglanti', kalici)
    otonom_pub = n.create_publisher(Bool, '/arac/otonom', kalici)
    baglanti_pub.publish(Bool(data=False))
    otonom_pub.publish(Bool(data=False))

    teensy = sorted(glob.glob('/dev/serial/by-id/*[Tt]eensy*'))
    if teensy:
        port = teensy[0]
    fd = None
    if kuru:
        log.warn("KURU CALISMA: Teensy'ye HICBIR SEY YAZILMIYOR. Gidecekler /arac/gonderilen'de.")
    else:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0                               # iflag, oflag, lflag: ham
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = termios.B4800                          # firmware Serial.begin(4800)
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIOFLUSH)
        log.info(f'Teensy baglandi (ESKI tek byte protokol): {port}')
        baglanti_pub.publish(Bool(data=True))

    s = {'steer': DUZ, 'komut': None, 'komut_t': None, 'son': None, 'tazele_t': 0.0, 'bayat': False,
         'satir_t': 0.0, 'geri_uyari': False, 'aktif': False, 'vites_gonder': False,
         'uc_goruldu': False, 'son_uc': -1e9, 'bekle': 0.0}

    def kuyruk() -> int:
        if fd is None:
            return 0
        return struct.unpack('i', fcntl.ioctl(fd, termios.TIOCOUTQ, b'\0\0\0\0'))[0]

    def yaz(*b: int) -> None:
        if fd is None:
            return
        try:
            os.write(fd, bytes(b))
        except BlockingIOError:
            pass

    def komut_geldi(m: AracKomutu) -> None:
        s['komut'], s['komut_t'] = m, time.monotonic()

    def surus_durumu(m: String) -> None:
        aktif = not m.data.startswith('BEKLIYOR')
        # Yedek yol: Teensy otonom girişini ("3") hiç bildirmediyse sürüş başında bir kez 204
        if aktif and not s['aktif'] and ileri_icin_204 and not s['uc_goruldu']:
            s['vites_gonder'] = True
        s['aktif'] = aktif

    def teensy_oku(t: float) -> None:
        """Firmware otonoma her girişte ~10 tane "3" satırı basar: girişi yakala (2 sn'de bir)."""
        if fd is None:
            return
        try:
            gelen = os.read(fd, 256)
        except (BlockingIOError, OSError):
            return
        if b'3' not in gelen:
            return
        if t - s['son_uc'] > 2.0:
            s['uc_goruldu'] = True
            otonom_pub.publish(Bool(data=True))
            s['vites_gonder'] = False                        # yedek yol gerekmez
            if ileri_icin_204:
                termios.tcflush(fd, termios.TCOFLUSH)        # bekleyen eski byte'lar atılsın
                yaz(FREN, VITES, DUZ)                        # fren, vites İLERİ, sonra farklı byte
                s['son'], s['tazele_t'], s['bekle'] = FREN, t, t + 1.5
                log.warn("Teensy OTONOM'a gecti -> FREN + VITES (204): ILERI. 1.5 sn frende bekleniyor")
            else:
                log.warn("Teensy OTONOM'a gecti (ileri_icin_204 kapali: vites gonderilmedi)")
        s['son_uc'] = t

    def tur() -> None:
        t = time.monotonic()
        teensy_oku(t)
        if t < s['bekle']:                                   # vites değişiminden sonra frende bekle
            return
        k = s['komut']
        bayat = s['komut_t'] is None or t - s['komut_t'] > zaman_asimi
        if bayat and not s['bayat']:
            log.warn(f'/arac/komut {zaman_asimi:.2f} sn gelmedi -> FREN')
        s['bayat'] = bayat
        gaz = not bayat and k.gaz and not k.fren
        steer = s['steer'] = DUZ if bayat else histerezis(int(k.direksiyon), s['steer'])
        if k is not None and k.geri and not s['geri_uyari']:
            log.error('Geri vites istendi: eski protokolde GONDERILMIYOR (204 vites degistirir)')
            s['geri_uyari'] = True
        if s['vites_gonder'] and not bayat and not gaz:      # frendeyken, gazdan önce
            yaz(VITES)
            yaz(steer)                                       # 204'ten sonra farklı byte: kenar sıfırlansın
            s['vites_gonder'] = False
            log.warn("-> Teensy VITES (204): yeni surus, ILERI (yedek yol: Teensy '3' bildirmedi)")
        g = GAZ if gaz else FREN
        if g != s['son']:
            if g == FREN and fd is not None:
                termios.tcflush(fd, termios.TCOFLUSH)        # fren bekleyen baytların arkasında kalmasın
            yaz(g)
            s['son'], s['tazele_t'] = g, t
            log.warn(f"-> Teensy {'GAZ (201)' if gaz else 'FREN (202)'} | direksiyon {steer}")
        elif t - s['tazele_t'] >= 0.5:                       # kaçan byte olursa tazele
            if kuyruk() < 8:
                yaz(g)
            s['tazele_t'] = t
        if kuyruk() < 8:
            yaz(steer)

        m = AracKomutu()
        m.header.stamp = n.get_clock().now().to_msg()
        m.kaynak = 'otonom' if not bayat else 'fren:komut yok'
        m.direksiyon, m.gaz, m.fren, m.geri = steer, gaz, not gaz, False
        pub.publish(m)
        if t - s['satir_t'] >= 0.5:
            s['satir_t'] = t
            log.info(f"[TX] ESKI gaz={int(gaz)} fren={int(not gaz)} steer={steer:3d} | "
                     f"kuyruk={kuyruk()} | yazma={'KURU' if fd is None else 'OK'}")

    n.create_subscription(AracKomutu, '/arac/komut', komut_geldi, 10)
    n.create_subscription(String, '/lidar_surus/durum', surus_durumu, 10)
    n.create_timer(0.1, tur)
    log.info('ESKI firmware seri yazici hazir (201 gaz / 202 fren / 25-165 direksiyon). '
             'Manuel / otonom = kumandada SWA. Baslangic: FREN')
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if fd is not None:
            try:
                termios.tcflush(fd, termios.TCOFLUSH)
                for _ in range(3):
                    yaz(FREN, DUZ)
                    time.sleep(0.1)
                print('>> eski_seri_node: kapanista FREN (202) gonderildi', flush=True)
            except OSError as e:                             # USB koptu
                print(f'>> eski_seri_node: kapanista FREN GONDERILEMEDI ({e})', flush=True)
            os.close(fd)


if __name__ == '__main__':
    main()
