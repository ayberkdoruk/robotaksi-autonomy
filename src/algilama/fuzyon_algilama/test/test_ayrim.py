import math
from types import SimpleNamespace

import pytest
from robotaksi_msgs.msg import KameraAlanDurumu, Nesne, NesneDizisi
from sensor_msgs.msg import CameraInfo
from zed_msgs.msg import Object, ObjectsStamped

from fuzyon_algilama.ayrim import Ayarlar, Ayirici, kutu_acisi


def iz(i, x, y):
    n = Nesne(id=i)
    n.merkez.x, n.merkez.y = float(x), float(y)
    return n


def kisi(x, y, etiket='PERSON', takip=1):
    return Object(sublabel=etiket, position=[x, y, 0.2], confidence=85.0, tracking_state=takip)


def ayir(izler=(), kisiler=(), *, ayirici=None, zed_yas=0.0, durum_yas=0.0,
         kor=False, bilgi=None, zaman=10.0, lidar_ns=1_000_000_000, zed_ns=0):
    lidar = NesneDizisi(nesneler=list(izler))
    lidar.header.frame_id = 'rslidar'
    lidar.header.stamp.sec, lidar.header.stamp.nanosec = divmod(lidar_ns, 1_000_000_000)
    zed = ObjectsStamped(objects=list(kisiler))
    zed.header.frame_id = 'zed_left_camera_frame'
    zed.header.stamp.sec, zed.header.stamp.nanosec = divmod(zed_ns, 1_000_000_000)
    durum = KameraAlanDurumu(header=zed.header, kor=kor)
    return (ayirici or Ayirici(Ayarlar())).siniflandir(
        lidar, zed, zaman - zed_yas, durum, zaman - durum_yas, bilgi, zaman)


def siniflar(sonuc):
    return [n.sinif for n in sonuc.nesneler]


def test_donusum_ve_en_yakin_birebir_eslesme():
    a = Ayirici(Ayarlar(zed_x_offset=1.0, zed_y_offset=2.0, zed_yaw_offset=90.0))
    sonuc = ayir([iz(1, 1, 5.9), iz(2, 1, 5)], [kisi(3., 0.), kisi(8., 1.)], ayirici=a)
    assert sonuc.header.frame_id == 'rslidar' and sonuc.header.stamp.sec == 1
    assert siniflar(sonuc) == ['engel', 'yaya', 'yaya']
    assert [n.zed_eslesti for n in sonuc.nesneler] == [False, True, False]
    zed = sonuc.nesneler[2].nesne
    assert zed.id == 0 and zed.merkez.x == pytest.approx(0.) and zed.merkez.y == 10.
    assert (zed.boyut.x, zed.boyut.y, zed.boyut.z) == (0.6, 0.6, 1.7)


def test_menzil_gorus_ve_takip_suzgeci():
    sonuc = ayir([iz(1, 2, 5), iz(2, 12, 0), iz(3, -0.8, 0), iz(4, 8, 0)],
                 [kisi(8.87, 0., takip=2), kisi(8.87, 0., etiket='VEHICLE')])
    assert siniflar(sonuc) == ['belirsiz', 'belirsiz', 'belirsiz', 'engel']


def derinliksiz(sol=280, sag=360):
    k = kisi(math.nan, math.nan, 'people', takip=0)
    for nokta, x in zip(k.bounding_box_2d.corners, (sol, sag, sag, sol)):
        nokta.kp[0] = x
    return k


def kamera(genislik=640):
    b = CameraInfo(width=genislik)
    b.k[0], b.k[2] = genislik / 2, genislik / 2
    return b


def test_derinliksiz_yaya_olcegi_yonu_ve_birden_cok_eslesme():
    sonuc = ayir([iz(1, 0.13, 0.5), iz(2, 0.73, 0.8), iz(3, 3.13, -2)],
                 [derinliksiz()], bilgi=kamera())
    assert siniflar(sonuc) == ['yaya', 'yaya', 'engel']
    assert not sonuc.konumsuz_yaya


def test_derinliksiz_yaya_uzak_duba_ve_arkadaki_izle_eslesmez():
    sonuc = ayir([iz(1, 9.13, 5), iz(2, -1.37, 0.25)], [derinliksiz()], bilgi=kamera())
    assert sonuc.konumsuz_yaya is True
    assert siniflar(sonuc) == ['belirsiz', 'belirsiz']


def test_acisal_esik_icinde_bile_kamera_duzlemindeki_iz_eslesmez():
    bilgi = kamera()
    bilgi.k[0] = 10.0
    sonuc = ayir([iz(1, -0.87, 1)], [derinliksiz()], bilgi=bilgi)
    assert sonuc.konumsuz_yaya is True
    assert siniflar(sonuc) == ['belirsiz']


@pytest.mark.parametrize('lidar_ns,zed_ns,gecerli', [
    (1_000_000_000, 1_300_000_001, False),
    (1_000_000_000, 699_999_999, False),
    (1_000_000_000, 1_300_000_000, True),
    (1_000_000_000, 900_000_000, True),
    (-1, 1_000_000_000, False), (1_000_000_000, -1, False),
    (0, 1_000_000_000, True), (1_000_000_000, 0, True), (0, 0, True),
])
def test_sensor_damgalari(lidar_ns, zed_ns, gecerli):
    assert ayir(lidar_ns=lidar_ns, zed_ns=zed_ns).kamera_gecerli is gecerli


@pytest.mark.parametrize('lidar_gecikme,zed_gecikme', [
    (0, 0), (310_000_000, 0), (0, 310_000_000), (400_000_000, 400_000_000),
])
def test_farkli_saatlerde_akis_gecikmesi_ve_kayit_dongusu(lidar_gecikme, zed_gecikme):
    a = Ayirici(Ayarlar())
    lidar, zed = 1_500_000_000_000_000_000, 1_790_000_000_000_000_000
    assert ayir(ayirici=a, lidar_ns=lidar, zed_ns=zed).kamera_gecerli
    sonuc = ayir(ayirici=a, zaman=10.4, lidar_ns=lidar + 400_000_000 - lidar_gecikme,
                 zed_ns=zed + 400_000_000 - zed_gecikme)
    assert sonuc.kamera_gecerli == (lidar_gecikme == zed_gecikme == 0)
    assert ayir(ayirici=a, zaman=10.5, lidar_ns=lidar + 500_000_000,
                zed_ns=zed + 500_000_000).kamera_gecerli
    assert ayir(ayirici=a, zaman=11., lidar_ns=lidar - 1_000_000_000,
                zed_ns=zed - 1_000_000_000).kamera_gecerli


def test_kutu_acisi_dinamik_genislik():
    ortada = derinliksiz(600, 680).bounding_box_2d
    assert kutu_acisi(ortada, kamera(640), Ayarlar().od_image_width) == 0.
    kutu = derinliksiz(1400, 1600).bounding_box_2d
    assert Ayarlar().od_image_width == 1280
    assert kutu_acisi(kutu, kamera(1920), Ayarlar().od_image_width) == pytest.approx(
        math.degrees(math.atan2(960 - 1500, 960)))
    kutu = derinliksiz(128, 208).bounding_box_2d
    assert kutu_acisi(kutu, kamera(672), Ayarlar(od_image_width=0).od_image_width) == pytest.approx(
        math.degrees(math.atan(0.5)))


@pytest.mark.parametrize('xs', [(5, math.nan, 15), (-1, 15), (4, 4), (300, 641)])
def test_gecersiz_kutu_acisi(xs):
    kutu = SimpleNamespace(corners=[SimpleNamespace(kp=[x]) for x in xs])
    assert kutu_acisi(kutu, kamera()) is None


@pytest.mark.parametrize('ayar', [dict(yakin_esleme_mesafesi=0), dict(od_image_width=-1)])
def test_gecersiz_ayar(ayar):
    with pytest.raises(ValueError):
        Ayarlar(**ayar)


@pytest.mark.parametrize('bilgi,izler', [(None, [iz(1, 3, 0)]), (kamera(), []),
                                        (kamera(), [iz(2, 5, -1)])])
def test_konumsuz_yaya_bos_listede_de_bildirilir(bilgi, izler):
    sonuc = ayir(izler, [derinliksiz()], bilgi=bilgi)
    assert sonuc.konumsuz_yaya and 'engel' not in siniflar(sonuc)


@pytest.mark.parametrize('durum', [dict(kor=True), dict(zed_yas=0.31),
                                    dict(zed_yas=0.51), dict(durum_yas=0.51)])
def test_kor_ve_bayat_veride_esleme_yapilmaz(durum):
    sonuc = ayir([iz(1, 3.13, 2)], [kisi(4., 2.)], **durum)
    assert not sonuc.kamera_gecerli
    assert siniflar(sonuc) == ['belirsiz']


def test_yaya_hafizasi_son_kamera_gozleminden_baslar():
    a, izler = Ayirici(Ayarlar()), [iz(5, 3.13, 2)]
    ayir(izler, [kisi(4., 2.)], ayirici=a, zed_yas=0.2)
    s = ayir(izler, ayirici=a, zaman=10.59)
    assert siniflar(s) == ['yaya'] and not s.nesneler[0].zed_eslesti
    assert siniflar(ayir(izler, ayirici=a, zaman=10.61)) == ['engel']


@pytest.mark.parametrize('kayip', [dict(kor=True), dict(zed_yas=0.35)])
def test_kamera_kaybinda_yaya_hafizasi(kayip):
    a, izler = Ayirici(Ayarlar()), [iz(1, 3.13, 2), iz(2, 5, 0)]
    ilk = ayir(izler, [kisi(4., 2.)], ayirici=a)
    for zaman in (10.1, 10.8):
        sonuc = ayir(izler, ayirici=a, zaman=zaman, **kayip)
        assert sonuc.kamera_gecerli is False
        assert siniflar(sonuc) == ['yaya', 'belirsiz']
        assert sonuc.nesneler[0].sinif_guveni == ilk.nesneler[0].sinif_guveni
        assert not sonuc.nesneler[0].zed_eslesti
    assert siniflar(ayir(izler, ayirici=a, zaman=10.81, **kayip)) == ['belirsiz', 'belirsiz']


def test_baslangicta_bos_liste_kamera_sagligi_bilinmiyor():
    sonuc = Ayirici(Ayarlar()).siniflandir(NesneDizisi(), None, 0., None, 0., None, 1.)
    assert not sonuc.kamera_gecerli and not sonuc.nesneler
