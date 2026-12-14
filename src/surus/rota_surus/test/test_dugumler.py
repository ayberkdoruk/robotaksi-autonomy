"""ROS ağına bağlanmadan gerçek mesajlarla düğüm geri çağrılarını sına."""

import math
import time
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from robotaksi_msgs.msg import (AcilKalkan, EngelDurumu, KameraAlanDurumu, OdometriDurumu,
                                SinifliNesne, SinifliNesneDizisi)
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String

import kacis_planlayici
from kacis_planlayici import KacisPlanlayici
from rota_takip import RotaTakip
from rota_surus.geometri import Referans
from rota_surus.kacis import Ayarlar
from rota_surus.veri import Taramalar


@pytest.fixture
def takip():
    t = RotaTakip.__new__(RotaTakip)
    a = Ayarlar()
    t.dingil, t.lidar_arka_dingil = a.dingil_mesafesi, a.lidar_arka_dingil
    t.ileri_bakis, t.maks_derece = a.ileri_bakis, a.maks_direksiyon_derece
    t.bitis, t.zaman_asimi = a.bitis_mesafesi, a.zaman_asimi
    t.sapma_siniri, t.baslangic_siniri = a.sapma_siniri, a.baslangic_siniri
    ref = Referans.duz((0., 0., 0.))
    t.yol, t.kumulatif = ref.yol, ref.s
    t.ilerleme, t.bekliyor = None, True
    t._yayinla = Mock()
    t._lok(String(data='TAMAM'))
    t._poz(konum(20.))
    return t


def konum(x):
    m = PoseStamped()
    m.pose.position.x = x
    m.pose.orientation.w = 1.
    return m


@pytest.mark.parametrize('hata', ['nan', 'kuaterniyon', 'bellek', 'aci'])
def test_gecersiz_poz_veya_aci_durdurur(takip, hata):
    if hata in ('nan', 'kuaterniyon'):
        m = konum(4.)
        if hata == 'nan':
            m.pose.position.y = math.nan
        else:
            m.pose.orientation.w = 2.
        takip._poz(m)
        assert takip.poz is None
    elif hata == 'bellek':
        takip.poz = (4., 0., math.nan)
    else:
        takip._aci = Mock(return_value=math.nan)
    takip._tur()
    takip._yayinla.assert_called_once()
    assert takip._yayinla.call_args.args[:2] == (0., True)


def test_mutex_beklemede_ve_kalkista_rotayi_yeniden_bulur(takip):
    takip._mutex(String(data='GIDIYOR'))
    takip._tur()
    ilk = takip.ilerleme
    takip._mutex(String(data='TABELA_DUR'))
    takip._mutex(String(data='GIDIYOR'))
    assert takip.ilerleme == ilk
    takip._mutex(String(data='BEKLIYOR izin yok'))
    assert takip.ilerleme is None
    takip._poz(konum(60.))
    takip._tur()
    assert takip.kumulatif[takip.ilerleme] == pytest.approx(60. - takip.lidar_arka_dingil, abs=.1)
    takip._mutex(String(data='BEKLIYOR'))
    assert takip.ilerleme is None
    takip._tur()
    takip._poz(konum(5.))
    takip._mutex(String(data='GIDIYOR'))
    assert takip.ilerleme is None
    takip._tur()
    assert takip.kumulatif[takip.ilerleme] == pytest.approx(5. - takip.lidar_arka_dingil, abs=.1)
    assert takip._yayinla.call_args.args[:2] == (0., False)


def test_takip_ilk_turdan_sonra_yalniz_ileri_pencereyi_tarar(takip, monkeypatch):
    uzaklik = Mock(wraps=np.hypot)
    monkeypatch.setattr(np, 'hypot', uzaklik)
    takip._tur()
    assert takip.kumulatif[takip.ilerleme] == pytest.approx(20. - takip.lidar_arka_dingil, abs=.1)
    assert len(uzaklik.call_args.args[0]) == len(takip.yol)

    bas = takip.ilerleme
    son = takip.kumulatif.searchsorted(takip.kumulatif[bas] + 5.)
    takip._poz(konum(25.))
    takip._tur()
    assert takip.ilerleme == son - 1
    assert len(uzaklik.call_args.args[0]) == son - bas

    takip.ilerleme = len(takip.yol) - 1
    takip._tur()
    assert len(uzaklik.call_args.args[0]) == 1
    assert takip._yayinla.call_args.args[1:3] == (True, 'rota bitti')


def planlayici(rotali=False, onizleme=False, aktif=False):
    p = KacisPlanlayici.__new__(KacisPlanlayici)
    p.a = Ayarlar()
    p.rota = Referans.duz((0., 0., 0.)) if rotali else None
    p.onizleme, p.aktif = onizleme, aktif
    p.son = {}
    p._sifirla()
    kaynaklar = ['poz', 'liste', 'kalkan', 'engel', 'bulut']
    if not rotali:
        kaynaklar.append('icp')
    p.kareler = Taramalar(kaynaklar)
    p._mutex(String(data='GIDIYOR' if aktif else 'BEKLIYOR'))
    return p


def kare(p, sira=1, x=0., donem=1, engel=False, hata=None):
    h = Header(frame_id='rslidar')
    h.stamp.sec = sira
    liste = SinifliNesneDizisi(header=h, kamera_gecerli=hata != 'kamera')
    if engel or hata == 'sinif':
        n = SinifliNesne(sinif='hata' if hata == 'sinif' else 'engel')
        n.nesne.merkez.x = 6.
        n.nesne.boyut.x = n.nesne.boyut.y = .5
        liste.nesneler.append(n)
    bulut = create_cloud_xyz32(h, [[math.nan if hata == 'nan' else 15., 0., 0.]])
    if hata == 'cerceve':
        bulut.header = Header(stamp=h.stamp, frame_id='yanlis')
    if hata == 'senkron':
        bulut.header = Header(frame_id='rslidar')
    mesajlar = {
        'liste': liste, 'bulut': bulut, 'zed': KameraAlanDurumu(kor=hata == 'zed_kor'),
        'kalkan': AcilKalkan(header=h, gecerli=hata != 'kalkan_gecersiz'),
        'engel': EngelDurumu(header=h, kor=hata == 'kor'),
    }
    poz = konum(x)
    if p.rota:
        poz.header = Header(stamp=h.stamp, frame_id='harita')
        mesajlar.update(poz=poz, lok=String(data='TAMAM'))
    else:
        odom = Odometry(header=Header(stamp=h.stamp, frame_id='lidar_odom'), child_frame_id='rslidar')
        odom.pose.pose = poz.pose
        mesajlar.update(poz=odom, icp=OdometriDurumu(header=h, donem=donem,
                                                     gecerli=hata != 'icp_gecersiz'))
    for ad, mesaj in mesajlar.items():
        if ad != hata:
            p._al(ad, mesaj)


def karar(p):
    return p._karar(time.monotonic()).durum


def test_ayni_taramada_geometri_tekrar_kullanilir_karar_yenilenir(monkeypatch):
    oku = Mock(wraps=kacis_planlayici.read_points_numpy)
    cevir = Mock(wraps=kacis_planlayici.cisimleri_cevir)
    monkeypatch.setattr(kacis_planlayici, 'read_points_numpy', oku)
    monkeypatch.setattr(kacis_planlayici, 'cisimleri_cevir', cevir)
    p = planlayici(aktif=True)
    kare(p)
    assert karar(p) == 'NORMAL'
    kalkan = AcilKalkan(gecerli=True, acil_engel_var=True)
    kalkan.header.stamp.sec = 2
    p._al('kalkan', kalkan)
    assert karar(p) == 'ACIL_DUR'
    assert oku.call_count == cevir.call_count == 1
    kare(p, 2)
    assert karar(p) == 'NORMAL'
    assert oku.call_count == cevir.call_count == 2
    kare(p, 3, hata='nan')
    assert karar(p) == 'VERI_YOK'
    assert karar(p) == 'VERI_YOK'
    assert oku.call_count == 4


@pytest.mark.parametrize('rotali', [False, True])
@pytest.mark.parametrize('onizleme,aktif', [(True, False), (True, True), (False, True), (False, False)])
def test_konum_kopuklugu_ve_kilit(rotali, onizleme, aktif):
    p = planlayici(rotali, onizleme, aktif)
    kare(p, engel=True)
    suruyor = onizleme or aktif
    assert karar(p) == ('KACISTA' if suruyor else 'BEKLIYOR')
    eski = p.motor
    if suruyor:
        assert eski.profil is not None
    x = 15. if rotali else 0.
    kare(p, 2, x, donem=2)
    assert karar(p) == ('KACIS_DUR' if suruyor else 'BEKLIYOR')
    assert p.motor is not eski and p.motor.profil is None
    assert p.onceki == (x, 0., 0.) and p.donem == (0 if rotali else 2)
    assert p.kesildi == (aktif and not onizleme)
    kare(p, 3, x + .1, donem=2)
    if onizleme:
        assert karar(p) == 'NORMAL'
    elif aktif:
        assert karar(p) == 'KACIS_DUR'
        p._mutex(String(data='BEKLIYOR'))
        assert not p.kesildi and karar(p) == 'BEKLIYOR'
        p._mutex(String(data='GIDIYOR'))
        assert karar(p) == 'NORMAL'
    else:
        assert karar(p) == 'BEKLIYOR'


@pytest.mark.parametrize('durum', ['KAYIP', 'ZAYIF 2/5'])
def test_lokalizasyon_kaybindan_sonra_yeni_baslangic(durum):
    p = planlayici(rotali=True, aktif=True)
    kare(p, engel=True)
    assert karar(p) == 'KACISTA' and p.lok_tamam
    eski = p.motor
    p._al('lok', String(data=durum))
    assert karar(p) == 'ROTA_DUR'
    assert p.motor is not eski and p.motor.profil is None
    assert p.onceki is None and not p.lok_tamam
    kare(p, 2, x=25.)
    assert karar(p) == 'NORMAL' and p.lok_tamam
    assert p.motor.s == pytest.approx(25.)


def test_iki_tur_arasinda_konum_kaybi_tam_ve_yarim_kareleri_siler():
    p = planlayici(rotali=True, aktif=True)
    kare(p, engel=True)
    assert karar(p) == 'KACISTA'
    kare(p, 2, hata='poz')
    p._al('lok', String(data='KAYIP'))
    p._al('lok', String(data='TAMAM'))
    assert karar(p) == 'VERI_YOK' and p.motor.profil is None
    poz = konum(0.)
    poz.header.frame_id = 'harita'
    poz.header.stamp.sec = 2
    p._al('poz', poz)
    assert karar(p) == 'VERI_YOK'
    kare(p, 3, x=25.)
    assert karar(p) == 'NORMAL'


@pytest.mark.parametrize('hata', [
    'zed', 'kalkan', 'icp', 'zed_kor', 'kalkan_gecersiz', 'icp_gecersiz',
    'kor', 'kamera', 'cerceve', 'senkron', 'nan', 'bayat', None,
])
def test_beklemede_hazirlik_kontrolleri(hata):
    p = planlayici()
    kare(p, hata=hata)
    if hata == 'bayat':
        p.son['poz'] = (p.son['poz'][0], -math.inf)
    assert karar(p) == ('VERI_YOK' if hata else 'BEKLIYOR')
    assert p.motor.ilerleme is None


def test_beklemede_gecersiz_nesne_reddedilir():
    p = planlayici()
    kare(p, hata='sinif')
    with pytest.raises(ValueError, match='Geçersiz nesne'):
        karar(p)  # _tur bu hatayı VERI_YOK olarak yayınlar.


def test_damga_sirasi_kopya_ve_bag_dongusu():
    t = Taramalar(['poz', 'bulut'])

    def msg(ns):
        m = PoseStamped()
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        return m

    yeni = 10_100_000_000
    eski = yeni - 500_000_000
    poz = msg(yeni)
    t.ekle('poz', poz, 1.)
    t.ekle('bulut', msg(eski), 1.1)
    t.ekle('bulut', msg(yeni), 1.2)
    t.ekle('poz', msg(eski), 1.3)
    t.ekle('poz', msg(yeni), 1.4)
    assert t.son['poz'] is poz and t.zaman == 1.
    assert t.son_damga_ns == yeni
    for ad in ('poz', 'bulut'):
        t.ekle(ad, msg(yeni - 1), 1.5)
    assert t.son['poz'] is poz
    bas = eski - 1
    t.ekle('bulut', msg(bas), 2.)
    assert not t.son and t.son_damga_ns is None and t.zaman == -math.inf
    assert list(t.bekleyen) == [bas]
    t.ekle('poz', msg(bas), 2.1)
    assert t.son_damga_ns == bas and t.zaman == 2.
