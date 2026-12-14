import math
from dataclasses import replace

import numpy as np
import pytest

from rota_surus.geometri import Profil, Referans, bulut_kapali, donus, egri_uygun, rota_oku
from rota_surus.kacis import Ayarlar, Cisim, Planlayici

BOS = np.empty((0, 2))
BAS = (0., 0., 0.)


def kutu(x, y=0., kimlik=1, sinif='engel', boy=0.5, en=0.5):
    return Cisim(kimlik, sinif, np.array([x, y]), 0., np.array([boy, en]) / 2,
                 x, False, 0., -1.)


def engel_noktalari(y):
    return np.column_stack((np.linspace(5.8, 6.2, 8), np.full(8, y)))


def tur(p, x=0., y=0., cisimler=(), noktalar=BOS, zaman=1., **kw):
    return p.tur((x, y, 0.), cisimler, noktalar, zaman, **kw)


def test_sinifli_dizinin_nesneleri_dunya_cercevesine_cevrilir():
    from robotaksi_msgs.msg import SinifliNesne, SinifliNesneDizisi
    from rota_surus.veri import cisimleri_cevir

    liste = SinifliNesneDizisi()
    poz = (3., 4., math.pi / 2)
    assert cisimleri_cevir(liste.nesneler, poz) == []
    kayit = SinifliNesne(sinif='engel')
    kayit.nesne.merkez.x = 6.
    kayit.nesne.boyut.x = 1.
    kayit.nesne.boyut.y = 0.5
    liste.nesneler.append(kayit)
    cisim, = cisimleri_cevir(liste.nesneler, poz)
    np.testing.assert_allclose(cisim.xy, [3., 10.])
    np.testing.assert_allclose(cisim.yari_boy, [0.5, 0.25])
    assert cisim.yon == pytest.approx(math.pi / 2)
    assert cisim.x_lidar == 6.


def test_izle_kilitle_don_bellek():
    p = Planlayici(Ayarlar())
    assert tur(p, cisimler=[kutu(8)]).durum == 'IZLIYOR'
    k = tur(p, cisimler=[kutu(6)])
    assert k.durum == 'KACISTA' and k.derece > 0
    ilk = p.profil
    assert ilk.hedef == 1.5
    assert ilk.kayma(ilk.giris) == pytest.approx(1.5)
    assert ilk.kayma(ilk.son) == pytest.approx(0.)
    assert egri_uygun(p.yol(ilk.son, ilk), p.a.kappa * 0.85)
    tur(p, .1, cisimler=[kutu(6.04)])
    assert p.profil is ilk
    for x in range(1, 9):
        assert not tur(p, x, ilk.kayma(x)).dur
    assert not p.gecilen
    assert ilk.cikis == pytest.approx(6.25 + 3.063)
    assert tur(p, ilk.cikis, 1.5).durum == 'DONUSTE'
    assert p.gecildi(kutu(6.1, kimlik=55))
    assert not p.gecildi(kutu(8.5))
    for x in range(10, 16):
        k = tur(p, x, ilk.kayma(x))
    assert k.durum == 'NORMAL' and not p.profil
    assert tur(p, 15., cisimler=[kutu(6, kimlik=55)], acil=True).durum == 'ACIL_DUR'
    tur(p, 15., zaman=32.)
    assert not p.gecilen


def test_sol_kapali_sag_serbest():
    p = Planlayici(Ayarlar())
    k = tur(p, cisimler=[kutu(6)], noktalar=engel_noktalari(1.5))
    assert k.durum == 'KACISTA' and k.derece < 0 and p.profil.hedef < 0


def test_iki_taraf_kapali_acilinca_yeniden_dene():
    p = Planlayici(Ayarlar())
    noktalar = np.vstack([engel_noktalari(1.5), engel_noktalari(-1.5)])
    assert tur(p, cisimler=[kutu(6)], noktalar=noktalar).durum == 'KACIS_KAPALI'
    assert p.profil is None
    assert tur(p, cisimler=[kutu(6)]).durum == 'KACISTA'


def test_ayni_noktayi_bir_kez_say():
    yalniz_yedi = engel_noktalari(1.5)[:7]
    yol = engel_noktalari(1.5)
    assert not bulut_kapali(yol, np.vstack([yalniz_yedi, [10., 10.]]), .875, 8)
    assert bulut_kapali(yol, yol, .875, 8)


@pytest.mark.parametrize('cisim,durum', [
    (kutu(5, sinif='yaya'), 'YAYA_DUR'), (kutu(5, sinif='belirsiz'), 'KACIS_KAPALI'),
    (kutu(4.5), 'KACISTA'), (kutu(3), 'KACIS_KAPALI'), (kutu(6, en=5), 'KACIS_KAPALI'), (kutu(6, y=2), 'NORMAL'),
    (replace(kutu(3), hareketli=True, hiz=1.), 'KACIS_KAPALI'),
    (replace(kutu(3), hareketli=True, hiz=1., ttc=4.), 'KACIS_KAPALI'),
    (replace(kutu(6), hareketli=True, hiz=1., ttc=-1.), 'NORMAL'),
    (replace(kutu(6), hareketli=True, hiz=1., ttc=0.), 'ACIL_DUR'),
    (replace(kutu(6), hareketli=True, hiz=1., ttc=2.), 'ACIL_DUR'),
    (replace(kutu(6), hareketli=True, hiz=1., ttc=2.5), 'NORMAL'),
    (replace(kutu(6), hareketli=True, hiz=.1), 'KACISTA'),
])
def test_aday_suzgecleri(cisim, durum):
    p = Planlayici(Ayarlar())
    assert tur(p, cisimler=[cisim]).durum == durum


def test_yaya_ve_kalkan_onceligi():
    p = Planlayici(Ayarlar())
    assert tur(p, konumsuz_yaya=True).durum == 'YAYA_DUR'
    assert tur(p, zed_dur=True).durum == 'ZED_DUR'
    assert tur(p, konumsuz_yaya=True, acil=True).durum == 'ACIL_DUR'
    tur(p, cisimler=[kutu(6)])
    assert tur(p, cisimler=[kutu(5, 1.5, 9, 'yaya')]).durum == 'YAYA_DUR'
    assert tur(p, zed_dur=True).durum == 'ZED_DUR'
    assert tur(p, noktalar=engel_noktalari(1.5)).durum == 'KACIS_KAPALI'
    assert tur(p, cisimler=[kutu(6, sinif='yaya')]).durum == 'YAYA_DUR'
    assert not p.profil and not p.hedefler


def test_hedef_yaya_olursa_iptal_ve_toparlanma():
    p = Planlayici(Ayarlar())
    tur(p, cisimler=[kutu(6)])
    for x in range(1, 5):
        tur(p, x, p.profil.kayma(x))
    assert tur(p, 4., 1.4, [kutu(6, sinif='yaya')]).durum == 'YAYA_DUR'
    assert tur(p, 4., 1.4, zed_dur=True).dur
    assert tur(p, 4., 1.4).durum == 'DONUSTE'
    assert p.profil.d_bas == 1.4


def test_hedef_yaya_olunca_aci_harekete_kadar_kilitli():
    p = Planlayici(Ayarlar())
    ilk = tur(p, cisimler=[kutu(6)])
    yaya = [kutu(6, sinif='yaya')]
    assert ilk.derece > 0.
    for _ in range(3):
        k = tur(p, cisimler=yaya)
        assert k.durum == 'YAYA_DUR' and p.profil is None
        assert k.derece == pytest.approx(ilk.derece)
    assert tur(p, zed_dur=True).derece == pytest.approx(ilk.derece)
    assert tur(p, acil=True).derece == pytest.approx(ilk.derece)
    assert tur(p).durum == 'NORMAL'
    assert tur(p, acil=True).derece == 0.


def test_donuse_baslarken_ikinci_engel():
    p = Planlayici(Ayarlar())
    tur(p, cisimler=[kutu(6)])
    for x in range(1, 9):
        tur(p, x, p.profil.kayma(x))
    x = p.profil.cikis + .05
    assert tur(p, x, 1.49).durum == 'DONUSTE'
    assert tur(p, x + .1, 1.48, [kutu(11., kimlik=2)]).durum == 'KACISTA'
    assert p.profil.kayma(11.) == pytest.approx(1.48)


def test_ikinci_engelle_paralel_uzat():
    p = Planlayici(Ayarlar())
    tur(p, cisimler=[kutu(6)])
    ilk = p.profil
    for x in range(1, 8):
        tur(p, x, ilk.kayma(x))
    k = tur(p, 8., 1.5, [kutu(11., kimlik=2)])
    assert k.durum == 'KACISTA'
    assert p.profil.cikis > ilk.cikis and p.profil.giris == ilk.giris
    assert p.profil.kayma(11.) == 1.5
    for x in range(9, 16):
        tur(p, x, p.profil.kayma(x))
    assert {c.id for c, _ in p.gecilen} == {1, 2}


def test_tabela_sonrasi_kaldigi_yerden_donus():
    p = Planlayici(Ayarlar())
    tur(p, cisimler=[kutu(6)])
    for x in range(1, 10):
        tur(p, x, p.profil.kayma(x))
    # Freni mutex yönetir. Planlayıcı geri beslemeyle freni kilitlememeli.
    x = p.profil.cikis + .1
    assert tur(p, x, 1.4, tabela=True).durum == 'DONUSTE'
    assert p.durdu
    assert tur(p, x, 1.4).durum == 'DONUSTE'
    assert p.profil.bas == x and p.profil.d_bas == 1.4


@pytest.mark.parametrize('noktalar', ['[0, 1, 2, 3]', '[[0, 1, 2], [3, 4, 5]]', '[[0, 1], [2]]'])
def test_rota_noktalari_iki_koordinatli_olmali(tmp_path, noktalar):
    f = tmp_path / 'rota.yaml'
    f.write_text('noktalar: ' + noktalar)
    with pytest.raises(RuntimeError, match='Rotada'):
        rota_oku(f)


def test_dikey_rota_ve_bitis(tmp_path):
    f = tmp_path / 'rota.yaml'
    f.write_text('noktalar: [[2, 0], [2, 0], [2, 40]]')
    p = Planlayici(Ayarlar(), Referans(rota_oku(f)))
    assert p.tur((2., 2., math.pi / 2), [kutu(2., 8.)], BOS, 1.).durum == 'KACISTA'
    assert p.profil.hedef > 0
    assert p.yol(10., p.profil)[-1, 0] < 1.
    p = Planlayici(Ayarlar(), Referans(rota_oku(f)))
    assert p.tur((2., 39.5, math.pi / 2), [], BOS, 1.).durum == 'ROTA_DUR'
    assert p.tur((2., 30., math.pi / 2), [], BOS, 2.).dur


def test_sapma_ve_sanal_cizgi_uzatma():
    p = Planlayici(Ayarlar(sapma_siniri=2.))
    tur(p)
    assert tur(p, 3., 3.).durum == 'ROTA_DUR'
    p = Planlayici(Ayarlar())
    for x in range(225):
        assert not tur(p, x).dur
    assert p.ref.s[-1] >= 400


def test_odometri_kopuklugu():
    from rota_surus.veri import kopuk
    a = Ayarlar()
    assert not kopuk(a, None, BAS, None, 10)
    assert not kopuk(a, (1., 0., 3.14), (1., 0., -3.14), 10, 10)
    assert kopuk(a, BAS, BAS, 10, 11)
    assert kopuk(a, BAS, (2., 0., 0.), 10, 10)
    assert kopuk(a, BAS, (0., 0., 1.), 10, 10)


def test_tarama_senkronu_gec_gelen_kare_geri_sarmasin():
    from types import SimpleNamespace
    from rota_surus.veri import Taramalar
    def msg(i):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=i, nanosec=0)))
    kareler = Taramalar(['poz', 'bulut'])
    kareler.ekle('poz', msg(10), 200.)
    kareler.ekle('bulut', msg(11), 201.)
    assert not kareler.son
    kareler.ekle('poz', msg(11), 201.02)
    kareler.ekle('bulut', msg(10), 201.03)
    assert kareler.zaman == 201. and kareler.son['poz'].header.stamp.sec == 11


def test_yetersiz_donus_mesafesi_ve_keskin_viraj():
    kisa = Referans.duz(BAS, 12)
    assert tur(Planlayici(Ayarlar(), kisa), cisimler=[kutu(6)]).durum == 'KACIS_KAPALI'
    assert not egri_uygun(np.array([[0., 0.], [1., 0.], [1., 1.]]), Ayarlar().kappa)


def test_gecilen_konum_yok_sayilir_ama_id_yeniden_kullanilabilir():
    p = Planlayici(Ayarlar())
    p.gecilen = [(kutu(6), 0.)]
    assert tur(p, cisimler=[kutu(6.1, kimlik=22)]).durum == 'NORMAL'
    assert tur(p, cisimler=[kutu(6.1, kimlik=22, sinif='yaya')]).durum == 'YAYA_DUR'
    p.gecilen = [(kutu(2.), 0.)]
    assert tur(p, cisimler=[kutu(8.)]).durum == 'IZLIYOR'
    assert tur(p, cisimler=[kutu(5.5)]).durum == 'KACISTA'


def govde_uzakligi(poz, a, engel):
    # Aracı LiDAR'a göre, engeli kendi merkezine göre tanımla.
    arka, on, yari = a.lidar_arka_tampon, a.lidar_on_tampon, a.arac_yari_genislik
    arac = np.array([[-arka, -yari], [on, -yari], [on, yari], [-arka, yari]])
    isaret = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    kutu = isaret * engel.yari_boy
    arac_yon, kutu_yon = donus(poz[2]), donus(engel.yon)
    arac_dunya = arac @ arac_yon.T + poz[:2]
    kutu_dunya = kutu @ kutu_yon.T + engel.xy

    # Ayıran eksen teoremi köşe içermeyen kenar kesişimlerini de yakalar.
    eksenler = np.column_stack((arac_yon, kutu_yon))
    u, v = arac_dunya @ eksenler, kutu_dunya @ eksenler
    if np.all((u.min(0) <= v.max(0)) & (v.min(0) <= u.max(0))):
        return 0.

    # Ayrık dikdörtgenlerde en yakın çiftin en az bir ucu köşedir.
    def mesafe(koseler, dikdortgen):
        yakin = np.clip(koseler, dikdortgen.min(0), dikdortgen.max(0))
        return np.linalg.norm(koseler - yakin, axis=1).min()

    return min(mesafe((arac_dunya - engel.xy) @ kutu_yon, kutu),
               mesafe((kutu_dunya - poz[:2]) @ arac_yon, arac))


@pytest.mark.parametrize('mesafe,en', [(5., .5), (10., .5), (10., 2.5)])
@pytest.mark.parametrize('aci', [30., (82 - 25) / 2.3])
def test_bisiklet_modeli_ile_kapali_cevrim(mesafe, en, aci):
    # Yalnızca izleme geometrisi: ideal teker açısı, adım başına 5 cm ilerleme.
    a = Ayarlar(maks_direksiyon_derece=aci)
    p = Planlayici(a)
    x, y, yaw = -a.lidar_arka_dingil, 0., 0.
    engel = kutu(mesafe, en=en)
    durumlar = set()
    for i in range(500):
        c, s = math.cos(yaw), math.sin(yaw)
        poz = (x + a.lidar_arka_dingil * c, y + a.lidar_arka_dingil * s, yaw)
        ileri = (mesafe - poz[0]) * c - poz[1] * s
        cisimler = [replace(engel, x_lidar=ileri)] if ileri > 0 else []
        k = p.tur(poz, cisimler, BOS, i * 0.05)
        durumlar.add(k.durum)
        assert not k.dur and abs(k.derece) <= a.maks_direksiyon_derece
        assert govde_uzakligi(poz, a, engel) >= a.bosluk_payi, (i, poz, k)
        x += 0.05 * c
        y += 0.05 * s
        yaw += 0.05 * math.tan(math.radians(k.derece)) / a.dingil_mesafesi
    beklenen = {'KACISTA', 'DONUSTE', 'NORMAL'}
    if mesafe == 10.:
        beklenen.add('IZLIYOR')
    assert durumlar == beklenen
    assert abs(y) < 0.1


@pytest.mark.parametrize('girdi,durum', [
    ({'acil': True}, 'ACIL_DUR'),
    ({'konumsuz_yaya': True}, 'YAYA_DUR'),
    ({'cisimler': [kutu(6, sinif='yaya')]}, 'YAYA_DUR'),
    ({'zed_dur': True}, 'ZED_DUR'),
    ({'noktalar': engel_noktalari(1.5)}, 'KACIS_KAPALI'),
])
def test_durusta_kacis_acisi_korunur(girdi, durum):
    p = Planlayici(Ayarlar())
    ilk = tur(p, cisimler=[kutu(6)])
    assert ilk.durum == 'KACISTA' and ilk.derece > 0.
    k = tur(p, **girdi)
    assert k.durum == durum and k.dur
    assert k.derece == pytest.approx(ilk.derece)


def test_aci_gecersiz_konum_ve_hesap(monkeypatch):
    p = Planlayici(Ayarlar(), Referans.duz(BAS))
    assert p._aci(None) == 0.
    k = tur(p, y=8.)
    assert k.durum == 'ROTA_DUR' and k.derece == 0.
    normal = tur(p, y=1.)
    kapali = tur(p, y=1., cisimler=[kutu(3.)])
    assert kapali.durum == 'KACIS_KAPALI'
    assert kapali.derece == normal.derece < 0.
    monkeypatch.setattr('rota_surus.kacis.teker_acisi', lambda *args: math.nan)
    assert tur(p, y=1.).derece == 0.


def test_yakin_koridor_bulut_ve_gecilen_engeli_de_kapsar():
    p = Planlayici(Ayarlar())
    duvar = np.column_stack((np.full(8, 3.), np.linspace(-.6, .6, 8)))
    assert tur(p, noktalar=duvar[:7]).durum == 'NORMAL'
    for cisimler in ([], [kutu(8.)]):
        k = tur(p, cisimler=cisimler, noktalar=duvar)
        assert k.durum == 'KACIS_KAPALI' and k.sebep == 'Ön koridorda yakın engel'
    p.gecilen = [(kutu(3.), 0.)]
    assert tur(p, cisimler=[kutu(3., kimlik=8)]).durum == 'KACIS_KAPALI'
    assert tur(p, cisimler=[kutu(5.)]).durum == 'KACISTA'


def test_koridor_tampondan_baslar_ve_ayarlanan_mesafede_biter():
    p = Planlayici(Ayarlar(dur_mesafesi=1.))
    arac = replace(kutu(3.), hareketli=True, hiz=p.a.yavas_hiz)
    assert tur(p, cisimler=[arac]).durum == 'NORMAL'
    assert tur(p, cisimler=[replace(arac, xy=np.array([1.6, 0.]))]).durum == 'KACIS_KAPALI'


def test_rotali_bellek_zaman_ve_mesafeyle_temizlenir():
    p = Planlayici(Ayarlar(), Referans.duz(BAS))
    p.gecilen = [(kutu(2.), 0.), (kutu(5.), 30.), (kutu(16.), 30.)]
    tur(p, zaman=31.)
    assert [c.xy[0] for c, _ in p.gecilen] == [5.]


@pytest.mark.parametrize('aktif', [False, True])
@pytest.mark.parametrize('sinif,durum', [('yaya', 'YAYA_DUR'), ('belirsiz', 'KACIS_KAPALI'),
                                          ('engel', 'KACIS_KAPALI')])
def test_sapmis_aracin_gercek_koridoru(aktif, sinif, durum):
    p = Planlayici(Ayarlar(), Referans.duz(BAS))
    if aktif:
        assert tur(p, cisimler=[kutu(6.)]).durum == 'KACISTA'
    # Araç profilin sağında. Nesne ideal yolun koridoruna girmiyor.
    c = kutu(1., -2., kimlik=9, sinif=sinif)
    assert not c.keser(p.yol(6., p.profil), 1.)
    assert tur(p, y=-2., cisimler=[c]).durum == durum


def test_donuste_zed_dur():
    p = Planlayici(Ayarlar())
    tur(p, cisimler=[kutu(6.)])
    for x in range(1, 11):
        k = tur(p, x, p.profil.kayma(x))
    assert k.durum == 'DONUSTE'
    assert tur(p, x, p.d, zed_dur=True).durum == 'ZED_DUR'


def test_donussuz_gecis_profili_sonlu():
    profil = Profil(0., 2., 4., 0., 4., 4.)
    with np.errstate(all='raise'):
        np.testing.assert_allclose(profil.kayma(np.array([0., 2., 4., 6.])), [2., 1., 0., 0.])
        assert profil.kayma(4.) == 0.


def test_kose_izdusumu_ve_engelin_tegeti_ayni_parcadan():
    ref = Referans([[0., 0.], [5., 0.], [5., 5.]])
    p = Planlayici(Ayarlar(), ref)
    c = kutu(5.5, -1., boy=2., en=.4)
    s, d, uzak, i = ref.izdusus_parca(c.xy)
    assert i == 0
    assert (s, d, uzak) == pytest.approx((5., -1., math.hypot(.5, 1.)))
    assert ref.izdusus(c.xy) == (s, d, uzak)
    e = p._engel(c)
    # Kırpılmamış boyuna izdüşüm 5.5, ilk parçadaki yanal izdüşüm -1.
    assert (e.on, e.arka, e.sag, e.sol) == pytest.approx((4.5, 6.5, -1.2, -.8))


@pytest.mark.parametrize('en', [.5, 1.2])
def test_ayni_karede_iki_engel_birlesik_profil(en):
    p = Planlayici(Ayarlar())
    cisimler = [kutu(10., kimlik=2, en=en), kutu(6.)]
    p.konum(BAS)
    adaylar = p._adaylar(cisimler)
    if en > .5:
        assert not p._acik(p._gecis_profili(adaylar[:1], 1), BOS, cisimler)
    k = tur(p, cisimler=cisimler)
    assert k.durum == 'KACISTA'
    assert [e.cisim.id for e in p.hedefler] == [1, 2]
    assert p.profil.cikis == pytest.approx(10.25 + p._arka_kurtarma())
    assert p.profil.hedef == pytest.approx(max(1.5, en / 2 + .625 + .55))
