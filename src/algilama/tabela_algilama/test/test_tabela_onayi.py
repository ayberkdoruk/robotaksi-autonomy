import struct
import sys
from queue import Queue
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest
from robotaksi_msgs.msg import Tabela
from sensor_msgs.msg import Image

import canli_deneme
from tabela_node import TabelaNode, TabelaOnayi, _bgr_coz, _derinlik_coz


def gozlem(onay, zaman, sinif="dur", guven=0.9, damga=None):
    t = Tabela(sinif=sinif, guven=guven, x1=10, y1=20, x2=50, y2=60)
    if damga is None:
        damga = 1_000_000_000 + round(zaman * 1_000_000_000)
    return onay.guncelle([t], damga, zaman)


@pytest.mark.parametrize("fps", [10, 5])
def test_normal_hizda_besinci_gozlemde_onay(fps):
    onay = TabelaOnayi()
    for i in range(4):
        assert gozlem(onay, i / fps) == []
    assert gozlem(onay, 4 / fps)[0].sinif == "dur"


@pytest.mark.parametrize("fps", [3, 4])
def test_dusuk_hizda_uc_tutarli_oy_gerekir(fps):
    onay = TabelaOnayi()
    assert gozlem(onay, 0) == []
    assert gozlem(onay, 1 / fps) == []
    assert gozlem(onay, 2 / fps)[0].sinif == "dur"

    onay = TabelaOnayi()
    for i, sinif in enumerate(["dur", "park", "sag", "sag"]):
        assert gozlem(onay, i / fps, sinif) == []
    assert gozlem(onay, 4 / fps, "sag")[0].sinif == "sag"


@pytest.mark.parametrize("sure,damga_ns,onayli", [
    (2.5, 2_500_000_000, True),
    (2.51, 2_500_000_000, False),
    (2.5, 2_500_000_001, False),
])
def test_yavas_pencere_iki_saati_de_denetler(sure, damga_ns, onayli):
    onay = TabelaOnayi()
    gozlem(onay, 0.0)
    gozlem(onay, 1.0)
    assert bool(gozlem(onay, sure, damga=1_000_000_000 + damga_ns)) is onayli


@pytest.mark.parametrize("eski,yeni", [
    ("yesil_isik", "kirmizi_isik"),
    ("kirmizi_isik", "yesil_isik"),
])
@pytest.mark.parametrize("fps,esik", [(10, 5), (4, 3)])
def test_iki_ardisik_oy_sinifi_ve_guveni_degistirir(eski, yeni, fps, esik):
    onay = TabelaOnayi()
    for i in range(esik):
        sonuc = gozlem(onay, i / fps, eski, 0.5 + i * 0.05)
    ilk = sonuc[0]
    tek = gozlem(onay, esik / fps, yeni, 0.8)[0]
    assert tek.sinif == eski and tek.guven == ilk.guven
    cift = gozlem(onay, (esik + 1) / fps, yeni, 0.95)[0]
    assert cift.takip_id == ilk.takip_id
    assert cift.sinif == yeni and cift.guven == pytest.approx(0.95)
    # Eski oylar hâlâ çoğunlukta olsa da tek karede geri dönmemeli.
    sapma = gozlem(onay, (esik + 2) / fps, eski, 0.7)[0]
    assert sapma.sinif == yeni and sapma.guven == cift.guven
    geri = gozlem(onay, (esik + 3) / fps, eski, 0.85)[0]
    assert geri.sinif == eski and geri.guven == pytest.approx(0.85)


def test_onayli_izde_pencere_daralsa_da_iki_yeni_oy_yeterli():
    onay = TabelaOnayi()
    for i in range(5):
        gozlem(onay, i / 10, "yesil_isik")
    # Damga ilerleyince ilk kırmızıyla yalnızca son yeşil aynı pencerede kalır.
    gozlem(onay, 0.5, "kirmizi_isik", damga=2_400_000_000)
    sonuc = gozlem(onay, 0.6, "kirmizi_isik", damga=2_500_000_000)
    assert sonuc[0].sinif == "kirmizi_isik"


def test_kucuk_geri_damga_reddedilir_buyuk_sicramada_gecmis_sifirlanir():
    onay = TabelaOnayi()
    for i in range(3):
        sonuc = gozlem(onay, i / 3, damga=3_000_000_000 + i * 300_000_000)
    ilk_id = sonuc[0].takip_id
    for damga in (-1, 0, 3_600_000_000, 3_599_999_999, 3_100_000_000):
        assert not onay.damga_uygun_mu(damga)
        assert gozlem(onay, 0.7, damga=damga) is None
        assert onay.son_damga == 3_600_000_000

    baslangic = 3_099_999_999
    assert onay.damga_uygun_mu(baslangic)
    for i in range(5):
        damga = baslangic + i * 100_000_000
        sonuc = gozlem(onay, 2.0 + i / 10, damga=damga)
        assert onay.son_damga == damga
        if i < 4:
            assert sonuc == []
    assert sonuc[0].takip_id != ilk_id


def test_dugum_geri_sicramadan_sonra_ilk_kareyi_isler():
    dugum = Mock(canli_kamera=False, son_isleme=0.0, onay=TabelaOnayi())
    dugum.get_parameter.return_value.value = 0
    dugum.model.predict.return_value = [SimpleNamespace(boxes=None)]
    dugum.gorsel_pub.get_subscription_count.return_value = 0
    gozlem(dugum.onay, 1.0)
    kare = Image(width=1, height=1, step=3, encoding="bgr8", data=b"abc")
    kare.header.stamp.sec = 1
    TabelaNode._goruntu_geldi(dugum, kare)
    assert dugum.onay.son_damga == 1_000_000_000
    dugum.liste_pub.publish.assert_called_once()
    TabelaNode._goruntu_geldi(dugum, kare)
    dugum.model.predict.assert_called_once()


def goruntu(encoding, step, data, w=2, h=1, big=False):
    return SimpleNamespace(encoding=encoding, step=step, data=data,
                           width=w, height=h, is_bigendian=big)


@pytest.mark.parametrize("enc,piksel", [
    ("bgr8", [1, 2, 3]), ("rgb8", [3, 2, 1]),
    ("bgra8", [1, 2, 3, 255]), ("rgba8", [3, 2, 1, 255]),
])
def test_renk_kanallari_ve_satir_dolgusu(enc, piksel):
    satir = bytes(piksel + [99])
    kare = _bgr_coz(goruntu(enc, len(satir), satir * 2, w=1, h=2))
    assert kare.tolist() == [[[1, 2, 3]], [[1, 2, 3]]]
    assert kare.flags.writeable and kare.flags.c_contiguous


@pytest.mark.parametrize("sira", ["<", ">"])
def test_derinlik_metre_ve_satir_dolgusu(sira):
    satir = struct.pack(sira + "ff", 1.25, 2.5) + b"xx"
    mesaj = goruntu("32FC1", len(satir), satir * 2, h=2, big=sira == ">")
    np.testing.assert_allclose(_derinlik_coz(mesaj), [[1.25, 2.5], [1.25, 2.5]])
    mesaj = goruntu("16UC1", 4, struct.pack(sira + "HH", 0, 1250), big=sira == ">")
    np.testing.assert_allclose(_derinlik_coz(mesaj), [[np.nan, 1.25]])


@pytest.mark.parametrize("coz,enc,bayt", [
    (_bgr_coz, "bgr8", 3), (_bgr_coz, "rgba8", 4),
    (_derinlik_coz, "32FC1", 4), (_derinlik_coz, "16UC1", 2),
])
def test_bozuk_goruntu_reddedilir(coz, enc, bayt):
    step = 2 * bayt
    veri = bytes(2 * step)
    assert coz(goruntu(enc, step - 1, veri)) is None
    assert coz(goruntu(enc, step, veri[:-1], h=2)) is None
    assert coz(goruntu(enc, step, list(veri))) is None
    for w, h in [(0, 1), (-1, 1), (1, 0), (1, -1)]:
        assert coz(goruntu(enc, step, veri, w=w, h=h)) is None


@pytest.mark.parametrize("w,h,kirp", [
    (2560, 720, True), (3840, 1080, True), (1344, 376, True),
    (1280, 720, False), (1920, 1080, False), (640, 480, False),
])
def test_sol_goz_kirp(w, h, kirp):
    kare = np.zeros((h, w, 3), dtype=np.uint8)
    kare[:, w // 2:] = 255
    sonuc = canli_deneme.sol_goz_kirp(kare)
    if kirp:
        assert sonuc.shape == (h, w // 2, 3) and not sonuc.any()
    else:
        assert sonuc is kare


def test_imagetk_olmadan_ppm(monkeypatch):
    monkeypatch.setitem(sys.modules, "PIL", SimpleNamespace(Image=Mock()))
    foto = Mock()
    monkeypatch.setattr(canli_deneme.tk, "PhotoImage", foto)
    kare = np.array([[[1, 2, 3], [4, 5, 6]]], dtype=np.uint8)
    assert canli_deneme.foto_hazirla(kare, 1, 1) is foto.return_value
    foto.assert_called_once_with(data=b"P6\n1 1\n255\n\x01\x02\x03", format="PPM")


def test_gosterim_hatasi_isciyi_durdurur_ve_arayuzu_serbest_birakir(monkeypatch):
    deneme = Mock(kareler=Queue(), hatalar=Queue())
    deneme.kareler.put((object(), 1))
    deneme.dur.is_set.return_value = False
    deneme.isci.is_alive.return_value = False
    monkeypatch.setattr(canli_deneme, "foto_hazirla", Mock(side_effect=ValueError("bozuk kare")))
    canli_deneme.Deneme.guncelle(deneme)
    deneme.dur.set.assert_called_once()
    assert "bozuk kare" in deneme.durum.set.call_args.args[0]
    assert deneme.isci is None
    assert deneme.dugme.configure.call_args.kwargs["state"] == "normal"


def test_kapat_zamanlayiciyi_iptal_edip_isciyi_bekler():
    deneme = Mock(zamanlayici="after#1")
    canli_deneme.Deneme.kapat(deneme)
    assert deneme.mock_calls == [
        call.dur.set(), call.pencere.after_cancel("after#1"),
        call.isci.join(timeout=2.0), call.pencere.destroy(),
    ]
