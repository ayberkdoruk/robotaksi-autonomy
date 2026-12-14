"""Sürüş panelinin ve LiDAR başlatıcısının kuru mod kontrolleri."""

import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

from launch import LaunchContext
import pytest

PANEL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PANEL / "scripts"))
from panel.moduller.surus import SurusModulu, aciklama, adimlar, komut  # noqa: E402


def test_kayittan_yalniz_kuru():
    args = dict(rota_yolu=None, harita=None, zed=False, tabela=False, rviz=False, kayittan=True)
    with pytest.raises(ValueError, match="Kayıttan sürüş yalnız kuru"):
        komut.olustur(**args, kuru=False)
    sonuc = komut.olustur(**args, kuru=True)
    assert "surucu:=false" in sonuc
    assert "kuru:=true" in sonuc
    secim = dict(kacis=False, ayrim=False, zed=False, tabela=False, rota=None)
    eksik = adimlar.yapilandirma(SimpleNamespace(kuru=False, kayittan=True), secim)
    assert any("--kuru --kayittan" in mesaj for mesaj in eksik)


def test_onizlemede_olculer_gerekli(monkeypatch):
    from robotaksi_baslat import olculer

    monkeypatch.setattr(adimlar, "_paket", lambda ad: True)
    monkeypatch.setattr(adimlar, "get_package_share_directory", lambda ad: str(PANEL / "test"))
    oku = Mock(return_value=None)
    monkeypatch.setattr(olculer, "olculeri_oku", oku)
    secim = dict(kacis=False, ayrim=True, zed=True, tabela=False, rota=None)
    eksik = adimlar.yapilandirma(SimpleNamespace(kuru=True, kayittan=True), secim)
    oku.assert_called_once_with(str(PANEL / "test/config/arac_olculeri.yaml"))
    assert len(eksik) == 1 and "arac_olculeri.yaml" in eksik[0]


@pytest.mark.parametrize("veri, taze, beklenen", [
    (None, True, (False, "")),
    ("", True, (False, "")),
    ("BEKLIYOR", False, (False, "")),
    ("VERI_YOK: /engel/durum gelmiyor", True, (False, "veri bekleniyor")),
    ("BEKLIYOR", True, (True, "araç frende")),
])
def test_hazir(veri, taze, beklenen):
    ros = Mock()
    ros.son.return_value = None if veri is None else SimpleNamespace(data=veri)
    ros.taze.return_value = taze
    s = SimpleNamespace(ros=ros, kuru=True, kayittan=True)
    secim = dict(zed=False, tabela=False, kacis=False, ayrim=False, rota=None, rviz=False)
    hazir = next(a for a in adimlar.olustur(s, None, secim) if a.ad == "Hazır")
    assert hazir.kontrol() == beklenen


def test_zed_yaya():
    _, yazi, _, kisa = aciklama.karar("ZED_DUR", "ZED koridorunda yaya var")
    assert (yazi, kisa) == ("Duruyor: yaya", "yaya")


@pytest.mark.parametrize("rota,kacis", [(False, True), (True, True), (True, False), (False, False)])
def test_kacis_ve_rota_satirlari(rota, kacis):
    panel = Mock()
    panel._rota_modu.return_value = rota
    panel.c_kacis.isChecked.return_value = kacis
    SurusModulu._mod_degisti(panel)
    panel.ozet.satir_goster.assert_any_call("Takip", rota and not kacis)
    panel.ozet.satir_goster.assert_any_call("Konum", rota)
    if kacis and not rota:
        assert "eşik" in panel.e_gorunum.setText.call_args.args[0]


@pytest.mark.parametrize("kacis,durum,taze,manevra", [
    (True, "KACISTA", True, True), (True, "DONUSTE", True, True),
    (True, "NORMAL", True, False), (True, "IZLIYOR", True, False),
    (True, "KACISTA", False, False), (False, "KACISTA", True, False),
])
def test_plan_ve_duz_koridor(kacis, durum, taze, manevra):
    panel = SurusModulu(Mock())
    panel.tablo = Mock()
    panel.s.kuru = True
    panel.secim = dict(rota=None, ayrim=True, kacis=kacis)
    ros = panel.s.ros
    ros.taze.side_effect = lambda ad, sn: taze and sn == 0.5 and ad != "kalkan"
    ros.son.side_effect = {"rota_komut": SimpleNamespace(kacis_durumu=durum, sebep="Komut açıklaması"),
                           "kacis": SimpleNamespace(data="KACISTA Öneri açıklaması")}.get
    assert panel._plan_goster(ros, True) is manevra
    metin = dict(c.args for c in panel.tablo.ayarla.call_args_list)
    assert "bekleniyor" in metin["Kalkan"]
    plan = metin["Kaçış" if kacis else "Önizleme"]
    assert durum not in plan
    if not taze:
        assert "bekleniyor" in plan
    elif kacis:
        assert "Komut açıklaması" in plan and "Öneri" not in plan
    else:
        assert "Öneri açıklaması" in plan and "kararı etkilemez" in plan
    panel._olculer = dict(lidar_on_tampon=.6, lidar_sol_kenar=.6, lidar_sag_kenar=.6, lidar_yukseklik=1.)
    panel.s.calisan_ayar = None
    panel.on = Mock()
    from robotaksi_msgs.msg import EngelDurumu
    engel = SimpleNamespace(kor=False, engel_var=True, durum=EngelDurumu.DUR,
                            engel_noktasi=SimpleNamespace(x=2., y=0.))
    panel._on_goster(True, engel, manevra)
    assert panel.on.alan_ayarla.call_args.args[0].manevra is manevra
    assert panel.on.engel_ayarla.call_args.args[0][2] == ("" if manevra else "dur")


@pytest.mark.parametrize("gecerli,engel,mesafe,yazi", [
    (False, False, 0., "geçersiz"), (True, False, float("inf"), "Engel yok"),
    (True, True, 1.25, "1.25 m"), (True, True, float("nan"), "Engel"),
])
def test_kalkan(gecerli, engel, mesafe, yazi):
    k = SimpleNamespace(gecerli=gecerli, acil_engel_var=engel, acil_mesafe=mesafe)
    metin, _ = aciklama.kalkan(k)
    assert yazi in metin and "nan" not in metin and "inf" not in metin


@pytest.mark.parametrize("derece,yazi", [(7.4, "7.4° sola"), (-8., "8.0° sağa"),
                                         (float("nan"), "—"), (31., "—")])
def test_frende_direksiyon(derece, yazi):
    rk = SimpleNamespace(kacis_durumu="YAYA_DUR", dur=True, direksiyon_derece=derece)
    assert yazi in aciklama.direksiyon("YAYA_DUR", ("rota", derece), rk, True)
    assert "korunuyor" in aciklama.direksiyon("VERI_YOK", None, rk, True)
    panel = Mock()
    panel.secim = dict(rota=None, kacis=True)
    ros = panel.s.ros
    ros.taze.side_effect = lambda ad, sn: ad == "rota_komut" and sn == .5
    ros.son.return_value = rk
    SurusModulu._direksiyon_goster(panel, ros, True)
    assert yazi in panel.direksiyon.ayarla.call_args.args[3].split("  ·  ")[0]


def test_veri_yokken_planin_varsayilan_sifiri_direksiyon_istegi_degil():
    panel = Mock()
    panel.secim = dict(rota=None, kacis=True)
    ros = panel.s.ros
    ros.taze.side_effect = lambda ad, sn: ad == "rota_komut"
    ros.son.return_value = SimpleNamespace(kacis_durumu="VERI_YOK", dur=True, direksiyon_derece=0.)
    SurusModulu._direksiyon_goster(panel, ros, True)
    assert "Kaçış isteği: —" in panel.direksiyon.ayarla.call_args.args[3]


def test_kamera_kaybinda_hafizadaki_yaya_belirsiz_sayilmaz():
    panel = Mock()
    panel.secim = dict(ayrim=True)
    ros = panel.s.ros
    ros.son.return_value = SimpleNamespace(kamera_gecerli=False, nesneler=[
        SimpleNamespace(sinif="yaya"), SimpleNamespace(sinif="belirsiz")])
    SurusModulu._ayrim_goster(panel, ros, True)
    metin = panel.tablo.ayarla.call_args.args[1]
    assert "Kamera verisi geçersiz" in metin and "1 yaya" in metin and "1 belirsiz" in metin


def test_kalkan_ve_plan_hazirligi():
    ros = Mock()
    s = SimpleNamespace(ros=ros, kuru=True, kayittan=True)
    secim = dict(zed=True, tabela=True, kacis=True, ayrim=True, rota=None, rviz=False)
    adim = next(a for a in adimlar.olustur(s, None, secim) if a.ad == "Engel ayrımı ve kaçış")
    kalkan = SimpleNamespace(gecerli=False)
    plan = SimpleNamespace(kacis_durumu="BEKLIYOR", sebep="")
    ros.son.side_effect = {"ayrim": SimpleNamespace(kamera_gecerli=True),
                           "kalkan": kalkan, "rota_komut": plan}.get
    ros.taze.return_value = True
    assert not adim.kontrol()[0]
    kalkan.gecerli = True
    assert adim.kontrol()[0]
    for eksik in ("ayrim", "kalkan", "rota_komut"):
        ros.taze.side_effect = lambda ad, sure: ad != eksik and sure == 0.5
        assert not adim.kontrol()[0]
    ros.taze.side_effect = None
    plan.kacis_durumu = "VERI_YOK"
    assert not adim.kontrol()[0]


def test_launch_kayittan_yalniz_kuru():
    yol = PANEL.parents[1] / "surus/lidar_surus/launch/lidar_surus.launch.py"
    spec = importlib.util.spec_from_file_location("lidar_surus_launch", yol)
    modul = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modul)
    context = LaunchContext()
    context.launch_configurations.update(surucu="false", kuru="false")
    with pytest.raises(RuntimeError, match="Kayıttan sürüş .* yalnız kuru:=true"):
        modul._kur(context)
