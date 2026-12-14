"""
Otonom sürüş başlatma adımları (bağımlılık sırasıyla doğrulama; launch her şeyi aynı anda açar).
Her adım gerçek bir topic'e / düğüme bakar; süre dolarsa neden yazılır.
"""

import importlib.util
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from ...cekirdek.saglik import Adim

SERI_DUGUM = "serial_comm_node"      # eski_seri_node da bu adla açılır (arac.launch.py)
RVIZ_DUGUM = "rviz_surus"


def _paket(ad):
    try:
        get_package_share_directory(ad)
        return True
    except PackageNotFoundError:
        return False


def _tabela_ortami_var():
    if importlib.util.find_spec("ultralytics") is not None:
        return True
    adaylar = (
        os.environ.get("TABELA_PYTHON", ""),
        os.path.expanduser("~/tabela_venv/bin/python"),
        os.path.expanduser("~/Desktop/tabela_model/.venv/bin/python"),
        os.path.expanduser("~/yolo26/.venv/bin/python"),
    )
    return any(a and os.path.isfile(a) for a in adaylar)


def yapilandirma(s, secim):
    """Başlatmadan önce: eksikler (boş liste = başlatılabilir)."""
    if s.kayittan and not s.kuru:
        return ["Kayıttan deneme için paneli --kuru --kayittan ile açın."]
    eksik = []
    if secim["kacis"] and not (secim["zed"] and secim["ayrim"]):
        eksik.append("Engelden kaçış için ZED ve yaya–engel ayrımı gerekli.")
    elif secim["ayrim"] and not secim["zed"]:
        eksik.append("Yaya–engel ayrımı için ZED yaya algılamayı açın.")
    zed_gerek = (secim["zed"] or secim["tabela"]) and not s.kayittan
    rota_gerek = secim["kacis"] or secim["rota"] is not None or (s.kuru and secim["ayrim"])
    for paket, gerek in (("lidar_surus", True), ("surus_karar", True), ("rota_surus", rota_gerek),
                         ("tabela_algilama", secim["tabela"]), ("fuzyon_algilama", secim["ayrim"]),
                         ("rslidar_sdk", not s.kayittan), ("zed_wrapper", zed_gerek)):
        if gerek and not _paket(paket):
            eksik.append(f"{paket} bulunamadı" + (" (~/ros2_ws yüklü mü?)" if paket == "zed_wrapper" else
                                                  " (colcon build?)"))
    if secim["tabela"] and _paket("tabela_algilama"):
        model = os.path.join(get_package_share_directory("tabela_algilama"), "models", "best.pt")
        if not os.path.isfile(model):
            eksik.append(f"Tabela modeli bulunamadı ({model})")
        if not _tabela_ortami_var():
            eksik.append("Tabela Python ortamı (ultralytics) bulunamadı (~/Desktop/tabela_model/.venv ya da ~/tabela_venv)")
    if not s.kuru or secim["kacis"] or (s.kuru and secim["ayrim"]):
        try:
            from robotaksi_baslat import olculer
            yol = os.path.join(get_package_share_directory("robotaksi_baslat"), "config", "arac_olculeri.yaml")
            if olculer.olculeri_oku(yol) is None:
                eksik.append("Araç ölçüleri girilmemiş (robotaksi_baslat/config/arac_olculeri.yaml)")
        except Exception as e:  # noqa: BLE001
            eksik.append(f"Araç ölçüleri okunamadı: {e}")
    if secim["rota"] is not None:
        harita, rota_yolu = secim["harita"], secim["rota"]
        if not os.path.isfile(os.path.join(harita, "harita.pcd")):
            eksik.append("Haritada harita.pcd yok (Rota Planlayıcı > Haritayı çıkar)")
        if not os.path.isfile(rota_yolu):
            eksik.append("Rota dosyası bulunamadı")
        elif secim.get("nokta", 0) < 2:
            eksik.append("Rotada en az 2 nokta olmalı")
    return eksik


def ayrim_listesi(ros):
    return ros.son("ayrim") if ros.taze("ayrim", 0.5) else None


def olustur(s, sr, secim):
    """sr: sistemin Surec'i. secim: {'rota', 'harita', 'zed', 'rviz', ...}"""
    ros = s.ros

    def program():
        if not sr.acik:
            return None, f"program kapandı (çıkış kodu {sr.cikis_kodu})"
        return (sr.calisma_suresi() > 2.0), ""

    def lidar():
        hz = ros.hz("lidar")
        return (ros.taze("lidar", 1.0) and hz >= 5.0), (f"{hz:.1f} Hz" if hz else "")

    def algilama():
        if not (ros.taze("engel", 0.5) and ros.taze("nesne", 0.5)):
            return False, ""
        if ros.son("engel").kor:
            return False, "LiDAR kör: önde zemin görülmüyor (lens kapalı / LiDAR kaymış?)"
        return True, ""

    def zed():
        if not ros.taze("zed", 0.5):
            return False, ""
        m = ros.son("zed")
        return not m.kor, (f"Kamera kör: {m.kor_sebebi}" if m.kor else "")

    def ayrim():
        liste = ayrim_listesi(ros)
        if liste is None:
            return False, "Sınıflı nesne listesi bekleniyor"
        if not liste.kamera_gecerli:
            return False, "ZED verisi geçersiz"
        if secim["kacis"]:
            if not ros.taze("kalkan", 0.5) or not ros.son("kalkan").gecerli:
                return False, "Geçerli acil kalkan verisi bekleniyor"
            if not ros.taze("rota_komut", 0.5):
                return False, "Kaçış planı bekleniyor"
            komut = ros.son("rota_komut")
            if not komut.kacis_durumu or komut.kacis_durumu == "VERI_YOK":
                return False, komut.sebep or "Kaçış komutu geçersiz"
        return True, ""

    def tabela():
        if not ros.taze("tabela", 0.5):
            return False, ""
        m = ros.son("tabela")
        n = len(m.tabelalar) if m else 0
        return True, (f"{n} tabela görülüyor" if n else "")

    def teensy():
        m = ros.son("baglanti")
        return bool(m is not None and m.data and ros.dugum_var(SERI_DUGUM)), ""

    def konum():
        m = ros.son("lok_durum")
        if not ros.taze("lok_durum", 0.5):
            return False, ""
        return m.data.startswith("TAMAM"), m.data[:70]

    def surus():
        m = ros.son("surus_durum")
        return ros.taze("surus_durum", 0.5), (m.data.split(":")[0].split()[0] if m and m.data else "")

    def rviz():
        return ros.dugum_var(RVIZ_DUGUM), ""

    def hazir():
        m = ros.son("surus_durum")
        if not m or not m.data or not ros.taze("surus_durum", 0.5):
            return False, ""
        if m.data.startswith("VERI_YOK"):
            return False, "veri bekleniyor"
        return True, "araç frende" if m.data.startswith("BEKLIYOR") else "sürüş aktif"

    lidar_hata = ("Kayıt oynatılmıyor: başka terminalde 'ros2 bag play <kayıt>' başlat" if s.kayittan else
                  "LiDAR verisi gelmiyor: LiDAR'ın gücünü ve Ethernet kablosunu kontrol et")
    return [
        Adim("Yapılandırma", lambda: (True, "kontrol edildi"), 1, ""),
        Adim("Program açıldı", program, 10, "program açılmadı"),
        Adim("LiDAR verisi", lidar, 20, lidar_hata),
        Adim("Algılama (engel + nesne)", algilama, 20, "engel_node / nesne_node veri vermiyor"),
        Adim("ZED kamera", zed, 60, "ZED verisi gelmiyor (kamera takılı mı? USB 3 portunda mı?)",
             atla=not secim["zed"], atla_mesaji="seçilmedi"),
        Adim("Engel ayrımı ve kaçış" if secim["kacis"] else "Yaya–engel ayrımı", ayrim, 10,
             "Sınıflandırma, acil kalkan veya kaçış planı eksik" if secim["kacis"] else "Sınıflandırma verisi eksik",
             atla=not secim["ayrim"], atla_mesaji="seçilmedi"),
        Adim("Tabela algılama (ZED)", tabela, 60,
             "Tabela düğümünden veri gelmiyor (ZED kamerası takılı mı? model yükleniyor olabilir)",
             atla=not secim["tabela"], atla_mesaji="seçilmedi"),
        Adim("Teensy bağlantısı", teensy, 15, "Teensy bulunamadı (USB takılı mı? başka program portu kullanıyor mu?)",
             atla=s.kuru, atla_mesaji="kuru deneme: Teensy'ye yazılmıyor"),
        Adim("Konum bulundu", konum, 60, "Konum bulunamadı: 'Başlangıç yerini göster' ile aracın yerini haritada işaretle",
             atla=secim["rota"] is None, atla_mesaji="rotasız sürüş"),
        Adim("Karar düğümü", surus, 20, "mutex_node durum yayınlamıyor"),
        Adim("RViz", rviz, 20, "RViz açılmadı", atla=not secim["rviz"], atla_mesaji="seçilmedi"),
        Adim("Hazır", hazir, 5, "sürüş düğümü cevap vermiyor"),
    ]
