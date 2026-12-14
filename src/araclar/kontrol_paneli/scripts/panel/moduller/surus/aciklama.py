"""
Sürüş kararının ve direksiyonun ekranda gösterilen kısa sebebi. Karar vermez, ROS / Qt bilmez:
/mutex_node/durum yazısını ("AD: sebep") ve algılama mesajlarını okunur cümleye çevirir.
"""

import math
import re

# /mutex_node/durum adı → (şerit rengi, büyük yazı)
KARAR = {"GIDIYOR": ("gidiyor", "Gidiyor"), "DIKKAT": ("dikkat", "Dikkat"), "DUR": ("dur", "Duruyor"),
         "TABELA_DUR": ("dur", "Duruyor: tabela"), "ZED_DUR": ("dur", "Duruyor"),
         "ACIL_DUR": ("dur", "Acil duruş"), "YAYA_DUR": ("dur", "Duruyor: yaya"),
         "KACIS_KAPALI": ("dur", "Duruyor: engel"),
         "ROTA_DUR": ("dur", "Duruyor"), "VERI_YOK": ("dur", "Duruyor: veri yok"),
         "SURE_DOLDU": ("dur", "Duruyor: süre doldu"), "BEKLIYOR": ("frende", "Frende"),
         "KALKIS_BEKLE": ("frende", "Kalkış bekleniyor")}
DURUS = ("ACIL_DUR", "YAYA_DUR", "KACIS_KAPALI", "DUR", "ZED_DUR", "TABELA_DUR", "ROTA_DUR", "VERI_YOK")
PLAN = {"NORMAL": "Normal seyir", "IZLIYOR": "Engel izleniyor", "KACISTA": "Engel geçiliyor",
        "DONUSTE": "Ana çizgiye dönüş", "BEKLIYOR": "Beklemede", "KACIS_DUR": "Kaçış durdu",
        "KACIS_KAPALI": "Geçiş kapalı", "ROTA_DUR": "Rota durdu", "VERI_YOK": "Veri yok",
        "ACIL_DUR": "Acil duruş", "YAYA_DUR": "Yaya için duruş", "ZED_DUR": "ZED yaya uyarısı"}
DIREKSIYON_EKI = re.compile(r"\s*\((rota|yon hatasi) ([+-][0-9.]+) derece, direksiyon -?\d+\)$")
NESNE = re.compile(r"^nesne #\d+ (\S*) ([0-9.]+) m( \(carpisma yakin\))?")
ZED = re.compile(r"^ZED (\S+) ([0-9.]+) m")
KUTU_PAYI = 0.4      # m: engel noktası nesne kutusunun bu kadar dışındaysa da aynı nesne sayılır
# LiDAR etiketi kaba bir tahmindir (nesne_node): kesin yaya denmez
LIDAR_AD = {"yapi": "duvar / yapı"}
ZED_AD = {"yaya": "yaya", "arac": "araç"}
TABELA_AD = {
    "dur": "Dur",
    "durak": "Durak",
    "engelli_park": "Engelli park",
    "ileri_ve_sag": "İleri ve sağ",
    "ileri_ve_sol": "İleri ve sol",
    "kavsak": "Döner kavşak",
    "kirmizi_isik": "Kırmızı ışık",
    "park": "Park",
    "parkedilemez": "Park edilemez",
    "parknot": "Duraklamak ve park yasak",
    "sag": "Sağ mecburi yön",
    "sagadon": "Sağa dön",
    "sagnot": "Sağa dönülmez",
    "sol": "Sol mecburi yön",
    "soladon": "Sola dön",
    "solnot": "Sola dönülmez",
    "tasitgiremez": "Taşıt giremez",
    "yayagecidi": "Yaya geçidi",
    "yesil_isik": "Yeşil ışık",
    "zduba": "Duba",
    "zikiyon": "İki yönlü yol",
    "zileri": "İleri mecburi yön",
    "zilerivemelih": "İleri mecburi",
    "zsagcapraz": "Sağdan gidiniz",
    "ztunel": "Tünel",
}
VERI_YOK = (("/engel/durum", "LiDAR engel verisi gelmiyor."), ("/nesne/liste", "LiDAR nesne verisi gelmiyor."),
            ("/zed_alan/durum", "ZED kamera verisi gelmiyor."), ("/rota/komut", "Rota takipçisinden veri gelmiyor."),
            ("/tabela/liste", "Güncel tabela algılama sonucu gelmiyor."),
            ("ZED kor", "ZED kamera önünü göremiyor."),
            ("yon (", "Yön verisi gelmiyor."), ("LiDAR kor", "LiDAR önünü göremiyor (kapalı, kirli ya da oynamış)."))


def ayir(durum):
    """"AD: sebep (rota +3.2 derece, direksiyon 75)" → (ad, sebep, yön eki ya da None)"""
    ek = DIREKSIYON_EKI.search(durum)
    govde = durum[:ek.start()] if ek else durum
    ad, _, sebep = govde.partition(":")
    return ad.strip(), sebep.strip(), ((ek.group(1), float(ek.group(2))) if ek else None)


def nesne_bul(nesneler, nokta):
    """engel_node'un noktası hangi nesnenin kutusunda? Etiketi döner; hiçbirinde değilse ""."""
    for n in nesneler:
        dx, dy = nokta.x - n.merkez.x, nokta.y - n.merkez.y
        c, s = math.cos(n.yon), math.sin(n.yon)
        if (abs(c * dx + s * dy) <= n.boyut.x / 2 + KUTU_PAYI and
                abs(-s * dx + c * dy) <= n.boyut.y / 2 + KUTU_PAYI):
            return n.etiket
    return ""


def _engel_cumlesi(sebep, engel, nesneler, zed, on_tampon):
    """LiDAR'ın gördüğü: (kısa ad, cümle). sebep: "engel 2.4 m" ya da "nesne #3 engel 2.4 m"."""
    m = NESNE.match(sebep)
    if m:
        ad, uzak, ek = m.group(1), f"LiDAR'dan {m.group(2)} m", ", çarpışma yakın" if m.group(3) else ""
    else:
        ad, uzak, ek = "", sebep.split("|")[0].replace("engel", "LiDAR'dan", 1).strip(), ""
        if engel is not None and engel.engel_var:
            ad = nesne_bul(nesneler, engel.engel_noktasi)
            if on_tampon is not None:            # ekranda her yerde ön tampondan (Araç Ayarları ile aynı)
                uzak = f"ön tampona {max(engel.mesafe - on_tampon, 0.0):.1f} m"
    kisa = LIDAR_AD.get(ad, "engel")
    cumle = f"LiDAR: {kisa}, {uzak}{ek}."
    if zed is not None and zed.nesne_var and not zed.kor:
        cumle += f" Kamera: {ZED_AD.get(zed.etiket, zed.etiket)}, {zed.mesafe:.1f} m."
    return kisa, cumle


def _rota_cumlesi(sebep):
    if sebep.startswith("rota bitti"):
        return "rota bitti", "Yeniden sürmek için sistemi kapatıp başlat."
    if sebep.startswith("rotadan sapti"):
        return "rotadan çıktı", f"Rotaya uzaklık {sebep.removeprefix('rotadan sapti').strip()}."
    if sebep.startswith("arac rotaya"):
        return "rota uzakta", f"Araç rotaya {sebep.removeprefix('arac rotaya').replace('uzak', '').strip()} uzakta."
    if "Odometri" in sebep:
        return "odometri kesildi", sebep
    if sebep.startswith(("Konum kesildi", "Harita konumu sıçradı")):
        return "konum kesildi", sebep
    if "KAYIP" in sebep:
        return "konum kayboldu", "Haritada konum kayboldu, yeniden aranıyor."
    return "konum yok", "Haritada konum bulunamadı."


def karar(ad, sebep, engel=None, nesneler=(), zed=None, on_tampon=None, gaz=None, son_durus="", hazir=True):
    """(şerit rengi, büyük yazı, sebep cümlesi, kısa duruş sebebi)"""
    renk, yazi = KARAR.get(ad, ("kapali", ad))
    ana = sebep
    kisa, neden = "", ana
    if ad in ("DUR", "DIKKAT"):
        kisa, neden = _engel_cumlesi(ana, engel, nesneler, zed if ad == "DUR" else None, on_tampon)
        yazi += f": {kisa}"
        if ad == "DIKKAT":
            neden += " Gaz kesildi." if gaz is False else " Durma mesafesinde değil, gidiyor."
    elif ad in ("YAYA_DUR", "KACIS_KAPALI", "ACIL_DUR"):
        kisa = {"YAYA_DUR": "yaya", "KACIS_KAPALI": "engel", "ACIL_DUR": "acil duruş"}[ad]
    elif ad == "ZED_DUR":
        m = ZED.match(ana)
        if m:
            kisa = ZED_AD.get(m.group(1), m.group(1))
        else:
            kisa = "yaya" if "yaya" in ana.lower() else "kamera"
        yazi += f": {kisa}"
        neden = (f"ZED koridorunda yaya, {m.group(2)} m." if m else "ZED koridorunda yaya var.")
    elif ad == "TABELA_DUR":
        durum, _, sinif = ana.partition(" ")
        kisa = TABELA_AD.get(sinif, sinif) if durum in ("goruluyor", "kayboldu") and sinif else "tabela"
        yazi = f"Duruyor: {kisa}"
        neden = ("Durduran tabela kayboldu. Kalkış süresi bekleniyor." if "kayboldu" in ana
                 else "Durduran tabela hâlâ görünür durumda.")
    elif ad == "ROTA_DUR":
        kisa, neden = _rota_cumlesi(ana)
        yazi += f": {kisa}"
    elif ad == "VERI_YOK":
        kisa = "veri kesildi"
        neden = next((y for bas, y in VERI_YOK if ana.startswith(bas)), ana)
    elif ad == "SURE_DOLDU":
        neden = "Azami sürüş süresi doldu. Yeniden kalkmak için Frene al, sonra Sürüşü başlat."
    elif ad == "KALKIS_BEKLE":
        neden = f"Yol açık, {ana} sonra kalkar." + (f" Önceki duruş: {son_durus}." if son_durus else "")
    elif ad == "BEKLIYOR":
        neden = ("Sistem hazır. “Sürüşü başlat” düğmesiyle izin verebilirsiniz." if hazir else
                 "Sürüş izni için başlatma adımlarının tamamlanması bekleniyor.")
    elif ad == "GIDIYOR":
        neden = (ana if ana else
                 "Önünde engel var ama uzakta." if engel is not None and engel.engel_var else
                 "Koridorda engel yok." if engel is not None else "")
    return renk, yazi, neden.strip(), kisa


def _yon(derece):
    return "sola" if derece > 0 else "sağa"


def kalkan(m):
    if m is None:
        return "Veri bekleniyor", "soluk"
    if not m.gecerli:
        return "Direksiyon verisi geçersiz", "uyari"
    if not m.acil_engel_var:
        return "Engel yok", "soluk"
    mesafe = m.acil_mesafe
    return (f"Engel {mesafe:.2f} m" if math.isfinite(mesafe) and mesafe >= 0 else "Engel var"), "hata"


def aci(derece):
    if derece is None or not math.isfinite(derece) or abs(derece) > 30.:
        return "—"
    return "düz" if abs(derece) < 0.05 else f"{abs(derece):.1f}° {_yon(derece)}"


def direksiyon(ad, yon_eki, rota_komut, rota_modu):
    """Direksiyonun o anki sebebi. yon_eki: ayir()'ın üçüncü değeri."""
    if ad == "VERI_YOK":
        return "Son geçerli direksiyon komutu korunuyor."
    if ad in ("BEKLIYOR", "SURE_DOLDU"):
        return "Direksiyon düz."
    if rota_modu:
        yon = aci(yon_eki[1] if yon_eki else None)
        if yon != "—" and rota_komut and not rota_komut.kacis_durumu and not rota_komut.dur and rota_komut.sebep:
            return f"Direksiyon {yon}: {rota_komut.sebep}."
        return f"Direksiyon {yon}."
    if yon_eki:                                  # yon_tutma lidar / imu: + = araç sağa sapmış
        h = yon_eki[1]
        if abs(h) < 0.5:
            return "Direksiyon düz: yön korunuyor."
        return f"Direksiyon {_yon(h)}: araç {abs(h):.1f}° {_yon(-h)} sapmış, yönü düzeltiyor."
    return "Direksiyon düz: rotasız modda dönmez."


def tabela_ozeti(tabelalar, en_cok=3):
    """Tabela[] → [(görünen_ad, ayrıntı_metni), ...], ek_sayı.
    Örn: [("Sağa dön", "3.8 m · %94"), ("Durak", "7.1 m · %88")], 0."""
    liste = []
    for t in tabelalar[:en_cok]:
        ad = TABELA_AD.get(t.sinif, t.sinif)
        parca = []
        if math.isfinite(t.mesafe) and t.mesafe > 0.0:
            parca.append(f"{t.mesafe:.1f} m")
        else:
            parca.append("mesafe ölçülemedi")
        parca.append(f"%{t.guven * 100.0:.0f}")
        liste.append((ad, " · ".join(parca)))
    return liste, max(0, len(tabelalar) - en_cok)
