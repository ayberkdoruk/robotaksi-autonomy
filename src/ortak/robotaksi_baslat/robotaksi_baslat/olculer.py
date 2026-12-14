"""Araç ölçülerinden (config/arac_olculeri.yaml) algılama ve sürüş parametrelerini hesaplar.

Tek kaynak: lidar_algilama.launch.py, lidar_surus.launch.py ve Kontrol Merkezi (Araç Ayarları)
aynı hesabı kullanır. Ölçüler LiDAR'ın merkezinden, boşluklar ön tampondan metre cinsindendir.
"""

import math

import yaml

OLCULER = ('lidar_yukseklik', 'lidar_on_tampon', 'lidar_arka_tampon',
           'lidar_sol_kenar', 'lidar_sag_kenar')


def olculeri_oku(yol):
    """arac_olculeri.yaml'ı okur. Ölçüler doldurulmamışsa (hepsi 0) None döner."""
    with open(yol) as f:
        o = yaml.safe_load(f) or {}
    if all(float(o.get(ad, 0.0)) == 0.0 for ad in OLCULER):
        return None
    eksik = [ad for ad in OLCULER if ad not in o]
    if eksik:
        raise RuntimeError(f'{yol}: eksik olcu: {", ".join(eksik)}')
    o = {ad: float(deger) for ad, deger in o.items()}
    if o['lidar_yukseklik'] <= o.get('zemin_payi', 0.15) + 0.1:
        raise RuntimeError(f'{yol}: lidar_yukseklik ({o["lidar_yukseklik"]}) cok kucuk')
    for ad in OLCULER[1:]:
        if o[ad] < 0.0:
            raise RuntimeError(f'{yol}: {ad} negatif olamaz (mesafe yazin, yon degil)')
    return o


def olculerden_parametreler(o):
    """Araç ölçülerinden (engel_node, nesne_node) parametre sözlüklerini hesaplar."""
    h = o['lidar_yukseklik']
    on = o['lidar_on_tampon']
    yarim = max(o['lidar_sol_kenar'], o['lidar_sag_kenar'])  # koridor LiDAR'a göre simetrik
    yan_pay = o.get('yan_pay', 0.35)
    zemin_payi = o.get('zemin_payi', 0.15)
    govde_payi = o.get('govde_payi', 0.04)
    # Eski ölçü dosyalarındaki geniş kırpma payı kalkanın yan şeridini silmesin.
    on_govde_payi = min(govde_payi, 0.05)
    yan_govde_payi = min(govde_payi, 0.05)

    dur = on + o.get('durma_boslugu', 2.0)
    dikkat = max(on + o.get('dikkat_boslugu', 4.0), dur + 0.5)
    koridor_yari = yarim + yan_pay
    # engel_node koridorla bakar: tampondan itibaren her mesafede aracın genişliği + yan_pay
    # (yelpaze yakında daralıp köşeleri kaçırır). gorus_genisligi sadece koridor_genislik
    # 0'a çekilirse kullanılır: o zaman DUR mesafesinde koridoru kapsayan yelpaze.
    aci = 2.0 * math.degrees(math.atan2(koridor_yari, dur))
    aci = min(max(aci, 10.0), 180.0)

    engel = {
        'merkez_aci': 0.0,
        'gorus_genisligi': round(aci, 1),
        'koridor_genislik': round(2.0 * koridor_yari, 2),
        'kor_kontrol': True,
        'zemin_z': round(-h, 2),
        'min_mesafe': round(min(on + on_govde_payi, 3.0), 2),   # aracın kendi kaputu
        'z_min': round(-(h - zemin_payi), 2),
        'dur_mesafesi': round(dur, 2),
        'dikkat_mesafesi': round(dikkat, 2),
    }
    nesne = {
        'nesne_merkez_aci': 0.0,
        'nesne_gorus_genisligi': 180.0,
        'menzil': 20.0,
        'voxel_boyu': 0.08,
        'zemin_z': round(-h, 2),
        'lidar_on_tampon': round(on, 2),
        'govde_x_min': round(-(o['lidar_arka_tampon'] + yan_govde_payi), 2),
        'govde_x_max': round(on + on_govde_payi, 2),
        'govde_y_min': round(-(o['lidar_sag_kenar'] + yan_govde_payi), 2),
        'govde_y_max': round(o['lidar_sol_kenar'] + yan_govde_payi, 2),
        'koridor_genislik': round(2.0 * koridor_yari, 2),
        'koridor_uzunluk': round(max(8.0, dikkat + 1.0), 1),
    }
    return engel, nesne


def surus_parametreleri(o):
    """mutex_node parametreleri: nesne DUR / DİKKAT mesafeleri (LiDAR'dan) ve varsa kalkis_bekleme."""
    on = o['lidar_on_tampon']
    dur = on + o.get('durma_boslugu', 2.0)
    p = {
        'nesne_dur_mesafesi': round(dur, 2),
        'nesne_dikkat_mesafesi': round(max(on + o.get('dikkat_boslugu', 4.0), dur + 0.5), 2),
    }
    for ad in ('kalkis_bekleme', 'tabela_izleme_mesafesi', 'tabela_dur_mesafesi', 'tabela_kalkis_bekleme'):
        if ad in o:
            p[ad] = round(float(o[ad]), 2)
    return p


# Çalışan sisteme canlı gönderilebilen (Araç Ayarları'nın değiştirdiği) parametreler
CANLI_ENGEL = ('dur_mesafesi', 'dikkat_mesafesi', 'koridor_genislik', 'gorus_genisligi')
CANLI_NESNE = ('koridor_genislik', 'koridor_uzunluk')
