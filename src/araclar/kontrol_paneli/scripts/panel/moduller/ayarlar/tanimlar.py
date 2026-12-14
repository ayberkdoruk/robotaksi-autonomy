"""
Araç Ayarları sekmesindeki ayarlar. Sadece sahada gerçekten değiştirilenler; yenisi eklenecekse
buraya bir satır (dosyadaki alan adı, sınırlar, açıklama, etkisi).
"""

from dataclasses import dataclass

KORIDOR = "koridor"   # dosyada değil: yan_pay'den hesaplanan toplam genişlik


@dataclass
class Ayar:
    anahtar: str        # arac_olculeri.yaml'daki alan (koridor hariç)
    ad: str
    birim: str
    alt: float
    ust: float
    adim: float
    ondalik: int
    varsayilan: float
    aciklama: str
    etki: str


SURUS_AYARLARI = [
    Ayar("durma_boslugu", "DUR mesafesi", "m", 1.0, 10.0, 0.1, 2, 3.0,
         "Düz koridorda ön tampondan ölçülen fren eşiği.",
         "Mesafeyi artırınca araç düz koridordaki engel için daha erken fren yapar."),
    Ayar("dikkat_boslugu", "DİKKAT mesafesi", "m", 1.5, 20.0, 0.1, 2, 5.0,
         "Ön tampondan uyarı eşiği. DUR mesafesinden en az 0,5 m fazla olmalı.",
         "DİKKAT bölgesi değişir. DUR mesafesi aynı kalır."),
    Ayar(KORIDOR, "Koridor genişliği", "m", 1.25, 4.0, 0.05, 2, 1.95,
         "LiDAR’ın önde izlediği şeridin toplam genişliği. En az araç kadar geniş olmalı.",
         "Koridoru genişletince yol kenarındaki nesneler de fren bölgesine girebilir."),
    Ayar("kalkis_bekleme", "Kalkış beklemesi", "sn", 1.0, 10.0, 0.5, 1, 2.0,
         "Sürüş başlatıldığında veya engel ya da yaya çekildiğinde araç bu süre boyunca bekler.",
         "Süreyi uzatınca araç kalkıştan önce daha uzun bekler."),
]

TABELA_AYARLARI = [
    Ayar("tabela_izleme_mesafesi", "Tabela izleme mesafesi", "m", 0.3, 35.0, 0.5, 1, 35.0,
         "Karar şeridi bu menzildeki en yakın tabelayı gösterir.",
         "Mesafeyi artırınca tabela karar şeridinde daha erken görünür."),
    Ayar("tabela_dur_mesafesi", "Tabelada fren mesafesi", "m", 0.3, 35.0, 0.1, 1, 3.0,
         "Dur, Yaya geçidi, Kırmızı ışık ve Taşıt giremez için kameradan ölçülür.",
         "Mesafeyi artırınca durdurucu tabelalarda daha erken fren istenir."),
    Ayar("tabela_kalkis_bekleme", "Tabela sonrası bekleme", "sn", 0.1, 35.0, 0.1, 1, 2.0,
         "Kamera bu süre boyunca durdurucu tabela görmemeli.",
         "Durdurucu tekrar görülürse bekleme yeniden başlar."),
]

AYARLAR = SURUS_AYARLARI + TABELA_AYARLARI


def alt_sinir(a, olculer, yeni):
    """Diğer değerlere bağlı alt sınır (dikkat ≥ durma + 0.5, koridor ≥ araç genişliği)."""
    if a.anahtar == "dikkat_boslugu":
        return max(a.alt, yeni["durma_boslugu"] + 0.5)
    if a.anahtar == "tabela_izleme_mesafesi":
        return max(a.alt, yeni["tabela_dur_mesafesi"])
    if a.anahtar == KORIDOR:
        return max(a.alt, 2.0 * max(olculer.get("lidar_sol_kenar", 0.0), olculer.get("lidar_sag_kenar", 0.0)))
    return a.alt
