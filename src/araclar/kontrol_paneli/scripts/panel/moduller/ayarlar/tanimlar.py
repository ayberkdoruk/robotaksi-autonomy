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


AYARLAR = [
    Ayar("tabela_izleme_mesafesi", "Tabelayı izlemeye başla", "m", 0.3, 35.0, 0.5, 1, 35.0,
         "ZED’in ölçtüğü en yakın tabela bu mesafeye girince sürüş kararında gösterilir.",
         "İzleme mesafesi büyüdükçe sürücü tabelayı karar şeridinde daha erken görür."),
    Ayar("tabela_dur_mesafesi", "Tabelada fren mesafesi", "m", 0.3, 35.0, 0.1, 1, 3.0,
         "Herhangi bir tabela ZED kameraya bu kadar yaklaştığında fren istenir.",
         "Büyütünce tabela daha uzaktayken fren istenir."),
    Ayar("tabela_kalkis_bekleme", "Tabela sonrası bekleme", "sn", 0.1, 35.0, 0.1, 1, 2.0,
         "Durduran tabela kaybolduktan sonra kamera bu süre boyunca güncel kare göndermeli.",
         "Yeni bir yakın tabela doğrulanırsa bekleme yeniden başlar."),
    Ayar("durma_boslugu", "Durma mesafesi", "m", 1.0, 10.0, 0.1, 2, 3.0,
         "Engel ya da yaya ön tampona bu kadar yaklaşınca araç durur (fren).",
         "Büyütünce araç engelden daha uzakta durur; küçültünce engele daha çok yaklaşır."),
    Ayar("dikkat_boslugu", "Dikkat mesafesi", "m", 1.5, 20.0, 0.1, 2, 5.0,
         "Engel ön tampona bu kadar yaklaşınca DİKKAT bildirilir. En az durma mesafesi + 0.5 m.",
         "DİKKAT bölgesi büyür ya da küçülür; aracın durma noktası değişmez."),
    Ayar(KORIDOR, "Yol koridoru genişliği", "m", 1.25, 4.0, 0.05, 2, 1.95,
         "Aracın önünde izlenen şeridin toplam genişliği. Sadece bu şeritteki engel ve yayalar "
         "aracı durdurur. En az aracın genişliği.",
         "Genişletince yol kenarındaki nesneler de aracı durdurur; daraltınca yandan gelenler geç fark edilir."),
    Ayar("kalkis_bekleme", "Yeniden kalkış süresi", "sn", 1.0, 10.0, 0.5, 1, 2.0,
         "Engel çekildikten sonra yol bu kadar süre boş kalınca araç yeniden hareket eder.",
         "Uzatınca araç daha temkinli kalkar; kısaltınca engel gider gitmez kalkar."),
]


def alt_sinir(a, olculer, yeni):
    """Diğer değerlere bağlı alt sınır (dikkat ≥ durma + 0.5, koridor ≥ araç genişliği)."""
    if a.anahtar == "dikkat_boslugu":
        return max(a.alt, yeni["durma_boslugu"] + 0.5)
    if a.anahtar == "tabela_izleme_mesafesi":
        return max(a.alt, yeni["tabela_dur_mesafesi"])
    if a.anahtar == KORIDOR:
        return max(a.alt, 2.0 * max(olculer.get("lidar_sol_kenar", 0.0), olculer.get("lidar_sag_kenar", 0.0)))
    return a.alt
