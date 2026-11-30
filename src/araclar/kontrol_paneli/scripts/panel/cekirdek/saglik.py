"""
Başlatma adımları: her adım "neye bakılır + ne kadar beklenir + başarısızlıkta ne yazılır".

Launch her şeyi aynı anda açar; adımlar BAĞIMLILIK SIRASIYLA DOĞRULAMADIR. Bir adım, öncekiler
tamamlanınca (TAMAM / ATLANDI) etkinleşir ve süresi o andan sayılır. Kontrol fonksiyonu
(sonuç, mesaj) döndürür: True = geçti, False = henüz değil, None = kesin hata (ör. program çöktü).
Geçmiş bir adım sonradan bozulursa (ör. LiDAR koptu) HATA olur; düzelirse yeniden TAMAM.
"""

import time

BEKLIYOR, CALISIYOR, TAMAM, HATA, ATLANDI = "bekliyor", "calisiyor", "tamam", "hata", "atlandi"


class Adim:
    def __init__(self, ad, kontrol, sure, hata, atla=False, atla_mesaji=""):
        self.ad, self.kontrol, self.sure, self.hata = ad, kontrol, sure, hata
        self.atla, self.atla_mesaji = atla, atla_mesaji
        self.durum, self.mesaj, self.baslangic = BEKLIYOR, "", 0.0


class AdimTakip:
    def __init__(self):
        self.adimlar = []
        self.calisiyor = False

    def baslat(self, adimlar):
        self.adimlar = list(adimlar)
        self.calisiyor = True

    def durdur(self):
        """Sistem kapandı: adımlar son hâlinde donar (neden görünür kalsın)."""
        self.calisiyor = False

    def temizle(self):
        self.adimlar, self.calisiyor = [], False

    def guncelle(self):
        if not self.calisiyor:
            return
        simdi = time.monotonic()
        onceki_tamam = True
        for a in self.adimlar:
            if a.atla:
                a.durum, a.mesaj = ATLANDI, a.atla_mesaji
                continue
            if not onceki_tamam:
                a.durum, a.mesaj = BEKLIYOR, ""
                continue
            if a.durum == BEKLIYOR:
                a.durum, a.baslangic = CALISIYOR, simdi
            sonuc, mesaj = a.kontrol()
            if sonuc is True:
                a.durum, a.mesaj = TAMAM, mesaj
            elif sonuc is None:
                a.durum, a.mesaj = HATA, mesaj or a.hata
            elif a.durum == TAMAM:                       # geçmişti, bozuldu
                a.durum, a.mesaj = HATA, "kesildi: " + (mesaj or a.hata)
            elif a.durum == CALISIYOR and simdi - a.baslangic > a.sure:
                a.durum, a.mesaj = HATA, a.hata
            elif a.durum == CALISIYOR:
                a.mesaj = mesaj
            elif a.durum == HATA:                        # zaman aşımı sürüyor
                pass
            onceki_tamam = a.durum == TAMAM

    def durumlar(self):
        return [(a.ad, a.durum, a.mesaj) for a in self.adimlar]

    def hazir(self):
        return bool(self.adimlar) and self.calisiyor and all(a.durum in (TAMAM, ATLANDI) for a in self.adimlar)

    def hatali(self):
        return [a for a in self.adimlar if a.durum == HATA]
