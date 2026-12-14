"""Dünya çerçevesinde tek bir kilitli kaçış profili ve geçilen nesneler."""

import math
from dataclasses import dataclass, fields, replace

import numpy as np

from .geometri import Profil, Referans, bulut_kapali, donus, egri_uygun, teker_acisi


@dataclass(frozen=True)
class Ayarlar:
    dingil_mesafesi: float = 1.48
    lidar_arka_dingil: float = 1.737
    lidar_on_tampon: float = 0.60
    lidar_arka_tampon: float = 2.05
    arac_yari_genislik: float = 0.625
    maks_direksiyon_derece: float = 30.
    ileri_bakis: float = 2.5
    baslangic_siniri: float = 5.
    sapma_siniri: float = 5.
    bitis_mesafesi: float = 1.
    zaman_asimi: float = 0.5
    izleme_mesafesi: float = 10.
    dur_mesafesi: float = 3.0
    kacis_baslat_mesafesi: float = 5.
    serit_payi: float = 0.225
    yan_guvenlik_payi: float = 0.55
    min_kayma: float = 1.5
    maks_kayma: float = 3.2
    min_gecis_boyu: float = 3.5
    on_pay: float = 1.
    arka_gecis_payi: float = 2.2
    donus_boyu: float = 4.5
    bosluk_payi: float = 0.25
    bosluk_min_nokta: int = 8
    yaya_dur_mesafesi: float = 6.
    yaya_koridor_genisligi: float = 1.95
    gecilen_yaricap: float = 1.2
    gecilen_pay: float = 0.5
    bellek_suresi: float = 30.
    bellek_mesafesi: float = 15.
    yavas_hiz: float = 0.4
    carpisma_suresi_dur: float = 2.5
    maks_sicrama: float = 1.
    maks_yon_sicramasi: float = 25.

    def __post_init__(self):
        if (not all(0 < getattr(self, f.name) < math.inf for f in fields(self))
                or self.maks_direksiyon_derece >= 90 or self.min_kayma > self.maks_kayma
                or self.kacis_baslat_mesafesi > self.izleme_mesafesi
                or self.yan_guvenlik_payi <= self.bosluk_payi):
            raise ValueError("Geçersiz kaçış ayarları")

    @property
    def kappa(self):
        return math.tan(math.radians(self.maks_direksiyon_derece)) / self.dingil_mesafesi

    def gecis(self, kayma):
        return max(self.min_gecis_boyu, math.pi * math.sqrt(abs(kayma) / (2 * 0.85 * self.kappa)))


@dataclass(frozen=True)
class Cisim:
    id: int
    sinif: str
    xy: np.ndarray
    yon: float
    yari_boy: np.ndarray
    x_lidar: float
    hareketli: bool
    hiz: float
    ttc: float

    def keser(self, yol, yaricap):
        # Dönük kutuya en yakın nokta. Yalnız ZED kaydında boyutlar sıfırdır.
        yerel = (yol - self.xy) @ donus(self.yon)
        fark = np.maximum(0., np.abs(yerel) - self.yari_boy)
        return np.any((fark * fark).sum(axis=1) <= yaricap ** 2)


@dataclass(frozen=True)
class Engel:
    cisim: Cisim
    on: float
    arka: float
    sag: float
    sol: float


@dataclass
class Karar:
    durum: str
    sebep: str
    derece: float = 0.

    @property
    def dur(self):
        return self.durum not in ('NORMAL', 'IZLIYOR', 'KACISTA', 'DONUSTE')


class Planlayici:
    def __init__(self, ayar, rota=None):
        self.a = ayar
        self.duz = rota is None
        self.ref = rota
        self.ilerleme = None
        self.profil = None
        self.hedefler = []
        self.gecilen = []
        self.durdu = False
        self.yaya_fren_acisi = None
        self.s = 0.
        self.d = 0.

    def konum(self, poz):
        a = self.a
        if self.ref is None:
            self.baslangic = poz
            self.ref = Referans.duz(poz)
        if self.duz and self.ref.s[-1] - self.s < 40:
            self.ref = Referans.duz(self.baslangic, round(self.ref.s[-1]) + 200)

        self.poz = poz
        self.dingil = poz[:2] - donus(poz[2])[:, 0] * a.lidar_arka_dingil
        onceki = self.ilerleme
        if onceki is None:
            ilerleme, _, sapma = self.ref.izdusus(self.dingil)
            if sapma > a.baslangic_siniri:
                return Karar('ROTA_DUR', f'arac rotaya {sapma:.1f} m uzak')
        else:
            ilerleme, _, sapma = self.ref.izdusus(self.dingil, onceki, onceki + 5.)
            ilerleme = max(ilerleme, onceki)
        self.ilerleme = ilerleme
        self.s, self.d, _ = self.ref.izdusus(poz[:2], ilerleme - 1., ilerleme + 5.)
        if not self.duz and self.ref.s[-1] - ilerleme - a.lidar_arka_dingil < a.bitis_mesafesi:
            return Karar('ROTA_DUR', 'rota bitti')
        if sapma > a.sapma_siniri + (a.maks_kayma if self.profil else 0.):
            return Karar('ROTA_DUR', f'rotadan sapti {sapma:.1f} m')

    def yol(self, son, profil=None, adim=0.2):
        return self._yol(self.s, son, profil, adim)

    def _yol(self, bas, son, profil, adim):
        son = min(son, self.ref.s[-1])
        s = np.linspace(min(bas, son), son, max(1, math.ceil((son - bas) / adim)) + 1)
        return self.ref.noktalar(s, profil.kayma(s) if profil else 0.)

    def _guvenlik_yolu(self, son, bas=None, adim=0.2):
        bas = self.s if bas is None else bas
        a, profil = self.a, self.profil
        if profil is None and abs(self.d) > 0.1:
            gecis_son = self.s + a.gecis(self.d)
            profil = Profil(self.s, self.d, gecis_son, 0., gecis_son, gecis_son)
        yol = self._yol(bas, son, profil, adim)
        if self.profil is None:
            return yol
        delta = self.d - profil.kayma(self.s)
        if abs(delta) <= 0.2:
            return yol
        # Kilitli güzergâhı ve aracın o güzergâha bağlandığı yolu birlikte tara.
        boy = a.gecis(delta)
        bitis = min(son, self.ref.s[-1], self.s + boy)
        if bas >= bitis:
            return yol
        s = np.linspace(bas, bitis, math.ceil((bitis - bas) / adim) + 1)
        d = profil.kayma(s) + delta * (1 + np.cos(np.pi * (s - self.s) / boy)) / 2
        return np.vstack((yol, self.ref.noktalar(s, d)))

    def _engel(self, cisim):
        # Kutu boyunu ve enini yerel rota teğetine izdüşür.
        _, d, _, i = self.ref.izdusus_parca(
            cisim.xy, self.s - 5., self.s + self.a.izleme_mesafesi + 10.)
        tx, ty = self.ref.yon[i]
        # Parça ucuna kırpılmış izdüşümde, ucun ötesindeki boyuna mesafeyi koru.
        s = float(self.ref.s[i] + (cisim.xy - self.ref.yol[i]) @ self.ref.yon[i])
        aci = cisim.yon - math.atan2(ty, tx)
        boy, en = np.abs(donus(aci)) @ cisim.yari_boy
        return Engel(cisim, s - boy, s + boy, d - en, d + en)

    def gecildi(self, cisim):
        return any(np.linalg.norm(cisim.xy - eski.xy) <= self.a.gecilen_yaricap
                   for eski, _ in self.gecilen)

    def _bellek(self, cisimler, zaman):
        a = self.a
        self.gecilen = [(c, t) for c, t in self.gecilen if zaman - t <= a.bellek_suresi
                        and np.linalg.norm(c.xy - self.poz[:2]) <= a.bellek_mesafesi]
        kalan = []
        for e in self.hedefler:
            gorunuyor = any(c.id == e.cisim.id and c.x_lidar >= a.lidar_on_tampon for c in cisimler)
            if not gorunuyor and self.s - a.lidar_arka_tampon > e.arka + a.gecilen_pay:
                self.gecilen.append((e.cisim, zaman))
            else:
                kalan.append(e)
        self.hedefler = kalan

    def _adaylar(self, cisimler):
        a = self.a
        yari = a.arac_yari_genislik + a.serit_payi
        adaylar = []
        for c in cisimler:
            if c.sinif != 'engel' or (c.hareketli and c.hiz >= a.yavas_hiz) or self.gecildi(c):
                continue
            e = self._engel(c)
            mesafe = e.on - self.s - a.lidar_on_tampon
            if (mesafe <= a.izleme_mesafesi and e.arka >= self.s + a.lidar_on_tampon
                    and e.sag <= yari and e.sol >= -yari):
                adaylar.append(e)
        return sorted(adaylar, key=lambda e: e.on)

    def _acik(self, profil, noktalar, cisimler):
        a = self.a
        if profil.son + a.bitis_mesafesi + a.lidar_arka_dingil > self.ref.s[-1]:
            return False
        yol = self.yol(profil.son, profil)
        yaricap = a.arac_yari_genislik + a.bosluk_payi
        if not egri_uygun(yol, a.kappa):
            return False
        if profil is self.profil and abs(self.d - profil.kayma(self.s)) > 0.2:
            yol = self._guvenlik_yolu(profil.son)
        for c in cisimler:
            pay = max(yaricap, a.yaya_koridor_genisligi / 2) if c.sinif == 'yaya' else yaricap
            if c.keser(yol, pay):
                return False
        return not bulut_kapali(yol, noktalar, yaricap, a.bosluk_min_nokta)

    def _arka_kurtarma(self):
        a = self.a
        return max(a.arka_gecis_payi, a.lidar_arka_tampon
                   + max(0., a.ileri_bakis - a.lidar_arka_dingil) + a.bosluk_payi)

    def _gecis_profili(self, grup, yon):
        a = self.a
        kenar = max(e.sol if yon > 0 else -e.sag for e in grup)
        kayma = max(a.min_kayma, kenar + a.arac_yari_genislik + a.yan_guvenlik_payi)
        hedef = yon * kayma
        giris = a.gecis(hedef - self.d)
        if kayma > a.maks_kayma or giris + a.on_pay > a.izleme_mesafesi:
            return None
        cikis = max(e.arka for e in grup) + self._arka_kurtarma()
        son = cikis + max(a.donus_boyu, giris, a.gecis(hedef))
        return Profil(self.s, self.d, self.s + giris, hedef, cikis, son)

    def _giris_acik(self, yon, engel):
        # Kutuya kadar zorunlu açıklığı kazanmak için gereken geçiş boyu.
        # Daha geniş yanal hedefe kutunun yanında ulaşılabilir.
        a = self.a
        kenar = engel.sol if yon > 0 else -engel.sag
        gerekli = max(0., kenar + a.arac_yari_genislik + a.bosluk_payi - yon * self.d)
        return engel.on - self.s >= a.gecis(gerekli)

    def _baslat(self, adaylar, noktalar, cisimler):
        a = self.a
        engel = adaylar[0]
        uzak = engel.on - self.s - a.lidar_on_tampon
        denemeler = []
        for yon in (1, -1):
            profil = self._gecis_profili([engel], yon)
            if profil is not None:
                denemeler.append((yon, profil))
        if not denemeler:
            return self._dur('KACIS_KAPALI', 'Kayma veya dönüş sınırı aşılıyor')
        tetik = max(p.giris - self.s + a.on_pay for _, p in denemeler)
        if uzak > max(a.kacis_baslat_mesafesi, tetik):
            return Karar('IZLIYOR', f'Engel #{engel.cisim.id} izleniyor ({uzak:.1f} m)')
        for yon, profil in denemeler:
            if uzak < a.min_gecis_boyu or not self._giris_acik(yon, engel):
                continue
            acik = self._acik(profil, noktalar, cisimler)
            # Dönüş bölgesindeki kutular için çıkışı ve yanal açıklığı birlikte hesapla.
            grup = [e for e in adaylar if e.on <= profil.son + a.on_pay]
            if len(grup) > 1:
                uzun = self._gecis_profili(grup, yon)
                if (uzun is not None and all(self._giris_acik(yon, e) for e in grup[1:])
                        and self._acik(uzun, noktalar, cisimler)):
                    self.profil, self.hedefler = uzun, grup
                    return
            if acik:
                self.profil, self.hedefler = profil, [engel]
                return
        return self._dur('KACIS_KAPALI', 'Yeterli geçiş mesafesi veya boş yan şerit yok')

    def _devam(self, adaylar, noktalar, cisimler):
        a, p = self.a, self.profil
        # İlk kutunun konumu oynasa da giriş ve paralel kesim sabit kalır.
        if self.s <= p.cikis or abs(self.d - p.hedef) < 0.15:
            for e in adaylar:
                if any(e.cisim.id == h.cisim.id or e.on <= h.arka + 0.1 for h in self.hedefler):
                    continue
                cikis = e.arka + self._arka_kurtarma()
                if e.on > p.son + a.on_pay or cikis <= p.cikis:
                    continue
                if self.s <= p.cikis:
                    uzun = replace(p, cikis=cikis, son=cikis + p.son - p.cikis)
                else:
                    # Dönüşe yeni başlandıysa mevcut paralel ofsetten devam et.
                    son = cikis + max(a.donus_boyu, a.gecis(self.d))
                    uzun = Profil(self.s, self.d, self.s, self.d, cikis, son)
                if self._acik(uzun, noktalar, cisimler):
                    self.profil = p = uzun
                    self.hedefler.append(e)
                break
        if self.durdu and abs(self.d) > 0.1:
            # Durulan yanal konumdan doğrudan dönülebiliyorsa yeni dönüşü kilitle.
            son = self.s + max(a.donus_boyu, a.gecis(self.d))
            donus_yolu = Profil(self.s, self.d, self.s, self.d, self.s, son)
            if not self.hedefler and self._acik(donus_yolu, noktalar, cisimler):
                self.profil = p = donus_yolu
        if not self._acik(p, noktalar, cisimler):
            return self._dur('KACIS_KAPALI', 'Kalan kaçış yolu kapalı')
        self.durdu = False
        if self.s >= p.cikis:
            return Karar('DONUSTE', 'Ana çizgiye dönülüyor')
        taraf = 'soldan' if p.hedef > 0 else 'sağdan'
        return Karar('KACISTA', f'Engel #{self.hedefler[0].cisim.id} {taraf} geçiliyor'
                     if self.hedefler else 'Paralel şeritte ilerleniyor')

    def _dur(self, durum, sebep):
        self.durdu = self.durdu or self.profil is not None
        derece = self.yaya_fren_acisi
        if derece is None:
            derece = self._aci(getattr(self, 'poz', None))
        return Karar(durum, sebep, derece)

    def tur(self, poz, cisimler, noktalar, zaman, *, acil=False, konumsuz_yaya=False,
            zed_dur=False, tabela=False):
        hata = self.konum(poz)
        if hata:
            return hata
        a = self.a
        self._bellek(cisimler, zaman)
        if self.profil and self.s >= self.profil.son:
            self.profil = None
            self.durdu = False
        yol = self._guvenlik_yolu(self.s + a.izleme_mesafesi + a.lidar_on_tampon)
        yari = a.arac_yari_genislik + a.bosluk_payi
        if acil or any(c.hareketli and 0 <= c.ttc < a.carpisma_suresi_dur and c.keser(yol, yari)
                       for c in cisimler):
            return self._dur('ACIL_DUR', 'Kalkan veya çarpışma süresi')
        yayalar = [c for c in cisimler if c.sinif == 'yaya']
        yaya_yolu = self._guvenlik_yolu(self.s + a.yaya_dur_mesafesi + a.lidar_on_tampon)
        if any(c.id == e.cisim.id or np.linalg.norm(c.xy - e.cisim.xy) <= a.gecilen_yaricap
               for e in self.hedefler for c in yayalar):
            if self.yaya_fren_acisi is None:
                self.yaya_fren_acisi = self._aci(poz)
            self.profil = None
            self.hedefler.clear()
            self.durdu = True
            return self._dur('YAYA_DUR', 'Kaçış hedefi yaya olarak tanındı')
        if konumsuz_yaya or any(c.keser(yaya_yolu, a.yaya_koridor_genisligi / 2) for c in yayalar):
            return self._dur('YAYA_DUR', 'Yaya algılandı')
        if zed_dur:
            return self._dur('ZED_DUR', 'ZED koridorunda yaya')
        if any(c.sinif == 'belirsiz' and c.keser(yol, yari) for c in cisimler):
            return self._dur('KACIS_KAPALI', 'Yolda sınıfı belirsiz nesne')
        adaylar = self._adaylar(cisimler)
        karar = Karar('NORMAL', '')
        if not self.profil and self.durdu:
            if abs(self.d) > 0.1:
                son = self.s + max(a.donus_boyu, a.gecis(self.d))
                self.profil = Profil(self.s, self.d, self.s, self.d, self.s, son)
            self.durdu = False
        if not self.profil and adaylar:
            karar = self._baslat(adaylar, noktalar, cisimler)
        if self.profil:
            karar = self._devam(adaylar, noktalar, cisimler)
        if karar.dur:
            return karar
        if self.profil is None:
            bas = self.s + a.lidar_on_tampon
            kisa_yol = self._guvenlik_yolu(bas + a.dur_mesafesi, bas)
            if (bulut_kapali(kisa_yol, noktalar, yari, a.bosluk_min_nokta)
                    or any(c.keser(kisa_yol, yari) for c in cisimler)):
                return self._dur('KACIS_KAPALI', 'Ön koridorda yakın engel')
        # Tabela freni ve bırakma süresi mutex'e ait. TABELA_DUR'u yeni bir
        # fren talebi olarak geri göndermeden, sonraki turda dönüşü denetle.
        if tabela and self.profil:
            self.durdu = True
        self.yaya_fren_acisi = None
        karar.derece = self._aci(poz)
        return karar

    def _aci(self, poz):
        if self.ref is None or self.ilerleme is None or poz is None:
            return 0.
        a = self.a
        hedef_s = min(self.ilerleme + a.ileri_bakis, self.ref.s[-1])
        d = self.profil.kayma(hedef_s) if self.profil else 0.
        hedef = self.ref.noktalar(np.array([hedef_s]), d)[0]
        derece = teker_acisi(a.dingil_mesafesi, *self.dingil, poz[2], *hedef)
        if not math.isfinite(derece):
            return 0.
        return max(-a.maks_direksiyon_derece, min(a.maks_direksiyon_derece, derece))
