"""Kayıt silme onayı: ne silinecek, kaç GB açılacak, silinince diskte ne kadar boş yer kalacak."""

from python_qt_binding.QtWidgets import QCheckBox, QDialog

from ...cekirdek.depolar import bos_alan, boyut_metni, klasor_boyutu
from ...cekirdek.onay import OnayPenceresi


def sor(ust, kayit, rotalar):
    """None = vazgeçildi; yoksa silinecek klasörler."""
    p = SilPenceresi(ust, kayit, rotalar)
    return p.silinecek() if p.exec_() == QDialog.Accepted else None


class SilPenceresi(OnayPenceresi):
    def __init__(self, ust, kayit, rotalar):
        self.kayit = kayit
        satirlar = [("Kayıt", kayit.ad), ("Silinecek", ""), ("Açılacak yer", ""), ("Şu an boş", ""),
                    ("Silinince boş", "")]
        super().__init__(ust, "Kalıcı olarak silmek istediğine emin misin?", satirlar,
                         uyarilar=["Çöp kutusuna gitmez; silinen geri getirilemez."],
                         onay_metni="Kalıcı olarak sil", tehlikeli=True)
        self.harita_boyutu = klasor_boyutu(kayit.harita)
        self.rotalar = rotalar
        self.kutu = QCheckBox(f"Haritasını ve rotalarını da sil ({boyut_metni(self.harita_boyutu)}, "
                              f"{len(rotalar)} rota)")
        # sorulacak bir şey yalnız hem kayıt hem hazır harita varsa var
        self.kutu.setChecked(not (kayit.yol and kayit.harita_hazir))
        self.kutu.setVisible(bool(kayit.yol and kayit.harita_hazir))
        self.kutu.toggled.connect(lambda _a: self._goster())
        self.layout().insertWidget(2, self.kutu)
        self._goster()

    def silinecek(self):
        k = self.kayit
        return [y for y, sil in ((k.yol, bool(k.yol)), (k.harita, self.kutu.isChecked() and self.harita_boyutu > 0))
                if sil]

    def _goster(self):
        k, harita = self.kayit, self.kayit.harita in self.silinecek()
        parca = [f"kayıt ({boyut_metni(k.boyut)})"] if k.yol else []
        if harita:
            parca.append(f"harita ({boyut_metni(self.harita_boyutu)})" if k.harita_hazir else "yarım harita çıktısı")
            if self.rotalar:
                parca.append("rotalar: " + ", ".join(ad for ad, _ in self.rotalar))
        acilan = (k.boyut if k.yol else 0) + (self.harita_boyutu if harita else 0)
        bos = bos_alan()
        self.degerler["Silinecek"].setText(", ".join(parca))
        self.degerler["Açılacak yer"].setText(boyut_metni(acilan))
        self.degerler["Şu an boş"].setText("?" if bos is None else boyut_metni(bos))
        self.degerler["Silinince boş"].setText("?" if bos is None else f"<b>{boyut_metni(bos + acilan)}</b>")
