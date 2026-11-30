"""
Modül sözleşmesi: her sekme bu sınıftan türer.

Kural: bir modül başka bir modülü import ETMEZ. Ortak ihtiyaçlar servislerden (Servisler) gelir:
s.ros (RosKopru), s.sistem (Sistem), s.depo (Depolar), s.pencere (onay pencerelerinin sahibi).
Yeni sekme eklemek: moduller/<ad>/ klasörü (MODUL = SınıfAdı) + moduller/__init__.py SIRA'ya bir satır.
"""


class Modul:
    kimlik = ""
    baslik = ""

    def __init__(self, s):
        self.s = s

    def ekran(self):
        """Sekmenin QWidget'ı (bir kez oluşturulup saklanmalı)."""
        raise NotImplementedError

    def girildi(self):
        """Sekme görünür oldu."""

    def ayrildi(self):
        """Başka sekmeye geçildi (çalışan sistemler KAPANMAZ)."""

    def yenile(self):
        """10 Hz; sekme görünmezken de çağrılır (durum makineleri ilerlesin). Hafif tutulmalı."""

    def kapanabilir_mi(self):
        """Uygulama kapanmadan önce: (bool, neden). Çalışan sistemleri kabuk ayrıca sorar."""
        return True, ""
