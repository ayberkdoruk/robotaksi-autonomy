"""Modüllere verilen ortak servisler."""

from dataclasses import dataclass
from typing import Any


@dataclass
class Servisler:
    ros: Any            # RosKopru
    sistem: Any         # Sistem
    depo: Any           # Depolar
    pencere: Any = None  # ana pencere (onay pencerelerinin sahibi)
    kuru: bool = False      # geliştirici: Teensy'ye yazma (kuru:=true)
    kayittan: bool = False  # geliştirici: sürücüler açılmaz, veri ros2 bag play'den (surucu:=false)
    calisan_ayar: Any = None  # çalışan sürüş sisteminin ayarları (Araç Ayarları yazar, Sürüş çizer)
