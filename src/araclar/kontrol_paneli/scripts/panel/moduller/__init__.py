"""
Sekmeler (modüller). Her modül kendi klasöründe, __init__.py'sinde MODUL = <Modul alt sınıfı>.

Yeni sekme eklemek: moduller/<ad>/ klasörünü yaz, aşağıdaki SIRA'ya adını ekle. Kabuğa dokunulmaz.
"""

import importlib

SIRA = ["surus", "slam", "rota", "ayarlar"]


def yukle(s):
    return [importlib.import_module(f".{ad}", __name__).MODUL(s) for ad in SIRA]
