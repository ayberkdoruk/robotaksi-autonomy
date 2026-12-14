"""Otonom sürüş sisteminin launch komutu (mevcut launch dosyaları tek kaynak)."""


def _b(x):
    return "true" if x else "false"


def olustur(rota_yolu, harita, zed, tabela, rviz, kuru, kayittan, ayrim=False, kacis=False):
    """rota_yolu None → rotasız sürüş (düz git, engelde dur): lidar_surus.launch.py.
    Aksi hâlde rota sürüşü: rota_surus.launch.py (lidar_surus + lokalizasyon + rota_takip)."""
    if kayittan and not kuru:
        raise ValueError("Kayıttan sürüş yalnız kuru modda çalıştırılabilir.")
    if kacis and not zed:
        raise ValueError("Kaçış için ZED yaya algılama gerekli.")
    if kuru and ayrim and not kacis:
        komut = ["ros2", "launch", "rota_surus", "kacis_izle.launch.py",
                 f"surucu:={_b(not kayittan)}", f"tabela:={_b(tabela)}", f"rviz:={_b(rviz)}"]
        if rota_yolu is not None:
            komut.extend([f"harita:={harita}", f"rota:={rota_yolu}"])
        return komut
    ortak = [f"zed:={_b(zed)}", f"tabela:={_b(tabela)}", f"rviz:={_b(rviz)}", f"kuru:={_b(kuru)}"] + (
        ["surucu:=false"] if kayittan else [])
    if kacis:
        ortak.append("kacis:=true")
    elif ayrim:
        ortak.append("ayrim:=true")
    if rota_yolu is None:
        return ["ros2", "launch", "lidar_surus", "lidar_surus.launch.py", "kumanda:=false"] + ortak
    return ["ros2", "launch", "rota_surus", "rota_surus.launch.py", f"harita:={harita}", f"rota:={rota_yolu}"] + ortak
