"""Otonom sürüş sisteminin launch komutu (mevcut launch dosyaları tek kaynak)."""


def _b(x):
    return "true" if x else "false"


def olustur(rota_yolu, harita, zed, tabela, rviz, kuru, kayittan):
    """rota_yolu None → rotasız sürüş (düz git, engelde dur): lidar_surus.launch.py.
    Aksi hâlde rota sürüşü: rota_surus.launch.py (lidar_surus + lokalizasyon + rota_takip)."""
    ortak = [f"zed:={_b(zed)}", f"tabela:={_b(tabela)}", f"rviz:={_b(rviz)}", f"kuru:={_b(kuru)}"] + (
        ["surucu:=false"] if kayittan else [])
    if rota_yolu is None:
        return ["ros2", "launch", "lidar_surus", "lidar_surus.launch.py", "kumanda:=false"] + ortak
    return ["ros2", "launch", "rota_surus", "rota_surus.launch.py", f"harita:={harita}", f"rota:={rota_yolu}"] + ortak
