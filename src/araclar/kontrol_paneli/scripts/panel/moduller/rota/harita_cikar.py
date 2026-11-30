"""
Kayıttan sürüş haritası çıkarma (masada; araç ve sensör gerekmez):
  1) GLIM (glim_rosbag): kayıttaki LiDAR (+ varsa ZED IMU) → konumlar + harita (dump klasörü)
  2) rota_surus/harita_hazirla: harita.pcd, harita_bilgi.yaml, iz.txt (rota çizimi ve sürüş için)
Ayarlar slam_kayit paketinde: config/glim_imu (IMU'lu kayıt), config/glim_lidar (sadece LiDAR).
GLIM zaten çıkarılmışsa (traj_lidar.txt var) sadece 2. adım çalışır.
"""

import os
import shlex

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

ASAMA = "=== ASAMA "     # çıktıda aşama satırı: "=== ASAMA 1/2 GLIM"
BASLANGIC_ATLA = 8.5     # sn: LiDAR'ın ilk taraması damgasız (bilinen durum), başta atlanır


def eksik():
    """Çalıştırmak için eksik olan (yoksa boş metin)."""
    try:
        get_package_share_directory("glim_ros")
    except PackageNotFoundError:
        return "GLIM (glim_ros) kurulu değil."
    try:
        get_package_share_directory("rota_surus")
    except PackageNotFoundError:
        return "rota_surus paketi derlenmemiş."
    return ""


def komut(kayit):
    """kayit: depolar.Kayit. sistem.baslat('glim', ...) için tek komut."""
    ayar = os.path.join(get_package_share_directory("slam_kayit"), "config",
                        "glim_imu" if kayit.imu else "glim_lidar")
    adimlar = []
    if not kayit.harita_var:
        adimlar += [f"echo '{ASAMA}1/2 GLIM (konumlar ve harita)'",
                    " ".join(shlex.quote(a) for a in [
                        "ros2", "run", "glim_ros", "glim_rosbag", kayit.yol, "--ros-args",
                        "-p", f"config_path:={ayar}", "-p", f"start_offset:={BASLANGIC_ATLA}",
                        "-p", f"dump_path:={kayit.harita}", "-p", "auto_quit:=true"]),
                    f"test -f {shlex.quote(os.path.join(kayit.harita, 'traj_lidar.txt'))} || "
                    "{ echo 'GLIM konum dosyası (traj_lidar.txt) üretmedi'; exit 3; }"]
    adimlar += [f"echo '{ASAMA}2/2 sürüş haritası (harita_hazirla)'",
                " ".join(shlex.quote(a) for a in ["ros2", "run", "rota_surus", "harita_hazirla", kayit.harita,
                                                   "--kayit", kayit.yol])]
    return ["bash", "-c", "set -e\n" + "\n".join(adimlar)]
