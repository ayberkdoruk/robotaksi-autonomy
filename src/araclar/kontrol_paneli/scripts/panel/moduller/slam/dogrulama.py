"""
Kayıt bittikten sonra gerçekten diske yazıldı mı? (Yarım / boş kayıt "kaydedildi" gösterilmez.)
ros2 bag record metadata.yaml'ı ancak düzgün kapanınca yazar; mesaj sayıları da oradadır.
"""

import os

from ...cekirdek.depolar import IMU_KONU, LIDAR_KONU, kayit_ozeti

TAMAM, UYARI, HATA = "tamam", "uyari", "hata"


def dogrula(yol, imu_bekleniyor):
    """(durum, metin, KayitOzeti | None). durum: TAMAM | UYARI (kullanılabilir ama eksik) | HATA."""
    if not yol or not os.path.isdir(yol):
        return HATA, "Kayıt klasörü oluşmadı.", None
    ozet = kayit_ozeti(yol)
    if ozet is None:
        return HATA, (f"Kayıt düzgün kapanmadı (metadata.yaml yok). Kurtarmayı denemek için: "
                      f"ros2 bag reindex {yol}"), None
    lidar, imu = ozet.sayilar.get(LIDAR_KONU, 0), ozet.sayilar.get(IMU_KONU, 0)
    if lidar == 0:
        return HATA, "Kayıt boş: LiDAR verisi yazılmadı (LiDAR açık mı, kablo takılı mı?).", ozet
    if imu_bekleniyor and imu == 0:
        return UYARI, "ZED IMU kaydedilmedi; kayıt sadece LiDAR'la kullanılabilir.", ozet
    return TAMAM, "", ozet
