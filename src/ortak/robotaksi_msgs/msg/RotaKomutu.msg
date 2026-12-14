# Rota takipçisinin (rota_surus/rota_takip) sürüş düğümüne verdiği direksiyon isteği (/rota/komut).
# Gaz / fren kararı yine sürüş düğümünde (mutex_node, yon_tutma:=rota): engelde durma kuralları
# aynen geçerli. Sürüş düğümü dereceyi Teensy birimine kendisi çevirir (duz_direksiyon dahil).
#
# SÜREKLİ YAYINLAYIN (20 Hz): veri_zaman_asimi içinde gelmezse sürüş düğümü FREN yapar.

std_msgs/Header header
float32 direksiyon_derece          # tekerin istenen açısı, SOLA +
bool dur                           # true: rota bitti / konum kayıp / rotadan sapıldı -> FREN
string sebep                       # dur ise neden; değilse direksiyon neden çevrildi, düzse "" (ekranda görünür)
string kacis_durumu                # rota_takip için boş. Kaçışta karar, açı ve dur isteği aynı turdan gelir.
