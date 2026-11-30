# engel_node'un secili alandaki (yelpaze ya da koridor) en yakin engele gore verdigi bolge durumu (/engel/durum).
# Bu bir surus komutu DEGILDIR: "engel hangi bolgede" der; ne yapilacagina surus yontemi karar verir.
# Konumlar LiDAR frame'inde (rslidar): x = ileri, y = sol, z = yukari, metre.

uint8 GUVENLI = 0                  # alanda engel yok ya da dikkat_mesafesi'nden uzak
uint8 DIKKAT = 1                   # engel dikkat_mesafesi'nden yakin
uint8 DUR = 2                      # engel dur_mesafesi'nden yakin

std_msgs/Header header             # gelen nokta bulutunun basligi (zaman + frame)
uint8 durum                        # GUVENLI | DIKKAT | DUR (histerezisli)
bool engel_var                     # alanda en az min_nokta_sayisi nokta var mi
float32 mesafe                     # en yakin N'inci noktanin mesafesi (m; koridorda ileri, yelpazede yatay); engel yoksa +inf
geometry_msgs/Point engel_noktasi  # durumu belirleyen nokta; engel yoksa (0, 0, 0)

# Kor sensor kontrolu (engel_node kor_kontrol: true iken). LiDAR'in onu kapanir, kirlenir ya da
# LiDAR yerinden oynarsa izlenen alan "bos" gorunur; bu yuzden alanda beklenen yukseklikte
# (zemin_z ± zemin_tolerans) yeterince zemin noktasi goruluyor mu diye bakilir.
bool kor                           # true: zemin gorulmuyor, bu olcume GUVENME. kor_kontrol kapaliysa hep false
uint32 zemin_nokta_sayisi          # izlenen alanda zemin bandindaki nokta sayisi (kor_kontrol kapaliysa 0)
