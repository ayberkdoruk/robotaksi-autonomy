# Bir kameranın (ZED 2) seçilen alanında nesne (yaya / araç) var mı (/zed_alan/durum,
# zed_algilama/zed_alan_node). Alan: kameradan bakınca bir yatay açı aralığı, aracın önündeki
# koridor ve mesafe aralığı.
# Bu bir sürüş komutu DEĞİLDİR: ne yapılacağına sürüş yöntemi karar verir.
# Açı ve mesafe kamera frame'inde (zed_left_camera_frame): x = ileri, y = sol.

std_msgs/Header header             # ZED nesne listesinin başlığı
bool nesne_var                     # alanda nesne var mı (onay_suresi / birakma_suresi süzgecinden sonra)
uint32 nesne_sayisi                # bu karede alandaki nesne sayısı (süzgeçsiz)
string etiket                      # alandaki en yakın nesne: "yaya" | "arac"; hiç görülmediyse ""
float32 mesafe                     # en yakın nesnenin mesafesi (m; koridor açıksa ileri, kapalıysa yatay); yoksa +inf
float32 aci                        # en yakın nesnenin yatay açısı (derece, 0 = ileri, + = sol)
float32 guven                      # en yakın nesnenin ZED güveni (0..100)
# nesne_var birakma_suresi yüzünden hâlâ true iken (alan bu karede boş) etiket / mesafe / aci /
# guven alanda son görülen nesnenindir.

# Kör kamera kontrolü: görüntü çok karanlık, çok parlak (güneş), düz (lens kapalı / buğulu) ya
# da hiç gelmiyorsa kamera bir şey görmese de "alan boş" demek değildir.
bool kor                           # true: bu ölçüme GÜVENME
string kor_sebebi                  # "cok karanlik" | "cok parlak" | "kontrast yok" | "goruntu gelmiyor" | ""
float32 parlaklik                  # görüntünün ortalama parlaklığı (0..255)
float32 kontrast                   # parlaklığın standart sapması (0..255)
