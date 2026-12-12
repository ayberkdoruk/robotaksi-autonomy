# Kameradan (ZED) algılanan tek bir trafik tabelası (/tabela/liste, tabela_algilama/tabela_node).
# Bu bir sürüş komutu DEĞİLDİR: ne yapılacağına sürüş yöntemi karar verir.
# Açı ve mesafe kamera frame'inde (zed_left_camera_frame): x = ileri, y = sol, metre.

string sinif                       # YOLO sınıf adı: "dur", "kirmizi_isik", "sagadon", ...
uint64 takip_id                    # aynı tabelanın ardışık görüntülerdeki kimliği
float32 guven                      # model güven puanı (0..1)
float32 mesafe                     # kameradan ileri mesafe (metre, derinlik haritasından); ölçülemediyse +inf
float32 aci                        # yatay açı (derece, 0 = ileri, + = sol); camera_info yoksa 0
int32 x1                           # görüntüdeki kutu sol üst x (piksel)
int32 y1                           # görüntüdeki kutu sol üst y (piksel)
int32 x2                           # görüntüdeki kutu sağ alt x (piksel)
int32 y2                           # görüntüdeki kutu sağ alt y (piksel)
