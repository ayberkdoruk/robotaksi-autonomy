# Sürüş

| Paket | Sorumluluk |
|---|---|
| [surus_karar](surus_karar/README.md) | `mutex_node` etkin algılama ve rota girdilerini değerlendirip `/arac/komut` ve `/mutex_node/durum` yayınlar. |
| [lidar_surus](lidar_surus/README.md) | Algılama, karar, seri sürücü ve isteğe bağlı RViz için ortak launch. |
| [rota_surus](rota_surus/README.md) | Haritada konum bulur, rotayı izler ve `/rota/komut` üzerinden direksiyon ve durma isteği yayınlar. |

Yeni bir sürüş yöntemi, karar düğümüne kendi isteğini iletir. Seçili yöntemin verisi kesildiğinde `mutex_node` fren verir. Seri düğüm ayrıca nihai komut akışını izler ve zaman aşımında fren uygular.
