# algilama/

Sensör verisinden çevreyi anlayan paketler: engel, nesne, şerit, tabela… Bir algılama paketi araca
komut vermez; sonuçlarını topic olarak yayınlar, sürüş yöntemleri (`surus/`) istediğini okur.

| Paket | İçerik |
|---|---|
| `lidar_algilama` | `engel_node` (DUR/DİKKAT/GÜVENLİ kararı) ve `nesne_node` (3B kutu, mesafe, etiket, takip) — [README](lidar_algilama/README.md) |
| `zed_algilama` | `zed_alan_node`: ZED 2'nin yaya kutularından seçilen açı + mesafe alanındakiler (`/zed_alan/durum`) — [README](zed_algilama/README.md) |
| `tabela_algilama` | `tabela_node`: ZED kamera görüntüsü ve derinlik haritasından YOLO (`best.pt`, 25 sınıf) ile trafik tabelaları (`/tabela/liste`, `/tabela/gorsel`) — [README](tabela_algilama/README.md) |
