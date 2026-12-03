"""LiDAR algılama düğümlerini (engel_node + nesne_node) başlatan launch dosyası.

Kullanım:
  ros2 launch lidar_algilama lidar_algilama.launch.py              # iki düğüm
  ros2 launch lidar_algilama lidar_algilama.launch.py nesne:=false # nesne_node'u açma
  ros2 launch lidar_algilama lidar_algilama.launch.py arac_olculeri:=<yaml>
                                                                   # araç ölçülerinden hesapla

Sürücü + algılama + RViz hepsi birden: ros2 launch lidar_surus lidar_surus.launch.py

Parametreler şu sırayla yüklenir (sonraki öncekinin üstüne yazar):
  1) config/engel_params.yaml / config/nesne_params.yaml -> paketin varsayılan değerleri
  2) ~/.ros/kontrol_merkezi/son_ayarlar.yaml -> eski ayar panelinden kalan ayarlar (varsa;
     onu yazan araç artık yok, elle düzenlenir ya da silinir)
     (dosyada "engel_node:" ve "nesne_node:" bölümleri ayrı ayrı durur)
  3) arac_olculeri verildiyse: o ölçülerden hesaplanan geometri (bakış yönü, engel koridoru,
     zemin + kör sensör kontrolü, gövde kutusu, yol koridoru, DUR / DİKKAT mesafeleri). son_ayarlar'ın geri kalanı
     (kümeleme, hareket, takip...) olduğu gibi kalır.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotaksi_baslat.olculer import olculeri_oku, olculerden_parametreler

SON_AYARLAR = os.path.expanduser('~/.ros/kontrol_merkezi/son_ayarlar.yaml')

def _kur(context):
    paket = get_package_share_directory('lidar_algilama')
    engel_parametreler = [os.path.join(paket, 'config', 'engel_params.yaml')]
    nesne_parametreler = [os.path.join(paket, 'config', 'nesne_params.yaml')]
    eylemler = []

    if os.path.exists(SON_AYARLAR):
        engel_parametreler.append(SON_AYARLAR)
        nesne_parametreler.append(SON_AYARLAR)  # dosyadaki "nesne_node:" bölümü kullanılır
        eylemler.append(LogInfo(msg=f'Kayitli ayarlar yukleniyor: {SON_AYARLAR}'))
    else:
        eylemler.append(LogInfo(msg='Kayitli ayar yok, varsayilan degerler kullaniliyor.'))

    olcu_yolu = LaunchConfiguration('arac_olculeri').perform(context)
    if olcu_yolu:
        o = olculeri_oku(olcu_yolu)
        if o is None:
            eylemler.append(LogInfo(
                msg=f'UYARI: {olcu_yolu} doldurulmamis, arac olculeri UYGULANMADI.'))
        else:
            engel, nesne = olculerden_parametreler(o)
            engel_parametreler.append(engel)
            nesne_parametreler.append(nesne)
            satirlar = [f'Arac olculeri uygulandi ({olcu_yolu}):']
            satirlar += [f'  engel_node.{k} = {v}' for k, v in engel.items()]
            satirlar += [f'  nesne_node.{k} = {v}' for k, v in nesne.items()]
            eylemler.append(LogInfo(msg='\n'.join(satirlar)))

    eylemler.append(Node(
        package='lidar_algilama',
        executable='engel_node',
        name='engel_node',          # yaml'daki en üst anahtarla aynı olmalı
        output='screen',            # terminalde canlı satırlar görünsün
        parameters=engel_parametreler,
    ))
    if LaunchConfiguration('nesne').perform(context).lower() == 'true':
        eylemler.append(Node(
            package='lidar_algilama',
            executable='nesne_node',
            name='nesne_node',      # nesne_params.yaml'daki en üst anahtarla aynı olmalı
            output='screen',
            parameters=nesne_parametreler,
        ))
    return eylemler


def generate_launch_description():
    return LaunchDescription([
        # "nesne:=false" yazılırsa nesne algılama (kutular) açılmaz
        DeclareLaunchArgument(
            'nesne', default_value='true',
            description='nesne_node (kutu/mesafe/takip) ac (true/false)'),
        DeclareLaunchArgument(
            'arac_olculeri', default_value='',
            description='Arac olculeri dosyasi (robotaksi_baslat/config/arac_olculeri.yaml); '
                        'bos = uygulama'),
        OpaqueFunction(function=_kur),
    ])
