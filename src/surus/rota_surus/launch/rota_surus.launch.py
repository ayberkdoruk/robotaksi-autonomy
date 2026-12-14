"""Rotada sürüş: lidar_surus (algılama + Teensy + mutex_node, yon_tutma:=rota)
+ lokalizasyon (hazır haritada konum) + rota_takip (direksiyon).

  ros2 launch rota_surus rota_surus.launch.py harita:=<GLIM klasörü> rota:=<rota.yaml>
  ...  kuru:=true            # Teensy'ye yazma (masada)
  ...  baslangic:=x,y,yaw    # aracın kabaca yeri (yaw radyan). Verilmezse kaydın başlangıcı.
  ...  zed:=true rviz:=true
  ...  surucu:=false         # kayıt oynatırken (LiDAR sürücüsü açılmaz)

Harita klasöründe harita.pcd olmalı (ros2 run rota_surus harita_hazirla <klasör>).
Araç açılışta FRENDEDİR. Kalkmak: ros2 param set /mutex_node surus_aktif true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotaksi_msgs.msg import AracKomutu


def _kur(context):
    harita = os.path.expanduser(LaunchConfiguration('harita').perform(context))
    rota = os.path.expanduser(LaunchConfiguration('rota').perform(context))
    pcd = os.path.join(harita, 'harita.pcd')
    if not os.path.exists(pcd):
        raise RuntimeError(f'\n\n  HARITA YOK: {pcd}\n  Once: ros2 run rota_surus harita_hazirla {harita}\n')
    if not os.path.exists(rota):
        raise RuntimeError(f'\n\n  ROTA YOK: {rota}\n')

    # Başlangıç: argüman > kaydın ilk konumu
    bas = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
    bilgi = os.path.join(harita, 'harita_bilgi.yaml')
    if os.path.exists(bilgi):
        with open(bilgi, encoding='utf-8') as f:
            bas.update((yaml.safe_load(f) or {}).get('baslangic', {}))
    arg = LaunchConfiguration('baslangic').perform(context).strip()
    if arg:
        x, y, yaw = (float(v) for v in arg.split(','))
        bas.update(x=x, y=y, yaw=yaw)

    ayar = os.path.join(get_package_share_directory('rota_surus'), 'config', 'rota_params.yaml')
    mutex_ayari = os.path.join(get_package_share_directory('surus_karar'), 'config', 'mutex_params.yaml')
    with open(ayar, encoding='utf-8') as f:
        takip = yaml.safe_load(f)['rota_takip']['ros__parameters']
    with open(mutex_ayari, encoding='utf-8') as f:
        mutex = yaml.safe_load(f)['mutex_node']['ros__parameters']
    duz, birim = mutex['duz_direksiyon'], mutex['rota_birim_derece']
    pay = min(duz - AracKomutu.DIREKSIYON_SOL, AracKomutu.DIREKSIYON_SAG - duz)
    if not pay > 0 or not birim > 0:
        raise RuntimeError('Rota takibi için direksiyon kalibrasyonu geçersiz.')
    sinir = min(float(takip['maks_direksiyon_derece']), pay / birim, 30.0)
    surus = get_package_share_directory('lidar_surus')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(surus, 'launch', 'lidar_surus.launch.py')),
            launch_arguments={
                'yon_tutma': 'rota',
                'kacis': LaunchConfiguration('kacis'),
                'kacis_onizleme': LaunchConfiguration('kacis_onizleme'),
                'kacis_rotasi': rota,
                'kumanda': 'false',
                'zed': LaunchConfiguration('zed').perform(context),
                'ayrim': LaunchConfiguration('ayrim').perform(context),
                'tabela': LaunchConfiguration('tabela').perform(context),
                'kuru': LaunchConfiguration('kuru').perform(context),
                'rviz': LaunchConfiguration('rviz').perform(context),
                'seri': LaunchConfiguration('seri').perform(context),
                'surucu': LaunchConfiguration('surucu').perform(context),
            }.items(),
        ),
        Node(
            package='rota_surus', executable='lokalizasyon_node', name='lokalizasyon', output='screen',
            parameters=[ayar, {'harita_dosyasi': pcd, 'baslangic_x': float(bas['x']),
                               'baslangic_y': float(bas['y']), 'baslangic_z': float(bas['z']),
                               'baslangic_yaw': float(bas['yaw']),
                               'zaman_asimi': float(takip.get('zaman_asimi', 0.5))}],
        ),
        Node(
            condition=UnlessCondition(LaunchConfiguration('kacis')),
            package='rota_surus', executable='rota_takip', name='rota_takip', output='screen',
            parameters=[ayar, {'rota_dosyasi': rota, 'maks_direksiyon_derece': sinir}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('harita', description='GLIM çıktı klasörü (harita.pcd içeren)'),
        DeclareLaunchArgument('rota', description='Rota dosyası (YAML, noktalar: [[x, y], ...])'),
        DeclareLaunchArgument('baslangic', default_value='',
                              description='x,y,yaw (yaw radyan); boş: kaydın başlangıcı'),
        DeclareLaunchArgument('zed', default_value='true'),
        DeclareLaunchArgument('kacis', default_value='false', choices=['true', 'false'],
                              description='Rota takipçisi yerine engelden kaçış planlayıcısını kullan'),
        DeclareLaunchArgument('kacis_onizleme', default_value='false'),
        DeclareLaunchArgument('ayrim', default_value='false',
                              description='ZED + LiDAR sınıflarını ve RViz kutularını yayınla'),
        DeclareLaunchArgument('tabela', default_value=LaunchConfiguration('zed')),
        DeclareLaunchArgument('kuru', default_value='false', description="true: Teensy'ye yazma"),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('seri', default_value='eski'),
        DeclareLaunchArgument('surucu', default_value='true',
                              description='false: LiDAR surucusu acilmaz (kayit oynatirken)'),
        OpaqueFunction(function=_kur),
    ])
