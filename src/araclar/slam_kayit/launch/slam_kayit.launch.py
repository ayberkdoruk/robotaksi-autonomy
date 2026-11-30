"""SLAM kaydı: LiDAR + ZED 2 IMU ham olarak kaydedilir. Harita masada, GLIM ile çıkarılır.

  ros2 launch slam_kayit slam_kayit.launch.py                 # LiDAR + ZED IMU
  ros2 launch slam_kayit slam_kayit.launch.py zed:=false      # ZED açılmazsa: sadece LiDAR
  ros2 launch slam_kayit slam_kayit.launch.py ad:=bina_onu    # kayıt adına ek
  ros2 launch slam_kayit slam_kayit.launch.py kayit:=false    # kaydetmeden, sadece durum

Teensy'ye BAĞLANMAZ: araç RC kumandayla sürülür (SWA = MANUEL).
Kayıt: ~/robotaksi_kayitlar/<TARIH_SAAT>_slam[_ad]  (Ctrl+C ile biter)

LiDAR saati: sürüş ayarı (robotaksi_baslat/config/lidar_surucu.yaml) use_lidar_clock: true
kullanıyor ve LiDAR'ın iç saati 2017'de; IMU ile eşleşmez. Bu launch o dosyanın geçici bir
kopyasını use_lidar_clock: false ile kullanır (takılış açısı aynı kalır, sürüş ayarı değişmez).
"""

import os
import re
from datetime import datetime

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KAYIT_KLASORU = os.path.expanduser('~/robotaksi_kayitlar')
LIDAR_KONU = '/rslidar_points'
IMU_KONU = '/zed/zed_node/imu/data'


def _evet(context, ad):
    return LaunchConfiguration(ad).perform(context).lower() == 'true'


def _lidar_ayari():
    """lidar_surucu.yaml'ın use_lidar_clock: false olan geçici kopyası."""
    asil = os.path.join(get_package_share_directory('robotaksi_baslat'), 'config',
                        'lidar_surucu.yaml')
    with open(asil, encoding='utf-8') as f:
        metin = f.read()
    yeni, n = re.subn(r'use_lidar_clock:\s*true', 'use_lidar_clock: false', metin)
    if n == 0 and not re.search(r'use_lidar_clock:\s*false', metin):
        raise RuntimeError(f'\n\n  {asil} içinde use_lidar_clock bulunamadı.\n')
    kopya = '/tmp/slam_kayit_lidar_surucu.yaml'
    with open(kopya, 'w', encoding='utf-8') as f:
        f.write(yeni)
    return kopya


def _kur(context):
    eylemler = []
    zed = _evet(context, 'zed')
    kayit = _evet(context, 'kayit')

    # --- LiDAR sürücüsü (bilgisayar saatiyle) ---
    eylemler.append(Node(
        namespace='rslidar_sdk',
        package='rslidar_sdk',
        executable='rslidar_sdk_node',
        output='screen',
        parameters=[{'config_path': _lidar_ayari()}],
    ))

    # --- ZED 2: sadece IMU lazım. Yoksa kayıt yine LiDAR'la alınır. ---
    if zed:
        try:
            zed_wrapper = get_package_share_directory('zed_wrapper')
        except PackageNotFoundError:
            zed_wrapper = None
            zed = False
            eylemler.append(LogInfo(msg='\n\n  ZED SURUCUSU (zed_wrapper) BULUNAMADI '
                                        '(~/ros2_ws yuklu degil). Kayit SADECE LiDAR ile '
                                        'aliniyor.\n'))
        if zed_wrapper:
            eylemler.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(zed_wrapper, 'launch', 'zed_camera.launch.py')),
                launch_arguments={
                    'camera_model': 'zed2',
                    'ros_params_override_path': os.path.join(
                        get_package_share_directory('slam_kayit'), 'config', 'zed_imu.yaml'),
                }.items(),
            ))

    # --- Kayıt ---
    klasor = ''
    if kayit:
        ad = LaunchConfiguration('ad').perform(context).strip()
        klasor = os.path.join(
            KAYIT_KLASORU,
            datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '_slam' + (f'_{ad}' if ad else ''))
        os.makedirs(KAYIT_KLASORU, exist_ok=True)
        konular = [LIDAR_KONU] + ([IMU_KONU, '/tf_static'] if zed else [])
        eylemler.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', klasor, '--topics'] + konular,
            output='screen',
        ))

    # --- Durum satırı ---
    eylemler.append(Node(
        package='slam_kayit',
        executable='kayit_durum',
        name='slam_kayit_durum',
        output='screen',
        parameters=[{'zed': zed, 'kayit_klasoru': klasor}],
    ))
    return eylemler


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('zed', default_value='true',
                              description='ZED 2 IMU da kaydedilsin (false: sadece LiDAR)'),
        DeclareLaunchArgument('kayit', default_value='true',
                              description='false: kaydetme, sadece sensörleri ve durumu göster'),
        DeclareLaunchArgument('ad', default_value='',
                              description='Kayıt klasörü adına eklenecek kısa ad'),
        OpaqueFunction(function=_kur),
    ])
