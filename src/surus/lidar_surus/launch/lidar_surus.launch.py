"""Aracı LiDAR (+ ZED 2) ile sürmek için her şey: LiDAR sürücüsü + engel_node + nesne_node +
ZED wrapper + zed_alan_node + araç katmanı (serial_comm_node + gamepad_node) + mutex_node + RViz.

  ros2 launch lidar_surus lidar_surus.launch.py                  # araçta, tam sistem
  ros2 launch lidar_surus lidar_surus.launch.py kuru:=true       # Teensy'ye YAZMA (masada)
  ros2 launch lidar_surus lidar_surus.launch.py seri:=5byte      # yeni firmware (varsayılan eski)
  ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false   # kumandasız
  ros2 launch lidar_surus lidar_surus.launch.py zed:=false       # sadece LiDAR (ZED yok)
  ros2 launch lidar_surus lidar_surus.launch.py tabela:=true     # ZED ile tabela algılama (best.pt)
  ros2 launch lidar_surus lidar_surus.launch.py rviz:=false      # ekransız
  ros2 launch lidar_surus lidar_surus.launch.py surucu:=false    # kayıt (rosbag) oynatırken
                                                                 # (LiDAR ve ZED sürücüsü açılmaz)
  ros2 launch lidar_surus lidar_surus.launch.py algilama:=false  # LiDAR sürücüsü + algılama zaten açık
                                                                 # (ör. ayrı bir lidar_algilama.launch)

ZED wrapper (zed_wrapper) ~/ros2_ws'te derlidir. zed:=true için o çalışma alanı da yüklenmeli:
  source ~/ros2_ws/install/setup.bash   (robotaksi_ws'in setup.bash'inden ÖNCE)
ZED alanı (açı / mesafe): zed_algilama/config/zed_alan_params.yaml, canlı: ros2 param set /zed_alan ...

Araç ölçüleri robotaksi_baslat/config/arac_olculeri.yaml'dan okunur; algılama geometrisi ve
DUR mesafeleri onlardan hesaplanır. Doldurulmamışsa araçta (kuru:=false) launch açılmaz.

Araç açılışta FRENDEDİR. Kalkmak için:   ros2 param set /mutex_node surus_aktif true
Durdurmak için:                          ros2 param set /mutex_node surus_aktif false
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotaksi_baslat.olculer import olculeri_oku
from robotaksi_baslat.olculer import surus_parametreleri as olculer_surus_parametreleri

def _evet(context, ad):
    return LaunchConfiguration(ad).perform(context).lower() == 'true'


def _kur(context):
    surus = get_package_share_directory('lidar_surus')
    algilama = get_package_share_directory('lidar_algilama')
    arac = get_package_share_directory('arac_haberlesme')
    eylemler = []

    # --- Araç ölçüleri ---
    olcu_yolu = LaunchConfiguration('olculer').perform(context)
    o = olculeri_oku(olcu_yolu)
    dolu = o is not None
    kuru = _evet(context, 'kuru')
    surus_parametreleri = {}
    if dolu:
        # nesne mesafesi LiDAR'dan ölçülür; boşluklar ön tampondan (robotaksi_baslat/olculer.py)
        surus_parametreleri = olculer_surus_parametreleri(o)
        eylemler.append(LogInfo(msg=f'Arac olculeri: {olcu_yolu}  -> mutex_node '
                                    f'{surus_parametreleri}'))
    elif kuru:
        eylemler.append(LogInfo(
            msg=f'UYARI: {olcu_yolu} doldurulmamis. Masa (kuru) denemesi: kayitli ayarlarla devam.'))
    else:
        raise RuntimeError(
            f'\n\n  ARAC OLCULERI GIRILMEMIS: {olcu_yolu}\n'
            '  Aracta surmeden once LiDAR yuksekligi ve tampon / kenar mesafelerini yazin.\n'
            '  (Masada denemek icin: kuru:=true)\n')

    # --- LiDAR sürücüsü + algılama ---
    if _evet(context, 'algilama'):
        if _evet(context, 'surucu'):
            # robotaksi_baslat'taki sürücü
            # ayarı (LiDAR'ın takılış açısı düzeltmesi dahil, lidar_yon_ayari yazar)
            eylemler.append(Node(
                namespace='rslidar_sdk',
                package='rslidar_sdk',
                executable='rslidar_sdk_node',
                output='screen',
                parameters=[{'config_path': os.path.join(
                    get_package_share_directory('robotaksi_baslat'), 'config',
                    'lidar_surucu.yaml')}],
            ))
        eylemler.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(algilama, 'launch', 'lidar_algilama.launch.py')),
            launch_arguments={'arac_olculeri': olcu_yolu if dolu else ''}.items(),
        ))
    elif dolu:
        eylemler.append(LogInfo(
            msg='UYARI: algilama:=false -> arac olculeri engel_node / nesne_node\'a '
                'UYGULANMADI (onlari acan program kendi ayarlarini kullanir).'))

    # --- ZED 2: wrapper + zed_alan_node (yaya) ve/veya tabela_node (trafik tabelası) ---
    zed = _evet(context, 'zed')
    tabela = _evet(context, 'tabela')
    if (zed or tabela) and _evet(context, 'surucu'):
        try:
            zed_wrapper = get_package_share_directory('zed_wrapper')
        except PackageNotFoundError:
            raise RuntimeError(
                '\n\n  ZED SURUCUSU (zed_wrapper) BULUNAMADI.\n'
                '  ~/ros2_ws yuklu degil: source ~/ros2_ws/install/setup.bash\n'
                '  (robotaksi_ws\'in setup.bash\'inden once). ZED\'siz surmek icin: '
                'zed:=false tabela:=false\n')
        zed_args = {'camera_model': LaunchConfiguration('zed_model').perform(context)}
        if not zed:
            zed_args['ros_params_override_path'] = os.path.join(
                get_package_share_directory('tabela_algilama'), 'config',
                'zed_sadece_goruntu.yaml')
        eylemler.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(zed_wrapper, 'launch', 'zed_camera.launch.py')),
            launch_arguments=zed_args.items(),
        ))
    if zed:
        eylemler.append(Node(
            package='zed_algilama',
            executable='zed_alan_node',
            name='zed_alan',              # yaml'daki en üst anahtarla aynı olmalı
            output='screen',
            parameters=[os.path.join(get_package_share_directory('zed_algilama'), 'config',
                                     'zed_alan_params.yaml')],
        ))
    if tabela:
        eylemler.append(Node(
            package='tabela_algilama',
            executable='tabela_node',
            name='tabela_algilama',       # yaml'daki en üst anahtarla aynı olmalı
            output='screen',
            parameters=[os.path.join(get_package_share_directory('tabela_algilama'), 'config',
                                     'tabela_params.yaml'), {'canli_kamera': _evet(context, 'surucu')}],
        ))

    # --- Araç katmanı ---
    eylemler.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arac, 'launch', 'arac.launch.py')),
        launch_arguments={
            'kumanda': LaunchConfiguration('kumanda').perform(context),
            'kuru': LaunchConfiguration('kuru').perform(context),
            'seri': LaunchConfiguration('seri').perform(context),
        }.items(),
    ))

    # --- Sürüş ---
    eylemler.append(Node(
        package='surus_karar',
        executable='mutex_node',
        name='mutex_node',           # yaml'daki en üst anahtarla aynı olmalı
        output='screen',
        parameters=[os.path.join(get_package_share_directory('surus_karar'), 'config', 'mutex_params.yaml'),
                    surus_parametreleri, {'zed_kullan': zed, 'tabela_kullan': tabela}] + (
                        [{'yon_tutma': LaunchConfiguration('yon_tutma').perform(context)}]
                        if LaunchConfiguration('yon_tutma').perform(context) else []),
    ))

    # --- Tek pencere: LiDAR (bulut, yelpaze, kutular) + ZED görüntüsü (alan, kutular, karar) ---
    if _evet(context, 'rviz'):
        eylemler.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_surus',
            output='log',
            arguments=['-d', os.path.join(surus, 'rviz', 'lidar_zed.rviz')],
        ))
    return eylemler


def generate_launch_description():
    varsayilan_olculer = os.path.join(
        get_package_share_directory('robotaksi_baslat'), 'config', 'arac_olculeri.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('surucu', default_value='true',
                              description='LiDAR ve ZED surucusunu ac (rosbag oynatirken false)'),
        DeclareLaunchArgument('zed', default_value='true',
                              description='ZED 2 ile yaya algila (false: sadece LiDAR)'),
        DeclareLaunchArgument('tabela', default_value=LaunchConfiguration('zed'),
                              description='ZED ile trafik tabelasi algila (best.pt -> /tabela/liste)'),
        DeclareLaunchArgument('zed_model', default_value='zed2',
                              description='ZED kamera modeli (zed_wrapper camera_model)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='LiDAR + ZED goruntusunu tek RViz penceresinde ac'),
        DeclareLaunchArgument('algilama', default_value='true',
                              description='Surucu + engel_node + nesne_node ac (zaten aciksa false)'),
        DeclareLaunchArgument('kumanda', default_value='true',
                              description='gamepad_node ac'),
        DeclareLaunchArgument('seri', default_value='eski',
                              description='eski: tek byte firmware (RC kumanda, SWA) | 5byte: yeni firmware'),
        DeclareLaunchArgument('kuru', default_value='false',
                              description="true: Teensy'ye yazma (masada deneme)"),
        DeclareLaunchArgument('olculer', default_value=varsayilan_olculer,
                              description='Arac olculeri dosyasi'),
        DeclareLaunchArgument('yon_tutma', default_value='',
                              description="Bos: yaml'daki deger. rota: direksiyon /rota/komut'tan "
                                          "(rota_surus.launch.py verir)"),
        OpaqueFunction(function=_kur),
    ])
