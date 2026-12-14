"""Aracı LiDAR (+ ZED 2) ile sürmek için her şey: LiDAR sürücüsü + engel_node + nesne_node +
ZED wrapper + zed_alan_node + araç katmanı (serial_comm_node + gamepad_node) + mutex_node + RViz.

  ros2 launch lidar_surus lidar_surus.launch.py                  # araçta, tam sistem
  ros2 launch lidar_surus lidar_surus.launch.py kuru:=true       # Teensy'ye YAZMA (masada)
  ros2 launch lidar_surus lidar_surus.launch.py seri:=5byte      # yeni firmware (varsayılan eski)
  ros2 launch lidar_surus lidar_surus.launch.py kumanda:=false   # kumandasız
  ros2 launch lidar_surus lidar_surus.launch.py zed:=false       # sadece LiDAR (ZED yok)
  ros2 launch lidar_surus lidar_surus.launch.py tabela:=true     # ZED ile tabela algılama (best.pt)
  ros2 launch lidar_surus lidar_surus.launch.py rviz:=false      # ekransız
  ros2 launch lidar_surus lidar_surus.launch.py surucu:=false kuru:=true  # kayıt (rosbag) oynatırken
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

import yaml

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
    kuru = _evet(context, 'kuru')
    surucu = _evet(context, 'surucu')
    if not surucu and not kuru:
        raise RuntimeError("Kayıttan sürüş (surucu:=false) yalnız kuru:=true modda çalıştırılabilir.")

    surus = get_package_share_directory('lidar_surus')
    algilama = get_package_share_directory('lidar_algilama')
    arac = get_package_share_directory('arac_haberlesme')
    eylemler = []

    # --- Araç ölçüleri ---
    olcu_yolu = LaunchConfiguration('olculer').perform(context)
    o = olculeri_oku(olcu_yolu)
    dolu = o is not None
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

    mutex_ayari = os.path.join(get_package_share_directory('surus_karar'), 'config', 'mutex_params.yaml')
    kacis = _evet(context, 'kacis')
    onizleme = _evet(context, 'kacis_onizleme')
    if onizleme and (kacis or not kuru):
        raise RuntimeError('Önizleme yalnız kuru modda ve kaçış kapalıyken kullanılabilir.')
    ayrim = kacis or onizleme or _evet(context, 'ayrim')
    zed = _evet(context, 'zed')
    if ayrim and not zed:
        raise RuntimeError('Ayrım ve engelden kaçış için zed:=true gerekli.')
    if ayrim and not _evet(context, 'algilama'):
        eylemler.append(LogInfo(msg='Harici nesne_node için kacis_alani_yayinla:=true gerekli.'))

    yon = LaunchConfiguration('yon_tutma').perform(context)
    takip_ayari = ''
    if kacis or onizleme:
        if not dolu:
            raise RuntimeError('Engelden kaçış için araç ölçüleri gerekli.')
        # rota_surus sadece bu isteğe bağlı modda gereklidir.
        config = os.path.join(get_package_share_directory('rota_surus'), 'config')
        takip_ayari = os.path.join(config, 'rota_params.yaml')
        with open(takip_ayari, encoding='utf-8') as f:
            takip = yaml.safe_load(f)['rota_takip']['ros__parameters']
        with open(mutex_ayari, encoding='utf-8') as f:
            mutex = yaml.safe_load(f)['mutex_node']['ros__parameters']
        rota = LaunchConfiguration('kacis_rotasi').perform(context)
        if (yon == 'rota') != bool(rota):
            raise RuntimeError('Rotalı kaçış için rota dosyası ve rota yön kaynağı birlikte gerekli.')
        if kacis:
            yon = 'rota'
        # İki yönde de uygulanabilen açıyı kullan. Servo merkezinin iki yanı eşit değil.
        from robotaksi_msgs.msg import AracKomutu
        duz, birim = mutex['duz_direksiyon'], mutex['rota_birim_derece']
        pay = min(duz - AracKomutu.DIREKSIYON_SOL, AracKomutu.DIREKSIYON_SAG - duz)
        if pay <= 0 or not birim > 0:
            raise RuntimeError('Kaçış için direksiyon kalibrasyonu geçersiz.')
        takip['maks_direksiyon_derece'] = min(takip['maks_direksiyon_derece'], pay / birim, 30.0)
        plan = dict(takip, onizleme=onizleme, mod='rota' if rota else 'duz', rota_dosyasi=rota,
                    lidar_on_tampon=o['lidar_on_tampon'], lidar_arka_tampon=o['lidar_arka_tampon'],
                    arac_yari_genislik=max(o['lidar_sol_kenar'], o['lidar_sag_kenar']),
                    carpisma_suresi_dur=mutex['carpisma_suresi_dur'])
        eylemler.append(Node(
            package='rota_surus', executable='kacis_planlayici', output='screen',
            parameters=[os.path.join(config, 'kacis_params.yaml'), plan]))

    # --- LiDAR sürücüsü + algılama ---
    if _evet(context, 'algilama'):
        if surucu:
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
            launch_arguments={'arac_olculeri': olcu_yolu if dolu else '',
                              'direksiyon_ayarlari': mutex_ayari,
                              'takip_ayarlari': takip_ayari,
                              'kacis_alani_yayinla': str(ayrim).lower()}.items(),
        ))
    elif dolu:
        eylemler.append(LogInfo(
            msg='UYARI: algilama:=false -> arac olculeri engel_node / nesne_node\'a '
                'UYGULANMADI (onlari acan program kendi ayarlarini kullanir).'))

    # --- ZED 2: wrapper + zed_alan_node (yaya) ve/veya tabela_node (trafik tabelası) ---
    tabela = _evet(context, 'tabela')
    if (zed or tabela) and surucu:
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
    if ayrim:
        eylemler.append(Node(
            package='fuzyon_algilama', executable='engel_ayirici_node', output='screen',
            parameters=[os.path.join(get_package_share_directory('fuzyon_algilama'), 'config',
                                     'engel_ayirici.yaml')],
        ))
    if tabela:
        eylemler.append(Node(
            package='tabela_algilama',
            executable='tabela_node',
            name='tabela_algilama',       # yaml'daki en üst anahtarla aynı olmalı
            output='screen',
            parameters=[os.path.join(get_package_share_directory('tabela_algilama'), 'config',
                                     'tabela_params.yaml'), {'canli_kamera': surucu}],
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
        parameters=[mutex_ayari,
                    surus_parametreleri, {'zed_kullan': zed, 'tabela_kullan': tabela,
                                         'kacis_aktif': kacis}] + ([{'yon_tutma': yon}] if yon else []),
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
        DeclareLaunchArgument('kacis', default_value='false', choices=['true', 'false'],
                              description='Engelden kaçış planlayıcısını karar düğümüne bağla'),
        DeclareLaunchArgument('kacis_rotasi', default_value='',
                              description='Rota dosyası, rota_surus.launch.py tarafından verilir'),
        DeclareLaunchArgument('kacis_onizleme', default_value='false',
                              description='Kuru modda ayrı öneri yayınla'),
        DeclareLaunchArgument('ayrim', default_value='false',
                              description='ZED + LiDAR sınıflarını ve RViz kutularını yayınla'),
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
