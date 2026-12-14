"""Faz 2 kuru gözlemi. Mevcut takipçiye paralel çalışır, öneri /kacis/komut'a gider."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _kur(context):
    def arg(ad):
        return LaunchConfiguration(ad).perform(context)

    rota = os.path.expanduser(arg('rota'))
    if bool(rota) != bool(arg('harita')):
        raise RuntimeError('Rotalı gözlem için harita ve rota birlikte verilmeli')
    paket = 'rota_surus' if rota else 'lidar_surus'
    baslatici = os.path.join(get_package_share_directory(paket), 'launch', paket + '.launch.py')
    ortak = {'kuru': 'true', 'zed': 'true', 'ayrim': 'true', 'tabela': arg('tabela'),
             'surucu': arg('surucu'), 'rviz': arg('rviz'), 'kumanda': 'false'}
    ortak.update(kacis='false', kacis_onizleme='true')
    if rota:
        ortak.update(harita=arg('harita'), rota=rota, baslangic=arg('baslangic'))
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(baslatici),
                                     launch_arguments=ortak.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('harita', default_value=''),
        DeclareLaunchArgument('rota', default_value=''),
        DeclareLaunchArgument('baslangic', default_value=''),
        DeclareLaunchArgument('surucu', default_value='false'),
        DeclareLaunchArgument('tabela', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_kur),
    ])
