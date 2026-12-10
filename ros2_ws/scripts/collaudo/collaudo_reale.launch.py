"""Stima per il collaudo sul drone VERO: FAST-LIO sul Mid-360 e il ponte della stima verso PX4.

Gli stessi nodi e topic della simulazione (/drone_1/lio/odometry, /drone_1/lio/salute,
/fmu/in/vehicle_visual_odometry), a tempo reale e senza nulla di Gazebo. Il driver Livox e
l'agente DDS li avvia avvia_collaudo.sh. Uso: ros2 launch collaudo_reale.launch.py

Se c'e' una telecamera USB (CAMERA_DEV, di serie /dev/video0; CAMERA=0 per non avviarla) la
pubblica su /camera/image_raw con cam2image di image_tools (gia' in ROS, OpenCV): 640x480 a
10 Hz. Per ora serve solo alla fase 1 del collaudo (la missione fa la mappa grigia).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

QUI = os.path.dirname(os.path.abspath(__file__))


def montaggio_lidar():
    """Posizione (m) e rotazione (gradi) del Mid-360 sul drone, come in run_reale_exploration.sh:
    LIDAR_POS (di serie 0.16,0,0.02, misurata il 1 dicembre 2026) e LIDAR_ROT (di serie 0,0,0: oggi e' montato dritto;
    col supporto a 45 gradi 0,45,0). Le usa il ponte della stima per mandare a PX4 la posa del
    corpo e non quella del sensore (c2x_px4_bridge/montaggio_lidar.hpp, 30 novembre 2026)."""
    pos = [float(v) for v in os.environ.get('LIDAR_POS', '0.16,0,0.02').split(',')]
    rot = [float(v) for v in os.environ.get('LIDAR_ROT', '0,0,0').split(',')]
    if len(pos) != 3 or len(rot) != 3:
        raise RuntimeError('LIDAR_POS e LIDAR_ROT vogliono tre valori separati da virgole')
    return pos, rot


def telecamera():
    dev = os.environ.get('CAMERA_DEV', '/dev/video0')
    if os.environ.get('CAMERA', '1') != '1' or not os.path.exists(dev):
        return []
    num = dev.rstrip('0123456789')
    num = int(dev[len(num):]) if dev[len(num):] else 0
    return [Node(
        package='image_tools', executable='cam2image', name='telecamera', output='log',
        # CAMERA_LARGHEZZA / CAMERA_ALTEZZA: con la TOALLIN 2K (16:9) un formato 16:9, es. 1280x720
        parameters=[{'device_id': num, 'width': int(os.environ.get('CAMERA_LARGHEZZA', '640')),
                     'height': int(os.environ.get('CAMERA_ALTEZZA', '480')), 'frequency': 10.0,
                     'reliability': 'best_effort', 'frame_id': 'telecamera'}],
        remappings=[('image', '/camera/image_raw')],
    )]


def generate_launch_description():
    ns = '/drone_1'
    lidar_pos, lidar_rot = montaggio_lidar()
    return LaunchDescription(telecamera() + [
        Node(
            package='fast_lio', executable='fastlio_mapping', name='fast_lio', namespace=ns,
            output='log',
            # FAST_LIO_CONFIG (avvia_collaudo.sh): per esempio fast_lio_mid360_aperto.yaml per le
            # prove all'aperto (fasi 9 e 10); un nome senza cartella si cerca accanto a questo file.
            # rot_iniziale: terna del mondo = corpo all'avvio col lidar inclinato (presuppone il
            # drone in piano: col Mid-360 dritto non si passa e FAST-LIO resta come prima).
            parameters=[os.path.join(QUI, os.environ.get('FAST_LIO_CONFIG') or 'fast_lio_mid360.yaml')]
                       + ([{'mapping.rot_iniziale': lidar_rot}] if any(lidar_rot) else []),
            remappings=[('/Odometry', f'{ns}/lio/odometry'),
                        ('/cloud_registered', f'{ns}/lio/cloud'),
                        ('/path', f'{ns}/lio/path'),
                        ('/lio_salute', f'{ns}/lio/salute')],
        ),
        # Stima di FAST-LIO dentro PX4 come visione esterna, con i controlli di salute
        # (atterraggio se i punti agganciati restano sotto 500 o se la stima diverge).
        Node(
            package='c2x_px4_bridge', executable='lio_to_px4_bridge', name='lio_to_px4_bridge',
            namespace=ns, output='log',
            parameters=[{'px4_ns': '', 'lio_topic': f'{ns}/lio/odometry',
                         'salute_topic': f'{ns}/lio/salute',
                         'salute_min_agganciati':
                             float(os.environ.get('SALUTE_MIN_AGGANCIATI', 500)),
                         'lidar_offset_body': lidar_pos, 'lidar_rot_body': lidar_rot}],
        ),
    ])
