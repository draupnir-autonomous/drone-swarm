#!/usr/bin/env python3
"""RIGIOCA FAST-LIO SU UNA BAG DI MISSIONE (9 dicembre 2026): la stessa missione, la stessa IMU e lo
stesso lidar, con le impostazioni di FAST-LIO che si vogliono provare, in pochi minuti invece di
rifare un volo da 10 (che poi va ogni volta diverso).

Perche': a 2 m/s, o girando la webcam in volo, in cubicle_office FAST-LIO scivolava in quota di
11-68 cm quando il drone imbardava oltre ~1 rad/s (3 dicembre 2026), e le prove a percorso fisso in
office_small non lo riproducevano. Con la bag di un volo che scivola (run_multi_exploration.sh
BAG_LIO=1) le varianti si confrontano sugli stessi dati.

Cosa fa: in un dominio ROS separato (ROS_DOMAIN_ID 88) avvia fastlio_mapping come il lancio
(c2x_sim.yaml, argomenti del lidar e della IMU, montaggio mapping.rot_iniziale) piu' le varianti di
--parametri, rigioca lidar e IMU della bag col tempo della bag, registra la nuova stima e la
confronta:
  - con la stima originale (registrata nella bag): di quanto si discosta;
  - con la VERITA' del simulatore (registro di PX4 della run, valuta_lio.py): errore 3D assoluto,
    di forma e locale, coi tempi allineati sul decollo.
Uscita: <bag>/rigiochi/<nome>.csv (t, x, y, z, qw, qx, qy, qz) e una riga di riassunto, con gli
errori 3D contro la verita' di valuta_lio.py (9 dicembre: prima solo la quota).

Uso (con ROS caricato): rigioca_fastlio.py <cartella run> [--parametri "max_iteration=5,mapping.acc_cov=0.01"]
                        [--nome base] [--velocita 1.0] [--rot 0,45,0] [--dominio 88]
Piu' varianti in parallelo: una per dominio (--dominio 88, 89, ...), ciascuna circa un core.
"""
import argparse
import glob
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(QUI)
LID = '/drone_1/lidar/points_lio'
IMU = '/drone_1/lidar/imu'
ODOM = '/drone_1/lio/odometry'
USCITA = '/rigioco/odometry'
DOMINIO = '88'     # di serie; --dominio per piu' rigiochi in parallelo


def valore(testo):
    if testo in ('true', 'false'):
        return testo == 'true'
    try:
        return int(testo)
    except ValueError:
        pass
    try:
        return float(testo)
    except ValueError:
        return testo


def leggi_odometria_bag(bag, topic):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    righe = []
    while r.has_next():
        _, dati, _ = r.read_next()
        m = deserialize_message(dati, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        righe.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.w, q.x, q.y, q.z))
    return np.array(righe)


def rigioca(bag, parametri, velocita, rot, csv, dominio=DOMINIO):
    """FAST-LIO sulla bag; ritorna l'array della nuova stima (come leggi_odometria_bag)."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    # Solo UDP, niente memoria condivisa: l'avvio di una missione (preflight.sh, pf_clean_shm)
    # cancella /dev/shm/fastrtps_* e i rigiochi in corso restavano sordi (9 dicembre 2026: rigiochi
    # fermi dopo 11 stime).
    env = dict(os.environ, ROS_DOMAIN_ID=str(dominio), FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    os.environ['ROS_DOMAIN_ID'] = str(dominio)
    os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
    config = os.path.join(WS, 'install', 'fast_lio', 'share', 'fast_lio', 'config', 'c2x_sim.yaml')
    par = {'use_sim_time': True, 'common.lid_topic': LID, 'common.imu_topic': IMU,
           'mapping.rot_iniziale': [float(v) for v in rot.split(',')],
           'publish.map_en': False, 'publish.scan_publish_en': False}
    par.update({k: valore(v) for k, v in (x.split('=', 1) for x in parametri.split(',') if '=' in x)})
    import yaml
    f_par = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump({'/**': {'ros__parameters': par}}, f_par)
    f_par.close()
    # FAST-LIO da un collegamento con un altro nome: l'avvio e la fine di una missione fanno
    # pkill -9 -f fastlio_mapping (run_multi_exploration.sh)
    cartella_lio = tempfile.mkdtemp(prefix='rigioco_')
    eseguibile = os.path.join(cartella_lio, 'lio_rigioco')
    os.symlink(os.path.join(WS, 'install', 'fast_lio', 'lib', 'fast_lio', 'fastlio_mapping'), eseguibile)
    lio = subprocess.Popen([eseguibile, '--ros-args', '--params-file', config,
                            '--params-file', f_par.name, '-r', f'/Odometry:={USCITA}', '-r', '__node:=fast_lio_rigioco'],
                           env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    nodo = Node('rigioco_ascolto')
    stima = []
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

    def cb(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        stima.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.w, q.x, q.y, q.z))
    nodo.create_subscription(Odometry, USCITA, cb, qos)
    fermo = threading.Event()

    def gira():
        while not fermo.is_set():
            rclpy.spin_once(nodo, timeout_sec=0.1)
    th = threading.Thread(target=gira, daemon=True)
    th.start()
    time.sleep(4.0)                               # FAST-LIO pronto e iscritto
    subprocess.run(['ros2', 'bag', 'play', bag, '--clock', '200', '--rate', str(velocita),
                    '--topics', LID, IMU], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(3.0)
    fermo.set()
    th.join()
    os.killpg(lio.pid, signal.SIGINT)
    try:
        lio.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(lio.pid, signal.SIGKILL)
    nodo.destroy_node()
    rclpy.shutdown()
    os.unlink(f_par.name)
    os.unlink(eseguibile)
    os.rmdir(cartella_lio)
    a = np.array(stima)
    if len(a):
        np.savetxt(csv, a, delimiter=',', header='t,x,y,z,qw,qx,qy,qz', comments='', fmt='%.6f')
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cartella')
    ap.add_argument('--parametri', default='', help='varianti di FAST-LIO, "nome=valore,..."')
    ap.add_argument('--nome', default='', help='nome del rigioco (di serie dai parametri)')
    ap.add_argument('--velocita', type=float, default=1.0, help='velocita\' della bag (1 = tempo vero)')
    ap.add_argument('--rot', default='0,45,0', help='montaggio del lidar, gradi (mapping.rot_iniziale)')
    ap.add_argument('--dominio', default=DOMINIO, help='ROS_DOMAIN_ID del rigioco (uno diverso per ognuno in parallelo)')
    a = ap.parse_args()
    rif = os.path.join(a.cartella, 'rel_bag_lio.txt')
    bag = open(rif).read().strip() if os.path.exists(rif) else a.cartella
    if not glob.glob(os.path.join(bag, '*.mcap')):
        sys.exit(f'nessuna bag in {bag} (missione con BAG_LIO=1?)')
    nome = a.nome or (a.parametri.replace('=', '').replace(',', '_') or 'base')
    os.makedirs(os.path.join(bag, 'rigiochi'), exist_ok=True)
    csv = os.path.join(bag, 'rigiochi', nome + '.csv')
    orig = leggi_odometria_bag(bag, ODOM)
    t0 = time.time()
    nuova = rigioca(bag, a.parametri, a.velocita, a.rot, csv, a.dominio)
    if len(nuova) < 10:
        sys.exit(f'{nome}: FAST-LIO non ha prodotto stime ({len(nuova)})')
    # scostamento dalla stima originale, agli stessi istanti
    comuni = (orig[:, 0] >= nuova[0, 0]) & (orig[:, 0] <= nuova[-1, 0])
    tb = orig[comuni, 0]
    dev = np.stack([np.interp(tb, nuova[:, 0], nuova[:, j]) - orig[comuni, j] for j in (1, 2, 3)], 1)
    riga = (f'{nome:34s} stime {len(nuova):5d} ({time.time() - t0:.0f} s) | dalla stima originale: xy mediana '
            f'{100 * np.median(np.hypot(dev[:, 0], dev[:, 1])):5.1f} cm, z mediana {100 * np.median(np.abs(dev[:, 2])):5.1f} cm')
    # contro la verita' del simulatore (valuta_lio.py): assoluto, forma e finestre di 10 s
    import valuta_lio
    r = valuta_lio.errore(a.cartella, nuova)
    if r is not None:
        riga += ' |' + valuta_lio.riga('', r)[30:]
    print(riga, flush=True)


if __name__ == '__main__':
    main()
