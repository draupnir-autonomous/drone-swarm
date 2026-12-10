#!/usr/bin/env python3
"""CHIUSURA D'ANELLO SULLA STIMA DI FAST-LIO (9 dicembre 2026): quanto si guadagna correggendo la
traiettoria di FAST-LIO con un grafo delle pose che lega i momenti in cui il drone rivede gli stessi
posti, misurato contro la verita' del simulatore.

FAST-LIO e' un'odometria: aggancia ogni scansione alla mappa che ha costruito fino a li', e la
deriva dei primi secondi (salita e giro iniziale vicino al pavimento) resta per tutto il volo
(4-8 cm in orizzontale nelle missioni di cubicle_office del 9 dicembre, con la quota a 0.5 cm). Qui,
dopo il volo, dalla bag della missione (run_multi_exploration.sh BAG_LIO=1):
  1. ogni scansione posata con la stima di FAST-LIO (nel mondo di FAST-LIO), a gruppi di --gruppo s;
  2. grafo delle pose di raffina_mappa.py (raffina_grafo): un nodo per gruppo piu' l'ANCORA (i
     gruppi a terra prima del decollo, che sono esatti) fissa; archi ICP punto-piano fra gruppi
     consecutivi e fra gruppi vicini in momenti diversi (le chiusure d'anello, "incerte": Open3D
     scarta quelle che contraddicono le altre); ottimizzazione di Levenberg-Marquardt;
  3. correzioni dei gruppi interpolate nel tempo e applicate alla stima: errore contro la verita'
     prima e dopo (valuta_lio.py: assoluto, forma, finestre di 10 s).

Uso (ROS caricato): chiusura_anello.py <cartella run> [--gruppo 1.0] [--anelli 6] [--giri 2]
                     [--voxel 0.05] [--raggio_anelli 4.0] [--gdl 4] [--causale 5] [--salva corretta.csv]
  --causale N: il grafo come girerebbe in volo (ottimizzato ogni N gruppi, ogni posa corretta solo
  con cio' che si sapeva in quel momento): e' la misura di cosa vedrebbe PX4.
"""
import argparse
import os
import sys
import time

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import raffina_mappa as rm  # noqa: E402
import valuta_lio as vl  # noqa: E402

LID = '/drone_1/lidar/points_lio'
ODOM = '/drone_1/lio/odometry'


def quat_matrice(qw, qx, qy, qz):
    return vl.matrici_q(np.array([[qw, qx, qy, qz]]))[0]


def matrice_quat(R):
    w = np.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)])


def leggi_bag(bag, voxel):
    """(odometria come array t,x,y,z,qw,qx,qy,qz; lista di (t, punti nel sensore) sottocampionati)."""
    import open3d as o3d
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[LID, ODOM]))
    odo, scan = [], []
    while r.has_next():
        topic, dati, _ = r.read_next()
        if topic == ODOM:
            m = deserialize_message(dati, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            odo.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.w, q.x, q.y, q.z))
        else:
            m = deserialize_message(dati, PointCloud2)
            xyz = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
            d = np.linalg.norm(xyz, axis=1)
            xyz = xyz[(d > 0.5) & (d < 20.0)]          # come FAST-LIO: zona cieca e portata
            pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz)).voxel_down_sample(voxel)
            scan.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, np.asarray(pc.points)))
    return np.array(odo), scan


def grafo_causale(pts_g, iniziali, sens_g, a):
    """Il grafo come in volo: i gruppi entrano uno alla volta (arco ICP col precedente, chiusure
    d'anello coi gruppi vecchi vicini e con l'ancora), l'ottimizzazione gira ogni --causale gruppi, e
    ogni gruppo prende la correzione nota quando comincia: quella del gruppo prima dopo l'ultima
    ottimizzazione. Ritorna le correzioni dei gruppi."""
    REG = rm.REG
    ini = np.flatnonzero(iniziali)
    altri = np.flatnonzero(~iniziali)
    nuv = [rm.nuvola(np.concatenate([pts_g[i] for i in ini]), a.voxel)]
    pos = [sens_g[ini].mean(0)]
    pose = [np.eye(4)]
    pg = REG.PoseGraph()
    pg.nodes.append(REG.PoseGraphNode(np.eye(4)))
    T_caus = [np.eye(4) for _ in pts_g]
    anelli = 0
    t0 = time.time()

    def arco(s, t, incerto):
        T0 = np.linalg.inv(pose[t]) @ pose[s]
        T, idon, _ = rm.allinea(nuv[s], nuv[t], T0)
        mossa = rm.salto(T, T0)
        buono = idon >= a.min_idoneita and mossa[0] < 0.15 and mossa[1] < 1.5
        if not buono:
            if incerto:
                return False
            T = T0
        info = REG.get_information_matrix_from_point_clouds(nuv[s], nuv[t], 0.05, T)
        pg.edges.append(REG.PoseGraphEdge(s, t, T, info, uncertain=incerto))
        return buono

    for cont, i in enumerate(altri):
        n = len(nuv)
        T_caus[i] = pose[n - 1].copy()          # la correzione nota quando il gruppo comincia
        nuv.append(rm.nuvola(pts_g[i], a.voxel))
        pos.append(sens_g[i])
        pose.append(pose[n - 1].copy())
        pg.nodes.append(REG.PoseGraphNode(pose[n]))
        arco(n, n - 1, False)
        d = np.linalg.norm(np.array(pos[:n]) - pos[n], axis=1)
        cand = [int(t) for t in np.argsort(d) if t < n - 3 and d[t] < a.raggio_anelli]
        if d[0] < a.raggio_ancora and 0 not in cand[:a.anelli]:
            cand = [0] + cand
        for t in cand[:a.anelli]:
            anelli += arco(n, t, True)
        if (cont + 1) % a.causale == 0:
            REG.global_optimization(
                pg, REG.GlobalOptimizationLevenbergMarquardt(), REG.GlobalOptimizationConvergenceCriteria(),
                REG.GlobalOptimizationOption(max_correspondence_distance=0.05, edge_prune_threshold=0.25,
                                             preference_loop_closure=a.peso_anelli, reference_node=0))
            pose = [np.asarray(nd.pose).copy() for nd in pg.nodes]
    for i in ini:
        T_caus[i] = np.eye(4)
    print(f'[anello] grafo causale: {len(nuv)} nodi, anelli accettati {anelli}, ottimizzazione ogni '
          f'{a.causale} gruppi ({time.time() - t0:.0f} s)', flush=True)
    return T_caus


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cartella')
    ap.add_argument('--gruppo', type=float, default=1.0)
    ap.add_argument('--anelli', type=int, default=6)
    ap.add_argument('--giri', type=int, default=2)
    ap.add_argument('--voxel', type=float, default=0.05)
    ap.add_argument('--raggio_anelli', type=float, default=4.0)
    ap.add_argument('--raggio_ancora', type=float, default=8.0)
    ap.add_argument('--peso_anelli', type=float, default=2.0)
    ap.add_argument('--min_idoneita', type=float, default=0.4)
    ap.add_argument('--gdl', type=int, default=4, choices=(4, 6),
                    help='4: dal grafo solo orizzontale e imbardata (quota, rollio e beccheggio restano '
                         'di FAST-LIO, che col pavimento piatto li ha a 0.5 cm); 6: tutta la correzione')
    ap.add_argument('--causale', type=int, default=0,
                    help='> 0: grafo come in volo, ottimizzato ogni N gruppi, ogni posa corretta solo con '
                         'cio\' che si sapeva in quel momento (vedi grafo_causale); 0: tutto il volo insieme')
    ap.add_argument('--salva', default='')
    a = ap.parse_args()
    t0 = time.time()
    rif = os.path.join(a.cartella, 'rel_bag_lio.txt')
    bag = open(rif).read().strip() if os.path.exists(rif) else a.cartella
    odo, scan = leggi_bag(bag, a.voxel)
    print(f'[anello] {len(odo)} pose, {len(scan)} scansioni ({time.time() - t0:.0f} s)', flush=True)
    # scansioni nel mondo con la posa di FAST-LIO dello stesso istante
    to = odo[:, 0]
    tempi, sens, pts = [], [], []
    for ts, p in scan:
        k = int(np.argmin(np.abs(to - ts)))
        if abs(to[k] - ts) > 0.01:
            continue
        R = quat_matrice(*odo[k, 4:8])
        tempi.append(ts)
        sens.append(odo[k, 1:4])
        pts.append(p @ R.T + odo[k, 1:4])
    tempi, sens = np.array(tempi), np.array(sens)
    # ancora: scansioni prima del decollo (sensore entro 3 cm dalla quota iniziale)
    decollo = np.argmax(sens[:, 2] > sens[0, 2] + 0.03)
    g_id = np.floor((tempi - tempi[0]) / a.gruppo).astype(int)
    gruppi = [np.flatnonzero(g_id == g) for g in np.unique(g_id)]
    tempi_g = np.array([tempi[g].mean() for g in gruppi])
    pts_g = [np.concatenate([pts[k] for k in g]) for g in gruppi]
    sens_g = np.array([sens[g].mean(axis=0) for g in gruppi])
    iniziali = np.array([g.max() < decollo for g in gruppi])
    print(f'[anello] {len(gruppi)} gruppi da {a.gruppo} s, di cui {iniziali.sum()} a terra (ancora)', flush=True)
    opz = argparse.Namespace(pavimento=0, voxel_rif=a.voxel, giri_grafo=a.giri, min_idoneita=a.min_idoneita,
                             raggio_anelli=a.raggio_anelli, anelli=a.anelli, raggio_ancora=a.raggio_ancora,
                             peso_anelli=a.peso_anelli)
    T_g = grafo_causale(pts_g, iniziali, sens_g, a) if a.causale > 0 else rm.raffina_grafo(pts_g, iniziali, sens_g, opz)
    if a.gdl == 4:
        # Il grafo (6 gradi di liberta') non ha il vincolo del pavimento di FAST-LIO: la quota
        # peggiorava da 1.5 a 3.5 cm (prima prova, run 1725). Si tiene solo imbardata e spostamento
        # orizzontale della correzione.
        for k, T in enumerate(T_g):
            psi = np.arctan2(T[1, 0], T[0, 0])
            T4 = np.eye(4)
            T4[:2, :2] = [[np.cos(psi), -np.sin(psi)], [np.sin(psi), np.cos(psi)]]
            T4[:2, 3] = T[:2, 3]
            T_g[k] = T4
    # stima corretta: ogni posa di FAST-LIO con la correzione del suo istante
    corr = odo.copy()
    for i in range(len(odo)):
        if a.causale > 0:      # in volo: la correzione del gruppo in corso, senza guardare avanti
            T = T_g[max(0, min(len(T_g) - 1, int(np.searchsorted(tempi_g - 0.5 * a.gruppo, odo[i, 0])) - 1))]
        else:
            T = rm.correzione_a(tempi_g, T_g, odo[i, 0])
        R = T[:3, :3] @ quat_matrice(*odo[i, 4:8])
        corr[i, 1:4] = T[:3, :3] @ odo[i, 1:4] + T[:3, 3]
        corr[i, 4:8] = matrice_quat(R)
    ver = vl.verita(a.cartella)
    print(vl.riga('stima di FAST-LIO', vl.errore(a.cartella, odo, ver=ver)))
    print(vl.riga('con chiusura d\'anello', vl.errore(a.cartella, corr, ver=ver)))
    if a.salva:
        np.savetxt(a.salva, corr, delimiter=',', header='t,x,y,z,qw,qx,qy,qz', comments='', fmt='%.6f')
    print(f'[anello] fatto in {time.time() - t0:.0f} s', flush=True)


if __name__ == '__main__':
    main()
