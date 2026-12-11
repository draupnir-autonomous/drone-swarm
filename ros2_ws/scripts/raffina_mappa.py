#!/usr/bin/env python3
"""RAFFINAMENTO DELLA MAPPA DOPO IL VOLO: toglie la deriva della stima di volo dalle scansioni e
dalle pose delle foto, prima di ricostruisci_mappa.py e mappa_texture.py.

In volo FAST-LIO posa ogni scansione con la stima del momento: la deriva (qualche centimetro in
qualche minuto, e un'inclinazione di qualche decimo di grado che viene dalla IMU) finisce nella
mappa 3D, che risulta doppia o storta di 3-6 cm. Dopo il volo si possono riallineare le scansioni
con la sola geometria, senza la IMU, a una mappa di riferimento densa:
  1. riferimento: i punti dei primi --inizio secondi (decollo e giro iniziale: la posa e' nota,
     la deriva ancora nulla);
  2. le scansioni a gruppi di --gruppo secondi, in ordine di tempo: ciascun gruppo, con la
     correzione del gruppo prima come partenza, si allinea al riferimento (ICP punto-piano di
     Open3D, a passi di 10, 5 e 2.5 cm, con un nucleo robusto); se l'allineamento e' buono la
     correzione si tiene e il gruppo corretto entra nel riferimento;
  3. correzioni (rotazione + traslazione nel mondo) interpolate nel tempo per ogni scansione e
     ogni foto; --passate > 1 rifa' l'allineamento di ogni gruppo al riferimento INTERO della
     passata prima (tutti gli altri gruppi gia' corretti);
  4. uscita: una cartella come quella di registra_mappa.py (punti.npz, fotogrammi/ con pose.json
     corretto e le immagini collegate), da passare a ricostruisci_mappa.py e mappa_texture.py.

Vuole scansioni.npz (registra_mappa.py --scansioni, run_multi_exploration.sh SCANSIONI=1).

Uso: raffina_mappa.py <cartella di registra_mappa> [--uscita DIR] [--inizio 15] [--gruppo 1.0]
                      [--passate 2]
"""
import argparse
import json
import os
import time

import numpy as np
import open3d as o3d

REG = o3d.pipelines.registration


def slerp(R0, R1, s):
    """Interpolazione fra due rotazioni (matrici 3x3), s in [0, 1]."""
    D = R0.T @ R1
    ang = np.arccos(np.clip((np.trace(D) - 1) / 2, -1, 1))
    if ang < 1e-9:
        return R0.copy()
    w = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / (2 * np.sin(ang))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    a = s * ang
    return R0 @ (np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K)


def rot_da_quat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_da_rot(R):
    """Quaternione w x y z di una rotazione (metodo di Shepperd)."""
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = [s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = np.zeros(4)
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = s / 4
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.asarray(q, float)
    return q / np.linalg.norm(q)


def correzione_a(tempi_g, T_g, t):
    """Correzione (4x4) al tempo t, interpolata fra quelle dei gruppi (costante agli estremi)."""
    if t <= tempi_g[0]:
        return T_g[0]
    if t >= tempi_g[-1]:
        return T_g[-1]
    i = int(np.searchsorted(tempi_g, t)) - 1
    s = (t - tempi_g[i]) / max(tempi_g[i + 1] - tempi_g[i], 1e-9)
    T = np.eye(4)
    T[:3, :3] = slerp(T_g[i][:3, :3], T_g[i + 1][:3, :3], s)
    T[:3, 3] = (1 - s) * T_g[i][:3, 3] + s * T_g[i + 1][:3, 3]
    return T


def nuvola(punti, voxel, normali=True):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(punti.astype(np.float64)))
    pc = pc.voxel_down_sample(voxel)
    if normali:
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=4 * voxel, max_nn=30))
    return pc


def livella(punti, T, quota_max=0.25, soglia=0.02):
    """Correzione di rollio, beccheggio e quota perche' il pavimento (piano sotto quota_max, gia'
    con la correzione T) stia a z = 0 e orizzontale. Il drone parte dal pavimento in piano e il
    Mid-360 inclinato lo vede quasi sempre davanti: e' il riferimento assoluto della verticale che
    la sola geometria fra scansioni non da' (un mondo inclinato tutto insieme resta coerente).
    Ritorna (T corretta, quanti punti di pavimento) o (T, 0) se il pavimento non si vede bene."""
    q = (T[:3, :3] @ punti.T).T + T[:3, 3]
    basso = q[q[:, 2] < quota_max]
    if len(basso) < 300:
        return T, 0
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(basso.astype(np.float64)))
    piano, dentro = pc.segment_plane(distance_threshold=soglia, ransac_n=3, num_iterations=200)
    a, b, c, d = piano
    n = np.array([a, b, c])
    if n[2] < 0:
        n, d = -n, -d
    if len(dentro) < 200 or n[2] < np.cos(np.radians(3.0)):
        return T, 0
    # rotazione minima che porta n su z, attorno al baricentro del pavimento visto
    asse = np.cross(n, [0.0, 0.0, 1.0])
    s_ = np.linalg.norm(asse)
    R = np.eye(3)
    if s_ > 1e-9:
        asse /= s_
        ang = np.arcsin(min(s_, 1.0))
        K = np.array([[0, -asse[2], asse[1]], [asse[2], 0, -asse[0]], [-asse[1], asse[0], 0]])
        R = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
    g = basso[dentro].mean(axis=0)
    zg = g[2]                                   # quota del pavimento visto
    if abs(zg) > 0.15:                          # non e' il pavimento (un ripiano basso)
        return T, 0
    L = np.eye(4)
    L[:3, :3] = R
    L[:3, 3] = g - R @ g                         # rotazione attorno al baricentro
    L[2, 3] -= zg                                # e pavimento a z = 0
    return L @ T, len(dentro)


SOGLIE_ICP = (0.10, 0.05, 0.025)


def allinea(sorgente, riferimento, T0):
    """ICP punto-piano a passi decrescenti; ritorna (T, idoneita', rmse). L'idoneita' (quota di
    punti del gruppo con un vicino nel riferimento) si misura a 5 cm: a 2.5 cm, col rumore del
    lidar (1 cm) e i punti a passo di 4 cm, scartava quasi tutti i gruppi buoni."""
    T = T0
    for soglia in SOGLIE_ICP:
        ris = REG.registration_icp(
            sorgente, riferimento, soglia, T,
            REG.TransformationEstimationPointToPlane(REG.TukeyLoss(k=soglia)),
            REG.ICPConvergenceCriteria(relative_fitness=1e-7, relative_rmse=1e-7, max_iteration=30))
        T = ris.transformation
    val = REG.evaluate_registration(sorgente, riferimento, 0.05, T)
    return T, val.fitness, val.inlier_rmse


def salto(T, T0):
    """Spostamento (m) e rotazione (gradi) fra due correzioni."""
    D = np.linalg.inv(T0) @ T
    ang = np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))
    return np.linalg.norm(D[:3, 3]), ang


def raffina_grafo(pts_g, iniziali, sens_g, a):
    """Correzioni dei gruppi con un GRAFO DELLE POSE (Open3D, Levenberg-Marquardt): un nodo per
    gruppo, piu' l'ANCORA (i gruppi a terra insieme, livellati) che resta fissa; archi = ICP fra
    gruppi consecutivi (certi) e fra gruppi che vedono le stesse cose in momenti diversi (incerti:
    l'ottimizzazione puo' scartarli se contraddicono gli altri), ciascuno pesato con la sua matrice
    d'informazione (un corridoio vincola poco lungo il suo asse, e il grafo lo sa).
    Perche' (2 dic, office_small): la catena (ogni gruppo al riferimento che cresce, poi passate sul
    riferimento intero) lasciava la mappa coerente (0.41 cm dal vero dopo un allineamento rigido) ma
    SCIVOLATA di 4 cm e 0.08 gradi rispetto alle scansioni a terra, che sono esatte (0.5 cm): ogni
    passata allinea al riferimento di tutti, dove le scansioni in deriva sono la maggioranza."""
    ini = np.flatnonzero(iniziali)
    altri = np.flatnonzero(~iniziali)
    anc = np.concatenate([pts_g[i] for i in ini])
    T_anc = livella(anc, np.eye(4))[0] if a.pavimento else np.eye(4)
    nuv = [nuvola(anc, a.voxel_rif)]
    nuv[0].transform(T_anc)
    nuv += [nuvola(pts_g[i], a.voxel_rif) for i in altri]
    pos = np.vstack([sens_g[ini].mean(0)] + [sens_g[i] for i in altri])
    n = len(nuv)
    pose = [np.eye(4)] + [T_anc.copy() for _ in altri]
    t0 = time.time()
    for giro in range(a.giri_grafo):
        pg = REG.PoseGraph()
        for P in pose:
            pg.nodes.append(REG.PoseGraphNode(P))
        fatti = set()
        catena_fallita = anelli = 0

        def arco(s, t, incerto):
            T0 = np.linalg.inv(pose[t]) @ pose[s]
            T, idon, _ = allinea(nuv[s], nuv[t], T0)
            buono = idon >= a.min_idoneita and salto(T, T0)[0] < 0.15 and salto(T, T0)[1] < 1.5
            if not buono:
                if incerto:
                    return False
                T = T0              # catena senza ICP buono: il moto relativo di FAST-LIO
            info = REG.get_information_matrix_from_point_clouds(nuv[s], nuv[t], 0.05, T)
            pg.edges.append(REG.PoseGraphEdge(s, t, T, info, uncertain=incerto))
            return buono

        for s in range(n - 1):
            catena_fallita += not arco(s, s + 1, False)
            fatti.add((s, s + 1))
        for s in range(1, n):
            d = np.linalg.norm(pos - pos[s], axis=1)
            cand = [t for t in np.argsort(d) if abs(int(t) - s) > 2 and d[t] < a.raggio_anelli]
            if d[0] < a.raggio_ancora and 0 not in cand[:a.anelli]:
                cand = [0] + cand
            for t in cand[:a.anelli + 1]:
                chiave = (min(s, int(t)), max(s, int(t)))
                if chiave in fatti:
                    continue
                fatti.add(chiave)
                anelli += arco(s, int(t), True)
        REG.global_optimization(
            pg, REG.GlobalOptimizationLevenbergMarquardt(), REG.GlobalOptimizationConvergenceCriteria(),
            REG.GlobalOptimizationOption(max_correspondence_distance=0.05, edge_prune_threshold=0.25,
                                         preference_loop_closure=a.peso_anelli, reference_node=0))
        nuove = [np.asarray(nd.pose).copy() for nd in pg.nodes]
        mosse = [salto(nuove[k], pose[k])[0] for k in range(1, n)]
        pose = nuove
        print(f'[raffina] grafo, giro {giro + 1}: {n} nodi, archi di catena {n - 1} (senza ICP buono '
              f'{catena_fallita}), anelli {anelli}; spostamento dei nodi mediano {100 * np.median(mosse):.1f} '
              f'cm, massimo {100 * max(mosse):.1f} cm ({time.time() - t0:.0f} s)', flush=True)
    T_g = [None] * len(pts_g)
    for i in ini:
        T_g[i] = T_anc
    for k, i in enumerate(altri):
        T_g[i] = pose[k + 1]
        if a.pavimento > 1:
            T_g[i] = livella(pts_g[i], T_g[i])[0]
    return T_g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cartella')
    ap.add_argument('--uscita', default='', help='di serie <cartella>/raffinata')
    ap.add_argument('--inizio', type=float, default=5.0,
                    help='secondi di riferimento iniziale (a terra e inizio del decollo)')
    ap.add_argument('--gruppo', type=float, default=1.0, help='secondi di scansioni per gruppo')
    ap.add_argument('--metodo', default='grafo', choices=('grafo', 'catena'),
                    help='grafo delle pose con l\'ancora fissa (vedi raffina_grafo) o la catena di '
                         'allineamenti al riferimento che cresce (prima versione)')
    ap.add_argument('--giri_grafo', type=int, default=2,
                    help='grafo: archi ricalcolati dalle pose del giro prima')
    ap.add_argument('--anelli', type=int, default=6, help='grafo: archi non consecutivi per nodo')
    ap.add_argument('--raggio_anelli', type=float, default=4.0,
                    help='grafo: distanza massima fra i sensori di due gruppi collegati (m)')
    ap.add_argument('--raggio_ancora', type=float, default=8.0,
                    help='grafo: gruppi collegati sempre all\'ancora entro questa distanza (m)')
    ap.add_argument('--peso_anelli', type=float, default=2.0,
                    help='grafo: preference_loop_closure di Open3D')
    ap.add_argument('--passate', type=int, default=2)
    ap.add_argument('--voxel_rif', type=float, default=0.03)
    ap.add_argument('--voxel', type=float, default=0.02, help='voxel di punti.npz in uscita')
    ap.add_argument('--min_idoneita', type=float, default=0.4)
    ap.add_argument('--pavimento', type=int, default=1,
                    help='1: ogni gruppo con pavimento a z = 0 e orizzontale (vedi livella)')
    ap.add_argument('--soglie', default='0.10,0.05,0.025', help='passi dell\'ICP (m)')
    ap.add_argument('--gdl', type=int, default=6, choices=(4, 6),
                    help='grafo: 4 = della correzione solo imbardata e spostamento orizzontale (quota, '
                         'rollio e beccheggio restano della stima di volo: FAST-LIO col pavimento piatto li '
                         'ha a 0.5 cm, vedi chiusura_anello.py)')
    a = ap.parse_args()
    global SOGLIE_ICP
    SOGLIE_ICP = tuple(float(x) for x in a.soglie.split(','))
    t0 = time.time()
    uscita = a.uscita or os.path.join(a.cartella, 'raffinata')
    os.makedirs(os.path.join(uscita, 'fotogrammi'), exist_ok=True)
    d = np.load(os.path.join(a.cartella, 'scansioni.npz'))
    tempi, sensori, punti, inizi = d['tempi'], d['sensori'], d['punti'], d['inizi']
    fini = np.append(inizi[1:], len(punti))
    ordine = np.argsort(tempi)
    tempi, sensori, inizi, fini = tempi[ordine], sensori[ordine], inizi[ordine], fini[ordine]
    print(f'[raffina] {len(tempi)} scansioni, {len(punti)} punti, {tempi[-1] - tempi[0]:.0f} s '
          f'({time.time() - t0:.0f} s)', flush=True)
    # gruppi di scansioni
    g_id = np.floor((tempi - tempi[0]) / a.gruppo).astype(int)
    gruppi = [np.flatnonzero(g_id == g) for g in np.unique(g_id)]
    tempi_g = np.array([tempi[g].mean() for g in gruppi])
    pts_g = [np.concatenate([punti[inizi[k]:fini[k]] for k in g]) for g in gruppi]
    iniziali = tempi_g - tempi[0] <= a.inizio
    sens_g = np.array([sensori[g].mean(axis=0) for g in gruppi])
    mosso = np.linalg.norm(sens_g[iniziali] - sens_g[0], axis=1).max()
    if mosso > 0.05:
        print(f'[raffina] ATTENZIONE: nei primi {a.inizio:.0f} s il sensore si sposta di {100 * mosso:.0f} cm: '
              'il riferimento iniziale non e\' solo a terra (ridurre --inizio)', flush=True)
    T_g = [np.eye(4) for _ in gruppi]
    if a.metodo == 'grafo':
        T_g = raffina_grafo(pts_g, iniziali, sens_g, a)
        if a.gdl == 4:
            for k, T in enumerate(T_g):
                psi = np.arctan2(T[1, 0], T[0, 0])
                T4 = np.eye(4)
                T4[:2, :2] = [[np.cos(psi), -np.sin(psi)], [np.sin(psi), np.cos(psi)]]
                T4[:2, 3] = T[:2, 3]
                T_g[k] = T4
    for passata in range(a.passate if a.metodo == 'catena' else 0):
        if passata == 0:
            if a.pavimento:
                for i in np.flatnonzero(iniziali):
                    T_g[i], _ = livella(pts_g[i], T_g[i])
            rif_pts = [(T_g[i][:3, :3] @ pts_g[i].T).T + T_g[i][:3, 3] for i in np.flatnonzero(iniziali)]
            rif = nuvola(np.concatenate(rif_pts), a.voxel_rif)
            nuovi = []
        accettati = rifiutati = 0
        spost = []
        if passata > 0:
            # riferimento intero della passata prima, costruito una volta: ogni gruppo vi pesa per
            # 1/numero di gruppi, quindi tira poco verso la posa che ha gia'
            rif = nuvola(np.concatenate([(T_g[j][:3, :3] @ pts_g[j].T).T + T_g[j][:3, 3]
                                         for j in range(len(gruppi))]), a.voxel_rif)
        for i in range(len(gruppi)):
            if iniziali[i]:
                continue
            src = nuvola(pts_g[i], a.voxel_rif, normali=False)
            T0 = T_g[i - 1] if passata == 0 else T_g[i]
            T, idon, rmse = allinea(src, rif, T0)
            if a.pavimento:
                T, _ = livella(pts_g[i], T)
            dist_salto, ang_salto = salto(T, T0)
            if idon >= a.min_idoneita and dist_salto < 0.15 and ang_salto < 1.5:
                T_g[i] = T
                accettati += 1
                spost.append(np.linalg.norm(T[:3, 3]))
                if passata == 0:
                    nuovi.append((T[:3, :3] @ pts_g[i].T).T + T[:3, 3])
                    # il riferimento cresce: ricostruito ogni 10 gruppi (le normali costano)
                    if len(nuovi) >= 10:
                        rif = nuvola(np.vstack([np.asarray(rif.points)] + nuovi), a.voxel_rif)
                        nuovi = []
            else:
                T_g[i] = T0
                rifiutati += 1
                if passata == 0:
                    # anche senza allineamento il gruppo entra nel riferimento (con la posa che ha):
                    # altrimenti le parti mai viste prima non entrano mai e i gruppi dopo non hanno
                    # a cosa allinearsi
                    nuovi.append((T0[:3, :3] @ pts_g[i].T).T + T0[:3, 3])
                    if len(nuovi) >= 10:
                        rif = nuvola(np.vstack([np.asarray(rif.points)] + nuovi), a.voxel_rif)
                        nuovi = []
        print(f'[raffina] passata {passata + 1}: gruppi allineati {accettati}, tenuti come prima '
              f'{rifiutati}; correzione mediana {100 * np.median(spost) if spost else 0:.1f} cm, '
              f'massima {100 * max(spost) if spost else 0:.1f} cm ({time.time() - t0:.0f} s)', flush=True)
    # scansioni corrette -> punti.npz come registra_mappa.py (centri, conteggi, direzioni)
    chiavi_l, pts_l, dir_l = [], [], []
    for k in range(len(tempi)):
        T = correzione_a(tempi_g, T_g, tempi[k])
        p = (T[:3, :3] @ punti[inizi[k]:fini[k]].T).T + T[:3, 3]
        s = T[:3, :3] @ sensori[k] + T[:3, 3]
        dr = s - p
        dr /= np.maximum(np.linalg.norm(dr, axis=1, keepdims=True), 1e-6)
        kk = np.floor(p / a.voxel).astype(np.int64) + (1 << 20)
        chiavi_l.append((kk[:, 0] << 42) | (kk[:, 1] << 21) | kk[:, 2])
        pts_l.append(p)
        dir_l.append(dr)
    ch = np.concatenate(chiavi_l)
    P = np.concatenate(pts_l)
    Dr = np.concatenate(dir_l)
    uniche, inv = np.unique(ch, return_inverse=True)
    n = len(uniche)
    cont = np.bincount(inv, minlength=n)
    centri = np.column_stack([np.bincount(inv, weights=P[:, j], minlength=n) for j in range(3)]) / cont[:, None]
    direz = np.column_stack([np.bincount(inv, weights=Dr[:, j], minlength=n) for j in range(3)])
    direz /= np.maximum(np.linalg.norm(direz, axis=1, keepdims=True), 1e-6)
    np.savez(os.path.join(uscita, 'punti.npz'), centri=centri.astype(np.float32),
             conteggi=cont.astype(np.int32), direzioni=direz.astype(np.float32), voxel=a.voxel)
    # foto: posa corretta al loro tempo
    pose_f = os.path.join(a.cartella, 'fotogrammi', 'pose.json')
    if os.path.exists(pose_f):
        dati = json.load(open(pose_f))
        senza_tempo = 0
        for f in dati.get('fotogrammi', []):
            if 'tempo' not in f:
                senza_tempo += 1
                continue
            T = correzione_a(tempi_g, T_g, f['tempo'])
            f['t'] = (T[:3, :3] @ np.array(f['t']) + T[:3, 3]).tolist()
            f['R'] = (T[:3, :3] @ np.array(f['R'])).tolist()
            # anche la posa del drone (11 dicembre 2026): ricostruisci_mappa.pose_allo_scatto
            # ricalcola la telecamera da p_corpo/q_corpo, e senza questo perdeva il raffinamento
            if 'p_corpo' in f and 'q_corpo' in f:
                f['p_corpo'] = (T[:3, :3] @ np.array(f['p_corpo']) + T[:3, 3]).tolist()
                f['q_corpo'] = quat_da_rot(T[:3, :3] @ rot_da_quat(f['q_corpo'])).tolist()
            dst = os.path.join(uscita, 'fotogrammi', f['file'])
            if not os.path.exists(dst):
                os.symlink(os.path.abspath(os.path.join(a.cartella, 'fotogrammi', f['file'])), dst)
        dati['raffinata'] = {'metodo': a.metodo, 'gruppo_s': a.gruppo, 'inizio_s': a.inizio,
                             'passate': a.passate, 'soglie': list(SOGLIE_ICP)}
        json.dump(dati, open(os.path.join(uscita, 'fotogrammi', 'pose.json'), 'w'))
        if senza_tempo:
            print(f'[raffina] {senza_tempo} foto senza tempo (registrate prima del 2 dic): pose non '
                  'corrette', flush=True)
    print(f'[raffina] {n} voxel in {uscita}/punti.npz ({time.time() - t0:.0f} s)', flush=True)


if __name__ == '__main__':
    main()
