#!/usr/bin/env python3
"""PRECISIONE DI UNA MAPPA 3D CONTRO IL MONDO VERO (10 dicembre 2026), in simulazione.

  precisione_mappa.py mesh <mondo.sdf> <mappa_realistica.ply> [...]
      distanza dei vertici della mappa colorata (nel mondo di Gazebo) dalla geometria vera del mondo
      (geometria_mondo.py, piu' il pavimento a z = 0 che li' resta a parte);
  precisione_mappa.py scansioni <cartella run> [stima.csv ...]
      distanza dei punti delle scansioni della bag (BAG_LIO=1) posati con le pose di FAST-LIO, o con
      quelle di un csv (t, x, y, z, qw, qx, qy, qz: per esempio chiusura_anello.py --salva), dalla
      geometria vera; la terna di FAST-LIO si porta nel mondo con la partenza (rel_mondo.json) e
      l'imbardata vera a riposo.
Uscita: mediana, p90, p95 della distanza e quota di punti oltre 5 cm. Il rumore del lidar simulato
(1 cm) da solo vale ~0.7 cm di mediana sui punti delle scansioni.

Perche': l'errore della stima (valuta_lio.py) non dice quanto e' storta la mappa; qui si vede per
esempio che la chiusura d'anello dopo il volo porta i vertici oltre 5 cm dal 2.2 allo 0.1% (run
2026-12-10_1106) e il p95 dei punti delle scansioni da 6.9-8.6 a 3.3-3.6 cm (run 1725, 1732).
"""
import os
import re
import sys

import numpy as np
import open3d as o3d

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import geometria_mondo as gm  # noqa: E402


def scena_vera(sdf):
    V, F = gm.carica(sdf).tutti()
    m = o3d.t.geometry.TriangleMesh()
    m.vertex.positions = o3d.core.Tensor(np.asarray(V, np.float32))
    m.triangle.indices = o3d.core.Tensor(np.asarray(F, np.int32))
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(m)
    return sc


def distanze(sc, P):
    d = sc.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy()
    return np.minimum(d, np.abs(P[:, 2]))       # il pavimento (piano a z = 0) non e' nella mesh


def riga(nome, d):
    return (f'{nome[-50:]:50s} {len(d):7d} punti | distanza dal vero: mediana {100 * np.median(d):4.2f} cm, '
            f'p90 {100 * np.percentile(d, 90):4.2f}, p95 {100 * np.percentile(d, 95):4.2f}, oltre 5 cm '
            f'{100 * np.mean(d > 0.05):4.1f}%')


def scansioni(cartella, csvs):
    import chiusura_anello as ca
    import valuta_lio as vl
    bag = open(os.path.join(cartella, 'rel_bag_lio.txt')).read().strip()
    odo, scan = ca.leggi_bag(bag, 0.10)
    tv, pv, Rv = ver = vl.verita(cartella)
    s = vl.errore(cartella, odo, ver=ver)['scarto']
    ts, ps = odo[:, 0], odo[:, 1:4]
    ks = np.argmax(ps[:, 2] > ps[0, 2] + 0.3)
    fermo = (ts > ts[ks] - 3.0) & (ts < ts[ks] - 1.0)
    i0 = np.searchsorted(tv, ts[fermo].mean() + s)
    yaw0 = np.arctan2(Rv[i0][1, 0], Rv[i0][0, 0])
    Rz = np.array([[np.cos(yaw0), -np.sin(yaw0), 0], [np.sin(yaw0), np.cos(yaw0), 0], [0, 0, 1]])
    p0s = ps[fermo].mean(0)
    # la verita' di PX4 e' nella terna locale: sensore a riposo nel mondo = partenza + montaggio
    pm = re.search(r'"partenze":\s*\[\s*"([-\d.]+),([-\d.]+),([-\d.]+)',
                   open(os.path.join(cartella, 'rel_mondo.json')).read())
    riposo = np.array([float(pm.group(i)) for i in (1, 2, 3)]) + Rz @ np.array(vl.MONTAGGIO)
    sc = scena_vera(os.path.join(cartella, 'rel_mondo.sdf'))
    rng = np.random.default_rng(0)

    def misura(nome, pose):
        to = pose[:, 0]
        tutti = []
        for t, p in scan[::3]:
            k = int(np.argmin(np.abs(to - t)))
            if abs(to[k] - t) > 0.01:
                continue
            q = p @ ca.quat_matrice(*pose[k, 4:8]).T + pose[k, 1:4]
            tutti.append((q - p0s) @ Rz.T + riposo)
        P = np.concatenate(tutti)
        P = P[rng.choice(len(P), min(300000, len(P)), replace=False)]
        print(riga(nome, distanze(sc, P)), flush=True)

    misura('pose di FAST-LIO', odo)
    for c in csvs:
        misura(os.path.basename(c), np.loadtxt(c, delimiter=',', skiprows=1))


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ('mesh', 'scansioni'):
        sys.exit(__doc__)
    if sys.argv[1] == 'mesh':
        sc = scena_vera(sys.argv[2])
        for f in sys.argv[3:]:
            print(riga(f, distanze(sc, np.asarray(o3d.io.read_triangle_mesh(f).vertices))))
    else:
        scansioni(sys.argv[2], sys.argv[3:])


if __name__ == '__main__':
    main()
