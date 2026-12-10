#!/usr/bin/env python3
"""PRECISIONE DELLA MAPPA 3D (quella colorata, non la mappa a voxel del pianificatore): distanza
di ogni vertice della superficie ricostruita dalla geometria VERA del mondo.

precisione_mappa.py misura la mappa del pianificatore (voxel da 10 cm: gia' la quantizzazione vale
qualche centimetro). Qui si misura il prodotto finale, mappa_realistica.ply (o la mesh con
texture): per ogni vertice la distanza dalla superficie vera piu' vicina (geometria di collisione
del mondo, geometria_mondo.py, piu' il piano di terra a quota 0), con la distanza esatta
punto-triangolo di Open3D. Si escludono i vertici oltre --oltre m da ogni superficie vera
(superficie inventata, o fuori dal mondo).

Uso: precisione_mappa3d.py <cartella run o file .ply> [...] [--oltre 0.5]
"""
import argparse
import glob
import os
import sys

import numpy as np
import open3d as o3d

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import geometria_mondo as gm  # noqa: E402


def mesh_vera(sdf):
    geo = gm.carica(sdf)
    V, F = geo.tutti()
    V = np.asarray(V, np.float64)
    F = np.asarray(F, np.int32)
    # piano di terra (quota 0) attorno agli ostacoli
    lo, hi = V[:, :2].min(0) - 5, V[:, :2].max(0) + 5
    base = len(V)
    V = np.vstack([V, [[lo[0], lo[1], 0], [hi[0], lo[1], 0], [hi[0], hi[1], 0], [lo[0], hi[1], 0]]])
    F = np.vstack([F, [[base, base + 1, base + 2], [base, base + 2, base + 3]]])
    m = o3d.t.geometry.TriangleMesh()
    m.vertex.positions = o3d.core.Tensor(V.astype(np.float32))
    m.triangle.indices = o3d.core.Tensor(F)
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(m)
    return scena


def trova(percorso):
    if percorso.endswith('.ply') or percorso.endswith('.glb') or percorso.endswith('.obj'):
        cartella = os.path.dirname(os.path.abspath(percorso))
        while not os.path.exists(os.path.join(cartella, 'rel_mondo.sdf')):
            sopra = os.path.dirname(cartella)
            if sopra == cartella:          # radice: non c'e'
                return percorso, None
            cartella = sopra
        return percorso, os.path.join(cartella, 'rel_mondo.sdf')
    mesh = sorted(glob.glob(os.path.join(percorso, 'rel_mappa3d_*', 'mappa_realistica.ply')))
    return (mesh[0] if mesh else None), os.path.join(percorso, 'rel_mondo.sdf')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('percorsi', nargs='+')
    ap.add_argument('--oltre', type=float, default=0.5)
    ap.add_argument('--mondo', default='', help='rel_mondo.sdf o nome del mondo, se non si trova')
    a = ap.parse_args()
    print(f'{"mappa":48s} {"vertici":>8s} | {"med":>5s} {"p90":>5s} {"p95":>5s} (cm) | '
          f'{"<1cm":>6s} {"<2cm":>6s} {"<5cm":>6s} | fuori')
    for p in a.percorsi:
        mesh_f, sdf = trova(p)
        if a.mondo:
            sdf = a.mondo if a.mondo.endswith('.sdf') else os.path.join(
                os.path.dirname(QUI), 'src', 'c2x_worlds', 'worlds', a.mondo + '.sdf')
        if not mesh_f or not sdf or not os.path.exists(sdf):
            print(f'{p}: mesh o mondo non trovati')
            continue
        mesh = o3d.io.read_triangle_mesh(mesh_f)
        v = np.asarray(mesh.vertices, np.float32)
        d = mesh_vera(sdf).compute_distance(o3d.core.Tensor(v)).numpy()
        dentro = d < a.oltre
        dd = d[dentro] * 100
        nome = os.path.relpath(mesh_f)[-48:]
        print(f'{nome:48s} {len(v):8d} | {np.median(dd):5.2f} {np.percentile(dd, 90):5.2f} '
              f'{np.percentile(dd, 95):5.2f}      | {100 * (dd < 1).mean():5.1f}% {100 * (dd < 2).mean():5.1f}% '
              f'{100 * (dd < 5).mean():5.1f}% | {100 * (~dentro).mean():.1f}%')


if __name__ == '__main__':
    main()
