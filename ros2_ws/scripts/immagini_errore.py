#!/usr/bin/env python3
"""Immagini della mappa 3D colorata per ERRORE: distanza di ogni vertice dalla geometria vera del
mondo (blu 0 cm, verde 2.5 cm, rosso 5 cm o piu'), dall'alto e in prospettiva, accanto ai colori
delle foto. Serve a vedere DOVE la mappa sbaglia (pareti doppie o spostate, pavimento storto).

Uso: immagini_errore.py <mappa.ply> <mondo> <cartella uscita> [--nome prefisso]
"""
import argparse
import os
import sys

import numpy as np
import open3d as o3d

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from precisione_mappa3d import mesh_vera  # noqa: E402
from ricostruisci_mappa import anteprime  # noqa: E402


def colori_errore(d, massimo=0.05):
    x = np.clip(d / massimo, 0, 1)
    # blu -> verde -> rosso
    r = np.clip(2 * x - 1, 0, 1)
    g = 1 - np.abs(2 * x - 1)
    b = np.clip(1 - 2 * x, 0, 1)
    return np.stack([r, g, b], 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mappa')
    ap.add_argument('mondo')
    ap.add_argument('uscita')
    ap.add_argument('--nome', default='mappa')
    a = ap.parse_args()
    os.makedirs(a.uscita, exist_ok=True)
    sdf = a.mondo if a.mondo.endswith('.sdf') else os.path.join(
        os.path.dirname(QUI), 'src', 'c2x_worlds', 'worlds', a.mondo + '.sdf')
    mesh = o3d.io.read_triangle_mesh(a.mappa)
    v = np.asarray(mesh.vertices, np.float32)
    d = mesh_vera(sdf).compute_distance(o3d.core.Tensor(v)).numpy()
    print(f'{a.nome}: errore mediano {100 * np.median(d):.2f} cm, entro 1 cm {100 * (d < 0.01).mean():.0f}%')
    for tipo, mesh_t in (('colori', mesh), ('errore', o3d.geometry.TriangleMesh(mesh))):
        if tipo == 'errore':
            mesh_t.vertex_colors = o3d.utility.Vector3dVector(colori_errore(d))
        tmp = os.path.join(a.uscita, f'_{a.nome}_{tipo}')
        os.makedirs(tmp, exist_ok=True)
        for p in anteprime(mesh_t, tmp):
            dest = os.path.join(a.uscita, f'{a.nome}_{tipo}_{os.path.basename(p).replace("anteprima_", "")}')
            os.replace(p, dest)
            print(dest)
        os.rmdir(tmp)


if __name__ == '__main__':
    main()
