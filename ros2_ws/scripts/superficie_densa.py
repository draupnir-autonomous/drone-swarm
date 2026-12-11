#!/usr/bin/env python3
"""SUPERFICIE DALLA NUVOLA PRECISA (11 dicembre 2026). La superficie per la mappa con texture, rifatta
dopo il volo dalla nuvola densa e precisa (nuvola_precisa.py: raffinata, senza rumore, con le normali
verso il lato osservato) invece che dalla mappa del volo (ricostruisci_mappa.py: voxel da 2 cm con la
deriva di FAST-LIO, decimata a ~1 milione di triangoli).

  1. solo i punti entro --raggio m (in pianta) dal percorso del drone: piu' lontano il lidar vede
     poco e male, e Poisson ci inventerebbe bolle;
  2. ridotti a --voxel m (media di punti e normali);
  3. Poisson (Open3D) alla profondita' --depth (celle di estensione / 2^depth);
  4. via i vertici sostenuti da pochi punti (quantile --taglio_densita) e quelli piu' lontani di
     --taglio m dalla nuvola (superficie inventata);
  5. semplificata a --triangoli (quadriche: dove e' piano i triangoli si allargano).

Uso: superficie_densa.py <nuvola_precisa.ply> <percorso pose.json> <uscita.ply> [--raggio 14]
                         [--voxel 0.01] [--depth 12] [--triangoli 4000000]
"""
import argparse
import json
import time

import numpy as np
import open3d as o3d


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('nuvola')
    ap.add_argument('pose', help='pose.json dei fotogrammi (il percorso del drone: p_corpo)')
    ap.add_argument('uscita')
    ap.add_argument('--raggio', type=float, default=14.0)
    ap.add_argument('--voxel', type=float, default=0.01)
    ap.add_argument('--depth', type=int, default=12)
    ap.add_argument('--taglio_densita', type=float, default=0.02)
    ap.add_argument('--taglio', type=float, default=0.04)
    ap.add_argument('--triangoli', type=int, default=4_000_000)
    a = ap.parse_args()
    t0 = time.time()
    pc = o3d.io.read_point_cloud(a.nuvola)
    if not pc.has_normals():
        raise SystemExit('[superficie] la nuvola non ha normali: rifarla con nuvola_precisa.py')
    P = np.asarray(pc.points)
    percorso = np.array([f['p_corpo'] for f in json.load(open(a.pose))['fotogrammi'] if 'p_corpo' in f])
    # distanza in pianta dal percorso, su una griglia di 1 m (il percorso ha migliaia di punti)
    cella = np.floor(percorso[:, :2]).astype(np.int64)
    lo = cella.min(0) - int(a.raggio) - 2
    dim = cella.max(0) - lo + int(a.raggio) + 3
    vicino = np.zeros(dim, bool)
    r = int(np.ceil(a.raggio))
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            if dx * dx + dy * dy <= a.raggio * a.raggio:
                vicino[cella[:, 0] - lo[0] + dx, cella[:, 1] - lo[1] + dy] = True
    ij = np.floor(P[:, :2]).astype(np.int64) - lo
    dentro = np.all((ij >= 0) & (ij < dim), 1)
    dentro[dentro] = vicino[ij[dentro, 0], ij[dentro, 1]]
    pc = pc.select_by_index(np.nonzero(dentro)[0])
    pc = pc.voxel_down_sample(a.voxel)
    pc.normalize_normals()
    print(f'[superficie] {dentro.sum()} punti entro {a.raggio:.0f} m dal percorso -> {len(pc.points)} a '
          f'{a.voxel * 100:.0f} cm ({time.time() - t0:.0f} s)', flush=True)
    mesh, densita = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        pc, depth=a.depth, linear_fit=True, n_threads=-1)
    densita = np.asarray(densita)
    est = np.ptp(np.asarray(pc.points), axis=0).max()
    print(f'[superficie] Poisson profondita\' {a.depth} (celle di {100 * est / 2 ** a.depth:.1f} cm): '
          f'{len(mesh.triangles)} triangoli ({time.time() - t0:.0f} s)', flush=True)
    via = densita < np.quantile(densita, a.taglio_densita)
    d = np.asarray(o3d.geometry.PointCloud(mesh.vertices).compute_point_cloud_distance(pc))
    via |= d > a.taglio
    mesh.remove_vertices_by_mask(via)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    print(f'[superficie] tolti i vertici inventati: {len(mesh.triangles)} triangoli', flush=True)
    if len(mesh.triangles) > a.triangoli:
        mesh = mesh.simplify_quadric_decimation(target_number_of_triangles=a.triangoli)
        mesh.remove_degenerate_triangles()
        mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(a.uscita, mesh, write_ascii=False, compressed=False,
                               write_vertex_colors=False)
    print(f'[superficie] {a.uscita}: {len(mesh.triangles)} triangoli, {mesh.get_surface_area():.0f} m2 '
          f'({time.time() - t0:.0f} s)', flush=True)


if __name__ == '__main__':
    main()
