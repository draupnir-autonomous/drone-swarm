#!/usr/bin/env python3
"""POSE DELLE FOTO RAFFINATE SUL GEMELLO (15 dicembre 2026, richiesta dell'utente: "utilizzerei tutte le
foto, non ne scarterei nessuna"). Ogni foto colora il gemello con la posa del volo, e 0.3 gradi d'errore
d'imbardata a 2 m sono ~1 cm, cioe' 5 pixel di una texture a 2 mm: piu' foto si mediano, piu' i dettagli si
sfocano. Qui le pose di TUTTE le foto d'ispezione dell'oggetto si correggono insieme sulla sua superficie con
l'ottimizzazione della mappa colori di Zhou e Koltun (SIGGRAPH 2014, Open3D color_map.run_rigid_optimizer):
cerca le pose che rendono i colori di ogni punto della superficie piu' uguali in tutte le foto che lo
vedono. La profondita' di ogni foto si disegna dalla superficie stessa (raggi), solo per la visibilita'.

Uso: raffina_pose_foto.py <run> <id_oggetto> [--foto 0 = tutte] [--lato 640] [--iterazioni 100]
Scrive <run>/gemelli/<id>_<classe>/pose_raffinate.json ({'pose': {file: {t, R}}, correzioni}), che
gemello_digitale.py --pose_raffinate e fotoconsistenza.py --pose_raffinate usano al posto di quelle del volo.
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from controllo_pose import scartate  # noqa: E402
from fotoconsistenza import DA_NOSTRA_A_O3D, estrinseca  # noqa: E402
from ricostruisci_mappa import pose_allo_scatto  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('oggetto', type=int)
    ap.add_argument('--cartella', default=None)
    ap.add_argument('--foto', type=int, default=0, help='quante foto d\'ispezione (0 = tutte)')
    ap.add_argument('--lato', type=int, default=640, help='larghezza delle foto nell\'ottimizzazione')
    ap.add_argument('--iterazioni', type=int, default=100)
    ap.add_argument('--max_triangoli', type=int, default=150000)
    ap.add_argument('--profondita_max', type=float, default=8.0)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    cartella = a.cartella or glob.glob(os.path.join(run, 'gemelli', f'{a.oggetto:02d}_*'))[0]
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    via = scartate(run)                        # foto con la posa sbagliata (controllo_pose.py): fuori anche qui
    info, _ = pose_allo_scatto([f for f in dati['fotogrammi'] if f['file'] not in via], dati.get('telecamera'))
    isp = [i for i, f in enumerate(info) if f.get('ispezione') == a.oggetto]
    if not isp:
        sys.exit(f'[raffina_pose] nessuna foto d\'ispezione dell\'oggetto {a.oggetto}')
    if a.foto and a.foto < len(isp):
        isp = [isp[int(k)] for k in np.linspace(0, len(isp) - 1, a.foto)]
    t0 = time.time()
    mesh = o3d.io.read_triangle_mesh(os.path.join(cartella, 'superficie_dettaglio.ply'))
    if len(mesh.triangles) > a.max_triangoli:
        mesh = mesh.simplify_quadric_decimation(a.max_triangoli)
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    f0 = info[isp[0]]
    W = a.lato
    H = int(round(W * f0['h'] / f0['w']))
    s = W / f0['w']
    yy, xx = np.mgrid[0:H, 0:W]
    rgbd, traiettoria = [], o3d.camera.PinholeCameraTrajectory()
    parametri = []
    for i in isp:
        f = info[i]
        K = np.array([[f['fx'] * s, 0, f['cx'] * s], [0, f['fy'] * s, f['cy'] * s], [0, 0, 1]])
        E = estrinseca(f)
        Ri = E[:3, :3].T
        occhio = -Ri @ E[:3, 3]
        d = np.stack([(xx + 0.5 - K[0, 2]) / K[0, 0], (yy + 0.5 - K[1, 2]) / K[1, 1], np.ones_like(xx, float)], -1)
        dm = d.reshape(-1, 3) @ Ri.T
        L = np.linalg.norm(dm, axis=1)
        raggi = np.hstack([np.repeat(occhio[None], len(dm), 0), dm / L[:, None]]).astype(np.float32)
        t = scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
        prof = np.where(np.isfinite(t), t / L, 0.0).reshape(H, W).astype(np.float32)   # z della telecamera
        colore = np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB')
                            .resize((W, H), Image.BILINEAR))
        rgbd.append(o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(colore)), o3d.geometry.Image(prof), depth_scale=1.0,
            depth_trunc=a.profondita_max, convert_rgb_to_intensity=False))
        p = o3d.camera.PinholeCameraParameters()
        p.intrinsic = o3d.camera.PinholeCameraIntrinsic(W, H, K[0, 0], K[1, 1], K[0, 2], K[1, 2])
        p.extrinsic = E
        parametri.append(p)
    traiettoria.parameters = parametri
    print(f'[raffina_pose] {len(isp)} foto {W}x{H}, superficie {len(mesh.triangles)} triangoli '
          f'({time.time() - t0:.0f} s)', flush=True)
    opz = o3d.pipelines.color_map.RigidOptimizerOption(
        maximum_iteration=a.iterazioni, maximum_allowable_depth=a.profondita_max,
        depth_threshold_for_visibility_check=0.03, depth_threshold_for_discontinuity_check=0.1,
        half_dilation_kernel_size_for_discontinuity_map=3, image_boundary_margin=10)
    with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Warning):
        _, nuova = o3d.pipelines.color_map.run_rigid_optimizer(mesh, rgbd, traiettoria, opz)
    pose, spost, rot = {}, [], []
    for i, p in zip(isp, nuova.parameters):
        E = np.asarray(p.extrinsic)
        R = E[:3, :3].T @ DA_NOSTRA_A_O3D          # colonne = assi della telecamera (x avanti, y sinistra, z su)
        tcam = -E[:3, :3].T @ E[:3, 3]
        f = info[i]
        spost.append(float(np.linalg.norm(tcam - np.asarray(f['t']))))
        dR = np.asarray(f['R']).T @ R
        rot.append(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))))
        pose[f['file']] = {'t': tcam.tolist(), 'R': R.tolist()}
    ris = {'oggetto': a.oggetto, 'foto': len(isp), 'lato': W, 'iterazioni': a.iterazioni,
           'spostamento_mediano_cm': round(100 * float(np.median(spost)), 2),
           'spostamento_p95_cm': round(100 * float(np.percentile(spost, 95)), 2),
           'rotazione_mediana_gradi': round(float(np.median(rot)), 3),
           'rotazione_p95_gradi': round(float(np.percentile(rot, 95)), 3),
           'secondi': round(time.time() - t0, 1), 'pose': pose}
    json.dump(ris, open(os.path.join(cartella, 'pose_raffinate.json'), 'w'))
    print(f'[raffina_pose] {os.path.basename(cartella)}: {len(isp)} pose corrette di {ris["spostamento_mediano_cm"]} cm '
          f'e {ris["rotazione_mediana_gradi"]} gradi in mediana (p95 {ris["spostamento_p95_cm"]} cm, '
          f'{ris["rotazione_p95_gradi"]} gradi), {ris["secondi"]} s', flush=True)


if __name__ == '__main__':
    main()
