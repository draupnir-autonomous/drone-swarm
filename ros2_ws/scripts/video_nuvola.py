#!/usr/bin/env python3
"""VIDEO DELLA NUVOLA (10 dicembre 2026). Gira con la scheda video, senza schermo (renderer fuori
schermo di Open3D, Filament su Vulkan/EGL: come le anteprime di ricostruisci_mappa.py), un video della
nuvola completa colorata di una run (postproduzione.py prima): un giro attorno alla mappa e poi il volo
lungo il percorso del drone, visto da dietro. Si guarda anche dove la grafica 3D non c'e' (desktop
remoto, browser senza WebGL).

Uso: video_nuvola.py <cartella_run> [--modo superficie|texture|punti] [--larghezza 1920] [--altezza 1080]
                     [--giro 10] [--volo 24]
Esce in <run>/postproduzione/volo.mp4 (volo_texture.mp4, volo_punti.mp4 con gli altri modi; H.264,
30 fotogrammi al secondo).
"""
import argparse
import json
import os
import shutil
import subprocess
import tempfile

import numpy as np
import open3d as o3d
import open3d.visualization.rendering as rendering


def leggi_nuvola(ply):
    """nuvola_completa.ply di postproduzione.py: x y z float, rosso verde blu, foto."""
    raw = open(ply, 'rb').read()
    inizio = raw.index(b'end_header\n') + len(b'end_header\n')
    d = np.frombuffer(raw[inizio:], dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'),
                                           ('green', 'u1'), ('blue', 'u1'), ('foto', 'u1')])
    xyz = np.stack([d['x'], d['y'], d['z']], 1).astype(np.float64)
    rgb = np.stack([d['red'], d['green'], d['blue']], 1).astype(np.float64) / 255.0
    rgb[d['foto'] == 0] = [0.36 * 0.6, 0.81 * 0.6, 0.89 * 0.6]   # visto solo dal lidar: azzurro
    return xyz, rgb


def liscia(p, n=9):
    """Media mobile sulla traiettoria (gli scatti sono a ~0.3 m: niente scosse della camera)."""
    k = np.ones(n) / n
    return np.stack([np.convolve(np.pad(p[:, i], (n // 2, n // 2), mode='edge'), k, mode='valid')
                     for i in range(3)], 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--larghezza', type=int, default=1920)
    ap.add_argument('--altezza', type=int, default=1080)
    ap.add_argument('--giro', type=float, default=10.0, help='secondi del giro attorno alla mappa')
    ap.add_argument('--volo', type=float, default=24.0, help='secondi del volo lungo il percorso')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--modo', choices=('superficie', 'texture', 'punti'), default='superficie',
                    help='superficie: la mappa ricostruita e colorata (rel_mappa3d_1_1), piena, con luce '
                         'e ombre; texture: la superficie con le texture delle foto (superficie_texture.py), '
                         'senza luce aggiunta (le ombre sono gia\' nelle foto), inquadrata sulla parte '
                         'fotografata; punti: la nuvola, che da vicino resta rada (limite dei punti qui sotto)')
    ap.add_argument('--punti', type=int, default=2_000_000,
                    help='punti nel video: oltre 2-3 milioni in tutto (anche divisi in piu\' oggetti) il '
                         'renderer fuori schermo di Open3D 0.20 da\' solo nero')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    post = os.path.join(run, 'postproduzione')
    xyz, rgb = leggi_nuvola(os.path.join(post, 'nuvola_completa.ply'))
    zmax = np.percentile(xyz[:, 2], 99.9)
    tutti = np.nonzero(xyz[:, 2] < zmax - 0.35)[0]   # senza soffitto: dall'alto coprirebbe tutto
    info = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))['fotogrammi']
    percorso = liscia(np.array([f['p_corpo'] for f in info if 'p_corpo' in f], np.float64))
    # Solo il volo: via decollo e atterraggio (o caduta) agli estremi del percorso.
    alto = np.nonzero(percorso[:, 2] > 0.5 * np.median(percorso[:, 2]))[0]
    if len(alto) > 10:
        percorso = percorso[alto[0]:alto[-1] + 1]
    lo, hi = xyz[tutti].min(0), xyz[tutti].max(0)
    modello = None
    if a.modo == 'texture':
        # superficie con le texture delle foto (superficie_texture.py); inquadratura sulla parte con
        # texture: all'aperto la nuvola arriva a 55 m e il giro restava lontanissimo
        modello = o3d.io.read_triangle_model(os.path.join(post, 'superficie_texture', 'superficie.obj'))
        for m in modello.materials:
            m.shader = 'defaultUnlit'
        con_texture = [mi.mesh for mi in modello.meshes if modello.materials[mi.material_idx].albedo_img is not None]
        vv = np.concatenate([np.asarray(m.vertices) for m in con_texture]) if con_texture else xyz[tutti]
        lo, hi = np.percentile(vv, 1, axis=0), np.percentile(vv, 99, axis=0)
    centro = (lo + hi) / 2
    est = max(hi[0] - lo[0], hi[1] - lo[1])
    su = np.array([0.0, 0.0, 1.0])

    def prepara(n_punti):
        """Renderer con n_punti a caso e il percorso; None se resta nero (limite di Open3D 0.20 fra
        2 e 3 milioni di punti in tutto, non fisso)."""
        r = rendering.OffscreenRenderer(a.larghezza, a.altezza)
        r.scene.set_background([0.035, 0.05, 0.075, 1.0])
        m = rendering.MaterialRecord()
        if a.modo == 'texture':
            r.scene.add_model('mappa', modello)
            via = tutti
        elif a.modo == 'superficie':
            # la superficie colorata dalle foto, senza soffitto, con luce del sole e ombre morbide
            mesh = o3d.io.read_triangle_mesh(os.path.join(run, 'rel_mappa3d_1_1', 'mappa_realistica.ply'))
            v = np.asarray(mesh.vertices)
            mesh.remove_vertices_by_mask(v[:, 2] > zmax - 0.35)
            mesh.compute_vertex_normals()
            m.shader = 'defaultLit'
            r.scene.add_geometry('mappa', mesh, m)
            r.scene.set_lighting(rendering.Open3DScene.LightingProfile.SOFT_SHADOWS, np.array([0.45, 0.35, -0.82]))
            via = tutti
        else:
            via = tutti if len(tutti) <= n_punti else np.random.default_rng(0).choice(tutti, n_punti, replace=False)
            nuvola = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz[via]))
            nuvola.colors = o3d.utility.Vector3dVector(rgb[via])
            m.shader = 'defaultUnlit'
            m.point_size = 3.0 * a.altezza / 1080
            r.scene.add_geometry('nuvola', nuvola, m)
        linea = o3d.geometry.LineSet(o3d.utility.Vector3dVector(percorso),
                                     o3d.utility.Vector2iVector([[i, i + 1] for i in range(len(percorso) - 1)]))
        linea.paint_uniform_color([1.0, 0.71, 0.30])
        ml = rendering.MaterialRecord()
        ml.shader = 'unlitLine'
        ml.line_width = 2.0 * a.altezza / 1080
        r.scene.add_geometry('percorso', linea, ml)
        r.setup_camera(45.0, centro, centro + np.array([-20.0, -20.0, 20.0]), su)
        for _ in range(60):                         # riscaldamento: i primi disegni escono neri
            if np.asarray(r.render_to_image()).max() > 0:
                print(f'[video] {a.modo if a.modo != "punti" else f"{len(via)} punti"}'
                      f'{"" if a.modo == "texture" else " (soffitto tolto)"}', flush=True)
                return r
        return None

    n_punti = a.punti
    for _ in range(5):
        r = prepara(n_punti)
        if r is not None:
            break
        print(f'[video] nero con {n_punti} punti: riprovo con meno', flush=True)
        n_punti = int(n_punti * 0.7)
    else:
        raise SystemExit('[video] il renderer fuori schermo da\' solo nero')

    cartella = tempfile.mkdtemp(prefix='video_nuvola_')
    n = 0

    def scatta(occhio, guarda, fov, tentativi=5):
        nonlocal n
        r.setup_camera(fov, guarda, occhio, su)
        for _ in range(tentativi):
            img = r.render_to_image()
            if np.asarray(img).max() > 0:
                break
        o3d.io.write_image(os.path.join(cartella, f'f_{n:05d}.png'), img)
        n += 1

    # 1) giro attorno alla mappa, dall'alto in diagonale
    passi = int(a.giro * a.fps)
    for k in range(passi):
        ang = -2.3 + 2 * np.pi * k / passi * 0.75
        occhio = centro + np.array([np.cos(ang) * est * 0.95, np.sin(ang) * est * 0.95, est * 0.75])
        scatta(occhio, centro, 45.0)
    # 2) volo lungo il percorso, da dietro e un po' sopra il drone
    lung = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(percorso, axis=0), axis=1))])
    passi = int(a.volo * a.fps)
    avanti_prec = None
    for k in range(passi):
        s = lung[-1] * k / max(passi - 1, 1)
        i = min(np.searchsorted(lung, s), len(percorso) - 1)
        p = percorso[i]
        j = min(np.searchsorted(lung, s + 1.5), len(percorso) - 1)
        avanti = percorso[j] - p
        avanti[2] = 0
        if np.linalg.norm(avanti) < 1e-3:
            avanti = avanti_prec if avanti_prec is not None else np.array([1.0, 0, 0])
        avanti = avanti / np.linalg.norm(avanti)
        if avanti_prec is not None:                 # niente giri bruschi della camera
            avanti = avanti_prec * 0.85 + avanti * 0.15
            avanti /= np.linalg.norm(avanti)
        avanti_prec = avanti
        occhio = p - 2.2 * avanti + np.array([0, 0, 1.1])
        scatta(occhio, p + 2.0 * avanti, 70.0)
        if (k + 1) % 150 == 0:
            print(f'[video] volo {k + 1}/{passi}', flush=True)

    uscita = os.path.join(post, 'volo.mp4' if a.modo == 'superficie' else f'volo_{a.modo}.mp4')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i',
                    os.path.join(cartella, 'f_%05d.png'), '-c:v', 'libx264', '-preset', 'slow',
                    '-pix_fmt', 'yuv420p', '-crf', '23', '-movflags', '+faststart', uscita], check=True)
    shutil.rmtree(cartella, ignore_errors=True)
    print(f'[video] {uscita} ({n} fotogrammi, {n / a.fps:.0f} s)', flush=True)
    os._exit(0)      # niente distruttori di Open3D: col modello con texture si fermava all'uscita


if __name__ == '__main__':
    main()
