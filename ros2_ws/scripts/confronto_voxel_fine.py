#!/usr/bin/env python3
"""Prova 0.5 cm contro 2 cm su una zona della mappa: la superficie del volo (mappa_realistica.ply)
campionata ogni PASSO metri e colorata dalle foto, contro i voxel del lidar a 2 cm colorati allo
stesso modo (postproduzione.colora_punti). Disegno a splat quadrati di lato in metri, con z-buffer,
dalla posa di un fotogramma (accanto alla foto vera) e da un punto di vista nuovo.

Uso: confronto_voxel_fine.py <run> <fotogramma> <cartella_uscita> [passo=0.005]
"""
import json
import os
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from postproduzione import colora_punti  # noqa: E402
from ricostruisci_mappa import pose_allo_scatto  # noqa: E402

run, k, uscita = sys.argv[1], int(sys.argv[2]), sys.argv[3]
PASSO = float(sys.argv[4]) if len(sys.argv) > 4 else 0.005
MAXD = 8.0
os.makedirs(uscita, exist_ok=True)
_pose = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
info, _ = pose_allo_scatto(_pose['fotogrammi'], _pose.get('telecamera'))   # come colora_punti
f = info[k]


def camera_nuova(f, destra=1.2, su=0.5, avanti=4.0):
    """Posa spostata a destra e in alto, che guarda il punto 'avanti' m davanti al fotogramma."""
    R, t = np.asarray(f['R']), np.asarray(f['t'])
    occhio = t - destra * R[:, 1] + su * R[:, 2]
    mira = t + avanti * R[:, 0]
    av = (mira - occhio) / np.linalg.norm(mira - occhio)
    sx = np.cross([0, 0, 1.0], av)
    sx /= np.linalg.norm(sx)
    g = dict(f)
    g['R'] = np.stack([av, sx, np.cross(av, sx)], 1).tolist()
    g['t'] = occhio.tolist()
    return g


g = camera_nuova(f)


def nel_campo(xyz, f, margine=0.25):
    R, t = np.asarray(f['R']), np.asarray(f['t'])
    pc = (xyz - t) @ R
    x = pc[:, 0]
    xs = np.where(x > 0.1, x, 1.0)
    u = f['cx'] - f['fx'] * pc[:, 1] / xs
    v = f['cy'] - f['fy'] * pc[:, 2] / xs
    return ((x > 0.1) & (x < MAXD) & (u > -margine * f['w']) & (u < (1 + margine) * f['w'])
            & (v > -margine * f['h']) & (v < (1 + margine) * f['h']))


def disegna(xyz, rgb, f, lato, finestra=None, scala=1.0, sfondo=(214, 226, 240)):
    """Splat quadrati di lato 'lato' m (in pixel: fx*lato/distanza), il piu' vicino vince."""
    R, t = np.asarray(f['R']), np.asarray(f['t'])
    fx, fy, cx, cy = (f[c] * scala for c in ('fx', 'fy', 'cx', 'cy'))
    w, h = int(f['w'] * scala), int(f['h'] * scala)
    u0, v0, u1, v1 = [int(c * scala) for c in finestra] if finestra else (0, 0, w, h)
    pc = (xyz - t) @ R
    x = pc[:, 0]
    ok = x > 0.15
    pc, col, x = pc[ok], rgb[ok], x[ok]
    u = cx - fx * pc[:, 1] / x - u0
    v = cy - fy * pc[:, 2] / x - v0
    W, H = u1 - u0, v1 - v0
    s = np.clip(np.ceil(fx * lato / x), 1, 80).astype(np.int64)
    dentro = (u > -s) & (u < W + s) & (v > -s) & (v < H + s)
    u, v, x, s, col = u[dentro], v[dentro], x[dentro], s[dentro], col[dentro]
    n = s * s
    rip = np.repeat(np.arange(len(s)), n)
    j = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
    ss = s[rip]
    uu = (u[rip] + j % ss - ss // 2).astype(np.int64)
    vv = (v[rip] + j // ss - ss // 2).astype(np.int64)
    ok = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
    pix, z, c = vv[ok] * W + uu[ok], x[rip][ok], col[rip][ok]
    o = np.lexsort((z, pix))
    pix, c = pix[o], c[o]
    primo = np.ones(len(pix), bool)
    primo[1:] = pix[1:] != pix[:-1]
    img = np.empty((H * W, 3), np.uint8)
    img[:] = sfondo
    img[pix[primo]] = c[primo]
    return img.reshape(H, W, 3)


t0 = time.time()
# --- superficie campionata ogni PASSO nella zona vista dai due punti di vista ---
mesh = o3d.io.read_triangle_mesh(os.path.join(run, 'rel_mappa3d_1_1', 'mappa_realistica.ply'))
V, T = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
cen = V[T].mean(1)
tieni = nel_campo(cen, f) | nel_campo(cen, g)
zona = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(T[tieni]))
zona.remove_unreferenced_vertices()
area = zona.get_surface_area()
n_fini = int(area / PASSO ** 2)
fini = np.asarray(zona.sample_points_uniformly(number_of_points=n_fini).points).astype(np.float32)
fini = fini[nel_campo(fini, f, 0.05) | nel_campo(fini, g, 0.05)]
print(f'[fine] zona {area:.0f} m2 -> {len(fini)} punti a {PASSO * 1000:.0f} mm ({time.time() - t0:.0f} s)', flush=True)
# --- voxel del lidar a 2 cm nella stessa zona ---
z = np.load(os.path.join(run, 'grezzi', 'punti.npz'))
vox = z['centri'].astype(np.float32)
vox = vox[nel_campo(vox, f, 0.05) | nel_campo(vox, g, 0.05)]
print(f'[fine] {len(vox)} voxel da 2 cm nella zona', flush=True)
rgb_v, visti_v = colora_punti(vox, run, MAXD)
rgb_f, visti_f = colora_punti(fini, run, MAXD)
print(f'[fine] colorati: voxel {100 * visti_v.mean():.0f}%, fini {100 * visti_f.mean():.0f}% ({time.time() - t0:.0f} s)',
      flush=True)
np.savez_compressed(os.path.join(uscita, 'zona.npz'), fini=fini, rgb_f=rgb_f, vox=vox, rgb_v=rgb_v)

# --- immagini: foto vera, 2 cm, 0.5 cm a meta' risoluzione; solo i punti colorati (gli altri sono
#     neri e sembrano buchi) ---
foto = np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB'))
SC = 0.5
viste = {'foto': np.asarray(Image.fromarray(foto).resize((int(f['w'] * SC), int(f['h'] * SC)), Image.LANCZOS)),
         'v2': disegna(vox[visti_v], rgb_v[visti_v], f, 0.022, scala=SC),
         'v05': disegna(fini[visti_f], rgb_f[visti_f], f, PASSO * 1.4, scala=SC),
         'n2': disegna(vox[visti_v], rgb_v[visti_v], g, 0.022, scala=SC),
         'n05': disegna(fini[visti_f], rgb_f[visti_f], g, PASSO * 1.4, scala=SC)}
for nome, im in viste.items():
    Image.fromarray(im).save(os.path.join(uscita, f'{nome}.png'))
print(f'[fine] immagini in {uscita} ({time.time() - t0:.0f} s)', flush=True)
