#!/usr/bin/env python3
"""ANTEPRIME DELLA SUPERFICIE CON TEXTURE (11 dicembre 2026), dopo superficie_texture.py: per alcune
foto, dalla loro posa, foto vera | superficie colorata per vertice (rel_mappa3d_1_1) | superficie con
texture; piu' una vista d'insieme. Con la scheda video, senza schermo (Open3D fuori schermo).

Uso: anteprime_texture.py <cartella_run> <foto,foto,...> [--uscita <cartella>]
Esce in <run>/postproduzione/superficie_texture/anteprime/ (confronto.jpg e le immagini singole).
"""
import argparse
import os
import sys

import numpy as np
import open3d as o3d
import open3d.visualization.rendering as rendering
from PIL import Image, ImageDraw

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from ricostruisci_mappa import pose_allo_scatto, superficie_e_pose  # noqa: E402


def renderer(w, h, run, cosa, superficie):
    r = rendering.OffscreenRenderer(w, h)
    r.scene.set_background([0.84, 0.89, 0.95, 1.0])
    if cosa == 'texture':
        modello = o3d.io.read_triangle_model(os.path.join(run, 'postproduzione', 'superficie_texture',
                                                          'superficie.obj'))
        for m in modello.materials:
            m.shader = 'defaultUnlit'
        r.scene.add_model('superficie', modello)
    else:
        mesh = o3d.io.read_triangle_mesh(superficie)
        # i colori dei vertici il renderer li prende come lineari: senza questo escono sbiaditi
        mesh.vertex_colors = o3d.utility.Vector3dVector(np.asarray(mesh.vertex_colors) ** 2.2)
        m = rendering.MaterialRecord()
        m.shader = 'defaultUnlit'
        r.scene.add_geometry('vertici', mesh, m)
    return r


def camera_foto(r, f, w, h):
    """Posa e ottica della foto (x avanti, y sinistra, z su) -> telecamera di Open3D (OpenCV)."""
    R, t = np.asarray(f['R']), np.asarray(f['t'])
    Rcv = np.stack([-R[:, 1], -R[:, 2], R[:, 0]])
    E = np.eye(4)
    E[:3, :3], E[:3, 3] = Rcv, -Rcv @ t
    s = w / f['w']
    K = np.array([[f['fx'] * s, 0, f['cx'] * s], [0, f['fy'] * s, f['cy'] * s], [0, 0, 1.0]])
    r.setup_camera(K, E, w, h)


def scatta(r):
    for _ in range(10):                  # i primi disegni escono neri
        img = np.asarray(r.render_to_image())
        if img.max() > 0:
            break
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('foto', help='indici delle foto, separati da virgole')
    ap.add_argument('--uscita', default=None)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    uscita = a.uscita or os.path.join(run, 'postproduzione', 'superficie_texture', 'anteprime')
    os.makedirs(uscita, exist_ok=True)
    scelte = [int(x) for x in a.foto.split(',')]
    # foto dalla loro posa nella terna della superficie, la stessa che ha usato superficie_texture.py (con
    # RAFFINA=1 le pose raffinate: ricostruisci_mappa.superficie_e_pose)
    superficie, dati, _ = superficie_e_pose(run)
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    W, H = info[0]['w'] // 2, info[0]['h'] // 2
    # Tutti i renderer creati prima e mai distrutti fino all'uscita: Open3D 0.20 si ferma
    # ("destroying MaterialInstance ... still in use") se se ne distrugge uno e se ne crea un altro.
    foto_r = {c: renderer(W, H, run, c, superficie) for c in ('vertici', 'texture')}
    insieme_r = {c: renderer(1920, 1080, run, c, superficie) for c in ('vertici', 'texture')}
    righe = []
    for k in scelte:
        f = info[k]
        imm = [np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB')
                          .resize((W, H), Image.LANCZOS))]
        for c in ('vertici', 'texture'):
            camera_foto(foto_r[c], f, W, H)
            imm.append(scatta(foto_r[c])[:, :, :3])
        for nome, im in zip(('foto', 'vertici', 'texture'), imm):
            Image.fromarray(im).save(os.path.join(uscita, f'f{k}_{nome}.png'))
        righe.append((k, imm))
    V = np.asarray(o3d.io.read_triangle_mesh(superficie).vertices)
    centro = np.median(V, 0)
    for c, r in insieme_r.items():
        r.setup_camera(50.0, centro, centro + np.array([-14.0, -18.0, 12.0]), np.array([0, 0, 1.0]))
        Image.fromarray(scatta(r)).save(os.path.join(uscita, f'insieme_{c}.png'))
    w3 = 300
    h3 = int(w3 * H / W)
    foglio = Image.new('RGB', (3 * (w3 + 6), len(righe) * (h3 + 24)), (25, 25, 25))
    d = ImageDraw.Draw(foglio)
    for i, (k, imm) in enumerate(righe):
        for j, (im, et) in enumerate(zip(imm, ('foto vera', 'colore per vertice', 'texture'))):
            foglio.paste(Image.fromarray(im).resize((w3, h3), Image.LANCZOS), (j * (w3 + 6), i * (h3 + 24)))
            d.text((j * (w3 + 6) + 6, i * (h3 + 24) + h3 + 5), f'{et}, foto {k}', fill=(255, 230, 120))
    foglio.save(os.path.join(uscita, 'confronto.jpg'), quality=90)
    print(f'[anteprime] {uscita}', flush=True)
    sys.stdout.flush()
    os._exit(0)                          # niente distruttori di Open3D (vedi sopra)


if __name__ == '__main__':
    main()
