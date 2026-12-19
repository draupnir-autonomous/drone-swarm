#!/usr/bin/env python3
"""NUVOLA DI PUNTI COLORATA SULLA GPU (15 dicembre 2026, l'utente: "non scartare nessuna foto e nessun punto
raccolto dal lidar ... la post-produzione verra' fatta su questo computer a piena potenza").

Tutti i punti delle scansioni del lidar (grezzi/scansioni.npz: ogni scansione, a SCANSIONI_VOXEL=0 tutti i
punti grezzi) e tutte le foto (grezzi/fotogrammi/pose.json), tranne quelle con la posa sbagliata
(controllo_pose.py, 19 dicembre 2026). Per ogni foto, sulla scheda video:
  1. JPEG decodificato da nvJPEG (torchvision.io.decode_jpeg su CUDA);
  2. solo i punti delle celle da 2 m a meno di --max_dist dalla telecamera (griglia fatta una volta);
  3. proiezione, e vista libera con uno z-buffer fatto dai punti stessi a 1/--zbuf della risoluzione (il
     punto conta se non sta piu' di 4 cm + 3% della distanza dietro il piu' vicino del suo pixel): niente
     superficie e niente Open3D;
  4. fuori dalle pale delle eliche (eliche.py), colore bilineare dalla foto intera, peso come
     postproduzione.colora_punti: 1/d^2 (d >= 0.3 m) e meno ai bordi dell'immagine.
Esce <run>/postproduzione/nuvola_tutti_i_punti.ply (x y z float, rosso verde blu, foto = 1 se colorato).

Va lanciato con il Python che ha PyTorch e CUDA: ~/.venv/drone_rl/bin/python scripts/colora_gpu.py <run>
Uso: colora_gpu.py <run> [--max_dist 8] [--zbuf 4] [--uscita file.ply]
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch
from torchvision.io import decode_jpeg

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from controllo_pose import scartate  # noqa: E402
from eliche import maschera_eliche  # noqa: E402


def scrivi_ply(percorso, xyz, rgb, foto):
    n = len(xyz)
    dati = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                              ('red', 'u1'), ('green', 'u1'), ('blue', 'u1'), ('foto', 'u1')])
    dati['x'], dati['y'], dati['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    dati['red'], dati['green'], dati['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    dati['foto'] = foto
    with open(percorso, 'wb') as f:
        f.write((f'ply\nformat binary_little_endian 1.0\nelement vertex {n}\n'
                 'property float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar foto\n'
                 'end_header\n').encode())
        dati.tofile(f)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--max_dist', type=float, default=8.0)
    ap.add_argument('--zbuf', type=int, default=4, help='lo z-buffer a 1/N della risoluzione della foto')
    ap.add_argument('--cella', type=float, default=2.0)
    ap.add_argument('--uscita', default=None)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    dev = torch.device('cuda')
    t0 = time.time()
    sc = np.load(os.path.join(run, 'grezzi', 'scansioni.npz'))
    xyz = sc['punti'].astype(np.float32)
    N = len(xyz)
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    tele = dati.get('telecamera', {})
    if not tele.get('reale', False) and 'odom_ritardo' not in tele:
        sys.exit('[colora_gpu] pose registrate prima dell\'11 dicembre 2026: correggerle prima (pose_allo_scatto)')
    # via le foto con la posa sbagliata: il file di controllo_pose.py (mappe_finali.py lo fa prima con la stima di
    # PX4; questo Python non ha pyulog e da solo ripiegherebbe sul percorso del lidar)
    via = scartate(run)
    info = [f for f in dati['fotogrammi'] if f['file'] not in via]
    print(f'[colora_gpu] {N} punti, {len(info)} foto ({time.time() - t0:.0f} s)', flush=True)
    # griglia di celle: per ogni foto solo i punti delle celle vicine
    cella = np.floor(xyz / a.cella).astype(np.int64)
    cmin = cella.min(0)
    cella -= cmin
    dim = cella.max(0) + 1
    chiave = (cella[:, 0] * dim[1] + cella[:, 1]) * dim[2] + cella[:, 2]
    ordine = np.argsort(chiave, kind='stable')
    chiavi_ord = chiave[ordine]
    uniche, inizi = np.unique(chiavi_ord, return_index=True)
    fini = np.append(inizi[1:], N)
    del cella, chiave, chiavi_ord
    centri_celle = (np.stack(np.unravel_index(uniche, (dim[0], dim[1], dim[2])), 1) + cmin + 0.5) * a.cella
    P = torch.from_numpy(xyz[ordine]).to(dev)                     # punti in ordine di cella
    somma = torch.zeros((N, 3), device=dev)
    peso = torch.zeros(N, device=dev)
    raggio_celle = a.max_dist + a.cella * 0.87
    maschere = {}
    grezzi = os.path.join(run, 'grezzi', 'fotogrammi')
    for k, f in enumerate(info):
        t = np.asarray(f['t'], np.float32)
        vicine = np.nonzero(np.linalg.norm(centri_celle - t, axis=1) < raggio_celle)[0]
        if len(vicine) == 0:
            continue
        idx = torch.from_numpy(np.concatenate([np.arange(inizi[c], fini[c]) for c in vicine])).to(dev)
        Rm = torch.tensor(np.asarray(f['R'], np.float32), device=dev)
        pc = (P[idx] - torch.tensor(t, device=dev)) @ Rm              # x avanti, y sinistra, z su
        x = pc[:, 0]
        d = torch.linalg.norm(pc, dim=1)
        W, H = int(f['w']), int(f['h'])
        ok = (x > 0.1) & (d < a.max_dist)
        xs = torch.where(ok, x, torch.ones_like(x))
        u = f['cx'] - f['fx'] * pc[:, 1] / xs
        v = f['cy'] - f['fy'] * pc[:, 2] / xs
        ok &= (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
        sel = torch.nonzero(ok).squeeze(1)
        if len(sel) == 0:
            continue
        u, v, d, idx = u[sel], v[sel], d[sel], idx[sel]
        # vista libera: z-buffer dai punti a risoluzione ridotta
        wz, hz = W // a.zbuf + 1, H // a.zbuf + 1
        pz = (v / a.zbuf).long() * wz + (u / a.zbuf).long()
        zb = torch.full((wz * hz,), float('inf'), device=dev)
        zb.scatter_reduce_(0, pz, d, reduce='amin')
        vis = d <= zb[pz] + 0.04 + 0.03 * d
        if not tele.get('reale', False):
            chiave_m = (W, H, f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave_m not in maschere:
                m = maschera_eliche(*chiave_m, **({'cam_t': np.array(tele['cam_pos']),
                                                    'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                                                   if 'cam_pos' in tele else {}))
                maschere[chiave_m] = torch.from_numpy(m).to(dev)
            vis &= ~maschere[chiave_m][v.long(), u.long()]
        s2 = torch.nonzero(vis).squeeze(1)
        if len(s2) == 0:
            continue
        u, v, d, idx = u[s2], v[s2], d[s2], idx[s2]
        with open(os.path.join(grezzi, f['file']), 'rb') as fh:
            img = decode_jpeg(torch.frombuffer(bytearray(fh.read()), dtype=torch.uint8), device=dev)  # 3 x H x W
        img = img.permute(1, 2, 0).float()
        x0, y0 = u.long(), v.long()
        ax, ay = (u - x0).unsqueeze(1), (v - y0).unsqueeze(1)
        col = ((img[y0, x0] * (1 - ax) + img[y0, x0 + 1] * ax) * (1 - ay)
               + (img[y0 + 1, x0] * (1 - ax) + img[y0 + 1, x0 + 1] * ax) * ay)
        r2 = ((u - f['cx']) / (W / 2)) ** 2 + ((v - f['cy']) / (H / 2)) ** 2
        w = (1.0 / torch.clamp(d, min=0.3) ** 2) * (1.0 - 0.4 * torch.clamp(r2, max=2.0) / 2.0)
        somma.index_add_(0, idx, col * w.unsqueeze(1))
        peso.index_add_(0, idx, w)
        if (k + 1) % 500 == 0:
            print(f'[colora_gpu] {k + 1}/{len(info)} foto, {time.time() - t0:.0f} s', flush=True)
    visti = peso > 0
    rgb = torch.zeros((N, 3), dtype=torch.uint8, device=dev)
    rgb[visti] = torch.clamp(somma[visti] / peso[visti].unsqueeze(1), 0, 255).to(torch.uint8)
    inv = np.empty(N, np.int64)
    inv[ordine] = np.arange(N)
    rgb_np, visti_np = rgb.cpu().numpy()[inv], visti.cpu().numpy()[inv]
    uscita = a.uscita or os.path.join(run, 'postproduzione', 'nuvola_tutti_i_punti.ply')
    os.makedirs(os.path.dirname(uscita), exist_ok=True)
    scrivi_ply(uscita, xyz, rgb_np, visti_np.astype(np.uint8))
    print(f'[colora_gpu] colore dalle foto per {int(visti_np.sum())}/{N} punti ({100 * visti_np.mean():.1f}%), '
          f'{len(info)} foto in {time.time() - t0:.0f} s -> {uscita}', flush=True)


if __name__ == '__main__':
    main()
