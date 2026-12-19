#!/usr/bin/env python3
"""SVILUPPATA FOTOGRAFICA DI UNA GALLERIA (19 dicembre 2026, R2 di PIANO_RILIEVI.md).

Il rivestimento "srotolato" (progressiva in orizzontale, ascissa della sezione in verticale: piede destro in basso,
chiave a meta', piede sinistro in alto) ricoperto con le foto della missione, a --cella m per pixel: e' il
documento su cui si segnano fessure, umidita' e distacchi.

Per ogni pixel il punto 3D del rivestimento: sagoma di progetto + scostamento misurato da galleria.py
(galleria/sviluppata.npz, celle da 5 cm, interpolato). Sulla scheda video (PyTorch + CUDA, come colora_gpu.py)
ogni foto si proietta sui punti entro --max_dist lungo l'asse: vista libera con uno z-buffer dei punti stessi,
fuori dalle eliche; il pixel prende il colore della foto che lo vede MEGLIO (punteggio cos(incidenza) / distanza),
non una media: con pose sbagliate di pochi mm la media sfuocherebbe le fessure.
Uscite in <run>/galleria/: sviluppata_foto.jpg (piena risoluzione), sviluppata_foto_ridotta.jpg (con le
progressive), sviluppata_foto.json (copertura, foto usate, tempi).
Uso (Python con PyTorch e CUDA): ~/.venv/drone_rl/bin/python scripts/sviluppata_foto.py <run> [--cella 0.005]
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from torchvision.io import decode_jpeg

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eliche import maschera_eliche  # noqa: E402

Image.MAX_IMAGE_PIXELS = None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--cella', type=float, default=0.005, help='m per pixel della sviluppata')
    ap.add_argument('--max_dist', type=float, default=6.0)
    ap.add_argument('--zbuf', type=int, default=4)
    ap.add_argument('--ogni', type=int, default=1, help='una foto ogni N')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    dev = torch.device('cuda')
    t0 = time.time()
    sv = np.load(os.path.join(run, 'galleria', 'sviluppata.npz'))
    G = sv['scostamento'].astype(np.float32)
    c0, R, h, L = float(sv['cella']), float(sv['raggio']), float(sv['piedritti']), float(sv['lunghezza'])
    P = 2 * h + math.pi * R
    G = np.where(np.isnan(G), 0.0, G)                    # dove non c'e' misura: la sagoma
    nx, ns = int(L / a.cella), int(P / a.cella)
    # punti 3D dei pixel (x lungo l'asse, s lungo la sezione), sulla GPU
    x = (torch.arange(nx, device=dev, dtype=torch.float32) + 0.5) * a.cella
    s = (torch.arange(ns, device=dev, dtype=torch.float32) + 0.5) * a.cella
    Gt = torch.from_numpy(G).to(dev)[None, None]          # 1 x 1 x nx0 x ns0
    gx = (x / (c0 * G.shape[0])) * 2 - 1
    gs = (s / (c0 * G.shape[1])) * 2 - 1
    # griglia (nx, ns, 2): [..., 0] lungo s (larghezza di G), [..., 1] lungo x (altezza di G)
    gr = torch.stack(torch.meshgrid(gs, gx, indexing='xy'), -1)[None]
    d = torch.nn.functional.grid_sample(Gt, gr, align_corners=False)[0, 0]        # nx x ns
    S = s[None, :].expand(nx, ns)
    y = torch.empty_like(S)
    z = torch.empty_like(S)
    ny = torch.empty_like(S)
    nz = torch.empty_like(S)
    m1 = S <= h
    y[m1], z[m1], ny[m1], nz[m1] = -R, S[m1], -1.0, 0.0
    m3 = S >= h + math.pi * R
    y[m3], z[m3], ny[m3], nz[m3] = R, h - (S[m3] - h - math.pi * R), 1.0, 0.0
    m2 = ~(m1 | m3)
    th = (S[m2] - h) / R
    y[m2], z[m2], ny[m2], nz[m2] = -R * torch.cos(th), h + R * torch.sin(th), -torch.cos(th), torch.sin(th)
    X = x[:, None].expand(nx, ns)
    punti = torch.stack([X, y + d * ny, z + d * nz], -1).reshape(-1, 3)          # nx*ns x 3, riga = x
    normali = torch.stack([torch.zeros_like(ny), ny, nz], -1).reshape(-1, 3)    # verso l'esterno
    del X, y, z, ny, nz, S, d
    meglio = torch.zeros(nx * ns, device=dev)
    colore = torch.zeros((nx * ns, 3), dtype=torch.uint8, device=dev)
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    tele = dati.get('telecamera', {})
    info = dati['fotogrammi'][::a.ogni]
    print(f'[sviluppata_foto] {nx} x {ns} pixel da {1000 * a.cella:.0f} mm, {len(info)} foto ({time.time() - t0:.0f} s)',
          flush=True)
    maschere = {}
    usate = 0
    cartella = os.path.join(run, 'grezzi', 'fotogrammi')
    for k, f in enumerate(info):
        t = np.asarray(f['t'], np.float32)
        i0, i1 = max(0, int((t[0] - a.max_dist) / a.cella)), min(nx, int((t[0] + a.max_dist) / a.cella) + 1)
        if i1 <= i0:
            continue
        idx = torch.arange(i0 * ns, i1 * ns, device=dev)
        Rm = torch.tensor(np.asarray(f['R'], np.float32), device=dev)
        tt = torch.tensor(t, device=dev)
        rel = punti[idx] - tt
        pc = rel @ Rm                                    # x avanti, y sinistra, z su
        dist = torch.linalg.norm(rel, dim=1)
        W, H = int(f['w']), int(f['h'])
        ok = (pc[:, 0] > 0.1) & (dist < a.max_dist)
        xs = torch.where(ok, pc[:, 0], torch.ones_like(dist))
        u = f['cx'] - f['fx'] * pc[:, 1] / xs
        v = f['cy'] - f['fy'] * pc[:, 2] / xs
        ok &= (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
        cosi = (rel * normali[idx]).sum(1) / dist.clamp(min=1e-6)       # raggio e normale esterna: stesso verso
        ok &= cosi > 0.15
        sel = torch.nonzero(ok).squeeze(1)
        if len(sel) == 0:
            continue
        u, v, dist, idx, cosi = u[sel], v[sel], dist[sel], idx[sel], cosi[sel]
        wz, hz = W // a.zbuf + 1, H // a.zbuf + 1
        pz = (v / a.zbuf).long() * wz + (u / a.zbuf).long()
        zb = torch.full((wz * hz,), float('inf'), device=dev)
        zb.scatter_reduce_(0, pz, dist, reduce='amin')
        vis = dist <= zb[pz] + 0.03 + 0.02 * dist
        if not tele.get('reale', False):
            chiave = (W, H, f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in maschere:
                mm = maschera_eliche(*chiave, **({'cam_t': np.array(tele['cam_pos']),
                                                   'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                                                  if 'cam_pos' in tele else {}))
                maschere[chiave] = torch.from_numpy(mm).to(dev)
            vis &= ~maschere[chiave][v.long(), u.long()]
        punteggio = cosi / dist
        vis &= punteggio > meglio[idx]
        s2 = torch.nonzero(vis).squeeze(1)
        if len(s2) == 0:
            continue
        u, v, idx, punteggio = u[s2], v[s2], idx[s2], punteggio[s2]
        with open(os.path.join(cartella, f['file']), 'rb') as fh:
            img = decode_jpeg(torch.frombuffer(bytearray(fh.read()), dtype=torch.uint8), device=dev)
        img = img.permute(1, 2, 0).float()
        x0, y0 = u.long(), v.long()
        ax, ay = (u - x0).unsqueeze(1), (v - y0).unsqueeze(1)
        col = ((img[y0, x0] * (1 - ax) + img[y0, x0 + 1] * ax) * (1 - ay)
               + (img[y0 + 1, x0] * (1 - ax) + img[y0 + 1, x0 + 1] * ax) * ay)
        meglio[idx] = punteggio
        colore[idx] = col.clamp(0, 255).to(torch.uint8)
        usate += 1
        if (k + 1) % 500 == 0:
            print(f'[sviluppata_foto] {k + 1}/{len(info)} foto, {time.time() - t0:.0f} s', flush=True)
    coperta = float((meglio > 0).float().mean())
    rgb = colore.reshape(nx, ns, 3).permute(1, 0, 2).flip(0).cpu().numpy()     # righe = s (chiave a meta')
    vuoti = (meglio == 0).reshape(nx, ns).permute(1, 0).flip(0).cpu().numpy()
    rgb[vuoti] = (128, 128, 128)
    out = os.path.join(run, 'galleria')
    Image.fromarray(rgb).save(os.path.join(out, 'sviluppata_foto.jpg'), quality=90)
    rid = Image.fromarray(rgb).resize((nx // 4, ns // 4), Image.LANCZOS)
    tela = Image.new('RGB', (rid.width + 120, rid.height + 60), 'white')
    tela.paste(rid, (110, 10))
    dr = ImageDraw.Draw(tela)
    font = ImageFont.truetype('DejaVuSans.ttf', 18)
    for xk in range(0, int(L) + 1, 5):
        uu = 110 + xk / (4 * a.cella)
        dr.line([(uu, 10 + rid.height), (uu, 18 + rid.height)], fill='black', width=2)
        dr.text((uu - 15, 22 + rid.height), f'{xk} m', fill='black', font=font)
    for sv_, et in ((0, 'piede dx'), (h + math.pi * R / 2, 'chiave'), (P, 'piede sx')):
        vv = 10 + (ns - sv_ / a.cella) / 4
        dr.text((5, vv - 10), et, fill='black', font=font)
    tela.save(os.path.join(out, 'sviluppata_foto_ridotta.jpg'), quality=88)
    esito = {'pixel': [nx, ns], 'cella_m': a.cella, 'coperta': round(coperta, 4), 'foto': len(info), 'foto_usate': usate,
             'secondi': round(time.time() - t0, 1)}
    json.dump(esito, open(os.path.join(out, 'sviluppata_foto.json'), 'w'), indent=1)
    print(f'[sviluppata_foto] coperta {100 * coperta:.1f}%, {usate}/{len(info)} foto usate, {time.time() - t0:.0f} s', flush=True)


if __name__ == '__main__':
    main()
