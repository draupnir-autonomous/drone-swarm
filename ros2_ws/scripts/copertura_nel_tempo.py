#!/usr/bin/env python3
"""COPERTURA DELLE FOTO NEL TEMPO (14 dicembre 2026, richiesta dell'utente: "diminuisci i metri
percorsi"). Quanta strada serve davvero alla mappa colorata finale? Per ogni vertice della superficie
ricostruita (mappa_realistica.ply della run) si cerca il PRIMO fotogramma che lo inquadra con la vista
libera, con lo stesso criterio di ricostruisci_mappa.colora (posa allo scatto, portata, maschera delle
eliche, raggio non ostruito), e si traccia la percentuale colorata contro il tempo e contro la strada
fatta (dalle posizioni del drone nei fotogrammi). Se l'ultimo tratto della missione aggiunge pochi
decimi di punto, quella strada si puo' risparmiare (fine anticipata o mete foto piu' selettive).

Uso: copertura_nel_tempo.py <cartella run> [...] [--max_dist 8] [--png curva.png]
"""
import argparse
import json
import os
import sys

import numpy as np
import open3d as o3d

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from ricostruisci_mappa import maschera_eliche, pose_allo_scatto  # noqa: E402


def prima_vista(run, max_dist):
    """Tempo, strada e indice del primo fotogramma che vede ogni vertice (inf se nessuno)."""
    mesh = o3d.io.read_triangle_mesh(os.path.join(run, 'rel_mappa3d_1_1', 'mappa_realistica.ply'))
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    tele = dati.get('telecamera')
    info = sorted(info, key=lambda f: f['tempo'])
    v = np.asarray(mesh.vertices)
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    prima = np.full(len(v), np.inf)
    tempi = np.array([f['tempo'] for f in info])
    pos = np.array([f['p_corpo'] for f in info])
    strada = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1))]
    maschere = {}
    for k, f in enumerate(info):
        t, R = np.array(f['t']), np.array(f['R'])
        nuovi = np.isinf(prima)
        if not nuovi.any():
            break
        cand = np.nonzero(nuovi)[0]
        pc = (v[cand] - t) @ R
        x = pc[:, 0]
        davanti = x > 0.1
        u = f['cx'] - f['fx'] * pc[:, 1] / np.where(davanti, x, 1)
        w = f['cy'] - f['fy'] * pc[:, 2] / np.where(davanti, x, 1)
        dist = np.linalg.norm(v[cand] - t, axis=1)
        dentro = davanti & (u >= 0) & (u < f['w'] - 1) & (w >= 0) & (w < f['h'] - 1) & (dist < max_dist)
        if not (tele and tele.get('reale')):
            chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in maschere:
                maschere[chiave] = maschera_eliche(*chiave, **(
                    {'cam_t': np.array(tele['cam_pos']), 'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                    if tele and 'cam_pos' in tele else {}))
            ok = np.nonzero(dentro)[0]
            dentro[ok] = ~maschere[chiave][w[ok].astype(int), u[ok].astype(int)]
        idx = np.nonzero(dentro)[0]
        if len(idx) == 0:
            continue
        direz = (v[cand[idx]] - t) / dist[idx, None]
        raggi = np.hstack([np.repeat(t[None, :], len(idx), 0), direz]).astype(np.float32)
        hit = scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
        visibili = hit >= dist[idx] - (0.04 + 0.03 * dist[idx])
        prima[cand[idx[visibili]]] = k
    return prima, tempi, strada


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='+')
    ap.add_argument('--max_dist', type=float, default=8.0)
    ap.add_argument('--png', default=None)
    a = ap.parse_args()
    curve = []
    for run in a.run:
        run = run.rstrip('/')
        prima, tempi, strada = prima_vista(run, a.max_dist)
        n = len(prima)
        visti = np.isfinite(prima)
        finale = visti.mean() * 100
        k = np.sort(prima[visti]).astype(int)
        frazione = np.arange(1, len(k) + 1) / n * 100      # % colorata dopo il fotogramma k[i]
        righe = []
        for soglia in (90, 95, 98, 99, 99.5, 99.8):
            obiettivo = finale * soglia / 100
            i = np.searchsorted(frazione, obiettivo)
            if i < len(k):
                f = k[i]
                righe.append(f'{soglia:g}% del finale a {tempi[f]:.0f} s e {strada[f]:.0f} m')
        print(f'{os.path.basename(run)}: {n} vertici, colorati {finale:.1f}% con {len(tempi)} fotogrammi, '
              f'strada nei fotogrammi {strada[-1]:.0f} m, ultimo vertice nuovo al fotogramma {k[-1]} '
              f'({tempi[k[-1]]:.0f} s, {strada[k[-1]]:.0f} m)')
        print('   ' + '; '.join(righe))
        curve.append((os.path.basename(run), strada[k], frazione, strada[-1]))
    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 6))
        for nome, s, fr, tot in curve:
            ax.plot(s, fr, label=f'{nome[11:32]} ({tot:.0f} m)')
        ax.set_xlabel('strada fatta (m)')
        ax.set_ylabel('vertici della mappa finale colorati (%)')
        ax.set_ylim(80, 100.5)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        plt.tight_layout()
        plt.savefig(a.png, dpi=80)


if __name__ == '__main__':
    main()
