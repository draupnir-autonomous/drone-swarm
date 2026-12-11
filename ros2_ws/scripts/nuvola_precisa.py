#!/usr/bin/env python3
"""NUVOLA DI PUNTI PRECISA (11 dicembre 2026, richiesta dell'utente: "una mappa nuvola di punti
estremamente precisa", come Elios 3). Dai voxel della mappa (punti.npz di registra_mappa.py, o di
raffina_mappa.py dopo il raffinamento) toglie il rumore del lidar senza perdere gli spigoli:
  - piani locali su celle di --voxel_piano m (2 cm): PCA dei punti delle 3x3x3 celle vicine, pesati
    con quante volte il lidar li ha visti, separate per LATO della superficie (direzione di
    osservazione): le due facce di una parete sottile non si fondono. Con voxel piu' fini (5 mm, da
    scansioni dense) ogni punto va sul piano della sua cella;
  - se l'intorno e' piano (autovalore minimo / medio < --piano) il centro del voxel si proietta sul
    piano; spigoli, angoli e oggetti sottili restano come sono;
  - via i voxel visti meno di --min_conteggio volte (rumore, scie).
Il rumore del lidar (1 cm in simulazione, 2-3 cm sul Mid-360) e' casuale: la media su un intorno di
6 cm lo riduce di molto; la deriva della stima no (per quella raffina_mappa.py prima).

Uso: nuvola_precisa.py <cartella con punti.npz> [--uscita file.ply] [--min_conteggio 2] [--piano 0.12]
Scrive x y z float, rosso verde blu (dalla quota) e conteggio; la precisione si misura con
precisione_mappa3d.py <file.ply> (simulazione: distanza dalla geometria vera del mondo).
"""
import argparse
import os
import time

import numpy as np

SPOSTAMENTI = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)], np.int64)


def piani_locali(p, w, d, voxel_piano, blocco=2_000_000):
    """Piano locale per celle di voxel_piano m divise per LATO (direzione di osservazione dominante,
    6 lati): per ogni cella media e covarianza dei punti delle 27 celle vicine dello stesso lato
    (direzioni concordi), pesati con quante volte sono stati visti. Ritorna per ogni PUNTO la media,
    la normale, il rapporto autovalore minimo / medio (0 = piano) e le celle vicine usate."""
    ijk = np.floor(p / voxel_piano).astype(np.int64)
    ijk -= ijk.min(0) - 1
    dim = ijk.max(0) + 2
    asse = np.argmax(np.abs(d), 1)
    lato = asse * 2 + (d[np.arange(len(d)), asse] > 0)
    chiave = ((ijk[:, 0] * dim[1] + ijk[:, 1]) * dim[2] + ijk[:, 2]) * 6 + lato
    celle, inv = np.unique(chiave, return_inverse=True)
    m = len(celle)
    W = np.bincount(inv, weights=w, minlength=m)
    S1 = np.stack([np.bincount(inv, weights=w * p[:, a], minlength=m) for a in range(3)], 1)
    S2 = np.stack([np.bincount(inv, weights=w * p[:, a] * p[:, b], minlength=m)
                   for a in range(3) for b in range(3)], 1).reshape(m, 3, 3)
    D = np.stack([np.bincount(inv, weights=w * d[:, a], minlength=m) for a in range(3)], 1)
    lato_c = celle % 6
    cella = celle // 6
    oz = cella % dim[2]
    oy = (cella // dim[2]) % dim[1]
    ox = cella // (dim[1] * dim[2])
    A0 = np.zeros(m)
    A1 = np.zeros((m, 3))
    A2 = np.zeros((m, 3, 3))
    vicini = np.zeros(m, np.int32)
    for sp in SPOSTAMENTI:
        kk = (((ox + sp[0]) * dim[1] + (oy + sp[1])) * dim[2] + (oz + sp[2])) * 6 + lato_c
        pos = np.minimum(np.searchsorted(celle, kk), m - 1)
        ok = (celle[pos] == kk) & (np.einsum('ij,ij->i', D, D[pos]) > 0.0)
        i = np.nonzero(ok)[0]
        j = pos[i]
        A0[i] += W[j]
        A1[i] += S1[j]
        A2[i] += S2[j]
        vicini[i] += 1
    mu = A1 / A0[:, None]
    C = A2 / A0[:, None, None] - mu[:, :, None] * mu[:, None, :]
    normale = np.zeros((m, 3))
    rapporto = np.ones(m)
    for a in range(0, m, blocco):
        val, vec = np.linalg.eigh(C[a:a + blocco])            # autovalori in ordine crescente
        normale[a:a + blocco] = vec[:, :, 0]
        rapporto[a:a + blocco] = val[:, 0] / np.maximum(val[:, 1], 1e-12)
    return mu[inv], normale[inv], rapporto[inv], vicini[inv]


def colori_quota(z):
    """Colori per quota, dal blu scuro al ciano al bianco (stile dei rilievi lidar)."""
    t = np.clip((z - np.percentile(z, 1)) / max(np.percentile(z, 99) - np.percentile(z, 1), 1e-6), 0, 1)
    tappe = np.array([[0.03, 0.10, 0.30], [0.05, 0.45, 0.80], [0.20, 0.80, 0.95], [0.90, 0.97, 1.00]])
    x = t * (len(tappe) - 1)
    i = np.minimum(x.astype(int), len(tappe) - 2)
    f = (x - i)[:, None]
    return (255 * (tappe[i] * (1 - f) + tappe[i + 1] * f)).astype(np.uint8)


def scrivi_ply(percorso, xyz, rgb, conteggio, normali=None):
    """PLY binario: x y z, normali (nx ny nz, se date), rosso verde blu, conteggio."""
    campi = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')]
    if normali is not None:
        campi += [('nx', '<f4'), ('ny', '<f4'), ('nz', '<f4')]
    campi += [('red', 'u1'), ('green', 'u1'), ('blue', 'u1'), ('conteggio', '<u2')]
    dati = np.empty(len(xyz), dtype=campi)
    dati['x'], dati['y'], dati['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if normali is not None:
        dati['nx'], dati['ny'], dati['nz'] = normali[:, 0], normali[:, 1], normali[:, 2]
    dati['red'], dati['green'], dati['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    dati['conteggio'] = np.minimum(conteggio, 65535)
    tipi = {'<f4': 'float', 'u1': 'uchar', '<u2': 'ushort'}
    with open(percorso, 'wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\ncomment nuvola_precisa.py\n'
                 f'element vertex {len(xyz)}\n' + ''.join(f'property {tipi[t]} {n}\n' for n, t in campi)
                 + 'end_header\n').encode())
        dati.tofile(f)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cartella', help='cartella con punti.npz (grezzi/ della run, o grezzi/raffinata)')
    ap.add_argument('--uscita', default=None, help='di serie <cartella>/nuvola_precisa.ply')
    ap.add_argument('--min_conteggio', type=int, default=2)
    ap.add_argument('--piano', type=float, default=0.12, help='autovalore minimo / medio sotto cui e\' piano')
    ap.add_argument('--min_vicini', type=int, default=6, help='celle vicine (dello stesso lato) per un piano')
    ap.add_argument('--voxel_piano', type=float, default=0.02, help='lato delle celle dei piani locali (m)')
    ap.add_argument('--max_scarto', type=float, default=0.03,
                    help='dove la superficie e\' piana, via i punti piu\' lontani di cosi\' dal piano (m): '
                         'rumore e scie (3 volte il rumore del lidar simulato)')
    a = ap.parse_args()
    t0 = time.time()
    z = np.load(os.path.join(a.cartella, 'punti.npz'))
    voxel = float(z['voxel'])
    tieni = z['conteggi'] >= a.min_conteggio
    p = z['centri'][tieni].astype(np.float64)
    w = z['conteggi'][tieni].astype(np.float64)
    d = z['direzioni'][tieni].astype(np.float64)
    print(f'[precisa] {len(p)} voxel da {voxel * 1000:.0f} mm (visti almeno {a.min_conteggio} volte, '
          f'{100 * tieni.mean():.0f}%)', flush=True)
    mu, normale, rapporto, vicini = piani_locali(p, w, d, max(a.voxel_piano, voxel))
    piano = (rapporto < a.piano) & (vicini >= a.min_vicini)
    spost = np.einsum('ij,ij->i', p - mu, normale)
    q = p.copy()
    q[piano] -= spost[piano, None] * normale[piano]
    resta = ~piano | (np.abs(spost) <= a.max_scarto)
    print(f'[precisa] proiettati sul piano locale {100 * piano.mean():.0f}% dei punti (spostamento mediano '
          f'{1000 * np.median(np.abs(spost[piano])):.1f} mm), tolti {100 * (1 - resta.mean()):.1f}% oltre '
          f'{100 * a.max_scarto:.0f} cm dal piano, {time.time() - t0:.0f} s', flush=True)
    uscita = a.uscita or os.path.join(a.cartella, 'nuvola_precisa.ply')
    os.makedirs(os.path.dirname(os.path.abspath(uscita)), exist_ok=True)
    # normali verso il lato da cui il lidar ha visto il punto (per Poisson in superficie_densa.py)
    normale[np.einsum('ij,ij->i', normale, d) < 0] *= -1
    scrivi_ply(uscita, q[resta], colori_quota(q[resta, 2]), z['conteggi'][tieni][resta], normale[resta])
    print(f'[precisa] {resta.sum()} punti', flush=True)
    print(f'[precisa] {uscita}', flush=True)


if __name__ == '__main__':
    main()
