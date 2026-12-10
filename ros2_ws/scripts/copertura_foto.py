#!/usr/bin/env python3
"""COPERTURA FOTOGRAFICA RAGGIUNGIBILE: quanta parte della mappa 3D si POTEVA fotografare, e quanta
e' stata fotografata.

Il foto% di ricostruisci_mappa.py conta tutti i vertici della mappa 3D, anche superfici che dal
volo non si possono fotografare: il lidar inclinato vede da sopra le pareti (che non arrivano al
soffitto) dentro le stanze chiuse, dove il drone non entra. Qui ogni vertice grigio (mai
fotografato) si prova dalle posizioni di volo RAGGIUNGIBILI (celle a 0.6 m dagli ostacoli
collegate alla partenza, quote 1.1 / 1.45 / 1.8 m): e' fotografabile se da almeno una si vede
(vista libera nel mondo vero) entro la portata della webcam e dentro il suo campo verticale
(l'imbardata si sceglie, il beccheggio no). Uscita: foto% della mappa e foto% sulle superfici
fotografabili.

--dettagli DIR: per le superfici fotografabili MANCATE, la massima distanza dagli ostacoli fra le
posizioni da cui si vedono (lo strato telecamera mette i punti di vista ad almeno
foto/distanza_ostacoli m, di serie 1.0) e un'immagine dall'alto in DIR/mancate_<run>.png.

Uso: copertura_foto.py <cartella run> [...] [--dettagli DIR]   (vuole addestramento/compila.sh fatto)
"""
import math
import os
import sys

import numpy as np
import open3d as o3d

QUI = os.path.dirname(os.path.abspath(__file__))
PROGETTO = os.path.dirname(os.path.dirname(QUI))
sys.path.insert(0, os.path.join(PROGETTO, 'addestramento'))
sys.path.insert(0, os.path.join(PROGETTO, 'addestramento', 'build'))
import mondi  # noqa: E402
from nucleo_esplorazione import Esplorazione  # noqa: E402

PORTATA = 8.0                       # m, come la colorazione (ricostruisci_mappa --max_dist)
BECCHEGGIO = math.radians(8.6)      # webcam inclinata in giu'
VFOV_MEZZO = math.radians(36.85)    # 640x480 con 90 gradi orizzontali
QUOTE = (1.1, 1.45, 1.8)


def posizioni_raggiungibili(m, passo=1.0):
    D = Esplorazione.dijkstra(m.libero_2d(0.6), m.origine[:2], m.ris, m.partenza.tolist())
    k = max(1, int(round(passo / m.ris)))
    ix, iy = np.nonzero(np.isfinite(D[::k, ::k]))
    xy = m.origine[:2] + (np.stack([ix * k, iy * k], 1) + 0.5) * m.ris
    return np.array([[x, y, z] for x, y in xy for z in QUOTE])


def fotografabili(nucleo, punti, posizioni, distanze=None):
    """Per ogni punto: True se una posizione lo vede entro portata e campo verticale. Con
    `distanze` (distanza dagli ostacoli di ogni posizione) ritorna invece, per ogni punto, la
    massima fra quelle delle posizioni che lo vedono (-1: nessuna)."""
    esito = np.zeros(len(punti), bool) if distanze is None else -np.ones(len(punti))
    for i, p in enumerate(punti):
        d = p - posizioni
        dist = np.linalg.norm(d, axis=1)
        elev = np.arcsin(np.clip(d[:, 2] / np.maximum(dist, 1e-6), -1, 1))
        ok = (dist > 0.3) & (dist < PORTATA) & (elev > -BECCHEGGIO - VFOV_MEZZO) & \
             (elev < -BECCHEGGIO + VFOV_MEZZO)
        idx = np.flatnonzero(ok)
        idx = idx[np.argsort(dist[idx] if distanze is None else -distanze[idx])][:40]
        for j in idx:
            if nucleo.vista_libera(posizioni[j].tolist(), p.tolist(), 0.15):
                esito[i] = True if distanze is None else distanze[j]
                break
    return esito


def dettagli(m, nucleo, nome, v, mancati, pos, cartella_png):
    """Distanza dagli ostacoli della migliore posizione per le superfici mancate, e immagine."""
    celle = np.array([m.cella(p) for p in pos])
    dist_pos = m.distanza_2d[celle[:, 0], celle[:, 1]]
    migliore = fotografabili(nucleo, v[mancati], pos, dist_pos)
    vista = migliore >= 0
    fasce = [(0, 0.8), (0.8, 1.0), (1.0, 99)]
    testo = ', '.join(f'{a:.1f}-{b:.1f} m {100 * ((migliore >= a) & (migliore < b)).sum() / max(1, vista.sum()):.0f}%'
                      .replace('-99.0 m', ' m e oltre') for a, b in fasce)
    z = v[mancati][vista, 2]
    print(f'  mancate fotografabili {vista.sum()}: posizione migliore a {testo} dagli ostacoli; quota '
          f'<0.15 m {100 * (z < 0.15).mean():.0f}%, 0.15-1.6 m {100 * ((z >= 0.15) & (z < 1.6)).mean():.0f}%, '
          f'>1.6 m {100 * (z >= 1.6).mean():.0f}%')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    est = [m.origine[0], m.origine[0] + m.distanza_2d.shape[0] * m.ris,
           m.origine[1], m.origine[1] + m.distanza_2d.shape[1] * m.ris]
    plt.figure(figsize=(9, 9))
    plt.imshow(np.minimum(m.distanza_2d, 2.0).T, origin='lower', extent=est, cmap='Greys_r')
    p = v[mancati][vista]
    sc = plt.scatter(p[:, 0], p[:, 1], c=migliore[vista], s=2, cmap='autumn', vmin=0.6, vmax=1.2)
    plt.colorbar(sc, shrink=0.7, label='distanza dagli ostacoli della posizione migliore (m)')
    plt.plot(*m.partenza[:2], 'c^', ms=10)
    plt.title(f'{nome}: superfici fotografabili mancate')
    os.makedirs(cartella_png, exist_ok=True)
    plt.savefig(os.path.join(cartella_png, f'mancate_{nome}.png'), dpi=110, bbox_inches='tight')
    plt.close()


def main():
    args = sys.argv[1:]
    cartella_png = None
    if '--dettagli' in args:
        k = args.index('--dettagli')
        cartella_png = args[k + 1]
        del args[k:k + 2]
    for cartella in args:
        mesh_f = os.path.join(cartella, 'rel_mappa3d_1_1', 'mappa_realistica.ply')
        if not os.path.exists(mesh_f):
            mesh_f = os.path.join(cartella, 'mappa_realistica.ply')
        mondo = open(os.path.join(cartella, 'rel_mondo.json')).read() if os.path.exists(
            os.path.join(cartella, 'rel_mondo.json')) else ''
        nome = next((n for n in ('cubicle_office', 'office_small', 'empty_room', 'parco', 'open_field')
                     if n in os.path.basename(cartella.rstrip('/')) or n in mondo), None)
        if nome is None:
            print(f'{cartella}: mondo non riconosciuto')
            continue
        m = mondi.da_gazebo(nome)
        nucleo = Esplorazione(m.occupato, m.origine, m.ris)
        mesh = o3d.io.read_triangle_mesh(mesh_f)
        v = np.asarray(mesh.vertices)
        c = np.asarray(mesh.vertex_colors)
        grigi = np.all(np.abs(c - 0.6) < 1e-3, axis=1)
        pos = posizioni_raggiungibili(m)
        rng = np.random.default_rng(0)
        idx = np.flatnonzero(grigi)
        camp = idx if len(idx) <= 4000 else rng.choice(idx, 4000, replace=False)
        f = fotografabili(nucleo, v[camp], pos)
        nome_run = os.path.basename(cartella.rstrip('/'))
        quota_fot = f.mean() if len(camp) else 0.0
        mancanti = quota_fot * grigi.sum()
        colorati = (~grigi).sum()
        print(f'{os.path.basename(cartella.rstrip("/"))}: foto% della mappa {100 * colorati / len(v):.1f}%, '
              f'grigi {grigi.sum()} di cui fotografabili {100 * quota_fot:.0f}% -> foto% sulle superfici '
              f'fotografabili {100 * colorati / (colorati + mancanti):.1f}%')
        if cartella_png is not None:
            dettagli(m, nucleo, nome_run[:15], v, camp[f], pos, cartella_png)


if __name__ == '__main__':
    main()
