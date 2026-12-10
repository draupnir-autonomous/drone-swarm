#!/usr/bin/env python3
"""Mondi per l'ambiente di addestramento: griglie di voxel occupati (di serie 0.2 m) e mappa 2D
della fascia di volo con la distanza dagli ostacoli.

Due sorgenti:
  - i mondi Gazebo del progetto (o qualsiasi .sdf), dalla geometria di collisione di
    ros2_ws/scripts/geometria_mondo.py, con zona e partenza tarate di prepara_mondo.py (TARATI);
  - uffici generati a caso (genera_ufficio), per addestrare su mondi sempre diversi.

Uso da riga di comando (controllo): mondi.py <nome|mondo.sdf> [--ris 0.2] [--png pianta.png]
"""
import argparse
import os
import sys
from dataclasses import dataclass, field

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(QUI), 'ros2_ws', 'scripts')
sys.path.insert(0, SCRIPT)
sys.path.insert(0, os.path.join(QUI, 'build'))
from nucleo_esplorazione import Esplorazione  # noqa: E402  (compila.sh)


@dataclass
class Mondo:
    occupato: np.ndarray          # (nx, ny, nz) uint8, 1 = occupato
    origine: np.ndarray           # angolo minimo (x, y, z) della griglia
    ris: float                    # lato del voxel
    partenza: np.ndarray          # (x, y) di decollo
    quota_min: float = 0.9        # fascia di volo del drone (volo.quota_min/max di EPIC)
    quota_max: float = 2.0
    nome: str = ''
    distanza_2d: np.ndarray = field(default=None, repr=False)   # (nx, ny) m dall'ostacolo piu' vicino

    def __post_init__(self):
        if self.distanza_2d is None:
            self.distanza_2d = distanza_fascia(self)

    def libero_2d(self, margine):
        """Celle 2D percorribili: almeno `margine` m dagli ostacoli della fascia di volo."""
        return (self.distanza_2d >= margine).astype(np.uint8)

    def cella(self, p):
        return np.floor((np.asarray(p[:2]) - self.origine[:2]) / self.ris).astype(int)

    def centro(self, ix, iy, iz=None):
        c = self.origine + (np.array([ix, iy, 0 if iz is None else iz]) + 0.5) * self.ris
        return c if iz is not None else c[:2]


def distanza_fascia(m, sopra=0.1, sotto=0.3):
    """Distanza 2D (m) dal piu' vicino voxel occupato (centro) fra quota_min - sotto e quota_max +
    sopra: il drone vola nella fascia, e le pareti dell'ufficio arrivano oltre (cubicle: 2.0-2.3 m).
    Sopra poco margine: il soffitto di cubicle_office e office_small e' a 2.27 m."""
    z = m.origine[2] + (np.arange(m.occupato.shape[2]) + 0.5) * m.ris
    fascia = (z >= m.quota_min - sotto) & (z <= m.quota_max + sopra)
    bloccato = m.occupato[:, :, fascia].any(axis=2).astype(np.uint8)
    return Esplorazione.distanza_2d(bloccato) * m.ris


def voxelizza_triangoli(T, origine, forma, ris):
    """Voxel toccati da triangoli T (n, 3, 3): punti baricentrici a passo <= ris/2."""
    occ = np.zeros(forma, np.uint8)
    lati = np.maximum(np.linalg.norm(T[:, 1] - T[:, 0], axis=1), np.linalg.norm(T[:, 2] - T[:, 0], axis=1))
    for k in np.unique(np.ceil(lati / (ris / 2)).astype(int).clip(1, 400)):
        sel = T[np.ceil(lati / (ris / 2)).astype(int).clip(1, 400) == k]
        a, b = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing='ij')
        m = (a + b) <= k
        u, v = a[m] / k, b[m] / k                                   # baricentriche
        P = (sel[:, None, 0] + u[None, :, None] * (sel[:, None, 1] - sel[:, None, 0])
             + v[None, :, None] * (sel[:, None, 2] - sel[:, None, 0])).reshape(-1, 3)
        I = np.floor((P - origine) / ris).astype(int)
        ok = np.all((I >= 0) & (I < np.array(forma)), axis=1)
        occ[I[ok, 0], I[ok, 1], I[ok, 2]] = 1
    return occ


def da_gazebo(nome_o_sdf, ris=0.2):
    """Mondo da un .sdf (o dal nome di un mondo del progetto), con zona e partenza tarate se ci
    sono (prepara_mondo.TARATI), altrimenti dall'ingombro degli ostacoli e dal centro."""
    import geometria_mondo as gm
    import prepara_mondo as pm
    sdf = pm.trova_mondo(nome_o_sdf)
    nome = os.path.splitext(os.path.basename(sdf))[0]
    geo = gm.carica(sdf)
    V, F = geo.tutti()
    T = V[F]
    if nome in pm.TARATI:
        partenze, (xmin, ymin, xmax, ymax, zmax) = pm.TARATI[nome]
        partenza = np.array([float(v) for v in partenze[0].split(',')[:2]])
    else:
        xmin, ymin = V[:, 0].min() - 0.5, V[:, 1].min() - 0.5
        xmax, ymax = V[:, 0].max() + 0.5, V[:, 1].max() + 0.5
        zmax, partenza = 2.5, np.array([(xmin + xmax) / 2, (ymin + ymax) / 2])
    origine = np.array([xmin, ymin, -ris])
    forma = (int(np.ceil((xmax - xmin) / ris)), int(np.ceil((ymax - ymin) / ris)),
             int(np.ceil((zmax + 0.5 + ris) / ris)))
    occ = voxelizza_triangoli(T, origine, forma, ris)
    occ[:, :, 0] = 1                                                # pavimento (z in [-ris, 0))
    return Mondo(occ, origine, ris, partenza, nome=nome)


def genera_ufficio(rng, lato=(16.0, 30.0), ris=0.2, altezza=2.5):
    """Ufficio a caso: perimetro, corridoi, stanze con porte, cubicoli (pareti a 1.5-2.3 m),
    scrivanie basse. Parte da un punto libero lontano dagli ostacoli."""
    lx, ly = rng.uniform(*lato), rng.uniform(*lato)
    nx, ny, nz = int(lx / ris), int(ly / ris), int((altezza + 0.5 + ris) / ris)
    occ = np.zeros((nx, ny, nz), np.uint8)
    occ[:, :, 0] = 1
    hz = lambda h: int(round((h + ris) / ris))                     # noqa: E731
    sp = max(1, int(0.2 / ris))                                     # spessore pareti

    def parete(x0, y0, x1, y1, h):
        i0, j0 = int(x0 / ris), int(y0 / ris)
        i1, j1 = max(int(x1 / ris), i0 + sp), max(int(y1 / ris), j0 + sp)
        occ[max(i0, 0):min(i1, nx), max(j0, 0):min(j1, ny), 1:hz(h)] = 1

    parete(0, 0, lx, 0.2, altezza); parete(0, ly - 0.2, lx, ly, altezza)
    parete(0, 0, 0.2, ly, altezza); parete(lx - 0.2, 0, lx, ly, altezza)
    # griglia di stanze/cubicoli con passaggi
    passo_x, passo_y = rng.uniform(3.5, 6.0), rng.uniform(3.5, 6.0)
    for x in np.arange(passo_x, lx - 1.0, passo_x):
        h = rng.choice([altezza, rng.uniform(1.5, 2.3)])
        y = 0.0
        while y < ly:
            seg = rng.uniform(2.0, 6.0)
            if rng.random() < 0.75:
                parete(x, y, x + 0.2, min(y + seg, ly), h)
            y += seg + rng.uniform(1.2, 2.0)                        # porta / varco
    for y in np.arange(passo_y, ly - 1.0, passo_y):
        h = rng.choice([altezza, rng.uniform(1.5, 2.3)])
        x = 0.0
        while x < lx:
            seg = rng.uniform(2.0, 6.0)
            if rng.random() < 0.6:
                parete(x, y, min(x + seg, lx), y + 0.2, h)
            x += seg + rng.uniform(1.2, 2.0)
    # scrivanie e mobili bassi
    for _ in range(int(lx * ly / 12)):
        x, y = rng.uniform(0.5, lx - 1.5), rng.uniform(0.5, ly - 1.5)
        parete(x, y, x + rng.uniform(0.6, 1.6), y + rng.uniform(0.5, 0.9), rng.uniform(0.4, 0.8))
    m = Mondo(occ, np.array([0.0, 0.0, -ris]), ris, np.zeros(2), nome='ufficio_casuale')
    # partenza: la cella piu' lontana dagli ostacoli (con un po' di caso fra le migliori)
    d = m.distanza_2d
    cand = np.argwhere(d >= min(1.5, d.max() * 0.8))
    ix, iy = cand[rng.integers(len(cand))]
    m.partenza = m.centro(ix, iy)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mondo')
    ap.add_argument('--ris', type=float, default=0.2)
    ap.add_argument('--png', default='')
    a = ap.parse_args()
    if a.mondo == 'casuale':
        m = genera_ufficio(np.random.default_rng(0), ris=a.ris)
    else:
        m = da_gazebo(a.mondo, a.ris)
    print(f'{m.nome}: griglia {m.occupato.shape}, occupati {int(m.occupato.sum())}, '
          f'partenza {m.partenza}, distanza dagli ostacoli alla partenza '
          f'{m.distanza_2d[tuple(m.cella(m.partenza))]:.2f} m, celle 2D percorribili (0.6 m) '
          f'{int(m.libero_2d(0.6).sum())}')
    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        plt.imshow(m.distanza_2d.T, origin='lower', cmap='viridis')
        plt.colorbar(label='m dall\'ostacolo')
        plt.plot(*m.cella(m.partenza), 'r*')
        plt.savefig(a.png, dpi=120)


if __name__ == '__main__':
    main()
