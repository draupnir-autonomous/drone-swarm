#!/usr/bin/env python3
"""POSA DELLE FOTO CONTRO LA VERITA' (11 dicembre 2026). Per una run in simulazione con i dati grezzi
(POSTPRODUZIONE=1): imbardata della posa del drone salvata con ogni foto (grezzi/fotogrammi/pose.json,
q_corpo al 'tempo' dello scatto) contro quella vera di Gazebo nel .ulg (vehicle_attitude_groundtruth;
stessa base dei tempi: il tempo simulato). Scrive l'errore medio, il 95esimo percentile, l'errore
sulle foto scattate girando a piu' di 60 gradi/s e lo spostamento di tempo che lo rende minimo
(negativo = posa vecchia rispetto alla foto), per le pose salvate e per quelle portate allo scatto da
ricostruisci_mappa.pose_allo_scatto (le run registrate prima dell'11 dicembre: posa di 100 ms prima).

Uso: ritardo_foto.py <cartella_run> [...]
"""
import copy
import json
import os
import sys

import numpy as np
from pyulog import ULog

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ricostruisci_mappa import pose_allo_scatto, ricalcola_pose  # noqa: E402


def imbardata(w, x, y, z):
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for run in sys.argv[1:]:
        run = run.rstrip('/')
        dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
        info, tele = dati['fotogrammi'], dati.get('telecamera')
        if tele:   # la posa della telecamera e' quella del drone con le misure della telecamera?
            rif = ricalcola_pose(copy.deepcopy(info), tele)
            scarto = max(np.abs(np.array(a['t']) - np.array(b['t'])).max() for a, b in zip(info, rif))
            if scarto > 1e-3:
                print(f'  ATTENZIONE: posa della telecamera diversa da quella ricalcolata ({scarto:.3f} m)')
        corrette, ritardo = pose_allo_scatto(info, tele)
        tf = np.array([f['tempo'] for f in info])
        ag = ULog(os.path.join(run, 'rel_ulog_1_0.ulg'), ['vehicle_attitude_groundtruth']).data_list[0].data
        tg = ag['timestamp'] / 1e6
        # verita' in NED (PX4) -> ENU come le pose del registratore
        yg = np.unwrap(np.pi / 2 - np.unwrap(imbardata(*[ag['q[%d]' % i] for i in range(4)])))
        w = np.interp(tf, tg, np.gradient(yg, tg))
        veloce = np.abs(w) > np.radians(60)
        for nome, ff in (('salvate', info),) + ((('allo scatto', corrette),) if ritardo else ()):
            yf = np.unwrap(imbardata(*np.array([f['q_corpo'] for f in ff]).T))

            def errore(s):
                d = yf - np.interp(tf + s, tg, yg)
                return (d - np.median(d) + np.pi) % (2 * np.pi) - np.pi   # meno la rotazione fra le terne
            passi = np.arange(-0.3, 0.3, 0.002)
            migliore = passi[np.argmin([np.sqrt(np.mean(errore(s) ** 2)) for s in passi])]
            e = np.degrees(np.abs(errore(0.0)))
            print(f'{os.path.basename(run)[:15]} {nome:11s}: errore d\'imbardata medio {e.mean():.2f} gradi, '
                  f'p95 {np.percentile(e, 95):.2f}, a >60 gradi/s {e[veloce].mean():.2f} ({veloce.sum()} foto); '
                  f'spostamento migliore {migliore * 1000:+.0f} ms', flush=True)


if __name__ == '__main__':
    main()
