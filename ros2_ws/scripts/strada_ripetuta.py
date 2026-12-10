#!/usr/bin/env python3
"""STRADA RIPETUTA (10 dicembre 2026): quanta strada il drone rifa' sui posti gia' visitati.

Dalla posizione VERA del simulatore (ulg di PX4, vehicle_local_position_groundtruth) in volo: la pianta
a celle di `cella` m; si rientra in una cella gia' visitata se la si era lasciata da piu' di `pausa` s
(passare avanti e indietro nello stesso istante non conta). Per run:
  strada        metri percorsi in volo (sopra `quota` m dalla partenza)
  celle         celle visitate almeno una volta
  passaggi      passaggi medi per cella (1 = ogni cella una volta sola)
  ripetuta      % della strada fatta in celle gia' visitate (rientri)
  ultima_nuova  s di volo dopo l'ultima cella mai vista (coda di soli rientri)

Uso: strada_ripetuta.py <cartella_run o .ulg> [...] [--cella 1.0] [--pausa 10] [--png uscita.png]
"""
import argparse
import glob
import os
import sys

import numpy as np


def traiettoria(percorso):
    from pyulog import ULog
    ulg = percorso if percorso.endswith('.ulg') else glob.glob(os.path.join(percorso, 'rel_ulog_*.ulg'))[0]
    u = ULog(ulg, ['vehicle_local_position_groundtruth'])
    d = u.data_list[0].data
    t = d['timestamp'] * 1e-6
    # PX4 locale NED: x nord, y est, z giu'
    return t, d['x'], d['y'], -d['z']


def misura(percorso, cella, pausa, quota):
    t, x, y, z = traiettoria(percorso)
    in_volo = z > z[0] + quota
    if not in_volo.any():
        return None
    i0, i1 = np.argmax(in_volo), len(in_volo) - np.argmax(in_volo[::-1]) - 1
    t, x, y = t[i0:i1 + 1], x[i0:i1 + 1], y[i0:i1 + 1]
    passo = np.hypot(np.diff(x), np.diff(y))
    ultimo = {}          # cella -> ultimo istante in cui c'era il drone
    passaggi = {}
    ripetuta = 0.0
    t_ultima_nuova = t[0]
    for k in range(1, len(t)):
        c = (int(np.floor(x[k] / cella)), int(np.floor(y[k] / cella)))
        if c not in ultimo:
            passaggi[c] = 1
            t_ultima_nuova = t[k]
        elif t[k] - ultimo[c] > pausa:
            passaggi[c] += 1
        if passaggi[c] > 1:
            ripetuta += passo[k - 1]
        ultimo[c] = t[k]
    strada = float(passo.sum())
    return {'strada': strada, 'celle': len(passaggi), 'passaggi': float(np.mean(list(passaggi.values()))),
            'ripetuta': 100.0 * ripetuta / max(strada, 1e-9), 'ultima_nuova': float(t[-1] - t_ultima_nuova),
            'xy': (x, y), 'passaggi_cella': passaggi}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='+')
    ap.add_argument('--cella', type=float, default=1.0)
    ap.add_argument('--pausa', type=float, default=10.0)
    ap.add_argument('--quota', type=float, default=0.5)
    ap.add_argument('--png')
    a = ap.parse_args()
    print(f'{"run":40s} {"strada":>7s} {"celle":>6s} {"passaggi":>8s} {"ripetuta":>8s} {"ultima_nuova":>12s}')
    risultati = []
    for r in a.run:
        m = misura(r, a.cella, a.pausa, a.quota)
        if m is None:
            print(f'{os.path.basename(r.rstrip("/")):40s} (nessun volo)')
            continue
        risultati.append((r, m))
        print(f'{os.path.basename(r.rstrip("/")):40s} {m["strada"]:6.0f}m {m["celle"]:6d} {m["passaggi"]:8.2f} '
              f'{m["ripetuta"]:7.1f}% {m["ultima_nuova"]:11.0f}s')
    if a.png and risultati:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, assi = plt.subplots(1, len(risultati), figsize=(6 * len(risultati), 6), squeeze=False)
        for ax, (r, m) in zip(assi[0], risultati):
            celle = m['passaggi_cella']
            for (cx, cy), n in celle.items():
                ax.add_patch(plt.Rectangle((cy * a.cella, cx * a.cella), a.cella, a.cella,
                                           color=plt.cm.YlOrRd(min(n, 6) / 6.0), lw=0))
            x, y = m['xy']
            ax.plot(y, x, 'k-', lw=0.4, alpha=0.6)
            ax.set_aspect('equal')
            ax.set_title(f'{os.path.basename(r.rstrip("/"))[:15]}: {m["strada"]:.0f} m, ripetuta {m["ripetuta"]:.0f}%')
            ax.autoscale()
        plt.tight_layout()
        plt.savefig(a.png, dpi=100)
        print('scritto', a.png)


if __name__ == '__main__':
    sys.exit(main())
