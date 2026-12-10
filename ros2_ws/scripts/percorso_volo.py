#!/usr/bin/env python3
"""PERCORSO VERO DI UNA MISSIONE: dove va il tempo (3 dicembre 2026, prove verso la missione da un
minuto in cubicle_office).

Dalla posizione vera del simulatore (vehicle_local_position_groundtruth nel registro di PX4):
durata del volo, strada fatta, velocita' media, quota di volo passata ferma (< 0.1 m/s), lenta
(< 0.4 m/s) e veloce (oltre meta' di VEL_MAX), quante volte si rientra nelle stesse celle da 1 m
(strada ripercorsa), velocita' massima vera; dalle righe [meta] del pianificatore, mete e tempo per
tipo (foto o frontiera). Con --png anche il disegno del percorso colorato col tempo sulla pianta
del mondo (vuole addestramento/compila.sh fatto).

Uso: percorso_volo.py <cartella run> [...] [--png DIR]
"""
import glob
import os
import re
import sys

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
PROGETTO = os.path.dirname(os.path.dirname(QUI))


def leggi(cartella):
    from pyulog import ULog
    ulg = sorted(glob.glob(os.path.join(cartella, 'rel_ulog_*.ulg')))
    if not ulg:
        return None
    u = ULog(ulg[0], ['vehicle_local_position_groundtruth'])
    if not u.data_list:
        return None
    g = u.data_list[0].data
    t = (g['timestamp'] - g['timestamp'][0]) / 1e6
    x, y, z = g['y'], g['x'], -g['z']           # NED -> ENU
    v = np.hypot(g['vx'], g['vy'])
    volo = z > z[0] + 0.3
    if not volo.any():
        return None
    i0, i1 = np.argmax(volo), len(volo) - np.argmax(volo[::-1]) - 1
    return t[i0:i1] - t[i0], x[i0:i1], y[i0:i1], z[i0:i1], v[i0:i1]


def mete(cartella):
    """Righe [meta] del registro del pianificatore (dal 3 dic 2026): per tipo, quante mete,
    guadagno mediano e tempo passato a inseguirle (fino al cambio di meta successivo)."""
    reg = os.path.join(cartella, 'rel_expl_1.log')
    if not os.path.exists(reg):
        return ''
    dati = []
    for riga in open(reg, errors='ignore'):
        m = re.search(r'\[(\d+\.\d+)\].*\[meta\] .*?, (foto|frontiera), guadagno ([\d.]+)', riga)
        if m:
            dati.append((float(m.group(1)), m.group(2), float(m.group(3))))
    if not dati:
        return ''
    t = np.array([d[0] for d in dati])
    durata = np.diff(np.append(t, t[-1]))
    parti = []
    for tipo in ('foto', 'frontiera'):
        g = [d[2] for d in dati if d[1] == tipo]
        tempo = sum(x for x, d in zip(durata, dati) if d[1] == tipo)
        parti.append(f'{tipo} {len(g)} mete, guadagno {np.median(g) if g else 0:.0f}, {tempo:.0f} s')
    return '   mete: ' + '; '.join(parti)


def vel_max_run(cartella):
    try:
        testo = open(os.path.join(cartella, 'run.txt')).read()
        m = re.search(r'VEL_MAX=([0-9.]+)', testo)
        return float(m.group(1)) if m else 1.0
    except OSError:
        return 1.0


def main():
    args = sys.argv[1:]
    png = None
    if '--png' in args:
        k = args.index('--png')
        png = args[k + 1]
        del args[k:k + 2]
    print(f'{"run":16s} {"volo s":>7s} {"strada":>7s} {"v media":>7s} {"v 99.5%":>7s} | {"ferma":>5s} '
          f'{"lenta":>5s} {"veloce":>6s} | {"celle":>5s} {"ripassate":>9s}')
    for cartella in args:
        d = leggi(cartella)
        nome = os.path.basename(cartella.rstrip('/'))[:15]
        if d is None:
            print(f'{nome:16s} niente volo nel registro')
            continue
        t, x, y, z, v = d
        strada = np.hypot(np.diff(x), np.diff(y)).sum()
        vm = vel_max_run(cartella)
        c = np.floor(np.stack([x, y], 1)).astype(int)
        cambi = np.flatnonzero(np.any(np.diff(c, axis=0) != 0, axis=1)) + 1
        ingressi = {}
        for k in cambi:
            ingressi[tuple(c[k])] = ingressi.get(tuple(c[k]), 0) + 1
        n = np.array(list(ingressi.values())) if ingressi else np.zeros(1)
        print(f'{nome:16s} {t[-1]:7.0f} {strada:6.0f}m {strada / t[-1]:7.2f} {np.percentile(v, 99.5):7.2f} | '
              f'{100 * (v < 0.1).mean():4.0f}% {100 * (v < 0.4).mean():4.0f}% {100 * (v > 0.5 * vm).mean():5.0f}% | '
              f'{len(n):5d} {100 * (n >= 2).mean():8.0f}%')
        riga_mete = mete(cartella)
        if riga_mete:
            print(riga_mete)
        if png:
            sys.path.insert(0, os.path.join(PROGETTO, 'addestramento'))
            sys.path.insert(0, os.path.join(PROGETTO, 'addestramento', 'build'))
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            import mondi
            testo = open(os.path.join(cartella, 'rel_mondo.json')).read() if os.path.exists(
                os.path.join(cartella, 'rel_mondo.json')) else ''
            nome_mondo = next((m for m in ('cubicle_office', 'office_small', 'empty_room', 'parco', 'open_field')
                               if m in testo or m in cartella), None)
            plt.figure(figsize=(10, 10))
            if nome_mondo:
                m = mondi.da_gazebo(nome_mondo)
                est = [m.origine[0], m.origine[0] + m.distanza_2d.shape[0] * m.ris,
                       m.origine[1], m.origine[1] + m.distanza_2d.shape[1] * m.ris]
                plt.imshow((m.distanza_2d > 0.3).T, origin='lower', extent=est, cmap='Greys_r', alpha=0.6)
            sc = plt.scatter(x, y, c=t, s=1, cmap='turbo')
            plt.colorbar(sc, shrink=0.7, label='tempo di volo (s)')
            plt.title(f'{nome}: {strada:.0f} m in {t[-1]:.0f} s (media {strada / t[-1]:.2f} m/s)')
            os.makedirs(png, exist_ok=True)
            plt.savefig(os.path.join(png, f'percorso_{nome}.png'), dpi=100, bbox_inches='tight')
            plt.close()


if __name__ == '__main__':
    main()
