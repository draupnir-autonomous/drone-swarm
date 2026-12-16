#!/usr/bin/env python3
"""INVERSIONI DI ROTTA (12 dicembre 2026, osservazione dell'utente: "certe volte prende una strada ma
poi torna sui suoi passi e va da un'altra parte"). Dalla posizione vera del simulatore (registro di
PX4) conta le inversioni: il drone va in una direzione ad almeno --v_min m/s e poco dopo (entro
--finestra s) va nella direzione opposta (oltre --angolo gradi). Per ciascuna misura quanta strada
aveva fatto nella direzione abbandonata (tratto prima dell'inversione dal suo ultimo cambio di
direzione) e la somma: e' la strada buttata. Una navigazione professionale ne ha poche e corte.

Uso: inversioni.py <cartella run> [...] [--v_min 0.5] [--angolo 120] [--finestra 3]
"""
import argparse
import os

import numpy as np
from pyulog import ULog


def analizza(run, v_min, angolo, finestra):
    d = {x.name: x.data for x in ULog(os.path.join(run, 'rel_ulog_1_0.ulg'),
                                      ['vehicle_local_position_groundtruth']).data_list}
    gt = d['vehicle_local_position_groundtruth']
    t = gt['timestamp'] / 1e6
    dt = 0.1
    tt = np.arange(t[0], t[-1], dt)
    x, y, z = (np.interp(tt, t, gt[k]) for k in ('x', 'y', 'z'))
    volo = np.nonzero(-z > 0.6)[0]
    if len(volo) < 10:
        return None
    sl = slice(volo[0], volo[-1] + 1)
    x, y, tt = x[sl], y[sl], tt[sl]
    vx, vy = np.gradient(x, dt), np.gradient(y, dt)
    v = np.hypot(vx, vy)
    strada = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    cos_lim = np.cos(np.radians(angolo))
    n = int(finestra / dt)
    inversioni, buttata, i = [], 0.0, 0
    while i < len(tt) - n:
        if v[i] >= v_min:
            u = np.array([vx[i], vy[i]]) / v[i]
            avanti = slice(i + 1, i + n)
            dop = np.nonzero((v[avanti] >= v_min) &
                             ((vx[avanti] * u[0] + vy[avanti] * u[1]) / np.maximum(v[avanti], 1e-6) < cos_lim))[0]
            if len(dop):
                j = i + 1 + dop[0]
                # tratto nella direzione abbandonata: indietro finche' la direzione resta entro 45 gradi
                k = i
                while k > 0 and v[k] > 0.2 and (vx[k] * u[0] + vy[k] * u[1]) / v[k] > 0.7:
                    k -= 1
                tratto = strada[i] - strada[k]
                inversioni.append((tt[i] - tt[0], tratto))
                buttata += tratto
                i = j + n
                continue
        i += 1
    return len(tt) * dt, strada[-1], inversioni, buttata


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='+')
    ap.add_argument('--v_min', type=float, default=0.5)
    ap.add_argument('--angolo', type=float, default=120.0)
    ap.add_argument('--finestra', type=float, default=3.0)
    a = ap.parse_args()
    print(f'{"run":36s} {"volo s":>6s} {"strada":>7s} {"inversioni":>10s} {"ogni":>6s} {"tratto med":>10s} '
          f'{"strada buttata":>14s}')
    for run in a.run:
        r = analizza(run.rstrip('/'), a.v_min, a.angolo, a.finestra)
        if r is None:
            print(f'{os.path.basename(run.rstrip("/")):36s} (nessun volo)')
            continue
        durata, strada, inv, buttata = r
        tratti = [s for _, s in inv]
        print(f'{os.path.basename(run.rstrip("/"))[:36]:36s} {durata:6.0f} {strada:6.0f}m {len(inv):10d} '
              f'{durata / max(len(inv), 1):5.0f}s {np.median(tratti) if tratti else 0:9.1f}m '
              f'{buttata:7.0f}m ({100 * buttata / max(strada, 1):.0f}%)')


if __name__ == '__main__':
    main()
