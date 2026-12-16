#!/usr/bin/env python3
"""PAGELLA DELLA NAVIGAZIONE (12 dicembre 2026, obiettivo dell'utente: "una navigazione
professionale": meno tempo e meno strada, niente ritorni sui propri passi, nuvola di qualita').
Una riga per run, tutto dalla posizione e dall'assetto veri del simulatore (registro di PX4) e dal
registro dell'esploratore:
  espl s   secondi dal via alla fine dell'esplorazione (EPIC), volo s: dal decollo all'atterraggio
  strada   metri in pianta in tutto, rientro: quelli dopo la fine dell'esplorazione
  inv      inversioni di rotta (oltre 120 gradi entro 3 s, scripts/inversioni.py), buttata: la strada
           fatta nella direzione poi abbandonata
  giri     imbardata totale / 360 gradi; fermo: % del volo sotto 0.15 m/s
  v moto   velocita' media quando si muove
  foto     % dei vertici colorati dalle foto (ricostruisci_mappa.py); urti: salti di velocita' vera
           oltre 3 m/s in 0.1 s; casa: distanza dell'atterraggio dalla partenza

Uso: pagella.py <cartella run> [...]
"""
import os
import re
import sys

import numpy as np
from pyulog import ULog

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from inversioni import analizza  # noqa: E402


def testo(p):
    try:
        return open(p, errors='ignore').read()
    except OSError:
        return ''


def riga(run):
    nome = os.path.basename(run.rstrip('/'))
    log = testo(os.path.join(run, 'rel_expl_1.log'))
    fin = re.findall(r'has finished exploration \(([0-9.]+) s dal via\)', log)
    foto = re.findall(r'colore dalle foto per \d+/\d+ vertici \((\d+)%\)', testo(os.path.join(run, 'rel_run_1.log')))
    d = {x.name: x.data for x in ULog(os.path.join(run, 'rel_ulog_1_0.ulg'),
                                      ['vehicle_local_position_groundtruth', 'vehicle_attitude_groundtruth']).data_list}
    gt, ag = d['vehicle_local_position_groundtruth'], d['vehicle_attitude_groundtruth']
    t = gt['timestamp'] / 1e6
    dt = 0.1
    tt = np.arange(t[0], t[-1], dt)
    x, y, z = (np.interp(tt, t, gt[k]) for k in ('x', 'y', 'z'))
    q = [np.interp(tt, ag['timestamp'] / 1e6, ag['q[%d]' % i]) for i in range(4)]
    yaw = np.unwrap(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
    volo = -z > 0.6
    if not volo.any():
        return f'{nome[:28]:28s} (nessun volo)'
    i0, i1 = np.argmax(volo), len(volo) - np.argmax(volo[::-1])
    sl = slice(i0, i1)
    v = np.hypot(np.gradient(x, dt), np.gradient(y, dt))[sl]
    passi = np.hypot(np.diff(x[sl]), np.diff(y[sl]))
    strada = passi.sum()
    giri = np.abs(np.diff(yaw[sl])).sum() / (2 * np.pi)
    vv = np.stack([np.interp(tt, t, gt[k]) for k in ('vx', 'vy', 'vz')], 1)
    urti = int((np.linalg.norm(np.diff(vv[sl], axis=0), axis=1) > 3.0).sum())
    casa = np.hypot(x[i1 - 1] - x[i0], y[i1 - 1] - y[i0])
    # rientro: strada dopo la fine dell'esplorazione (secondi dal via ~ secondi dal decollo)
    rientro = np.nan
    if fin:
        k = int(float(fin[-1]) / dt)
        rientro = passi[min(k, len(passi)):].sum()
    inv = analizza(run, 0.5, 120.0, 3.0)
    n_inv, buttata = (len(inv[2]), inv[3]) if inv else (0, 0.0)
    return (f'{nome[:28]:28s} {float(fin[-1]) if fin else float("nan"):6.1f} {(i1 - i0) * dt:6.0f} '
            f'{strada:6.0f}m {rientro:5.0f}m {n_inv:4d} {buttata:5.0f}m {giri:5.1f} '
            f'{100 * (v < 0.15).mean():4.0f}% {v[v >= 0.15].mean():5.2f} '
            f'{(foto[-1] + "%") if foto else "-":>5s} {urti:4d} {casa:5.2f}')


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    print(f'{"run":28s} {"espl s":>6s} {"volo s":>6s} {"strada":>7s} {"rientro":>6s} {"inv":>4s} '
          f'{"buttata":>6s} {"giri":>5s} {"fermo":>5s} {"v moto":>5s} {"foto":>5s} {"urti":>4s} {"casa":>5s}')
    for run in sys.argv[1:]:
        print(riga(run), flush=True)


if __name__ == '__main__':
    main()
