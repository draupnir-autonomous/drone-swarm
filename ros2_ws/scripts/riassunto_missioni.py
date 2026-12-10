#!/usr/bin/env python3
"""Riassunto di una o piu' missioni archiviate (cartelle di risultati_prova/), una riga per run.

Uso:  scripts/riassunto_missioni.py <cartella_run> [...]

Colonne (dal registro di volo vero di PX4, rel_ulog_1_0.ulg, e dai registri della run):
  espl s     secondi dal via a "has finished exploration" (registro del pianificatore EPIC)
  foto       vertici della mappa 3D colorati dalle foto (ricostruisci_mappa.py, rel_run_1.log)
  falliti    "optimize failed" dell'ottimizzatore di traiettoria di EPIC
  volo s     dal decollo all'atterraggio (quota vera > 0.6 m)
  fermo      quota del volo con velocita' orizzontale vera < 0.15 m/s
  giri       rotazione d'imbardata totale in giri (somma dei moduli)
  percorso   metri orizzontali percorsi; v moto = velocita' media quando non e' fermo
  cieco>60   quota del volo (sopra 0.3 m/s) con la velocita' a piu' di 60 gradi dalla prua: col
             Mid-360 a 45 gradi alla quota del drone si vede solo entro ~97 gradi dalla prua
  urti       salti di velocita' oltre 3 m/s in 0.1 s
  atterr m   distanza orizzontale fra il punto di decollo e quello di atterraggio
"""
import re
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog


def testo(percorso):
    try:
        return re.sub(r'\x1b\[[0-9;]*m', '', Path(percorso).read_text(errors='replace'))
    except OSError:
        return ''


def riga(cartella):
    c = Path(cartella)
    log = testo(c / 'rel_expl_1.log')
    fin = re.findall(r'has finished exploration \(([0-9.]+) s dal via\)', log)
    foto = re.findall(r'colore dalle foto per \d+/\d+ vertici \((\d+)%\)', testo(c / 'rel_run_1.log'))
    u = ULog(str(c / 'rel_ulog_1_0.ulg'),
             ['vehicle_local_position_groundtruth', 'vehicle_attitude_groundtruth'])
    d = {x.name: x.data for x in u.data_list}
    gt, ag = d['vehicle_local_position_groundtruth'], d['vehicle_attitude_groundtruth']
    q = [ag['q[%d]' % i] for i in range(4)]
    yaw = np.unwrap(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
    t, ta = gt['timestamp'] / 1e6, ag['timestamp'] / 1e6
    tt = np.arange(t[0], t[-1], 0.1)                      # 10 Hz
    x, y = np.interp(tt, t, gt['x']), np.interp(tt, t, gt['y'])
    z = np.interp(tt, t, -gt['z'])
    ya = np.interp(tt, ta, yaw)
    vx, vy = np.gradient(x, tt), np.gradient(y, tt)
    vv = np.stack([np.interp(tt, t, gt['vx']), np.interp(tt, t, gt['vy']), np.interp(tt, t, gt['vz'])], 1)
    volo = z > 0.6
    if not volo.any():
        return f'{c.name[:15]:15s} (nessun volo)'
    i0, i1 = np.argmax(volo), len(volo) - np.argmax(volo[::-1])
    sl = slice(i0, i1)
    v = np.hypot(vx, vy)[sl]
    fermo = v < 0.15
    giri = np.abs(np.diff(ya[sl])).sum() / (2 * np.pi)
    perc = np.hypot(np.diff(x[sl]), np.diff(y[sl])).sum()
    diff = np.degrees(np.abs((np.arctan2(vy, vx) - ya + np.pi) % (2 * np.pi) - np.pi))[sl]
    moto = v > 0.3
    cieco = 100 * (moto & (diff > 60)).sum() / max(moto.sum(), 1)
    salto = np.linalg.norm(vv[1:] - vv[:-1], axis=1)       # passo 0.1 s
    urti = int((salto > 3.0).sum())
    atterr = np.hypot(x[i1 - 1] - x[i0], y[i1 - 1] - y[i0])
    return (f'{c.name[:15]:15s} {fin[0] if fin else "-":>7s} {(foto[-1] + "%") if foto else "-":>5s} '
            f'{log.count("optimize failed"):7d} {0.1 * len(v):6.0f} {100 * fermo.mean():5.0f}% '
            f'{giri:5.1f} {perc:6.0f} m {v[~fermo].mean():5.2f} {cieco:7.1f}% {urti:4d} {atterr:7.2f}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    print(f'{"run":15s} {"espl s":>7s} {"foto":>5s} {"falliti":>7s} {"volo s":>6s} {"fermo":>6s} '
          f'{"giri":>5s} {"percorso":>8s} {"v moto":>6s} {"cieco>60":>8s} {"urti":>4s} {"atterr m":>8s}')
    for cartella in sys.argv[1:]:
        try:
            print(riga(cartella))
        except Exception as e:  # una run incompleta non deve fermare le altre
            print(f'{Path(cartella).name[:15]:15s} errore: {e}')
