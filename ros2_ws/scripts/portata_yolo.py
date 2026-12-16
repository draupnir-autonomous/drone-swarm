#!/usr/bin/env python3
"""PORTATA DEL RICONOSCIMENTO A DIVERSE RISOLUZIONI (15 dicembre 2026, domanda dell'utente: "perche' la
risoluzione in ingresso a YOLO e' cosi' bassa, con una fotocamera 2K?"). Sulle foto di una run simulata
(fuori dalle ispezioni, o tutte con --anche_ispezioni) gli oggetti veri inquadrati (rilevatore di verita':
riquadro dalla geometria del mondo, visibile abbastanza) fanno da riferimento; per ogni rete ONNX
(es. modelli_oggetti/yolo11n_384x640.onnx, _736x1280, _1440x2560) si conta quanti ne riconosce (stessa
classe, riquadri sovrapposti per IoU >= 0.3) per fasce di distanza, e il tempo per foto sulla CPU.

Uso: portata_yolo.py <run> <rete.onnx> [...] [--classi "auto,idrante"] [--ogni 3] [--fili 8]
"""
import argparse
import json
import os
import sys
import time

import numpy as np
from PIL import Image

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import oggetti as og  # noqa: E402
from ricostruisci_mappa import pose_allo_scatto  # noqa: E402

FASCE = [0, 5, 10, 15, 20, 30, 60]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('reti', nargs='+')
    ap.add_argument('--classi', default='auto,idrante')
    ap.add_argument('--ogni', type=int, default=3)
    ap.add_argument('--fili', type=int, default=8)
    ap.add_argument('--soglia', type=float, default=0.35)
    ap.add_argument('--anche_ispezioni', action='store_true')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    classi = og.classi_missione(a.classi)
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    if not a.anche_ispezioni:
        info = [f for f in info if 'ispezione' not in f]
    info = info[::a.ogni]
    vero = og.RilevatoreVerita(os.path.join(run, 'rel_mondo.sdf'), classi)
    centri = {v['nome']: v['centro'] for v in vero.veri()}
    reti = [(os.path.basename(r), og.RilevatoreOnnx(classi, r, a.soglia, fili=a.fili)) for r in a.reti]
    conti = {n: {} for n, _ in reti}          # rete -> (classe, fascia) -> [riconosciuti, inquadrati]
    piu_lontano = {n: {} for n, _ in reti}
    tempi = {n: [] for n, _ in reti}
    for k, f in enumerate(info):
        t, R, K = np.array(f['t']), np.array(f['R']), og.intrinseci(f)
        attesi = vero.rileva(t, R, K)
        if not attesi:
            continue
        img = np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB'))
        for n, rete in reti:
            t0 = time.time()
            trovati = rete.rileva_immagine(img)
            tempi[n].append(time.time() - t0)
            for at in attesi:
                d = float(np.linalg.norm(centri[at['verita']] - t))
                fascia = int(np.searchsorted(FASCE, d, side='right') - 1)
                ok = any(tr['classe'] == at['classe'] and og._iou(tr['box'], at['box']) >= 0.3 for tr in trovati)
                c = conti[n].setdefault((at['classe'], fascia), [0, 0])
                c[0] += int(ok)
                c[1] += 1
                if ok:
                    piu_lontano[n][at['classe']] = max(piu_lontano[n].get(at['classe'], 0.0), d)
        if (k + 1) % 50 == 0:
            print(f'[portata] {k + 1}/{len(info)} foto', flush=True)
    for n, _ in reti:
        print(f'== {n}: {1000 * np.mean(tempi[n]):.0f} ms per foto sulla CPU ({len(tempi[n])} foto)')
        for cl in sorted({c for c, _ in conti[n]}):
            righe = []
            for i in range(len(FASCE) - 1):
                r = conti[n].get((cl, i))
                if r:
                    righe.append(f'{FASCE[i]}-{FASCE[i + 1]} m {100 * r[0] / r[1]:.0f}% ({r[1]})')
            print(f'   {cl:13s} riconosciuto: ' + ', '.join(righe)
                  + f'; piu\' lontano {piu_lontano[n].get(cl, 0):.1f} m')


if __name__ == '__main__':
    main()
