#!/usr/bin/env python3
"""PROVA A TERRA DEL RICONOSCIMENTO DEGLI OGGETTI (14 dicembre 2026) sui dati grezzi di una run
(grezzi/fotogrammi con le pose allo scatto, grezzi/scansioni.npz): per ogni fotogramma il
rilevatore di verita' (oggetti.RilevatoreVerita, sul mondo della run) da' i riquadri, localizza()
li porta nello spazio coi punti del lidar di quell'istante e l'Inseguitore li fonde. Alla fine il
confronto con gli oggetti veri: centro, dimensioni, viste, falsi oggetti. Serve a tarare la
localizzazione prima di farci girare intorno il drone (rileva_oggetti.py in volo usa le stesse
funzioni).

Uso: prova_oggetti.py <cartella run> [--classi "auto,idrante,panchina"] [--ogni 2] [--finestra 1.0]
     [--json uscita.json]
"""
import argparse
import json
import os
import sys

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import oggetti as og  # noqa: E402
from ricostruisci_mappa import pose_allo_scatto  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--classi', default='auto,idrante,panchina,stop,fontana,cestino,cassetta postale')
    ap.add_argument('--ogni', type=int, default=2, help='un fotogramma ogni tanti')
    ap.add_argument('--finestra', type=float, default=1.0, help='s di scansioni prima dello scatto')
    ap.add_argument('--json', default=None)
    ap.add_argument('--rilevatore', choices=('verita', 'onnx'), default='verita',
                    help='onnx: la rete YOLO (--modello) sulle foto vere della run')
    ap.add_argument('--modello', default=os.path.join(os.path.dirname(os.path.dirname(QUI)), 'modelli_oggetti',
                                                      'yolo11n.onnx'))
    ap.add_argument('--soglia', type=float, default=0.35)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    classi = og.classi_missione(a.classi)
    ril = og.RilevatoreVerita(os.path.join(run, 'rel_mondo.sdf'), classi)
    print(f'classi {sorted(classi)}: {len(ril.oggetti)} oggetti veri nel mondo')
    rete = None
    if a.rilevatore == 'onnx':
        import time
        from PIL import Image
        rete = og.RilevatoreOnnx(classi, a.modello, a.soglia)
        print(f'rete {os.path.basename(a.modello)} su {rete.motore}, ingresso {rete.H} x {rete.W}')
        t_rete, n_rete = 0.0, 0
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    info = sorted(info, key=lambda f: f['tempo'])
    sc = np.load(os.path.join(run, 'grezzi', 'scansioni.npz'))
    tempi, inizi, punti = sc['tempi'], sc['inizi'], sc['punti']
    fine = np.append(inizi[1:], len(punti))
    ins = og.Inseguitore()
    rilevazioni = localizzate = 0
    for f in info[::a.ogni]:
        t, R, K = np.array(f['t']), np.array(f['R']), og.intrinseci(f)
        if rete is None:
            r = ril.rileva(t, R, K)
        else:
            img = np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB'))
            t0 = time.time()
            r = rete.rileva_immagine(img)
            t_rete += time.time() - t0
            n_rete += 1
        if not r:
            continue
        sel = np.nonzero((tempi >= f['tempo'] - a.finestra) & (tempi <= f['tempo'] + 0.15))[0]
        if len(sel) == 0:
            continue
        P = np.concatenate([punti[inizi[i]:fine[i]] for i in sel]).astype(np.float64)
        for d in r:
            rilevazioni += 1
            Po = og.localizza(d['box'], P, t, R, K, d['classe'])
            if Po is None:
                continue
            localizzate += 1
            ins.aggiorna(d['classe'], Po, t, f['tempo'], d['punteggio'], d.get('verita'))
    print(f'rilevazioni {rilevazioni}, localizzate {localizzate}, oggetti {len(ins.oggetti)}, '
          f'confermati {len(ins.confermati())}')
    if rete is not None and n_rete:
        print(f'rete: {1000 * t_rete / n_rete:.0f} ms per foto in media ({n_rete} foto)')
    veri = {v['nome']: v for v in ril.veri()}
    if rete is not None:
        # con la rete l'oggetto vero e' il piu' vicino della stessa classe (entro 2 m)
        for o in ins.oggetti:
            c, _ = o.ingombro()
            vicino = min(((np.linalg.norm((v['centro'] - c)[:2]), n) for n, v in veri.items()
                          if v['classe'] == o.classe), default=(99, None))
            o.verita = vicino[1] if vicino[0] < 2.0 else None
    for o in ins.oggetti:
        c, s = o.ingombro()
        v = veri.get(o.verita)
        conf = 'confermato' if o.stato != 'visto' else 'NON confermato'
        if v is not None:
            print(f'  {o.id:2d} {o.classe:12s} {o.verita:18s} {conf:15s} viste {len(o.viste):3d} '
                  f'centro errore {np.linalg.norm((c - v["centro"])[:2]):.2f} m (quota {c[2] - v["centro"][2]:+.2f}), '
                  f'dimensioni {s.round(2)} vere {v["dimensioni"].round(2)}')
        else:
            print(f'  {o.id:2d} {o.classe:12s} {"?":18s} {conf:15s} viste {len(o.viste):3d} centro {c.round(2)}')
    visti = {o.verita for o in ins.oggetti}
    mai = [n for n in veri if n not in visti]
    if mai:
        print('  mai visti:', ', '.join(mai))
    if a.json:
        json.dump([o.descrizione() for o in ins.oggetti], open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
