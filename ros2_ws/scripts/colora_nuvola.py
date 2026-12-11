#!/usr/bin/env python3
"""COLORI DELLE FOTO SU UNA NUVOLA GIA' FATTA (11 dicembre 2026): per la nuvola densa e precisa
(nuvola_precisa.py) i colori della webcam al posto di quelli per quota, con le pose delle foto
raffinate e la vista libera contro la superficie nuova (superficie_densa.py). I punti che nessuna foto
vede tengono il colore che avevano (per quota, blu). Gli altri campi del .ply restano uguali.

Uso: colora_nuvola.py <run> <nuvola.ply> <cartella_foto> <superficie.ply> <uscita.ply> [--max_dist 8]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from postproduzione import colora_punti  # noqa: E402


def leggi(percorso):
    raw = open(percorso, 'rb').read()
    fine = raw.index(b'end_header\n') + len(b'end_header\n')
    tipi = {'float': '<f4', 'uchar': 'u1', 'ushort': '<u2', 'int': '<i4', 'uint': '<u4', 'double': '<f8'}
    campi, n, testa = [], 0, []
    for riga in raw[:fine].decode().splitlines():
        parole = riga.split()
        if parole[:2] == ['element', 'vertex']:
            n = int(parole[2])
        elif parole[:1] == ['property']:
            campi.append((parole[2], tipi[parole[1]]))
    return np.frombuffer(raw[fine:], dtype=campi, count=n).copy(), raw[:fine]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('nuvola')
    ap.add_argument('cartella_foto')
    ap.add_argument('superficie')
    ap.add_argument('uscita')
    ap.add_argument('--max_dist', type=float, default=8.0)
    a = ap.parse_args()
    d, testa = leggi(a.nuvola)
    xyz = np.stack([d['x'], d['y'], d['z']], 1).astype(np.float32)
    rgb, visti = colora_punti(xyz, a.run.rstrip('/'), a.max_dist, cartella_foto=a.cartella_foto,
                              superficie=a.superficie)
    d['red'][visti], d['green'][visti], d['blue'][visti] = rgb[visti, 0], rgb[visti, 1], rgb[visti, 2]
    with open(a.uscita, 'wb') as f:
        f.write(testa)
        d.tofile(f)
    print(f'[colora] {a.uscita}: colore dalle foto per {visti.sum()}/{len(xyz)} punti ({100 * visti.mean():.1f}%)',
          flush=True)


if __name__ == '__main__':
    main()
