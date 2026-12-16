#!/usr/bin/env python3
"""FOGLIO DEI GEMELLI DI UNA RUN (15 dicembre 2026): un riquadro per oggetto con l'anteprima (quattro viste,
disegno esatto) e la sua scheda: classe, misure, punti del lidar, foto usate (d'ispezione), errore di FORMA
contro il modello vero dopo l'allineamento rigido (mediana/p95), superficie visibile coperta, fotoconsistenza
(PSNR contro foto vere, se fotoconsistenza.py l'ha misurata). Esce in <run>/gemelli/foglio_gemelli.jpg.

Uso: foglio_gemelli.py <run> [--uscita file.jpg]
"""
import argparse
import glob
import json
import os

from PIL import Image, ImageDraw, ImageFont

NOMI = {'car': 'auto', 'fire hydrant': 'idrante', 'bench': 'panchina', 'truck': 'camion'}


def righe(d):
    r = [f"{d['id']:02d} {NOMI.get(d['classe'], d['classe'])}: {d['lunghezza_m']:.2f} x {d['larghezza_m']:.2f} x "
         f"{d['altezza_m']:.2f} m",
         f"{d['punti'] / 1e6:.2f} M punti lidar, {d['foto_usate']} foto "
         f"({d.get('foto_ispezione_usate', '-')} d'ispezione), texture {d.get('impronta_mediana_mm', '-')} mm/pixel"]
    f = d.get('fedelta') or {}
    if 'forma_mediana_cm' in f:
        r.append(f"forma: {f['forma_mediana_cm']:.2f} cm mediana, {f['forma_p95_cm']:.2f} cm al 95%; "
                 f"superficie visibile coperta {100 * f['visibile_coperta_entro_2cm']:.0f}%")
    elif not f:
        r.append('nessun modello vero vicino (oggetto non del mondo o riconosciuto male)')
    c = d.get('fotoconsistenza')
    if c:
        r.append(f"fotoconsistenza: {c['errore_medio']:.1f}/255 d'errore medio, PSNR {c['psnr_db']:.1f} dB "
                 f"({c['foto']} foto)")
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--uscita', default=None)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    schede = sorted(glob.glob(os.path.join(run, 'gemelli', '*', 'scheda.json')))
    if not schede:
        raise SystemExit('[foglio_gemelli] nessun gemello')
    W, H, T = 1200, 933, 150
    font = ImageFont.truetype('DejaVuSans.ttf', 24)
    grassetto = ImageFont.truetype('DejaVuSans-Bold.ttf', 26)
    col = 2 if len(schede) > 1 else 1
    rig = (len(schede) + col - 1) // col
    foglio = Image.new('RGB', (col * W, rig * (H + T)), 'white')
    d = ImageDraw.Draw(foglio)
    for k, s in enumerate(schede):
        x, y = (k % col) * W, (k // col) * (H + T)
        sch = json.load(open(s))
        ant = os.path.join(os.path.dirname(s), 'anteprima.jpg')
        if os.path.exists(ant):
            foglio.paste(Image.open(ant).resize((W, H)), (x, y + T))
        for i, r in enumerate(righe(sch)):
            d.text((x + 16, y + 8 + i * 34), r, fill='black', font=grassetto if i == 0 else font)
    uscita = a.uscita or os.path.join(run, 'gemelli', 'foglio_gemelli.jpg')
    foglio.save(uscita, quality=88)
    print(f'[foglio_gemelli] {uscita} ({len(schede)} gemelli)')


if __name__ == '__main__':
    main()
