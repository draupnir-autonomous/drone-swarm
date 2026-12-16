#!/usr/bin/env python3
"""VIDEO DEL GEMELLO DIGITALE (14 dicembre 2026): un giro completo attorno all'oggetto ricostruito da
gemello_digitale.py (superficie.obj con la texture dalle foto, senza luci: i colori sono quelli delle
foto), un po' dall'alto e poi di lato, con la scheda (classe, misure, errore) in sovrimpressione.
Disegno esatto (disegno_esatto.py, 15 dicembre 2026): il disegno fuori schermo di Open3D rendeva le texture
piu' scure (un grigio 120 usciva 83), quindi i video di prima erano piu' scuri delle foto.

Uso: video_gemello.py <run>/gemelli/<id>_<classe> [...] [--secondi 10] [--fps 30] [--lato 1080]
Esce in <cartella>/giro.mp4 (H.264).
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from disegno_esatto import Disegno, guarda, intrinseca  # noqa: E402


def didascalia(scheda):
    righe = [f"{scheda.get('classe', '?')}  (oggetto {scheda.get('id', '?')})",
             f"{scheda.get('lunghezza_m', 0):.2f} x {scheda.get('larghezza_m', 0):.2f} x "
             f"{scheda.get('altezza_m', 0):.2f} m",
             f"{scheda.get('punti', 0) / 1e6:.2f} M punti lidar, {scheda.get('foto_usate', 0)} foto"]
    fed = scheda.get('fedelta')
    if fed:
        righe.append(f"errore dalla forma vera: {fed['distanza_mediana_cm']:.1f} cm mediano, "
                     f"{fed['distanza_p95_cm']:.1f} cm al 95%")
    return righe


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cartelle', nargs='+')
    ap.add_argument('--secondi', type=float, default=10.0)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--lato', type=int, default=1080, help='altezza del video (larghezza 16:9)')
    a = ap.parse_args()
    H = a.lato
    W = int(round(H * 16 / 9 / 2)) * 2
    K = intrinseca(40.0, W, H)
    try:
        font = ImageFont.truetype('DejaVuSans.ttf', max(16, H // 36))
    except OSError:
        font = ImageFont.load_default()
    for cartella in a.cartelle:
        cartella = cartella.rstrip('/')
        disegno = Disegno(os.path.join(cartella, 'superficie.obj'))
        centro, lato = disegno.centro_e_lato()
        scheda = {}
        if os.path.exists(os.path.join(cartella, 'scheda.json')):
            scheda = json.load(open(os.path.join(cartella, 'scheda.json')))
        n = int(a.secondi * a.fps)
        raggio = max(1.2, 1.25 * lato)
        testo = didascalia(scheda)
        with tempfile.TemporaryDirectory() as tmp:
            for k in range(n):
                ang = 2 * np.pi * k / n
                quota = 0.55 + 0.25 * np.cos(ang)          # un po' dall'alto, poi di lato
                occhio = centro + raggio * np.array([np.cos(ang), np.sin(ang), quota])
                img = Image.fromarray(disegno.disegna(K, guarda(occhio, centro), W, H, sfondo=(237, 237, 232))[0])
                d = ImageDraw.Draw(img)
                for i, riga in enumerate(testo):
                    d.text((24, 18 + i * int(font.size * 1.35)), riga, fill=(40, 40, 40), font=font)
                img.save(os.path.join(tmp, f'{k:05d}.png'))
            uscita = os.path.join(cartella, 'giro.mp4')
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i',
                            os.path.join(tmp, '%05d.png'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                            '-crf', '20', uscita], check=True)
        print(f'[video_gemello] {uscita} ({n} fotogrammi, {W}x{H})', flush=True)


if __name__ == '__main__':
    main()
