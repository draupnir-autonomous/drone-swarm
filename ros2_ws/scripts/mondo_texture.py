#!/usr/bin/env python3
"""MONDO CON TEXTURE: copia di un mondo a scatole (office_small, cubicle_office) con immagini sulle
pareti e sul pavimento, per misurare la mappa 3D A COLORI. Nei mondi di serie tutto e' grigio:
la colorazione non si puo' giudicare (le foto della webcam sono pareti e pavimento uniformi).

Le immagini sono generate qui (tessere colorate con lettere e numeri, manifesti con forme e
scritte, righe): dettagli da 1-10 cm in ogni zona, cosi' una foto colorata male (posa sbagliata,
fotogramma sfocato, colori mediati fra viste diverse) si vede e si misura. Stanno in una cartella
modello accanto al mondo (worlds/texture_ufficio, con model.config) e il mondo le chiama con
model://texture_ufficio/...: Gazebo le trova da GZ_SIM_RESOURCE_PATH, in cui run_multi mette la
cartella del mondo. La geometria non cambia (stesse scatole di collisione): geometria_mondo.py e
le misure di precisione valgono uguali. Il pavimento (piano) si riduce a 24 x 24 m: Gazebo stende
l'immagine su tutto il piano, e su 100 m un pixel sarebbe di 5 cm.

Uso: mondo_texture.py [office_small] [--lato_pavimento 24]  -> worlds/office_small_texture.sdf
"""
import argparse
import os
import re
import zlib

import numpy as np
from PIL import Image, ImageDraw, ImageFont

QUI = os.path.dirname(os.path.abspath(__file__))
MONDI = os.path.join(os.path.dirname(QUI), 'src', 'c2x_worlds', 'worlds')
CARTELLA = 'texture_ufficio'
N_PARETI = 12


def carattere(dim):
    for f in ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
              '/usr/share/fonts/truetype/freefont/FreeSansBold.ttf'):
        if os.path.exists(f):
            return ImageFont.truetype(f, dim)
    return ImageFont.load_default(size=dim)


def colore(rng, chiaro=False):
    c = rng.integers(40, 230, 3)
    if chiaro:
        c = 255 - (255 - c) // 3
    return tuple(int(v) for v in c)


def pavimento(rng, lato_px=4096, tessere=48):
    """Tessere colorate con bordo scuro e una sigla (riga, colonna)."""
    img = Image.new('RGB', (lato_px, lato_px))
    d = ImageDraw.Draw(img)
    t = lato_px / tessere
    f = carattere(int(t * 0.32))
    for i in range(tessere):
        for j in range(tessere):
            x0, y0 = i * t, j * t
            d.rectangle([x0, y0, x0 + t, y0 + t], fill=colore(rng, chiaro=True), outline=(50, 50, 50),
                        width=max(1, int(t * 0.04)))
            d.text((x0 + t * 0.15, y0 + t * 0.3), f'{chr(65 + i % 26)}{j}', fill=(30, 30, 30), font=f)
    return img


def parete(rng, k, lato_px=1024):
    """Manifesto: fondo a righe o tinta unita, forme colorate, una grande scritta e piccole."""
    img = Image.new('RGB', (lato_px, lato_px), colore(rng, chiaro=True))
    d = ImageDraw.Draw(img)
    if k % 3 == 0:
        passo = int(rng.integers(30, 90))
        for y in range(0, lato_px, passo):
            d.rectangle([0, y, lato_px, y + passo // 2], fill=colore(rng, chiaro=True))
    elif k % 3 == 1:
        passo = int(rng.integers(60, 140))
        for x in range(0, lato_px, passo):
            for y in range(0, lato_px, passo):
                if (x // passo + y // passo) % 2:
                    d.rectangle([x, y, x + passo, y + passo], fill=colore(rng, chiaro=True))
    for _ in range(int(rng.integers(8, 16))):
        x, y = rng.integers(0, lato_px, 2)
        r = int(rng.integers(30, 160))
        forma = rng.integers(0, 3)
        c = colore(rng)
        if forma == 0:
            d.ellipse([x - r, y - r, x + r, y + r], fill=c, outline=(20, 20, 20), width=4)
        elif forma == 1:
            d.rectangle([x - r, y - r // 2, x + r, y + r // 2], fill=c, outline=(20, 20, 20), width=4)
        else:
            d.polygon([(x, y - r), (x + r, y + r), (x - r, y + r)], fill=c, outline=(20, 20, 20))
    d.text((lato_px * 0.08, lato_px * 0.35), f'P{k:02d}', fill=(15, 15, 15), font=carattere(lato_px // 4))
    f = carattere(lato_px // 28)
    for r in range(6):
        d.text((lato_px * 0.05, lato_px * (0.75 + 0.035 * r)),
               ''.join(chr(int(c)) for c in rng.integers(65, 91, 24)), fill=(25, 25, 25), font=f)
    return img


MATERIALE = """<material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr><metal>
            <albedo_map>model://{cartella}/materials/textures/{file}</albedo_map>
            <roughness>0.9</roughness>
            <metalness>0.0</metalness>
          </metal></pbr>
        </material>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mondo', nargs='?', default='office_small')
    ap.add_argument('--lato_pavimento', type=float, default=24.0)
    a = ap.parse_args()
    rng = np.random.default_rng(7)
    tex = os.path.join(MONDI, CARTELLA, 'materials', 'textures')
    os.makedirs(tex, exist_ok=True)
    with open(os.path.join(MONDI, CARTELLA, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>texture_ufficio</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <description>Immagini per i mondi con texture '
                '(mondo_texture.py)</description>\n</model>\n')
    with open(os.path.join(MONDI, CARTELLA, 'model.sdf'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<sdf version="1.9"><model name="texture_ufficio"><static>true</static>'
                '<link name="l"/></model></sdf>\n')
    pavimento(rng).save(os.path.join(tex, 'pavimento.png'), optimize=True)
    for k in range(N_PARETI):
        parete(rng, k).save(os.path.join(tex, f'parete_{k:02d}.png'), optimize=True)
    sdf = open(os.path.join(MONDI, a.mondo + '.sdf')).read()
    sdf = sdf.replace(f'<world name="{a.mondo}">', f'<world name="{a.mondo}_texture">')
    # pavimento: piano ridotto e con l'immagine
    lato = f'{a.lato_pavimento:g} {a.lato_pavimento:g}'
    m = re.search(r'<model name="ground_plane">.*?</model>', sdf, re.S)
    terra = m.group(0)
    terra = re.sub(r'<size>100 100</size>', f'<size>{lato}</size>', terra)
    terra = re.sub(r'<material>.*?</material>', MATERIALE.format(cartella=CARTELLA, file='pavimento.png'),
                   terra, flags=re.S)
    sdf = sdf.replace(m.group(0), terra)

    # pareti: ogni visuale con uno dei manifesti (scelto dal nome, stabile fra le generazioni)
    def sostituisci(mv):
        blocco = mv.group(0)
        nome = re.search(r'<visual name="([^"]+)"', blocco).group(1)
        k = zlib.crc32(nome.encode()) % N_PARETI
        return re.sub(r'<material>.*?</material>', MATERIALE.format(cartella=CARTELLA, file=f'parete_{k:02d}.png'),
                      blocco, flags=re.S)
    m = re.search(r'<model name="building">.*?</model>', sdf, re.S)
    edificio = re.sub(r'<visual name="[^"]+">.*?</visual>', sostituisci, m.group(0), flags=re.S)
    sdf = sdf.replace(m.group(0), edificio)
    sdf = sdf.replace('<?xml version="1.0" encoding="UTF-8"?>\n',
                      f'<?xml version="1.0" encoding="UTF-8"?>\n<!-- GENERATO DA scripts/mondo_texture.py da '
                      f'{a.mondo}.sdf - non modificare a mano. -->\n', 1)
    uscita = os.path.join(MONDI, a.mondo + '_texture.sdf')
    open(uscita, 'w').write(sdf)
    n = sdf.count('albedo_map')
    print(f'{uscita}: {n} materiali con immagine ({N_PARETI} manifesti + pavimento in {tex})')


if __name__ == '__main__':
    main()
