#!/usr/bin/env python3
"""MONDO "GALLERIA" PER I RILIEVI (16 dicembre 2026, fase R2 di PIANO_RILIEVI.md: l'utente vuole fare col drone i
rilievi di gallerie, cantieri, industrie e dighe).

Una galleria in costruzione lunga --lunghezza m (asse lungo +x, imbocco a x = 0, fronte di scavo in fondo), con la
sezione di progetto a piedritti e calotta: piedritti verticali alti --piedritti, calotta a semicerchio di raggio
--raggio (larghezza 2 x raggio, chiave a piedritti + raggio), piano di calpestio a quota 0. Il rivestimento e' una
superficie continua (mesh a 5 cm) con texture di calcestruzzo proiettato, e DIFETTI NOTI per misurare il rilievo:
  - sovrascavi (il rivestimento piu' fuori della sagoma) e sottoscavi (piu' dentro: invadono la sagoma), a campana;
  - una convergenza: i piedritti e le reni che rientrano di qualche cm su qualche metro;
  - nicchie di sicurezza (rientranze di 0.8 m), giunti fra i conci ogni 1.5 m (scanalature di 1.5 cm);
  - fessure disegnate nella texture (per il riconoscimento dalle foto), macchie d'umidita';
  - corpi illuminanti in calotta (impianti, non difetti) e luci puntiformi: dentro la galleria fa buio.
Scrive in src/c2x_worlds/worlds/: galleria.sdf e galleria/ (rivestimento, pavimento e fronte in OBJ con le texture, collisione.stl
grossolana, verita.json: sagoma di progetto, difetti, nicchie, giunti, fessure, impianti).

Coordinate della sezione: s = ascissa curvilinea lungo il rivestimento da piede destro (y = -raggio, z = 0) a piede
sinistro, passando per la chiave; d = scostamento dalla sagoma lungo la normale verso l'esterno (> 0 sovrascavo,
< 0 sottoscavo).
Uso: mondo_galleria.py [--lunghezza 60] [--raggio 3] [--piedritti 2] [--seme 7]
"""
import argparse
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

QUI = os.path.dirname(os.path.abspath(__file__))
MONDI = os.path.join(os.path.dirname(QUI), 'src', 'c2x_worlds', 'worlds')


class Sagoma:
    """Sezione di progetto a piedritti e calotta semicircolare."""

    def __init__(self, raggio, piedritti):
        self.R, self.h = raggio, piedritti
        self.lunghezza = 2 * piedritti + math.pi * raggio

    def punto(self, s):
        """(y, z) e normale verso l'INTERNO per ascisse s (array)."""
        s = np.asarray(s, float)
        R, h = self.R, self.h
        y = np.empty_like(s)
        z = np.empty_like(s)
        ny = np.empty_like(s)
        nz = np.empty_like(s)
        a = s <= h                                   # piedritto destro, in salita (y = -R)
        y[a], z[a], ny[a], nz[a] = -R, s[a], 1.0, 0.0
        b = (s > h) & (s < h + math.pi * R)          # calotta: angolo da 0 (destra) a pi (sinistra)
        th = (s[b] - h) / R
        y[b], z[b] = -R * np.cos(th), h + R * np.sin(th)
        ny[b], nz[b] = np.cos(th), -np.sin(th)
        c = s >= h + math.pi * R                     # piedritto sinistro, in discesa (y = +R)
        y[c], z[c], ny[c], nz[c] = R, h - (s[c] - h - math.pi * R), -1.0, 0.0
        return y, z, ny, nz


def impianti_di_cantiere(L, R, h, rng):
    """Cio' che c'e' in una galleria in costruzione oltre al rivestimento (19 dicembre 2026): passerella dei cavi
    sulle mensole (piedritto destro), condotta di ventilazione (rene sinistra), tubazione dell'acqua (piede
    sinistro), armadi e cartelli in posizioni irregolari, due cumuli di materiale, il carro di perforazione
    vicino al fronte. Danno al lidar riferimenti lungo l'asse, come in un cantiere vero. Scatole: centro, lati,
    imbardata; cilindri: centro, raggio, lunghezza, asse lungo x."""
    o = []
    for x in np.arange(0.75, L - 3, 1.5):
        o.append({'tipo': 'mensola', 'forma': 'scatola', 'centro': [x, -R + 0.225, 1.7], 'lati': [0.06, 0.45, 0.06]})
    o.append({'tipo': 'passerella cavi', 'forma': 'scatola', 'centro': [L / 2 - 0.5, -R + 0.25, 1.77],
              'lati': [L - 4, 0.40, 0.08]})
    cy, cz = R * math.cos(math.pi / 4) - 0.55 * math.cos(math.pi / 4), h + R * math.sin(math.pi / 4) - 0.55 * math.sin(math.pi / 4)
    o.append({'tipo': 'condotta di ventilazione', 'forma': 'cilindro', 'centro': [(0.5 + L - 6) / 2, cy, cz],
              'raggio': 0.5, 'lunghezza': L - 6.5})
    for x in np.arange(3.0, L - 6, 5.0):
        o.append({'tipo': 'anello condotta', 'forma': 'cilindro', 'centro': [x, cy, cz], 'raggio': 0.54, 'lunghezza': 0.08})
    o.append({'tipo': 'tubazione', 'forma': 'cilindro', 'centro': [L / 2 - 0.5, R - 0.15, 0.35], 'raggio': 0.075,
              'lunghezza': L - 3})
    for x in np.arange(1.0, L - 2, 2.0):
        o.append({'tipo': 'staffa tubazione', 'forma': 'scatola', 'centro': [x, R - 0.08, 0.22], 'lati': [0.05, 0.16, 0.3]})
    for k in range(6):
        lato = 1 if k % 2 else -1
        o.append({'tipo': 'armadio', 'forma': 'scatola', 'centro': [float(rng.uniform(6, 48)), lato * (R - 0.2), 0.55],
                  'lati': [0.6, 0.35, 1.1]})
    for k in range(8):
        o.append({'tipo': 'cartello', 'forma': 'scatola', 'centro': [float(rng.uniform(4, 50)), R - 0.03, 1.3],
                  'lati': [0.5, 0.04, 0.35]})
    for k in range(2):
        o.append({'tipo': 'cumulo', 'forma': 'scatola', 'centro': [float(rng.uniform(12, 40)), -1.6, 0.3],
                  'lati': [1.6, 1.0, 0.6], 'imbardata': float(rng.uniform(-0.4, 0.4))})
    o += [{'tipo': 'carro di perforazione', 'forma': 'scatola', 'centro': [L - 7, 0.4, 0.95], 'lati': [4.5, 2.2, 1.5]},
          {'tipo': 'cabina del carro', 'forma': 'scatola', 'centro': [L - 8.7, 0.4, 2.2], 'lati': [1.2, 1.6, 1.0]},
          {'tipo': 'braccio del carro', 'forma': 'scatola', 'centro': [L - 4.2, -0.3, 2.0], 'lati': [3.0, 0.2, 0.2],
           'beccheggio': -0.15},
          {'tipo': 'braccio del carro', 'forma': 'scatola', 'centro': [L - 4.2, 1.1, 2.3], 'lati': [3.0, 0.2, 0.2],
           'beccheggio': -0.25}]
    return [{k: (round(v, 3) if isinstance(v, float) else [round(float(q), 3) for q in v] if isinstance(v, list) else v)
             for k, v in x.items()} for x in o]


def sdf_impianto(k, o):
    c = o['centro']
    if o['forma'] == 'scatola':
        posa = f"{c[0]} {c[1]} {c[2]} 0 {o.get('beccheggio', 0)} {o.get('imbardata', 0)}"
        geo = f"<box><size>{o['lati'][0]} {o['lati'][1]} {o['lati'][2]}</size></box>"
    else:
        posa = f"{c[0]} {c[1]} {c[2]} 0 1.5707963 0"
        geo = f"<cylinder><radius>{o['raggio']}</radius><length>{o['lunghezza']}</length></cylinder>"
    colori = {'condotta di ventilazione': '0.85 0.75 0.2', 'anello condotta': '0.6 0.55 0.2', 'tubazione': '0.2 0.35 0.7',
              'armadio': '0.7 0.2 0.15', 'cartello': '0.9 0.9 0.9', 'cumulo': '0.45 0.4 0.35',
              'carro di perforazione': '0.9 0.65 0.1', 'cabina del carro': '0.3 0.3 0.3', 'braccio del carro': '0.4 0.4 0.4'}
    col = colori.get(o['tipo'], '0.55 0.55 0.55')
    return f'''
        <visual name="v{k}"><pose>{posa}</pose><geometry>{geo}</geometry>
          <material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material></visual>
        <collision name="c{k}"><pose>{posa}</pose><geometry>{geo}</geometry></collision>'''


def campana(x, s, x0, s0, sx, ss):
    return np.exp(-0.5 * (((x - x0) / sx) ** 2 + ((s - s0) / ss) ** 2))


class Rugosita:
    """Irregolarita' del calcestruzzo proiettato: rumore liscio a due scale (~0.4 e ~1.2 m), deterministico.
    19 dicembre 2026: con il rivestimento perfettamente liscio FAST-LIO non vedeva l'avanzamento lungo l'asse
    (il drone e' uscito dall'imbocco credendosi dentro); lo spritz-beton vero ha qualche cm di irregolarita'."""

    def __init__(self, L, P, rng, ampiezze=((0.35, 0.008), (1.2, 0.010))):
        self.griglie = []
        for passo, sigma in ampiezze:
            nx, ns = int(L / passo) + 3, int(P / passo) + 3
            self.griglie.append((passo, rng.normal(0, sigma, (nx, ns))))

    def __call__(self, x, s):
        d = np.zeros(np.broadcast(x, s).shape)
        for passo, G in self.griglie:
            u, v = np.broadcast_to(x, d.shape) / passo, np.broadcast_to(s, d.shape) / passo
            i, j = np.floor(u).astype(int), np.floor(v).astype(int)
            a, b = u - i, v - j
            a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)          # interpolazione liscia
            i, j = np.clip(i, 0, G.shape[0] - 2), np.clip(j, 0, G.shape[1] - 2)
            d += ((G[i, j] * (1 - a) + G[i + 1, j] * a) * (1 - b) + (G[i, j + 1] * (1 - a) + G[i + 1, j + 1] * a) * b)
        return d


def scostamento(x, s, g, difetti, nicchie, giunti, prof_giunto=0.015, rugosita=None):
    """Scostamento d(x, s) dalla sagoma (verso l'esterno) di difetti, nicchie, giunti e rugosita'."""
    d = np.zeros(np.broadcast(x, s).shape)
    if rugosita is not None:
        d += rugosita(x, s)
    for f in difetti:
        if f['tipo'] in ('sovrascavo', 'sottoscavo'):
            d += f['ampiezza'] * campana(x, s, f['x'], f['s'], f['sigma_x'], f['sigma_s'])
        elif f['tipo'] == 'convergenza':
            # piedritti e reni rientrano (piu' dove la normale e' orizzontale)
            _, _, ny, _ = g.punto(np.broadcast_to(s, d.shape).ravel())
            peso = np.abs(ny).reshape(d.shape)
            d += f['ampiezza'] * np.exp(-0.5 * ((x - f['x']) / f['sigma_x']) ** 2) * peso
    for n in nicchie:
        # bordi di 5 cm: rientranza netta
        fx = np.clip((x - n['x0']) / 0.05, 0, 1) * np.clip((n['x1'] - x) / 0.05, 0, 1)
        fs = np.clip((s - n['s0']) / 0.05, 0, 1) * np.clip((n['s1'] - s) / 0.05, 0, 1)
        d += n['profondita'] * fx * fs
    for xg in giunti:
        d += prof_giunto * (np.abs(x - xg) < 0.026)
    return d


def texture_calcestruzzo(larghezza, altezza, L, P, giunti, fessure, macchie, rng):
    """Calcestruzzo proiettato: rumore a piu' scale, giunti, fessure e macchie (u lungo x, v lungo s)."""
    img = np.full((altezza, larghezza), 150.0)
    for scala, ampiezza in ((256, 14), (64, 10), (16, 8), (4, 6), (1, 7)):
        h, w = max(2, altezza // scala), max(2, larghezza // scala)
        r = Image.fromarray((rng.random((h, w)) * 255).astype(np.uint8)).resize((larghezza, altezza), Image.BICUBIC)
        img += (np.asarray(r, float) / 255 - 0.5) * 2 * ampiezza
    rgb = np.stack([img * 1.0, img * 0.98, img * 0.93], 2)
    pil = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(pil)
    px = larghezza / L
    pv = altezza / P
    for m in macchie:                             # umidita': piu' scuro, bordi sfumati
        maschera = Image.new('L', (larghezza, altezza), 0)
        dm = ImageDraw.Draw(maschera)
        dm.ellipse([(m['x'] - m['rx']) * px, (m['s'] - m['rs']) * pv, (m['x'] + m['rx']) * px,
                    (m['s'] + m['rs']) * pv], fill=110)
        maschera = maschera.filter(ImageFilter.GaussianBlur(25))
        scuro = Image.new('RGB', (larghezza, altezza), (70, 72, 70))
        pil = Image.composite(scuro, pil, maschera)
        d = ImageDraw.Draw(pil)
    for xg in giunti:
        d.line([(xg * px, 0), (xg * px, altezza)], fill=(95, 95, 92), width=max(2, int(0.02 * px)))
    for f in fessure:
        d.line([(x * px, s * pv) for x, s in f['punti']], fill=(40, 40, 40), width=max(1, int(f['larghezza'] * px)))
    return pil


def scrivi_obj(percorso, V, F, UV=None, materiale=None, mtl=None):
    with open(percorso, 'w') as f:
        if mtl:
            f.write(f'mtllib {mtl}\n')
        np.savetxt(f, V, fmt='v %.4f %.4f %.4f')
        if UV is not None:
            np.savetxt(f, UV, fmt='vt %.5f %.5f')
        if materiale:
            f.write(f'usemtl {materiale}\n')
        if UV is not None:
            np.savetxt(f, np.repeat(F + 1, 2, axis=1)[:, [0, 1, 2, 3, 4, 5]], fmt='f %d/%d %d/%d %d/%d')
        else:
            np.savetxt(f, F + 1, fmt='f %d %d %d')


def scrivi_stl(percorso, V, F):
    """STL binario: la collisione da mesh in Gazebo (DART/ODE) con un OBJ senza materiale va in crash
    (OdeMesh::fillArrays, 19 dicembre 2026); con l'STL no, come cubicle_office.stl."""
    t = V[F].astype(np.float32)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(F), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'], rec['v'] = n, t
    with open(percorso, 'wb') as f:
        f.write(b'mondo_galleria.py'.ljust(80, b' '))
        f.write(np.uint32(len(F)).tobytes())
        rec.tofile(f)


def griglia(nx, ns, chiusa=False):
    """Triangoli di una griglia nx x ns (indice = i * ns + j), avvolti per avere la normale verso l'interno."""
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ns - 1), indexing='ij')
    a = (i * ns + j).ravel()
    b, c, e = a + ns, a + 1, a + ns + 1
    return np.concatenate([np.stack([a, c, b], 1), np.stack([c, e, b], 1)])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lunghezza', type=float, default=60.0)
    ap.add_argument('--raggio', type=float, default=3.0)
    ap.add_argument('--piedritti', type=float, default=2.0)
    ap.add_argument('--passo', type=float, default=0.05, help='lato delle celle della mesh visiva (m)')
    ap.add_argument('--seme', type=int, default=7)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seme)
    L, g = a.lunghezza, Sagoma(a.raggio, a.piedritti)
    P, h, R = g.lunghezza, g.h, g.R
    reni_d = h + math.pi * R / 4                  # rene destra (45 gradi)
    chiave = h + math.pi * R / 2
    difetti = [
        {'id': 'D1', 'tipo': 'sovrascavo', 'x': 0.23 * L, 's': reni_d, 'sigma_x': 1.2, 'sigma_s': 0.8, 'ampiezza': 0.20},
        {'id': 'D2', 'tipo': 'sottoscavo', 'x': 0.45 * L, 's': chiave, 'sigma_x': 0.8, 'sigma_s': 0.6, 'ampiezza': -0.12},
        {'id': 'D3', 'tipo': 'sovrascavo', 'x': 0.63 * L, 's': P - 1.0, 'sigma_x': 1.5, 'sigma_s': 0.5, 'ampiezza': 0.10},
        {'id': 'D4', 'tipo': 'convergenza', 'x': 0.78 * L, 'sigma_x': 2.0, 'ampiezza': -0.06},
        {'id': 'D5', 'tipo': 'sottoscavo', 'x': 0.87 * L, 's': 0.8, 'sigma_x': 0.5, 'sigma_s': 0.3, 'ampiezza': -0.05},
    ]
    nicchie = [{'id': 'N1', 'x0': 0.33 * L, 'x1': 0.33 * L + 1.5, 's0': 0.0, 's1': 2.0, 'profondita': 0.8, 'lato': 'destro'},
               {'id': 'N2', 'x0': 0.70 * L, 'x1': 0.70 * L + 1.5, 's0': P - 2.0, 's1': P, 'profondita': 0.8, 'lato': 'sinistro'}]
    giunti = list(np.arange(1.5, L - 0.5, 1.5))
    fessure = []
    for k in range(9):
        x0, s0 = rng.uniform(3, L - 3), rng.uniform(0.5, P - 0.5)
        pts, ang = [(x0, s0)], rng.uniform(0, math.pi)
        for _ in range(int(rng.integers(6, 14))):
            ang += rng.normal(0, 0.35)
            x0, s0 = x0 + 0.12 * math.cos(ang), float(np.clip(s0 + 0.12 * math.sin(ang), 0.05, P - 0.05))
            pts.append((x0, s0))
        fessure.append({'id': f'F{k + 1}', 'punti': [[round(x, 3), round(s, 3)] for x, s in pts],
                        'larghezza': round(float(rng.uniform(0.003, 0.008)), 4)})
    macchie = [{'x': float(rng.uniform(5, L - 5)), 's': float(rng.uniform(1, P - 1)), 'rx': 0.6, 'rs': 0.4}
               for _ in range(4)]
    lampade = [float(x) for x in np.arange(5.0, L - 2, 10.0)]
    rug = Rugosita(L, P, np.random.default_rng(a.seme + 100))
    impianti = impianti_di_cantiere(L, R, h, np.random.default_rng(a.seme + 200))

    cartella = os.path.join(MONDI, 'galleria')
    os.makedirs(cartella, exist_ok=True)
    # --- rivestimento (mesh visiva) ---
    xs = np.arange(0.0, L + 1e-6, a.passo)
    ss = np.linspace(0, P, int(round(P / a.passo)) + 1)
    X, S = np.meshgrid(xs, ss, indexing='ij')
    y, z, ny, nz = g.punto(S.ravel())
    d = scostamento(X.ravel(), S.ravel(), g, difetti, nicchie, giunti, rugosita=rug)
    V = np.stack([X.ravel(), y - d * ny, z - d * nz], 1)      # verso l'esterno = contro la normale interna
    F = griglia(len(xs), len(ss))
    UV = np.stack([X.ravel() / L, 1 - S.ravel() / P], 1)
    # verifica: normali verso l'interno (verso l'asse), altrimenti il lidar non vede le pareti (facce dietro tagliate)
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    c = V[F].mean(1)
    verso_asse = np.stack([np.zeros(len(c)), -c[:, 1], h - c[:, 2]], 1)
    if np.mean(np.einsum('ij,ij->i', n, verso_asse) > 0) < 0.5:
        F = F[:, [0, 2, 1]]
    # pavimento e fronte di scavo
    xp = np.linspace(0, L, int(round(L / 0.5)) + 1)          # piano: basta una griglia da 0.5 m
    yp = np.linspace(-R, R, int(round(2 * R / 0.5)) + 1)
    Xp, Yp = np.meshgrid(xp, yp, indexing='ij')
    Vp = np.stack([Xp.ravel(), Yp.ravel(), np.full(Xp.size, 0.005)], 1)
    Fp = griglia(len(xp), len(yp))
    if np.cross(Vp[Fp[0, 1]] - Vp[Fp[0, 0]], Vp[Fp[0, 2]] - Vp[Fp[0, 0]])[2] < 0:
        Fp = Fp[:, [0, 2, 1]]
    UVp = np.stack([Xp.ravel() / L, (Yp.ravel() + R) / (2 * R)], 1)      # in [0, 1]: niente ripetizioni
    yf, zf, _, _ = g.punto(ss)
    Vf = np.concatenate([np.stack([np.full(len(ss), L), yf, zf], 1), [[L, 0.0, h]]])
    centro = len(Vf) - 1
    Ff = np.stack([np.arange(len(ss) - 1), np.arange(1, len(ss)), np.full(len(ss) - 1, centro)], 1)
    Ff = np.vstack([Ff, [[len(ss) - 1, 0, centro]]])          # il triangolo fra i due piedi e il centro
    if np.cross(Vf[Ff[0, 1]] - Vf[Ff[0, 0]], Vf[Ff[0, 2]] - Vf[Ff[0, 0]])[0] > 0:
        Ff = Ff[:, [0, 2, 1]]
    UVf = np.stack([(Vf[:, 1] + R) / (2 * R), Vf[:, 2] / (h + R)], 1)
    texture_calcestruzzo(8192, 2048, L, P, giunti, fessure, macchie, rng).save(os.path.join(cartella, 'calcestruzzo.jpg'),
                                                                               quality=92)
    terra = (rng.random((256, 2048)) * 40 + 70).astype(np.uint8)              # 3 cm per pixel su 60 x 6 m
    Image.fromarray(np.stack([terra, terra * 0.95, terra * 0.85], 2).astype(np.uint8)).resize((4096, 512)).filter(
        ImageFilter.GaussianBlur(1)).save(os.path.join(cartella, 'pavimento.jpg'), quality=90)
    roccia = (rng.random((256, 256)) * 60 + 80).astype(np.uint8)
    Image.fromarray(np.stack([roccia, roccia * 0.92, roccia * 0.82], 2).astype(np.uint8)).resize((1024, 1024)).save(
        os.path.join(cartella, 'roccia.jpg'), quality=90)
    # Tre mesh, ognuna col suo materiale PBR nel mondo (albedo_map): Gazebo non applicava la texture del .mtl e il
    # rivestimento usciva bianco nelle foto (galleria 1055, 19 dicembre 2026). Il .mtl resta per disegno_esatto.py.
    with open(os.path.join(cartella, 'materiali.mtl'), 'w') as f:
        for nome, tex in (('calcestruzzo', 'calcestruzzo.jpg'), ('pavimento', 'pavimento.jpg'), ('roccia', 'roccia.jpg')):
            f.write(f'newmtl {nome}\nKa 0.3 0.3 0.3\nKd 1 1 1\nKs 0.05 0.05 0.05\nNs 10\nmap_Kd {tex}\n\n')
    for file, nome, VV, FF, TT in (('rivestimento.obj', 'calcestruzzo', V, F, UV), ('pavimento.obj', 'pavimento', Vp, Fp, UVp),
                                   ('fronte.obj', 'roccia', Vf, Ff, UVf)):
        with open(os.path.join(cartella, file), 'w') as f:
            f.write(f'mtllib materiali.mtl\no {nome}\n')
            np.savetxt(f, VV, fmt='v %.4f %.4f %.4f')
            np.savetxt(f, TT, fmt='vt %.5f %.5f')
            f.write(f'usemtl {nome}\n')
            q = FF + 1
            np.savetxt(f, np.stack([q[:, 0], q[:, 0], q[:, 1], q[:, 1], q[:, 2], q[:, 2]], 1), fmt='f %d/%d %d/%d %d/%d')
    for vecchio in ('rivestimento.mtl',):
        if os.path.exists(os.path.join(cartella, vecchio)):
            os.remove(os.path.join(cartella, vecchio))
    # --- collisione grossolana (0.5 x 0.25 m) ---
    xc = np.arange(0.0, L + 1e-6, 0.5)
    sc = np.linspace(0, P, int(round(P / 0.25)) + 1)
    Xc, Sc = np.meshgrid(xc, sc, indexing='ij')
    yc, zc, nyc, nzc = g.punto(Sc.ravel())
    dc = scostamento(Xc.ravel(), Sc.ravel(), g, difetti, nicchie, [], rugosita=rug)
    Vc = np.stack([Xc.ravel(), yc - dc * nyc, zc - dc * nzc], 1)
    Fc = griglia(len(xc), len(sc))
    scrivi_stl(os.path.join(cartella, 'collisione.stl'), Vc, Fc)

    # --- mondo ---
    luci = ''.join(f'''
    <light type="point" name="luce_{k}">
      <pose>{x:.2f} 0 {h + R - 0.6:.2f} 0 0 0</pose>
      <diffuse>0.95 0.92 0.85 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <attenuation><range>12</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>''' for k, x in enumerate(np.arange(4.0, L, 8.0)))
    corpi = ''.join(f'''
      <visual name="lampada_{k}"><pose>{x:.2f} 0 {h + R - 0.04:.3f} 0 0 0</pose>
        <geometry><box><size>0.6 0.25 0.08</size></box></geometry>
        <material><ambient>0.9 0.9 0.85 1</ambient><diffuse>0.9 0.9 0.85 1</diffuse><emissive>0.6 0.6 0.5 1</emissive></material></visual>
      <collision name="lampada_c{k}"><pose>{x:.2f} 0 {h + R - 0.04:.3f} 0 0 0</pose>
        <geometry><box><size>0.6 0.25 0.08</size></box></geometry></collision>''' for k, x in enumerate(lampade))
    sdf = f'''<?xml version="1.0" ?>
<!-- Generato da scripts/mondo_galleria.py: galleria in costruzione con difetti noti (galleria/verita.json). -->
<sdf version="1.9">
  <world name="galleria">
    <light type="directional" name="sole">
      <cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose>
      <diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>{luci}
    <model name="terreno">
      <static>true</static>
      <link name="l">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry>
          <material><ambient>0.45 0.42 0.36 1</ambient><diffuse>0.45 0.42 0.36 1</diffuse></material></visual>
      </link>
    </model>
    <model name="galleria">
      <static>true</static>
      <link name="rivestimento">
{''.join(f'''
        <visual name="{nome}"><geometry><mesh><uri>galleria/{file}</uri></mesh></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>
            <pbr><metal><albedo_map>galleria/{tex}</albedo_map><roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr>
          </material></visual>''' for nome, file, tex in (('rivestimento', 'rivestimento.obj', 'calcestruzzo.jpg'),
                                                          ('pavimento', 'pavimento.obj', 'pavimento.jpg'),
                                                          ('fronte', 'fronte.obj', 'roccia.jpg')))}
        <collision name="c"><geometry><mesh><uri>galleria/collisione.stl</uri></mesh></geometry></collision>{corpi}
      </link>
    </model>
    <model name="impianti">
      <static>true</static>
      <link name="l">{''.join(sdf_impianto(k, o) for k, o in enumerate(impianti))}
      </link>
    </model>
  </world>
</sdf>
'''
    open(os.path.join(MONDI, 'galleria.sdf'), 'w').write(sdf)
    verita = {'descrizione': 'galleria in costruzione, asse lungo +x, imbocco a x = 0, fronte di scavo a x = lunghezza',
              'lunghezza': L, 'sagoma': {'tipo': 'piedritti_calotta', 'raggio': R, 'piedritti': h,
                                         'larghezza': 2 * R, 'chiave': h + R, 'perimetro': P},
              'convenzioni': 's da piede destro (y = -raggio) a piede sinistro passando per la chiave; d > 0 '
                             'sovrascavo (fuori dalla sagoma), d < 0 sottoscavo',
              'difetti': difetti, 'nicchie': nicchie, 'giunti': [round(float(x), 3) for x in giunti],
              'profondita_giunti': 0.015, 'fessure': fessure, 'macchie': macchie,
              'rugosita': 'rumore liscio a 0.35 m (sigma 0.8 cm) e 1.2 m (sigma 1.0 cm)',
              'impianti': [{'tipo': 'lampada', 'x': x, 'dimensioni': [0.6, 0.25, 0.08]} for x in lampade] + impianti}
    json.dump(verita, open(os.path.join(cartella, 'verita.json'), 'w'), indent=1)
    print(f'[galleria] {L:.0f} m, sezione {2 * R:.1f} x {h + R:.1f} m, rivestimento {len(V)} vertici e {len(F)} '
          f'triangoli, {len(difetti)} difetti, {len(nicchie)} nicchie, {len(giunti)} giunti, {len(fessure)} fessure '
          f'-> {os.path.join(MONDI, "galleria.sdf")}')


if __name__ == '__main__':
    main()
