#!/usr/bin/env python3
"""RILIEVO DI UNA GALLERIA (16-19 dicembre 2026, fase R2 di PIANO_RILIEVI.md).

Dalla nuvola del lidar della missione (grezzi/raffinata/punti.npz se c'e', o grezzi/punti.npz, o --punti) e dalla
SAGOMA DI PROGETTO (--sagoma: json con asse e sezione; in simulazione il verita.json del mondo, mondo_galleria.py)
fa cio' che si consegna dopo il rilievo di una galleria:
  1. scostamento di ogni punto del rivestimento dalla sagoma, lungo la normale: d > 0 SOVRASCAVO (il rivestimento e'
     fuori dalla sagoma), d < 0 SOTTOSCAVO (invade la sagoma: da togliere), con la progressiva (x lungo l'asse) e
     l'ascissa s lungo la sezione (da piede destro a piede sinistro passando per la chiave);
  2. la SVILUPPATA: la superficie della galleria "srotolata" (progressiva in orizzontale, s in verticale) colorata
     per scostamento, con i difetti segnati;
  3. i DIFETTI: zone di almeno --area_min m2 oltre +-soglia, con progressiva, posizione nella sezione (piedritto,
     rene, calotta, chiave), scostamento massimo e volume; le rientranze profonde e rettangolari sono nicchie;
  4. le SEZIONI ogni --passo m: area, sovra e sottoscavo, larghezza a 1 e 2 m, altezza in chiave (convergenze);
     sezioni.dxf con sagoma e sezione rilevata affiancate, sezioni.csv;
  5. i volumi di sovrascavo e sottoscavo;
  6. in simulazione, contro i difetti veri del mondo: quanti ritrovati, errore di posizione e di ampiezza.
Uscite in <run>/galleria/: sviluppata_scostamenti.png, sezioni.dxf, sezioni.png, sezioni.csv, difetti.csv,
convergenze.png, rapporto.md, riepilogo.json.
Uso: galleria.py <run> [--sagoma verita.json] [--punti file.npz|ply] [--passo 1] [--soglia 0.03] [--uscita DIR]
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw, ImageFont

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from rilievo_dxf import Dxf  # noqa: E402
from rilievo_ifc import Ifc  # noqa: E402

CELLA = 0.05            # m, griglia della sviluppata (progressiva x ascissa s)


class Sagoma:
    """Sezione di progetto campionata a 5 mm: punti (y, z), ascissa s e normale verso l'esterno."""

    def __init__(self, d):
        if d.get('tipo') != 'piedritti_calotta':
            raise SystemExit(f"[galleria] sagoma '{d.get('tipo')}' non gestita (per ora: piedritti_calotta)")
        self.R, self.h = float(d['raggio']), float(d['piedritti'])
        self.P = 2 * self.h + math.pi * self.R
        s = np.arange(0, self.P + 1e-9, 0.005)
        R, h = self.R, self.h
        y, z, ny, nz = np.empty_like(s), np.empty_like(s), np.empty_like(s), np.empty_like(s)
        a = s <= h
        y[a], z[a], ny[a], nz[a] = -R, s[a], -1.0, 0.0
        b = (s > h) & (s < h + math.pi * R)
        th = (s[b] - h) / R
        y[b], z[b], ny[b], nz[b] = -R * np.cos(th), h + R * np.sin(th), -np.cos(th), np.sin(th)
        c = s >= h + math.pi * R
        y[c], z[c], ny[c], nz[c] = R, h - (s[c] - h - math.pi * R), 1.0, 0.0
        self.s, self.yz, self.n = s, np.stack([y, z], 1), np.stack([ny, nz], 1)
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.c_[self.yz, np.zeros(len(s))]))
        self.albero = o3d.geometry.KDTreeFlann(pc)

    def scosta(self, yz):
        """(s, d) dei punti (y, z): ascissa del punto di sagoma piu' vicino e distanza con segno (fuori > 0)."""
        idx = np.empty(len(yz), np.int64)
        for i, p in enumerate(np.c_[yz, np.zeros(len(yz))]):
            idx[i] = self.albero.search_knn_vector_3d(p, 1)[1][0]
        d = np.einsum('ij,ij->i', yz - self.yz[idx], self.n[idx])
        return self.s[idx], d

    def zona(self, s):
        """Nome della parte della sezione all'ascissa s."""
        h, R, P = self.h, self.R, self.P
        if s <= h:
            return 'piedritto destro'
        if s >= P - h:
            return 'piedritto sinistro'
        th = math.degrees((s - h) / R)
        if th < 60:
            return 'rene destra'
        if th > 120:
            return 'rene sinistra'
        return 'chiave' if 80 <= th <= 100 else 'calotta'


def scosta_veloce(sag, yz):
    """Come Sagoma.scosta ma vettoriale per la sezione piedritti e calotta (milioni di punti)."""
    y, z = yz[:, 0], yz[:, 1]
    R, h, P = sag.R, sag.h, sag.P
    s = np.empty(len(y))
    d = np.empty(len(y))
    sotto = z <= h
    dx = y < 0
    a = sotto & dx
    s[a], d[a] = z[a], -y[a] - R
    b = sotto & ~dx
    s[b], d[b] = P - z[b], y[b] - R
    c = ~sotto
    th = np.arctan2(z[c] - h, -y[c])
    s[c], d[c] = h + R * np.clip(th, 0, math.pi), np.hypot(y[c], z[c] - h) - R
    return np.clip(s, 0, P), d


def componenti(maschera):
    """Componenti connesse (4-vicinato) di una griglia booleana, senza scipy: etichette e numero."""
    H, W = maschera.shape
    et = np.zeros((H, W), np.int32)
    n = 0
    for i, j in zip(*np.nonzero(maschera)):
        if et[i, j]:
            continue
        n += 1
        pila = [(i, j)]
        et[i, j] = n
        while pila:
            a, b = pila.pop()
            for c, e in ((a + 1, b), (a - 1, b), (a, b + 1), (a, b - 1)):
                if 0 <= c < H and 0 <= e < W and maschera[c, e] and not et[c, e]:
                    et[c, e] = n
                    pila.append((c, e))
    return et, n


def colore(d, fondo=12.0):
    """Scala divergente: blu sottoscavo, bianco 0, rosso sovrascavo (+-fondo cm)."""
    x = np.clip(np.asarray(d) * 100 / fondo, -1, 1)
    r = np.where(x > 0, 255, 255 * (1 + x))
    g = 255 * (1 - np.abs(x))
    b = np.where(x < 0, 255, 255 * (1 - x))
    return np.stack([r, g, b], -1).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--sagoma', default=None, help='json con "sagoma" (e "lunghezza"); di serie il verita.json del mondo')
    ap.add_argument('--punti', default=None)
    ap.add_argument('--passo', type=float, default=1.0)
    ap.add_argument('--soglia', type=float, default=0.04, help='m: scostamento oltre il quale c\'e\' un difetto')
    ap.add_argument('--area_min', type=float, default=0.15)
    ap.add_argument('--riferimento', choices=('pavimento', 'nessuno'), default='pavimento',
                    help='quote riferite al piano di calpestio di progetto (corregge la deriva in quota)')
    ap.add_argument('--impianti', type=float, default=0.20,
                    help='m: celle piu\' dentro della sagoma sono impianti (condotte, passerelle), non sottoscavi')
    ap.add_argument('--uscita', default=None)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    out = a.uscita or os.path.join(run, 'galleria')
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    # sagoma di progetto
    p_sag = a.sagoma
    if p_sag is None:
        m = re.search(r'\((/[^)]+\.sdf)\)', open(os.path.join(run, 'run.txt')).read()) if os.path.exists(
            os.path.join(run, 'run.txt')) else None
        cand = os.path.join(os.path.dirname(m.group(1)), 'galleria', 'verita.json') if m else None
        p_sag = cand if cand and os.path.exists(cand) else None
    if p_sag is None:
        sys.exit('[galleria] serve la sagoma di progetto: --sagoma file.json')
    progetto = json.load(open(p_sag))
    sag = Sagoma(progetto['sagoma'])
    L = float(progetto.get('lunghezza', 0)) or None
    # nuvola
    if a.punti and a.punti.endswith('.ply'):
        C = np.asarray(o3d.io.read_point_cloud(a.punti).points)
    else:
        p = a.punti or next((os.path.join(run, 'grezzi', x) for x in ('raffinata/punti.npz', 'punti.npz')
                             if os.path.exists(os.path.join(run, 'grezzi', x))), None)
        if p is None:
            sys.exit('[galleria] nessuna nuvola: grezzi/punti.npz o --punti')
        C = np.load(p)['centri'].astype(np.float64)
    # QUOTE RIFERITE AL PIANO DI CALPESTIO (19 dicembre 2026): nella galleria 1055 tutta la nuvola scendeva lungo
    # l'asse (pavimento da -2.4 a -8.6 cm, chiave da -3 a -9: deriva in quota di FAST-LIO) e la volta sembrava
    # tutta in sottoscavo. Senza capisaldi il riferimento e' il pavimento, a quota di progetto 0: per ogni metro
    # di galleria la sua quota mediana (punti a meno di 1 m dai piedritti esclusi) si toglie a tutti i punti.
    correzione = None
    if a.riferimento == 'pavimento':
        pav = (np.abs(C[:, 1]) < sag.R - 1.0) & (C[:, 2] > -0.3) & (C[:, 2] < 0.15)
        passi = np.arange(0.5, (L or C[:, 0].max()), 1.0)
        quote = np.array([np.median(C[pav & (np.abs(C[:, 0] - xk) < 0.5), 2]) if (pav & (np.abs(C[:, 0] - xk) < 0.5)).sum() > 200
                          else np.nan for xk in passi])
        buone = ~np.isnan(quote)
        if buone.sum() >= 3:
            quote = np.interp(passi, passi[buone], quote[buone])
            quote = np.array([np.median(quote[max(0, i - 2):i + 3]) for i in range(len(quote))])   # mediana mobile
            C[:, 2] -= np.interp(C[:, 0], passi, quote)
            correzione = {'da_cm': round(100 * float(quote.min()), 1), 'a_cm': round(100 * float(quote.max()), 1),
                          'progressive': [round(float(v), 1) for v in passi[::5]],
                          'quote_cm': [round(100 * float(v), 1) for v in quote[::5]]}
            print(f"[galleria] quote riferite al pavimento: correzione da {correzione['da_cm']} a {correzione['a_cm']} cm",
                  flush=True)
    x, yz = C[:, 0], C[:, 1:3]
    # il pavimento non e' rivestimento, il fronte di scavo (gli ultimi 10 cm) nemmeno
    dentro = (x >= 0) & (x <= (L - 0.10 if L else x.max())) & (yz[:, 1] > 0.15)
    x, yz = x[dentro], yz[dentro]
    s, d = scosta_veloce(sag, yz)
    vicino = np.abs(d) < 1.0                                          # oltre 1 m: impianti lontani, rumore
    x, s, d = x[vicino], s[vicino], d[vicino]
    print(f'[galleria] {len(x)} punti del rivestimento ({time.time() - t0:.0f} s)', flush=True)
    Lx = L or float(x.max())

    # 1-2. sviluppata: mediana dello scostamento per cella
    nx, ns = int(math.ceil(Lx / CELLA)), int(math.ceil(sag.P / CELLA))
    ix = np.clip((x / CELLA).astype(int), 0, nx - 1)
    js = np.clip((s / CELLA).astype(int), 0, ns - 1)
    chiave = ix * ns + js
    ordine = np.lexsort((d, chiave))
    ch_o, d_o = chiave[ordine], d[ordine]
    uniche, inizi, conti = np.unique(ch_o, return_index=True, return_counts=True)
    # la superficie piu' esterna della cella (90esimo percentile): il rivestimento sta DIETRO a impianti, cavi e
    # tubi; dove si vedono solo loro (piu' di --impianti m dentro la sagoma) la cella non e' rivestimento
    p90 = d_o[inizi + ((conti - 1) * 0.9).astype(int)]
    # mediana dei punti dello strato esterno (entro 3 cm dal 90esimo percentile): il percentile da solo spingeva
    # tutto 1-2 cm verso l'esterno col rumore del lidar
    fuori = d_o >= np.repeat(p90 - 0.03, conti)
    m_ = np.add.reduceat(fuori.astype(np.int64), inizi)
    esterni = d_o[inizi + conti - m_ + m_ // 2]
    griglia = np.full(nx * ns, np.nan)
    griglia[uniche] = esterni
    griglia = griglia.reshape(nx, ns)
    impianti = griglia < -a.impianti
    griglia[impianti] = np.nan
    # mediana 3 x 3 contro il rumore (celle vuote escluse)
    pila = np.stack([np.roll(np.roll(griglia, i, 0), j, 1) for i in (-1, 0, 1) for j in (-1, 0, 1)])
    vuote = np.isnan(griglia)
    with np.errstate(all='ignore'):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            griglia = np.nanmedian(pila, axis=0)
    griglia[vuote] = np.nan
    coperta = float(np.mean(~np.isnan(griglia)))
    # la griglia serve anche alla sviluppata fotografica (sviluppata_foto.py): dove sta davvero la superficie
    np.savez_compressed(os.path.join(out, 'sviluppata.npz'), scostamento=griglia.astype(np.float32), cella=CELLA,
                        raggio=sag.R, piedritti=sag.h, lunghezza=Lx)
    print(f'[galleria] sviluppata {nx} x {ns} celle da {100 * CELLA:.0f} cm, coperta {100 * coperta:.1f}%', flush=True)

    # 3. difetti
    difetti = []
    for segno, nome in ((1, 'sovrascavo'), (-1, 'sottoscavo')):
        m = np.nan_to_num(griglia * segno, nan=0) > a.soglia
        et, n = componenti(m)
        for k in range(1, n + 1):
            celle = np.nonzero(et == k)
            area = len(celle[0]) * CELLA ** 2
            if area < a.area_min:
                continue
            valori = griglia[celle]
            i_max = int(np.argmax(np.abs(valori)))
            xm, sm = (celle[0][i_max] + 0.5) * CELLA, (celle[1][i_max] + 0.5) * CELLA
            x0, x1 = celle[0].min() * CELLA, (celle[0].max() + 1) * CELLA
            s0, s1 = celle[1].min() * CELLA, (celle[1].max() + 1) * CELLA
            riempimento = len(celle[0]) / (((x1 - x0) / CELLA) * ((s1 - s0) / CELLA))
            tipo = nome
            if nome == 'sovrascavo' and np.max(valori) > 0.5 and riempimento > 0.7:
                tipo = 'nicchia'
            elif x1 - x0 > 5.0 and s1 - s0 < 0.4:
                tipo = 'impianto lineare'          # tubo o cavo lungo il piedritto, non un difetto
            difetti.append({'tipo': tipo, 'progressiva_m': round(float(xm), 2), 's_m': round(float(sm), 2),
                            'zona': sag.zona(sm), 'da_progressiva': round(float(x0), 2), 'a_progressiva': round(float(x1), 2),
                            'da_s': round(float(s0), 2), 'a_s': round(float(s1), 2), 'area_m2': round(area, 3),
                            'scostamento_max_cm': round(100 * float(valori[i_max]), 1),
                            'volume_m3': round(float(np.sum(valori)) * CELLA ** 2, 4), '_celle': celle})
    difetti.sort(key=lambda f: f['progressiva_m'])
    for i, f in enumerate(difetti):
        f['id'] = f'R{i + 1}'
    print(f'[galleria] {len(difetti)} zone oltre +-{100 * a.soglia:.0f} cm: '
          + ', '.join(f"{f['tipo']} {f['progressiva_m']} m {f['scostamento_max_cm']:+.1f} cm" for f in difetti), flush=True)

    # 4. sezioni
    righe = []
    progressive = np.arange(a.passo / 2, Lx, a.passo)
    for xk in progressive:
        sel = np.abs(x - xk) < 0.05
        if sel.sum() < 50:
            continue
        sk, dk = s[sel], d[sel]
        # profilo rilevato per tratti di 5 cm di s: mediana dello scostamento
        js_k = (sk / CELLA).astype(int)
        prof = np.full(ns, np.nan)
        for j in np.unique(js_k):
            prof[j] = np.median(dk[js_k == j])
        ok = ~np.isnan(prof)
        sm_ = (np.arange(ns) + 0.5) * CELLA
        # area della sezione: sagoma + integrale dello scostamento (approssimato sul tratto coperto)
        area_sag = 2 * sag.R * sag.h + math.pi * sag.R ** 2 / 2
        sovra = float(np.nansum(np.clip(prof, 0, None)) * CELLA)
        sotto = float(-np.nansum(np.clip(prof, None, 0)) * CELLA)
        # larghezze a 1 e 2 m e altezza in chiave
        def a_s(sv):
            j = int(sv / CELLA)
            vic = prof[max(0, j - 2):j + 3]
            return float(np.nanmedian(vic)) if np.any(~np.isnan(vic)) else np.nan
        largh = {q: 2 * sag.R + a_s(q) + a_s(sag.P - q) for q in (1.0, 2.0)}
        chiave_s = sag.h + math.pi * sag.R / 2
        righe.append({'progressiva_m': round(float(xk), 2), 'copertura': round(float(ok.mean()), 3),
                      'area_progetto_m2': round(area_sag, 3), 'area_rilevata_m2': round(area_sag + sovra - sotto, 3),
                      'sovrascavo_m2': round(sovra, 4), 'sottoscavo_m2': round(sotto, 4),
                      'max_sovrascavo_cm': round(100 * float(np.nanmax(prof)), 1) if ok.any() else None,
                      'max_sottoscavo_cm': round(100 * float(np.nanmin(prof)), 1) if ok.any() else None,
                      'larghezza_1m': round(largh[1.0], 3), 'larghezza_2m': round(largh[2.0], 3),
                      'altezza_chiave': round(sag.h + sag.R + a_s(chiave_s), 3), '_profilo': prof})
    with open(os.path.join(out, 'sezioni.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=[k for k in righe[0] if not k.startswith('_')], delimiter=';')
        w.writeheader()
        w.writerows([{k: v for k, v in r.items() if not k.startswith('_')} for r in righe])
    pubblici = [{k: v for k, v in f.items() if not k.startswith('_')} for f in difetti]
    with open(os.path.join(out, 'difetti.csv'), 'w', newline='') as f:
        if pubblici:
            w = csv.DictWriter(f, fieldnames=list(pubblici[0]), delimiter=';')
            w.writeheader()
            w.writerows(pubblici)

    # immagini: sviluppata
    font = ImageFont.truetype('DejaVuSans.ttf', 22)
    piccolo = ImageFont.truetype('DejaVuSans.ttf', 16)
    img = colore(np.nan_to_num(griglia.T[::-1], nan=0))
    img[np.isnan(griglia.T[::-1])] = (200, 200, 200)
    img[impianti.T[::-1]] = (90, 90, 90)
    scala = 4
    sv = Image.fromarray(img).resize((nx * scala, ns * scala), Image.NEAREST)
    margine_s, margine_b = 140, 70
    tela = Image.new('RGB', (sv.width + margine_s + 30, sv.height + margine_b + 60), 'white')
    tela.paste(sv, (margine_s, 50))
    dr = ImageDraw.Draw(tela)
    dr.text((margine_s, 10), f'Sviluppata degli scostamenti dalla sagoma (rosso sovrascavo, blu sottoscavo, '
            f'scala +-12 cm; grigio chiaro: non rilevato; grigio scuro: impianti)', fill='black', font=font)
    for xk in range(0, int(Lx) + 1, 5):
        u = margine_s + xk / CELLA * scala
        dr.line([(u, 50 + sv.height), (u, 58 + sv.height)], fill='black', width=2)
        dr.text((u - 18, 62 + sv.height), f'{xk} m', fill='black', font=piccolo)
    for sv_, etichetta in ((0, 'piede dx'), (sag.h, 'imposta dx'), (sag.h + math.pi * sag.R / 2, 'chiave'),
                           (sag.P - sag.h, 'imposta sx'), (sag.P, 'piede sx')):
        v = 50 + (ns - sv_ / CELLA) * scala
        dr.line([(margine_s - 8, v), (margine_s, v)], fill='black', width=2)
        dr.text((10, v - 10), etichetta, fill='black', font=piccolo)
    for f in difetti:
        u0 = margine_s + f['da_progressiva'] / CELLA * scala
        u1 = margine_s + f['a_progressiva'] / CELLA * scala
        v0 = 50 + (ns - f['a_s'] / CELLA) * scala
        v1 = 50 + (ns - f['da_s'] / CELLA) * scala
        dr.rectangle([u0, v0, u1, v1], outline=(0, 0, 0), width=2)
        dr.text((u0, v0 - 20), f"{f['id']} {f['scostamento_max_cm']:+.0f}", fill='black', font=piccolo)
    tela.save(os.path.join(out, 'sviluppata_scostamenti.png'))

    # sezioni: DXF (ogni 5 m e ai difetti) e foglio PNG
    dxf = Dxf()
    dxf.strato('PROGETTO', 1)
    dxf.strato('RILIEVO', 5)
    dxf.strato('TESTI', 7)
    scelte = [r for r in righe if abs((r['progressiva_m'] + a.passo / 2) % 5) < a.passo / 2 + 1e-6]
    for f in difetti:
        r = min(righe, key=lambda r: abs(r['progressiva_m'] - f['progressiva_m']))
        if r not in scelte:
            scelte.append(r)
    scelte.sort(key=lambda r: r['progressiva_m'])
    colonne = 4
    passo_x, passo_y = 2 * sag.R + 3, sag.h + sag.R + 3
    W_, H_ = 420, 380
    foglio = Image.new('RGB', (colonne * W_, ((len(scelte) + colonne - 1) // colonne) * H_), 'white')
    dfg = ImageDraw.Draw(foglio)
    sp_ = (np.arange(ns) + 0.5) * CELLA
    for k, r in enumerate(scelte):
        ox, oy = (k % colonne) * passo_x, -(k // colonne) * passo_y
        prog = sag.yz[np.clip(np.searchsorted(sag.s, sp_), 0, len(sag.s) - 1)]
        dxf.polilinea([(p[0] + ox, p[1] + oy) for p in prog], 'PROGETTO')
        prof = r['_profilo']
        ok = ~np.isnan(prof)
        idx = np.clip(np.searchsorted(sag.s, sp_), 0, len(sag.s) - 1)
        mis = sag.yz[idx] + prof[:, None] * sag.n[idx]
        # tratti continui della sezione rilevata
        tratti, corrente = [], []
        for j in range(ns):
            if ok[j]:
                corrente.append(mis[j])
            elif corrente:
                tratti.append(corrente)
                corrente = []
        if corrente:
            tratti.append(corrente)
        for t_ in tratti:
            if len(t_) > 1:
                dxf.polilinea([(p[0] + ox, p[1] + oy) for p in t_], 'RILIEVO')
        dxf.testo((ox - sag.R, oy - 0.8), 0.25, f"Pk {r['progressiva_m']:.2f}  sovra {r['max_sovrascavo_cm']} cm  "
                  f"sotto {r['max_sottoscavo_cm']} cm", 'TESTI')
        # immagine: scostamenti ingranditi x5 per vederli
        cx, cy = (k % colonne) * W_ + W_ / 2, (k // colonne) * H_ + H_ - 50
        sc_ = 50
        def px(p, esagera=None):
            return (cx + p[0] * sc_, cy - p[1] * sc_)
        dfg.line([px(p) for p in prog], fill=(220, 40, 40), width=2)
        es = sag.yz[idx] + 5 * prof[:, None] * sag.n[idx]
        for t_ in np.split(np.arange(ns), np.nonzero(~ok)[0]):
            t_ = [j for j in t_ if ok[j]]
            if len(t_) > 1:
                dfg.line([px(es[j]) for j in t_], fill=(30, 60, 200), width=2)
        dfg.text((cx - 190, (k // colonne) * H_ + 8), f"Pk {r['progressiva_m']:.2f} m: sovra {r['max_sovrascavo_cm']}, "
                 f"sotto {r['max_sottoscavo_cm']} cm", fill='black', font=piccolo)
    dxf.salva(os.path.join(out, 'sezioni.dxf'))
    ImageDraw.Draw(foglio).text((10, foglio.height - 24), 'rosso: sagoma di progetto; blu: sezione rilevata '
                                '(scostamenti ingranditi 5 volte)', fill='black', font=piccolo)
    foglio.save(os.path.join(out, 'sezioni.png'))

    # convergenze lungo la galleria
    Wc, Hc = 1600, 600
    graf = Image.new('RGB', (Wc, Hc), 'white')
    dg = ImageDraw.Draw(graf)
    serie = [('larghezza_1m', 2 * sag.R, (200, 40, 40), 'larghezza a 1 m'),
             ('larghezza_2m', 2 * sag.R, (40, 120, 40), 'larghezza a 2 m'),
             ('altezza_chiave', sag.h + sag.R, (40, 60, 200), 'altezza in chiave')]
    def gx(v):
        return 80 + v / Lx * (Wc - 120)
    def gy(v):
        return Hc / 2 - v * 100 / 0.10 * 2.4          # +-10 cm su +-240 px
    dg.line([(80, Hc / 2), (Wc - 40, Hc / 2)], fill='black')
    for cm in (-10, -5, 5, 10):
        dg.line([(80, gy(cm / 100)), (Wc - 40, gy(cm / 100))], fill=(220, 220, 220))
        dg.text((20, gy(cm / 100) - 8), f'{cm:+d} cm', fill='black', font=piccolo)
    for k, (chiave_, prog_v, col, etich) in enumerate(serie):
        pts = [(gx(r['progressiva_m']), gy(r[chiave_] - prog_v)) for r in righe if not np.isnan(r[chiave_])]
        if len(pts) > 1:
            dg.line(pts, fill=col, width=3)
        dg.text((100 + 300 * k, 10), etich, fill=col, font=font)
    dg.text((100, Hc - 30), 'scarto dalla sagoma lungo la galleria (negativo: la sezione si chiude)', fill='black',
            font=piccolo)
    graf.save(os.path.join(out, 'convergenze.png'))

    # modello IFC (come rilievo.py): sagoma di progetto (solido estruso lungo l'asse, trasparente), rivestimento
    # rilevato (superficie a celle da 25 cm) e un oggetto per ogni difetto, con le misure nelle proprieta'
    ifc = Ifc(progetto=f'Rilievo galleria {os.path.basename(run)}', edificio='Galleria', piano='Rilievo')
    sp = np.linspace(0, sag.P, 121)
    contorno = [(float(q[0]), float(q[1])) for q in sag.yz[np.clip(np.searchsorted(sag.s, sp), 0, len(sag.s) - 1)]]
    ifc.profilo_estruso('Sagoma di progetto', contorno, (0, 0, 0), (1, 0, 0), Lx,
                        proprieta={'Tipo': 'sagoma di progetto', 'Larghezza_m': 2 * sag.R,
                                   'AltezzaChiave_m': sag.h + sag.R, 'Lunghezza_m': Lx},
                        colore=(0.85, 0.3, 0.3), trasparente=True)

    def punto3d(xv, sv_, dv, rientro=0.0):
        j = np.clip(np.searchsorted(sag.s, sv_), 0, len(sag.s) - 1)
        q = sag.yz[j] + (dv - rientro)[..., None] * sag.n[j]
        return np.stack([xv, q[..., 0], q[..., 1]], -1)
    b = 5                                                   # celle da 25 cm
    gb = griglia[:nx // b * b, :ns // b * b].reshape(nx // b, b, ns // b, b)
    gm = np.nanmedian(gb.transpose(0, 2, 1, 3).reshape(nx // b, ns // b, -1), axis=2)
    xi = (np.arange(nx // b) + 0.5) * b * CELLA
    si = (np.arange(ns // b) + 0.5) * b * CELLA
    XI, SI = np.meshgrid(xi, si, indexing='ij')
    Vr = punto3d(XI, SI, np.nan_to_num(gm, nan=0.0)).reshape(-1, 3)
    nsb = ns // b
    tri = []
    for i in range(nx // b - 1):
        for j in range(nsb - 1):
            if not np.isnan(gm[i:i + 2, j:j + 2]).any():
                v0 = i * nsb + j
                tri += [(v0, v0 + 1, v0 + nsb), (v0 + 1, v0 + nsb + 1, v0 + nsb)]
    if tri:
        ifc.generico('Rivestimento rilevato', Vr, np.array(tri),
                     proprieta={'Copertura': round(coperta, 4), 'ScostamentoMediano_cm': round(100 * float(np.nanmedian(np.abs(griglia))), 2),
                                'Fonte': 'drone, lidar Mid-360'}, colore=(0.72, 0.72, 0.7))
    for f in difetti:
        ci, cj = f['_celle']
        x0c, s0c = ci * CELLA, cj * CELLA
        dv = griglia[ci, cj]
        angoli = [(x0c, s0c), (x0c + CELLA, s0c), (x0c + CELLA, s0c + CELLA), (x0c, s0c + CELLA)]
        V4 = np.stack([punto3d(ax_, as_, dv, rientro=0.01) for ax_, as_ in angoli], 1).reshape(-1, 3)
        base = np.arange(len(ci)) * 4
        F4 = np.concatenate([np.stack([base, base + 1, base + 2], 1), np.stack([base, base + 2, base + 3], 1)])
        col = {'sovrascavo': (0.85, 0.15, 0.15), 'sottoscavo': (0.15, 0.3, 0.85), 'nicchia': (0.95, 0.6, 0.1),
               'impianto lineare': (0.5, 0.5, 0.5)}[f['tipo']]
        ifc.generico(f"{f['id']} {f['tipo']}", V4, F4, proprieta={k: v for k, v in f.items() if not k.startswith('_')},
                     colore=col)
    ifc.salva(os.path.join(out, 'galleria.ifc'))
    riep = {'run': os.path.basename(run), 'sagoma': p_sag, 'punti_rivestimento': int(len(x)),
            'sviluppata_coperta': round(coperta, 4), 'sezioni': len(righe), 'difetti': pubblici,
            'volume_sovrascavo_m3': round(float(np.nansum(np.clip(griglia, 0, None))) * CELLA ** 2, 3),
            'volume_sottoscavo_m3': round(float(-np.nansum(np.clip(griglia, None, 0))) * CELLA ** 2, 3),
            'scostamento_mediano_cm': round(100 * float(np.nanmedian(np.abs(griglia))), 2),
            'impianti_m2': round(float(impianti.sum()) * CELLA ** 2, 2), 'correzione_quota': correzione}
    # 6. contro la verita'
    if 'difetti' in progetto:
        trovati = []
        for v in progetto['difetti']:
            if v['tipo'] == 'convergenza':
                vic = [r for r in righe if abs(r['progressiva_m'] - v['x']) < 1.0]
                misura = float(np.nanmin([r['larghezza_1m'] - 2 * sag.R for r in vic])) / 2 if vic else None
                trovati.append({'id': v['id'], 'tipo': v['tipo'], 'x_vero': v['x'], 'ampiezza_vera_cm': 100 * v['ampiezza'],
                                'misurata_cm': round(100 * misura, 1) if misura is not None else None})
                continue
            cand = [f for f in difetti if f['tipo'] == v['tipo'] and abs(f['progressiva_m'] - v['x']) < 1.5
                    and abs(f['s_m'] - v['s']) < 1.5]
            f = max(cand, key=lambda f: abs(f['scostamento_max_cm']), default=None)
            trovati.append({'id': v['id'], 'tipo': v['tipo'], 'x_vero': round(v['x'], 2), 's_vero': round(v['s'], 2),
                            'ampiezza_vera_cm': round(100 * v['ampiezza'], 1), 'trovato': f['id'] if f else None,
                            'errore_posizione_m': round(math.hypot(f['progressiva_m'] - v['x'], f['s_m'] - v['s']), 2) if f else None,
                            'ampiezza_misurata_cm': f['scostamento_max_cm'] if f else None})
        nicchie = [{'id': n_['id'], 'trovata': any(f['tipo'] == 'nicchia' and n_['x0'] - 0.5 < f['progressiva_m'] < n_['x1'] + 0.5
                                                    for f in difetti)} for n_ in progetto.get('nicchie', [])]
        noti = [(v['x'], v.get('s')) for v in progetto['difetti']] + \
               [((n_['x0'] + n_['x1']) / 2, (n_['s0'] + n_['s1']) / 2) for n_ in progetto.get('nicchie', [])]
        lampade = [i['x'] for i in progetto.get('impianti', []) if i.get('tipo') == 'lampada']
        falsi = [f['id'] for f in difetti if f['tipo'] != 'impianto lineare'
                 and not any(abs(f['progressiva_m'] - x_) < 2 for x_, _ in noti)
                 and not any(abs(f['progressiva_m'] - x_) < 0.6 and f['zona'] in ('chiave', 'calotta') for x_ in lampade)]
        riep['verita'] = {'difetti': trovati, 'nicchie': nicchie, 'zone_non_spiegate': falsi}
        print('[galleria] contro la verita\': ' + '; '.join(
            f"{t['id']} {t['tipo']} {t.get('ampiezza_vera_cm')} cm -> "
            + (f"{t.get('trovato')} {t.get('ampiezza_misurata_cm')} cm a {t.get('errore_posizione_m')} m"
               if t['tipo'] != 'convergenza' else f"{t.get('misurata_cm')} cm") for t in trovati)
              + f"; nicchie {sum(n_['trovata'] for n_ in nicchie)}/{len(nicchie)}; zone non spiegate {falsi}", flush=True)
    riep['secondi'] = round(time.time() - t0, 1)
    json.dump(riep, open(os.path.join(out, 'riepilogo.json'), 'w'), indent=1)
    with open(os.path.join(out, 'rapporto.md'), 'w') as f:
        f.write(f"# Rilievo della galleria ({os.path.basename(run)})\n\n"
                f"- {len(x)} punti del rivestimento; sviluppata a {100 * CELLA:.0f} cm coperta al {100 * coperta:.1f}%; "
                f"scostamento mediano dalla sagoma {riep['scostamento_mediano_cm']} cm.\n"
                f"- Volumi: sovrascavo {riep['volume_sovrascavo_m3']} m3, sottoscavo {riep['volume_sottoscavo_m3']} m3.\n"
                f"- {len(difetti)} zone oltre +-{100 * a.soglia:.0f} cm (difetti.csv); {len(righe)} sezioni ogni "
                f"{a.passo:g} m (sezioni.csv, sezioni.dxf).\n")
        for d_ in difetti:
            f.write(f"  - {d_['id']} {d_['tipo']} alla progressiva {d_['progressiva_m']} m, {d_['zona']}: "
                    f"{d_['scostamento_max_cm']:+.1f} cm, {d_['area_m2']} m2, {d_['volume_m3']} m3\n")
    print(f'[galleria] fatto in {time.time() - t0:.0f} s: {out}', flush=True)


if __name__ == '__main__':
    main()
