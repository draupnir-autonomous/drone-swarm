#!/usr/bin/env python3
"""DALLA NUVOLA AL MODELLO: IL RILIEVO DI UNA STRUTTURA (16 dicembre 2026, fase R1 di PIANO_RILIEVI.md; l'utente
vuole col drone "l'output che ottengono loro" [Moving Atoms, scan to BIM] in cantieri, gallerie, industrie, dighe).

Dai punti del lidar della missione (grezzi/raffinata/punti.npz se c'e', altrimenti grezzi/punti.npz: centri dei
voxel e direzione da cui sono stati visti) ricava gli ELEMENTI della struttura e li consegna come modello:
  1. normali dei punti a --voxel (2 cm), girate verso il lato da cui il lidar li ha visti (lo spazio libero);
  2. pavimento e soffitto: i piani orizzontali piu' estesi (il piu' esteso rivolto in su, e in giu');
  3. pareti: le direzioni verticali dominanti (istogramma delle normali); per ognuna le facce piane (picchi della
     distanza lungo la normale) spezzate dove si interrompono; poi, ogni 5 cm lungo la direzione, una faccia
     rivolta in un verso e la prima rivolta nell'altro entro 4-60 cm sono le due facce di una parete (spessore
     MISURATO); una faccia senza compagna da' una parete con lo spessore DEDOTTO (la mediana dei misurati), e lo
     si dice. Le parti consecutive con le stesse facce diventano un elemento; i doppioni (le testate delle pareti
     viste dall'altra direzione) si tolgono;
  4. pilastri: pareti corte (< 0.8 m) e isolate;
  5. scostamenti: distanza di OGNI punto della nuvola (non di quelli ridotti) dal modello: quanti entro 1, 2.5 e
     5 cm (Moving Atoms: "98.8% entro 25 mm"), per ogni elemento media e 95esimo percentile, mappa di calore;
  6. uscite in <run>/rilievo/: modello.ifc (oggetti IFC4 con misure, quantita' e scostamenti), modello_scostamenti.ifc
     (gli stessi colorati per scostamento), modello.ply, pianta.dxf e pianta.png (sezione a --quota_pianta: punti
     del lidar e pareti), scostamenti_*.png e scostamenti.ply, computo.csv, elementi.json, rapporto.md,
     riepilogo.json;
  7. in simulazione, contro la verita' del mondo (rel_mondo.sdf: i parallelepipedi di collisione alti piu' di 1 m):
     impronta delle pareti vere ritrovata, spessori e altezze.
Uso: rilievo.py <run> [--voxel 0.02] [--quota_pianta 1.2] [--uscita DIR] [--punti file.npz] [--max_punti 8000000]
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw, ImageFont

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from disegno_esatto import disegna_punti, guarda, intrinseca  # noqa: E402
from rilievo_dxf import Dxf  # noqa: E402
from rilievo_ifc import Ifc  # noqa: E402

PASSO = 0.05            # m, passo lungo le pareti per accoppiare le facce
SPESSORE_MIN, SPESSORE_MAX = 0.04, 0.60


def picchi(h, altezza, distanza):
    """Massimi locali di h alti almeno 'altezza', a 'distanza' bin l'uno dall'altro (vince il piu' alto). Senza
    scipy: quella di sistema e' compilata per numpy 1 e qui c'e' numpy 2 (~/.local)."""
    k = np.nonzero((h[1:-1] >= h[:-2]) & (h[1:-1] >= h[2:]) & (h[1:-1] >= altezza))[0] + 1
    presi = []
    for j in k[np.argsort(-h[k], kind='stable')]:
        if all(abs(j - i) >= distanza for i in presi):
            presi.append(j)
    return np.array(sorted(presi), int)


def leggi_zona(run):
    z = {}
    try:
        for m in re.finditer(r'zona\.(min|max)_(x|y|z):\s*(-?[\d.]+)', open(os.path.join(run, 'rel_config.yaml')).read()):
            z[m.group(1) + m.group(2)] = float(m.group(3))
    except OSError:
        pass
    return z if len(z) == 6 else None


def carica(run, file):
    p = file or next((os.path.join(run, 'grezzi', x) for x in ('raffinata/punti.npz', 'punti.npz')
                      if os.path.exists(os.path.join(run, 'grezzi', x))), None)
    if p is None:
        sys.exit('[rilievo] nessuna nuvola: grezzi/punti.npz (POSTPRODUZIONE=1)')
    d = np.load(p)
    return d['centri'], d['direzioni'], p


# --- facce e pareti ---------------------------------------------------------------------------------------------

def direzioni_verticali(N, quota_min=0.025):
    """Direzioni orizzontali dominanti delle normali delle superfici verticali (angoli in [0, pi)). Solo veri
    massimi (entro +-6 gradi) con almeno quota_min dei punti verticali entro +-2 gradi: con le normali rumorose le
    code del picco principale davano direzioni finte a +-9 gradi (cubicle_office, 16 dicembre 2026)."""
    th = np.arctan2(N[:, 1], N[:, 0]) % np.pi
    h, _ = np.histogram(th, bins=360, range=(0, np.pi))
    h = np.convolve(np.r_[h[-4:], h, h[:4]], np.ones(9), 'same')[4:-4].astype(float)    # punti entro +-2 gradi
    originale = h.copy()
    trovate = []
    while len(trovate) < 8:
        k = int(np.argmax(h))
        if h[k] < quota_min * len(th):                     # almeno quota_min dei punti verticali
            break
        if originale[k] < max(originale[(k + j) % 360] for j in range(-12, 13)):    # una spalla, non un picco
            h[k] = 0
            continue
        phi0 = (k + 0.5) * np.pi / 360
        d = (th - phi0 + np.pi / 2) % np.pi - np.pi / 2
        vicini = np.abs(d) < np.radians(4)
        phi = (0.5 * math.atan2(np.sin(2 * th[vicini]).mean(), np.cos(2 * th[vicini]).mean())) % np.pi
        trovate.append(phi)
        for j in range(-30, 31):                           # +-15 gradi tolti
            h[(k + j) % 360] = 0
    return trovate


def facce_di(P, N, phi, min_punti, voxel):
    """Facce piane verticali con la normale lungo +-phi: [(segno, s, a0, a1, z0, z1, punti)]."""
    n2 = np.array([math.cos(phi), math.sin(phi)])
    u2 = np.array([-math.sin(phi), math.cos(phi)])
    th = np.arctan2(N[:, 1], N[:, 0])
    d = (th - phi + np.pi / 2) % np.pi - np.pi / 2
    sel = np.nonzero(np.abs(d) < np.radians(6))[0]
    s = P[sel, :2] @ n2
    sg = np.sign(N[sel, :2] @ n2)
    facce = []
    for segno in (-1, 1):
        m = sg == segno
        ss, idx = s[m], sel[m]
        if len(ss) < min_punti:
            continue
        bordi = np.arange(ss.min() - 0.02, ss.max() + 0.03, 0.01)
        h, _ = np.histogram(ss, bordi)
        hs = np.convolve(h, [1, 1, 1], 'same')
        for k in picchi(hs, min_punti / 3, 3):
            s0 = 0.5 * (bordi[k] + bordi[k + 1])
            vic = np.abs(ss - s0) < 0.02
            if vic.sum() < min_punti:
                continue
            s0 = float(np.median(ss[vic]))
            dentro = np.nonzero(np.abs(ss - s0) < 0.015)[0]
            a = P[idx[dentro], :2] @ u2
            zz = P[idx[dentro], 2]
            # colonne da 5 cm lungo la faccia: c'e' superficie dove almeno un quarto dell'altezza della faccia
            # ha punti (celle da 5 cm). Punti radi allineati per caso (fino a 9 m con 60 punti al m2 contro i
            # ~2500 di una parete vera, cubicle_office 16 dicembre 2026) non fanno una faccia.
            ca = np.floor(a / 0.05).astype(np.int64)
            cz = np.floor(zz / 0.05).astype(np.int64)
            celle = np.unique(np.stack([ca, cz], 1), axis=0)
            col, pieni = np.unique(celle[:, 0], return_counts=True)
            alt = max(1, int(np.ceil((np.percentile(zz, 99.5) - np.percentile(zz, 0.5)) / 0.05)))
            buone = col[pieni >= 0.25 * alt]
            if len(buone) == 0:
                continue
            tagli = np.nonzero(np.diff(buone) > 5)[0]
            for gruppo in np.split(buone, tagli + 1):
                if len(gruppo) < 3:
                    continue
                m_ = (ca >= gruppo[0]) & (ca <= gruppo[-1])
                if m_.sum() < min_punti / 2:
                    continue
                aa, z_ = a[m_], zz[m_]
                a0, a1 = gruppo[0] * 0.05, (gruppo[-1] + 1) * 0.05
                if a1 - a0 < 0.12:
                    continue
                z0, z1 = np.percentile(z_, [0.5, 99.5])
                facce.append({'segno': segno, 's': s0, 'a0': float(a0), 'a1': float(a1), 'z0': float(z0),
                              'z1': float(z1), 'punti': idx[dentro[m_]]})
    return facce, n2, u2


def pareti_da_facce(facce, phi, n2, u2, spessore_dedotto):
    """Scansione lungo la direzione: a ogni passo le facce presenti, accoppiate in pareti."""
    if not facce:
        return []
    a_min = min(f['a0'] for f in facce)
    a_max = max(f['a1'] for f in facce)
    aperte, chiuse = [], []
    for a in np.arange(a_min, a_max + PASSO, PASSO):
        attive = sorted([f for f in facce if f['a0'] - PASSO / 2 <= a <= f['a1'] + PASSO / 2], key=lambda f: f['s'])
        corpi, usate = [], set()
        for i, f in enumerate(attive):
            if f['segno'] > 0 or i in usate:
                continue
            for j in range(i + 1, len(attive)):
                g = attive[j]
                T = g['s'] - f['s']
                if T > SPESSORE_MAX:
                    break
                if g['segno'] > 0 and T >= SPESSORE_MIN and j not in usate:
                    corpi.append((f['s'], g['s'], True, f, g))
                    usate.update((i, j))
                    break
        for i, f in enumerate(attive):
            if i in usate:
                continue
            if f['segno'] < 0:
                corpi.append((f['s'], f['s'] + spessore_dedotto, False, f, None))
            else:
                corpi.append((f['s'] - spessore_dedotto, f['s'], False, None, f))
        estese = set()          # una parete prende al piu' un tratto per passo
        for s1, s2, misurato, f, g in corpi:
            trovata = None
            for w in aperte:
                if id(w) not in estese and w['fine'] >= a - 2.5 * PASSO and (
                        (f is not None and abs(w['s1'] - s1) < 0.02) or (g is not None and abs(w['s2'] - s2) < 0.02)):
                    trovata = w
                    break
            if trovata is None:
                trovata = {'inizio': a, 'campioni': [], 'facce': set(), 's1': s1, 's2': s2}
                aperte.append(trovata)
            estese.add(id(trovata))
            trovata['fine'] = a
            trovata['campioni'].append((s1, s2, misurato))
            if misurato:
                trovata['s1'], trovata['s2'] = s1, s2
            for x in (f, g):
                if x is not None:
                    trovata['facce'].add(id(x))
        for w in aperte:
            if w['fine'] < a - 2.5 * PASSO:
                chiuse.append(w)
        aperte = [w for w in aperte if w['fine'] >= a - 2.5 * PASSO]
    chiuse += aperte
    per_id = {id(f): f for f in facce}
    pareti = []
    for w in chiuse:
        c = np.array([(s1, s2) for s1, s2, m in w['campioni'] if m])
        misurato = len(c) / len(w['campioni'])
        if len(c):
            s1, s2 = np.median(c[:, 0]), np.median(c[:, 1])
        else:
            c = np.array([(s1, s2) for s1, s2, m in w['campioni']])
            s1, s2 = np.median(c[:, 0]), np.median(c[:, 1])
        ff = [per_id[i] for i in w['facce']]
        lun = w['fine'] - w['inizio'] + PASSO
        # lato visibile (per le pareti senza la faccia opposta): faccia rivolta in -n -> il corpo e' verso +n
        meno = sum(f['segno'] < 0 for f in ff)
        verso = 1 if meno >= len(ff) - meno else -1
        pareti.append({'phi': phi, 'n': n2, 'u': u2, 's': float(0.5 * (s1 + s2)), 'spessore': float(s2 - s1),
                       'a0': float(w['inizio'] - PASSO / 2), 'a1': float(w['inizio'] - PASSO / 2 + lun),
                       'z0': float(min(f['z0'] for f in ff)), 'z1': float(max(f['z1'] for f in ff)),
                       'misurato': float(misurato), 'punti': int(sum(len(f['punti']) for f in ff)),
                       'faccia': float(s1 if verso > 0 else s2), 'verso': verso, 'spessore_da': (
                           'due facce' if misurato > 0.5 else 'dedotto')})
    return pareti


def spessore_dalle_testate(p, testate):
    """Parete vista da un lato solo: se a un'estremita' si vede la testata (faccia corta perpendicolare, rivolta
    verso l'esterno della parete), la sua larghezza e' lo spessore."""
    n, u = p['n'], p['u']
    trovati = []
    for a_, fuori in ((p['a0'], -1), (p['a1'], 1)):
        E = p['faccia'] * n + a_ * u
        for A, B, normale in testate:
            if normale @ (fuori * u) < 0.95:
                continue
            for X, Y in ((A, B), (B, A)):
                if np.linalg.norm(X - E) < 0.07:
                    T = (Y - E) @ n * p['verso']
                    if SPESSORE_MIN <= T <= SPESSORE_MAX and abs((Y - E) @ u) < 0.07:
                        trovati.append(T)
    return float(np.median(trovati)) if trovati else None


def impronta(p, res, origine, forma):
    """Pixel (indici piatti) dell'impronta rettangolare di una parete su una griglia."""
    n, u = p['n'], p['u']
    c = [p['s'] * n + p['a0'] * u, p['s'] * n + p['a1'] * u]
    h = p['spessore'] / 2
    angoli = np.array([c[0] - h * n, c[1] - h * n, c[1] + h * n, c[0] + h * n])
    lo = np.floor((angoli.min(0) - origine) / res).astype(int)
    hi = np.ceil((angoli.max(0) - origine) / res).astype(int)
    lo = np.maximum(lo, 0)
    hi = np.minimum(hi, np.array(forma[::-1]) - 1)
    if np.any(hi < lo):
        return np.zeros(0, np.int64)
    xs, ys = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1))
    q = origine + (np.stack([xs.ravel(), ys.ravel()], 1) + 0.5) * res
    s = q @ n - p['s']
    a = q @ u
    dentro = (np.abs(s) <= h + 1e-9) & (a >= p['a0']) & (a <= p['a1'])
    return (ys.ravel()[dentro] * forma[1] + xs.ravel()[dentro]).astype(np.int64)


def togli_doppioni(pareti, res, origine, forma):
    """Dalla piu' lunga: una parete gia' coperta per oltre il 60% da quelle tenute e' un doppione."""
    occupato = np.zeros(forma[0] * forma[1], bool)
    tenute = []
    for p in sorted(pareti, key=lambda p: -(p['a1'] - p['a0']) * (1 + p['misurato'])):
        pix = impronta(p, res, origine, forma)
        if len(pix) == 0 or occupato[pix].mean() > 0.6:
            continue
        occupato[pix] = True
        p['pixel'] = pix
        tenute.append(p)
    return tenute, occupato


# --- verita' del mondo simulato -----------------------------------------------------------------------------------

def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def posa(el):
    q = el.find('pose')
    v = [float(x) for x in q.text.split()] if q is not None and q.text else [0.0] * 6
    T = np.eye(4)
    T[:3, :3] = rpy(*v[3:6])
    T[:3, 3] = v[:3]
    return T


def scatole_vere(sdf, altezza_min=1.0):
    """Parallelepipedi di collisione del mondo (centro, rotazione, lati) alti piu' di altezza_min."""
    scatole = []
    for m in ET.parse(sdf).getroot().iter('model'):
        Tm = posa(m)
        for li in m.findall('link'):
            Tl = Tm @ posa(li)
            for c in li.findall('collision'):
                b = c.find('geometry/box/size')
                if b is None:
                    continue
                lati = np.array([float(x) for x in b.text.split()])
                T = Tl @ posa(c)
                if lati[2] * abs(T[2, 2]) >= altezza_min:
                    scatole.append((T, lati))
    return scatole


def impronta_vera(scatole, res, origine, forma):
    occ = np.zeros(forma[0] * forma[1], bool)
    ys, xs = np.mgrid[0:forma[0], 0:forma[1]]
    for T, lati in scatole:
        c = T[:3, 3]
        R = T[:3, :3]
        h = lati / 2
        r = abs(R[:2, 0]) * h[0] + abs(R[:2, 1]) * h[1]
        lo = np.maximum(np.floor((c[:2] - r - origine) / res).astype(int), 0)
        hi = np.minimum(np.ceil((c[:2] + r - origine) / res).astype(int), np.array(forma[::-1]) - 1)
        if np.any(hi < lo):
            continue
        sx, sy = xs[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1], ys[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1]
        q = origine + (np.stack([sx.ravel(), sy.ravel()], 1) + 0.5) * res - c[:2]
        loc = q @ R[:2, :2]
        dentro = (np.abs(loc[:, 0]) <= h[0]) & (np.abs(loc[:, 1]) <= h[1])
        occ[(sy.ravel()[dentro] * forma[1] + sx.ravel()[dentro])] = True
    return occ


# --- modello ------------------------------------------------------------------------------------------------------

def scatola(centro, R, lati):
    m = o3d.geometry.TriangleMesh.create_box(*lati)
    m.translate(-np.asarray(lati) / 2)
    m.rotate(R, center=(0, 0, 0))
    m.translate(centro)
    return m


def mesh_parete(p):
    R = np.column_stack([np.r_[p['n'], 0], np.r_[p['u'], 0], [0, 0, 1]])      # n x u = z: rotazione propria
    c2 = p['s'] * p['n'] + 0.5 * (p['a0'] + p['a1']) * p['u']
    return scatola([c2[0], c2[1], 0.5 * (p['z0'] + p['z1'])], R, [p['spessore'], p['a1'] - p['a0'], p['z1'] - p['z0']])


def colore_scostamento(d):
    """0 -> blu, 1 cm -> verde, 2.5 cm -> giallo, >= 5 cm -> rosso (0-255)."""
    x = np.clip(np.atleast_1d(np.asarray(d, float)) / 0.05, 0, 1)
    tappe = np.array([0, 0.2, 0.5, 1.0])
    colori = np.array([[40, 80, 220], [40, 190, 90], [245, 210, 40], [220, 40, 40]], float)
    return np.stack([np.interp(x, tappe, colori[:, k]) for k in range(3)], 1).astype(np.uint8)


def disegna_modello(scena, tavola, K, E, W, H, sfondo=(255, 255, 255)):
    """Il modello visto dalla telecamera (K, E): raggi sulla scena, colore dell'elemento colpito (tavola[id della
    geometria]) ombreggiato con una luce dall'alto."""
    raggi = o3d.t.geometry.RaycastingScene.create_rays_pinhole(o3d.core.Tensor(K), o3d.core.Tensor(E), W, H)
    r = scena.cast_rays(raggi)
    g = r['geometry_ids'].numpy()
    nrm = r['primitive_normals'].numpy()
    colpito = g != o3d.t.geometry.RaycastingScene.INVALID_ID
    luce = np.array([0.35, 0.25, 0.9])
    luce /= np.linalg.norm(luce)
    img = np.empty((H, W, 3), np.float32)
    img[:] = sfondo
    ombra = 0.35 + 0.65 * np.abs(nrm @ luce)
    img[colpito] = np.asarray(tavola, np.float32)[g[colpito]] * ombra[colpito][:, None]
    return np.clip(img, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--punti', default=None, help='nuvola .npz (centri, direzioni); di serie quella della run')
    ap.add_argument('--voxel', type=float, default=0.02)
    ap.add_argument('--quota_pianta', type=float, default=1.2)
    ap.add_argument('--spessore_dedotto', type=float, default=None,
                    help='spessore delle pareti viste da un lato solo e senza testata (di serie: il piu\' piccolo misurato, <= 25 cm)')
    ap.add_argument('--max_punti', type=int, default=8_000_000, help='punti per gli scostamenti (a caso)')
    ap.add_argument('--uscita', default=None)
    a = ap.parse_args()
    run = a.run.rstrip('/')
    out = a.uscita or os.path.join(run, 'rilievo')
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    riep = {'run': os.path.basename(run)}

    # 1. punti e normali
    C, D, sorgente = carica(run, a.punti)
    z = leggi_zona(run)
    if z:
        m = ((C[:, 0] >= z['minx']) & (C[:, 0] <= z['maxx']) & (C[:, 1] >= z['miny']) & (C[:, 1] <= z['maxy'])
             & (C[:, 2] >= z['minz']) & (C[:, 2] <= z['maxz']))
        C, D = C[m], D[m]
    print(f'[rilievo] {len(C)} punti da {sorgente} ({time.time() - t0:.0f} s)', flush=True)
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(C.astype(np.float64)))
    pc.normals = o3d.utility.Vector3dVector(D.astype(np.float64))
    pd = pc.voxel_down_sample(a.voxel)
    del pc
    P = np.asarray(pd.points).copy()
    vista = np.asarray(pd.normals).copy()
    pd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=4 * a.voxel, max_nn=50))
    N = np.asarray(pd.normals).copy()
    N[np.einsum('ij,ij->i', N, vista) < 0] *= -1
    print(f'[rilievo] {len(P)} punti a {100 * a.voxel:.0f} cm con le normali ({time.time() - t0:.0f} s)', flush=True)
    area_punto = a.voxel ** 2

    # 2. pavimento e soffitto
    def piano_orizzontale(sel):
        zz = P[sel, 2]
        if len(zz) < 1000:
            return None
        bordi = np.arange(zz.min() - 0.02, zz.max() + 0.03, 0.01)
        h, _ = np.histogram(zz, bordi)
        k = int(np.argmax(np.convolve(h, [1, 1, 1], 'same')))
        z0 = 0.5 * (bordi[k] + bordi[k + 1])
        vic = np.abs(zz - z0) < 0.03
        return float(np.median(zz[vic])), np.nonzero(sel)[0][vic]
    pav = piano_orizzontale(N[:, 2] > 0.9)
    sof = piano_orizzontale(N[:, 2] < -0.9)
    if sof is not None and len(sof[1]) * area_punto < 2.0:
        sof = None

    # 3. pareti
    vert = np.abs(N[:, 2]) < 0.15
    direzioni = direzioni_verticali(N[vert])
    print(f'[rilievo] direzioni delle pareti: {", ".join(f"{math.degrees(p):.1f}" for p in direzioni)} gradi', flush=True)
    min_punti = int(0.12 / area_punto)
    tutte_facce = []
    for phi in direzioni:
        f, n2, u2 = facce_di(P, N, phi, min_punti, a.voxel)
        tutte_facce.append((phi, f, n2, u2))
    # spessore dedotto: mediana degli spessori misurati in una prima passata
    misurati = []
    for phi, f, n2, u2 in tutte_facce:
        for p in pareti_da_facce(f, phi, n2, u2, 0.2):
            if p['misurato'] > 0.5:
                misurati.append(p['spessore'])
    # spessore dedotto: --spessore_dedotto, o lo spessore misurato piu' piccolo che ricorre (almeno due pareti),
    # al piu' 25 cm (tramezzi e pareti interne): meglio dire poco che inventare pareti grosse
    if a.spessore_dedotto:
        sp_dedotto = a.spessore_dedotto
    else:
        arr = np.round(np.array(misurati) / 0.05) * 0.05
        valori, conti = np.unique(arr, return_counts=True) if len(arr) else (np.array([]), np.array([]))
        ricorrenti = valori[conti >= 2]
        sp_dedotto = float(min(0.25, ricorrenti.min())) if len(ricorrenti) else 0.2
    pareti = []
    for phi, f, n2, u2 in tutte_facce:
        pareti += pareti_da_facce(f, phi, n2, u2, sp_dedotto)
    testate = []
    for phi, f, n2, u2 in tutte_facce:
        for x in f:
            if x['a1'] - x['a0'] <= SPESSORE_MAX + 0.05:
                testate.append((x['s'] * n2 + x['a0'] * u2, x['s'] * n2 + x['a1'] * u2, x['segno'] * n2))
    for p in pareti:
        if p['misurato'] <= 0.5:
            T = spessore_dalle_testate(p, testate)
            if T is not None:
                p['spessore'] = T
                p['s'] = p['faccia'] + p['verso'] * T / 2
                p['spessore_da'] = 'testata'
            else:
                p['spessore'] = sp_dedotto
                p['s'] = p['faccia'] + p['verso'] * sp_dedotto / 2
    pareti = [p for p in pareti if p['z1'] - p['z0'] >= 1.0 and p['a1'] - p['a0'] >= 0.1]
    res = 0.02
    xy = P[:, :2]
    origine = xy.min(0) - 1.0
    forma = tuple((np.ceil((xy.max(0) + 1.0 - origine) / res)).astype(int)[::-1])     # (righe, colonne)
    pareti, occupato = togli_doppioni(pareti, res, origine, forma)
    # pilastri: corti e isolati
    pilastri = []
    etichetta = np.full(forma[0] * forma[1], -1, np.int32)
    for i, p in enumerate(pareti):
        etichetta[p['pixel']] = i
    for i, p in enumerate(pareti):
        p['tipo'] = 'parete'
        if p['a1'] - p['a0'] < 0.8 and p['spessore'] > 0.12:
            r_, c_ = np.divmod(p['pixel'], forma[1])
            vicino = False
            for dr in (-3, 0, 3):
                for dc in (-3, 0, 3):
                    rr, cc = np.clip(r_ + dr, 0, forma[0] - 1), np.clip(c_ + dc, 0, forma[1] - 1)
                    e_ = etichetta[rr * forma[1] + cc]
                    vicino |= bool(((e_ >= 0) & (e_ != i)).any())
            if not vicino:
                p['tipo'] = 'pilastro'
                pilastri.append(p)
    for i, p in enumerate(sorted(pareti, key=lambda p: (p['tipo'], -(p['a1'] - p['a0'])))):
        p['id'] = f"{'P' if p['tipo'] == 'parete' else 'C'}{i + 1:03d}"
    n_par = sum(p['tipo'] == 'parete' for p in pareti)
    print(f'[rilievo] {n_par} pareti ({sum(p["a1"] - p["a0"] for p in pareti if p["tipo"] == "parete"):.1f} m, '
          f'spessore da due facce in {sum(p["spessore_da"] == "due facce" for p in pareti)}, dalle testate in '
          f'{sum(p["spessore_da"] == "testata" for p in pareti)}, dedotto ({sp_dedotto:.3f} m) negli altri), '
          f'{len(pilastri)} pilastri ({time.time() - t0:.0f} s)', flush=True)

    # contorno di pavimento e soffitto: rettangolo nella direzione principale
    phi1 = direzioni[0] if direzioni else 0.0
    n1, u1 = np.array([math.cos(phi1), math.sin(phi1)]), np.array([-math.sin(phi1), math.cos(phi1)])

    def rettangolo(idx):
        q = P[idx, :2]
        s0, s1 = np.percentile(q @ n1, [0.2, 99.8])
        b0, b1 = np.percentile(q @ u1, [0.2, 99.8])
        return [(s * n1 + b * u1).tolist() for s, b in ((s0, b0), (s1, b0), (s1, b1), (s0, b1))]
    solai = []
    if pav:
        solai.append({'id': 'S001', 'tipo': 'pavimento', 'quota': pav[0], 'contorno': rettangolo(pav[1]),
                      'spessore': 0.2, 'punti': int(len(pav[1]))})
    if sof:
        solai.append({'id': 'S002', 'tipo': 'soffitto', 'quota': sof[0] + 0.2, 'contorno': rettangolo(sof[1]),
                      'spessore': 0.2, 'punti': int(len(sof[1]))})

    # 4. modello e scostamenti di tutti i punti (a caso fino a --max_punti)
    scena = o3d.t.geometry.RaycastingScene()
    scena_vista = o3d.t.geometry.RaycastingScene()      # per le immagini: senza soffitto (spaccato)
    elementi = pareti + solai
    mesh_tutto = o3d.geometry.TriangleMesh()
    colori_tipo = {'parete': [0.85, 0.82, 0.75], 'pilastro': [0.75, 0.7, 0.6], 'pavimento': [0.6, 0.6, 0.62],
                   'soffitto': [0.7, 0.7, 0.72]}
    for e in elementi:
        if e['tipo'] in ('parete', 'pilastro'):
            m = mesh_parete(e)
        else:
            c = np.array(e['contorno'])
            lati_r = [np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[3] - c[0]), e['spessore']]
            R = np.column_stack([np.r_[n1, 0], np.r_[u1, 0], [0, 0, 1]])
            centro = [c.mean(0)[0], c.mean(0)[1], e['quota'] - e['spessore'] / 2]
            m = scatola(centro, R, lati_r)
        e['_mesh'] = m
        e['_geom'] = scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        if e['tipo'] != 'soffitto':
            e['_vista'] = scena_vista.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        m.paint_uniform_color(colori_tipo[e['tipo']])
        mesh_tutto += m
    o3d.io.write_triangle_mesh(os.path.join(out, 'modello.ply'), mesh_tutto)
    rng = np.random.default_rng(0)
    scelti = rng.choice(len(C), min(a.max_punti, len(C)), replace=False) if len(C) > a.max_punti else np.arange(len(C))
    Q = C[scelti].astype(np.float32)
    ris = scena.compute_closest_points(o3d.core.Tensor(Q))
    vicino = ris['points'].numpy()
    geom = ris['geometry_ids'].numpy()
    dist = np.linalg.norm(Q - vicino, axis=1)
    modellati = dist < 0.10
    quote = {f'entro_{int(10 * s) / 10:g}cm': round(float(np.mean(dist[modellati] < s / 100)), 4) for s in (1, 2.5, 5)}
    quote_tutti = {f'entro_{int(10 * s) / 10:g}cm': round(float(np.mean(dist < s / 100)), 4) for s in (1, 2.5, 5)}
    riep['scostamenti'] = {'punti': int(len(Q)), 'modellati_entro_10cm': round(float(modellati.mean()), 4),
                           'dei_punti_modellati': quote, 'di_tutti_i_punti': quote_tutti,
                           'mediana_mm': round(1000 * float(np.median(dist[modellati])), 1),
                           'p95_mm': round(1000 * float(np.percentile(dist[modellati], 95)), 1)}
    per_geom = {e['_geom']: e for e in elementi}
    for g, e in per_geom.items():
        mm = modellati & (geom == g)
        e['scostamento_medio_mm'] = round(1000 * float(dist[mm].mean()), 1) if mm.any() else None
        e['scostamento_p95_mm'] = round(1000 * float(np.percentile(dist[mm], 95)), 1) if mm.any() else None
        e['punti_vicini'] = int(mm.sum())
    s = riep['scostamenti']
    print(f"[rilievo] scostamenti di {len(Q)} punti dal modello: {100 * s['modellati_entro_10cm']:.1f}% entro 10 cm "
          f"(modellati); di questi {100 * quote['entro_1cm']:.1f}% entro 1 cm, {100 * quote['entro_2.5cm']:.1f}% entro "
          f"2.5 cm, {100 * quote['entro_5cm']:.1f}% entro 5 cm; mediana {s['mediana_mm']} mm ({time.time() - t0:.0f} s)",
          flush=True)

    # mappa di calore: nuvola colorata e due viste
    col = colore_scostamento(dist)
    col[~modellati] = (170, 170, 170)
    sotto = np.nonzero(Q[:, 2] < (sof[0] - 0.05 if sof else np.inf))[0]     # niente soffitto nelle viste
    vis = sotto[rng.choice(len(sotto), min(3_000_000, len(sotto)), replace=False)]
    nuv = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Q[vis].astype(np.float64)))
    nuv.colors = o3d.utility.Vector3dVector(col[vis] / 255.0)
    o3d.io.write_point_cloud(os.path.join(out, 'scostamenti.ply'), nuv)
    centro = np.r_[0.5 * (Q[:, :2].min(0) + Q[:, :2].max(0)), 0.8]
    lato = float(np.max(Q[:, :2].max(0) - Q[:, :2].min(0)))
    W, H = 1600, 1000
    immagini = []
    for nome, ang in (('a', 225), ('b', 45)):
        r_ = math.radians(ang)
        occhio = centro + np.array([math.cos(r_) * 0.75 * lato, math.sin(r_) * 0.75 * lato, 0.55 * lato])
        img, _ = disegna_punti(Q[vis], col[vis], intrinseca(50, W, H), guarda(occhio, centro), W, H, lato_px=2)
        Image.fromarray(img).save(os.path.join(out, f'scostamenti_{nome}.png'))
        immagini.append(f'scostamenti_{nome}.png')
        # il modello dallo stesso punto: colori per tipo e per scostamento medio dell'elemento
        tavola_tipo = np.zeros((len(elementi), 3))
        tavola_sc = np.zeros((len(elementi), 3))
        for e in elementi:
            if '_vista' not in e:
                continue
            tavola_tipo[e['_vista']] = 255 * np.array(colori_tipo[e['tipo']])
            d = e['scostamento_medio_mm']
            tavola_sc[e['_vista']] = colore_scostamento(d / 1000)[0] if d is not None else (170, 170, 170)
        for coda, tavola in (('', tavola_tipo), ('_scostamenti', tavola_sc)):
            im = disegna_modello(scena_vista, tavola, intrinseca(50, W, H), guarda(occhio, centro), W, H)
            Image.fromarray(im).save(os.path.join(out, f'modello{coda}_{nome}.png'))
            immagini.append(f'modello{coda}_{nome}.png')

    # 5. pianta: sezione a --quota_pianta
    banda = np.abs(Q[:, 2] - a.quota_pianta) < 0.025
    sez = Q[banda, :2]
    lo2, hi2 = Q[:, :2].min(0) - 0.5, Q[:, :2].max(0) + 0.5
    scala = 1 / 0.01
    Wp, Hp = (np.ceil((hi2 - lo2) * scala)).astype(int)
    pianta = Image.new('RGB', (int(Wp), int(Hp)), 'white')
    disegno = ImageDraw.Draw(pianta)

    def px(p):
        return ((p[0] - lo2[0]) * scala, (hi2[1] - p[1]) * scala)
    dxf = Dxf()
    dxf.strato('NUVOLA', 8)
    dxf.strato('PARETI', 1)
    dxf.strato('PILASTRI', 5)
    dxf.strato('TESTI', 3)
    for e in pareti:
        h = e['spessore'] / 2
        c0, c1 = e['s'] * e['n'] + e['a0'] * e['u'], e['s'] * e['n'] + e['a1'] * e['u']
        ang = [c0 - h * e['n'], c1 - h * e['n'], c1 + h * e['n'], c0 + h * e['n']]
        rosso = (200, 30, 30) if e['tipo'] == 'parete' else (30, 60, 200)
        disegno.polygon([px(p) for p in ang], outline=rosso, fill=(255, 225, 225) if e['spessore_da'] != 'dedotto' else (255, 240, 200))
        dxf.polilinea(ang, 'PARETI' if e['tipo'] == 'parete' else 'PILASTRI', chiusa=True)
        mid = 0.5 * (c0 + c1)
        dxf.testo(mid + 0.15 * e['n'], 0.12, f"{e['id']} sp {100 * e['spessore']:.0f}", 'TESTI')
    griglia = np.unique(np.floor(sez / 0.02).astype(np.int64), axis=0)
    for g in griglia:
        p = (g + 0.5) * 0.02
        dxf.punto(p, 'NUVOLA')
    xy_px = np.column_stack([(sez[:, 0] - lo2[0]) * scala, (hi2[1] - sez[:, 1]) * scala]).astype(int)
    arr = np.asarray(pianta).copy()
    ok = (xy_px[:, 0] >= 0) & (xy_px[:, 0] < arr.shape[1]) & (xy_px[:, 1] >= 0) & (xy_px[:, 1] < arr.shape[0])
    arr[xy_px[ok, 1], xy_px[ok, 0]] = (0, 0, 0)
    pianta = Image.fromarray(arr)
    disegno = ImageDraw.Draw(pianta)
    try:
        font = ImageFont.truetype('DejaVuSans.ttf', 22)
    except OSError:
        font = ImageFont.load_default()
    for e in pareti:
        if e['a1'] - e['a0'] > 1.0:
            mid = e['s'] * e['n'] + 0.5 * (e['a0'] + e['a1']) * e['u']
            disegno.text(px(mid + 0.2 * e['n']), e['id'], fill=(0, 110, 0), font=font)
    dxf.salva(os.path.join(out, 'pianta.dxf'))
    pianta.save(os.path.join(out, 'pianta.png'))

    # 6. computo, elementi, IFC
    righe = []
    for e in pareti:
        L, T, Hh = e['a1'] - e['a0'], e['spessore'], e['z1'] - e['z0']
        p0 = e['s'] * e['n'] + e['a0'] * e['u']
        p1 = e['s'] * e['n'] + e['a1'] * e['u']
        e.update({'p0': p0.tolist(), 'p1': p1.tolist(), 'lunghezza': L, 'altezza': Hh})
        righe.append({'id': e['id'], 'tipo': e['tipo'], 'x0': round(p0[0], 3), 'y0': round(p0[1], 3), 'x1': round(p1[0], 3),
                      'y1': round(p1[1], 3), 'lunghezza_m': round(L, 3), 'spessore_m': round(T, 3),
                      'altezza_m': round(Hh, 3), 'base_m': round(e['z0'], 3), 'area_laterale_m2': round(L * Hh, 3),
                      'volume_m3': round(L * T * Hh, 3), 'spessore_da': e['spessore_da'],
                      'scostamento_medio_mm': e['scostamento_medio_mm'], 'scostamento_p95_mm': e['scostamento_p95_mm']})
    for e in solai:
        c = np.array(e['contorno'])
        area = 0.5 * abs(float(np.dot(c[:, 0], np.roll(c[:, 1], 1)) - np.dot(c[:, 1], np.roll(c[:, 0], 1))))
        e['area'] = area
        righe.append({'id': e['id'], 'tipo': e['tipo'], 'x0': '', 'y0': '', 'x1': '', 'y1': '', 'lunghezza_m': '',
                      'spessore_m': e['spessore'], 'altezza_m': '', 'base_m': round(e['quota'], 3),
                      'area_laterale_m2': round(area, 3), 'volume_m3': round(area * e['spessore'], 3),
                      'spessore_da': 'dedotto', 'scostamento_medio_mm': e['scostamento_medio_mm'],
                      'scostamento_p95_mm': e['scostamento_p95_mm']})
    with open(os.path.join(out, 'computo.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(righe[0]), delimiter=';')
        w.writeheader()
        w.writerows(righe)
    nome_run = os.path.basename(run)
    for colora in (False, True):
        ifc = Ifc(progetto=f'Rilievo {nome_run}', edificio='Struttura rilevata')
        for e in elementi:
            prop = {'Spessore': e.get('spessore_da', 'dedotto'), 'PuntiVicini': e['punti_vicini'],
                    'ScostamentoMedio_mm': e['scostamento_medio_mm'] or 0.0,
                    'ScostamentoP95_mm': e['scostamento_p95_mm'] or 0.0, 'Fonte': 'drone, lidar Mid-360'}
            colore = None
            if colora:
                d = (e['scostamento_medio_mm'] or 999) / 1000
                colore = colore_scostamento(d)[0] / 255.0
            if e['tipo'] == 'parete':
                ifc.parete(e['id'], e['p0'], e['u'], e['lunghezza'], e['spessore'], e['z0'], e['altezza'], prop, colore)
            elif e['tipo'] == 'pilastro':
                centro2 = 0.5 * (np.array(e['p0']) + np.array(e['p1']))
                ifc.pilastro(e['id'], centro2, e['z0'], e['altezza'], lati=(e['lunghezza'], e['spessore']),
                             direzione=e['u'], proprieta=prop, colore=colore)
            else:
                ifc.solaio(e['id'] + ' ' + e['tipo'], e['contorno'], e['quota'], e['spessore'], prop, colore)
        ifc.salva(os.path.join(out, 'modello_scostamenti.ifc' if colora else 'modello.ifc'))
    elenco = [{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in e.items()
               if not k.startswith('_') and k not in ('pixel',)} for e in elementi]
    json.dump(elenco, open(os.path.join(out, 'elementi.json'), 'w'), indent=1)
    riep['elementi'] = {'pareti': n_par, 'pilastri': len(pilastri), 'solai': len(solai),
                        'lunghezza_pareti_m': round(sum(e['lunghezza'] for e in pareti if e['tipo'] == 'parete'), 2),
                        'spessore_due_facce': sum(e['spessore_da'] == 'due facce' for e in pareti),
                        'spessore_testata': sum(e['spessore_da'] == 'testata' for e in pareti),
                        'spessore_dedotto_m': round(sp_dedotto, 3)}

    # 7. verita' del mondo simulato
    sdf = os.path.join(run, 'rel_mondo.sdf')
    if os.path.exists(sdf):
        vere = scatole_vere(sdf)
        if z:
            vere = [(T, l) for T, l in vere if z['minx'] <= T[0, 3] <= z['maxx'] and z['miny'] <= T[1, 3] <= z['maxy']]
        occ_vero = impronta_vera(vere, res, origine, forma)
        occ_mod = np.zeros_like(occ_vero)
        for e in pareti:
            occ_mod[e['pixel']] = True
        # impronta vera osservata: solo dove il lidar ha punti (entro 10 cm)
        visto = np.zeros_like(occ_vero)
        g = np.floor((P[:, :2] - origine) / res).astype(int)
        ok = (g[:, 0] >= 0) & (g[:, 0] < forma[1]) & (g[:, 1] >= 0) & (g[:, 1] < forma[0])
        visto[g[ok, 1] * forma[1] + g[ok, 0]] = True
        vg = visto.reshape(forma)
        for _ in range(5):
            vg = vg | np.roll(vg, 1, 0) | np.roll(vg, -1, 0) | np.roll(vg, 1, 1) | np.roll(vg, -1, 1)
        visto = vg.ravel()
        inter = float((occ_vero & occ_mod).sum())
        # spessore vero: ingombro dei blocchi veri attraversati dalla normale a meta' parete (pareti doppie di due
        # blocchi affiancati: 40 cm; con un'intercapedine invisibile al lidar: tutto l'ingombro)
        spessori, altezze = [], []
        ov = occ_vero.reshape(forma)
        for e in pareti:
            if e['tipo'] != 'parete' or e['lunghezza'] < 0.5:
                continue
            mid = e['s'] * e['n'] + 0.5 * (e['a0'] + e['a1']) * e['u']
            t_ = np.arange(-e['spessore'] / 2 - 0.1, e['spessore'] / 2 + 0.1, res / 2)
            q = mid + t_[:, None] * e['n']
            g = np.floor((q - origine) / res).astype(int)
            pieni = ov[np.clip(g[:, 1], 0, forma[0] - 1), np.clip(g[:, 0], 0, forma[1] - 1)]
            if not pieni.any():
                continue
            spessori.append(e['spessore'] - (t_[pieni].max() - t_[pieni].min() + res))
            for T, lati in vere:
                loc = (np.r_[q[pieni][0], 1.2] - T[:3, 3]) @ T[:3, :3]
                if np.all(np.abs(loc) <= lati / 2 + 0.02):
                    altezze.append(e['altezza'] - lati[2])
                    break
        riep['verita'] = {
            'scatole_vere': len(vere),
            'impronta_vera_ritrovata': round(inter / max(1.0, float(occ_vero.sum())), 4),
            'impronta_vera_vista_ritrovata': round(float((occ_vero & occ_mod & visto).sum()) / max(1.0, float((occ_vero & visto).sum())), 4),
            'impronta_modello_giusta': round(inter / max(1.0, float(occ_mod.sum())), 4),
            'iou': round(inter / max(1.0, float((occ_vero | occ_mod).sum())), 4),
            'errore_spessore_cm': {'mediana': round(100 * float(np.median(spessori)), 2) if spessori else None,
                                   'p95_assoluto': round(100 * float(np.percentile(np.abs(spessori), 95)), 2) if spessori else None,
                                   'pareti': len(spessori)},
            'errore_altezza_cm': {'mediana': round(100 * float(np.median(altezze)), 2) if altezze else None}}
        v = riep['verita']
        print(f"[rilievo] contro la verita' ({len(vere)} pareti vere): impronta vera ritrovata {100 * v['impronta_vera_ritrovata']:.1f}% "
              f"(dove il lidar e' arrivato {100 * v['impronta_vera_vista_ritrovata']:.1f}%), impronta del modello giusta "
              f"{100 * v['impronta_modello_giusta']:.1f}%, IoU {v['iou']:.3f}; spessore {v['errore_spessore_cm']}, "
              f"altezza {v['errore_altezza_cm']}", flush=True)
        # confronto in pianta: verde = giusto, rosso = solo modello, blu = solo vero (visto)
        img = np.full((forma[0], forma[1], 3), 255, np.uint8)
        img[(occ_vero & occ_mod).reshape(forma)] = (40, 170, 70)
        img[(occ_mod & ~occ_vero).reshape(forma)] = (220, 40, 40)
        img[(occ_vero & ~occ_mod & visto).reshape(forma)] = (40, 80, 220)
        img[(occ_vero & ~occ_mod & ~visto).reshape(forma)] = (190, 190, 230)
        Image.fromarray(img[::-1]).save(os.path.join(out, 'confronto_verita.png'))
        immagini.append('confronto_verita.png')

    riep['secondi'] = round(time.time() - t0, 1)
    riep['uscite'] = ['modello.ifc', 'modello_scostamenti.ifc', 'modello.ply', 'pianta.dxf', 'pianta.png',
                      'scostamenti.ply', *immagini, 'computo.csv', 'elementi.json']
    json.dump(riep, open(os.path.join(out, 'riepilogo.json'), 'w'), indent=1)
    s = riep['scostamenti']
    with open(os.path.join(out, 'rapporto.md'), 'w') as f:
        f.write(f"# Rilievo di {nome_run}\n\n"
                f"- Nuvola: {len(C)} punti del lidar ({os.path.relpath(sorgente, run)}), elementi cercati a "
                f"{100 * a.voxel:.0f} cm.\n"
                f"- Elementi: {n_par} pareti ({riep['elementi']['lunghezza_pareti_m']} m), {len(pilastri)} pilastri, "
                f"{len(solai)} solai. Spessore misurato fra le due facce per {riep['elementi']['spessore_due_facce']} "
                f"elementi, dalla testata per {riep['elementi']['spessore_testata']}; per gli altri (visti da un lato "
                f"solo) DEDOTTO: {100 * sp_dedotto:.1f} cm.\n"
                f"- Scostamenti dal modello ({s['punti']} punti): {100 * s['modellati_entro_10cm']:.1f}% dei punti a meno "
                f"di 10 cm da un elemento; di questi {100 * s['dei_punti_modellati']['entro_1cm']:.1f}% entro 1 cm, "
                f"{100 * s['dei_punti_modellati']['entro_2.5cm']:.1f}% entro 2.5 cm, "
                f"{100 * s['dei_punti_modellati']['entro_5cm']:.1f}% entro 5 cm (mediana {s['mediana_mm']} mm). "
                f"Il resto (arredi, oggetti, punti fuori dalla struttura) non e' modellato.\n")
        if 'verita' in riep:
            v = riep['verita']
            f.write(f"- Contro la geometria vera del mondo simulato: impronta delle pareti vere ritrovata "
                    f"{100 * v['impronta_vera_ritrovata']:.1f}% ({100 * v['impronta_vera_vista_ritrovata']:.1f}% dove il "
                    f"lidar e' arrivato), impronta del modello giusta {100 * v['impronta_modello_giusta']:.1f}%; errore "
                    f"di spessore {v['errore_spessore_cm']['mediana']} cm (mediana), di altezza "
                    f"{v['errore_altezza_cm']['mediana']} cm.\n")
        f.write('\nFile: ' + ', '.join(riep['uscite']) + '\n')
    print(f'[rilievo] fatto in {time.time() - t0:.0f} s: {out}', flush=True)


if __name__ == '__main__':
    main()
