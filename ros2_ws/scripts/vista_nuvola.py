#!/usr/bin/env python3
"""IMMAGINE DI UNA NUVOLA DI PUNTI IN STILE RILIEVO LIDAR (11 dicembre 2026): tutti i punti (decine di
milioni: il renderer fuori schermo di Open3D da' nero oltre 2-3 milioni), ciascuno come un quadrato del
suo lato in metri con z-buffer, ombreggiatura eye-dome (EDL: scurisce dove i vicini sullo schermo sono
piu' vicini alla telecamera, come in CloudCompare), dissolvenza con la distanza, sfondo scuro. Con la
CPU, senza schermo: si usa anche dal desktop remoto.

Uso: vista_nuvola.py <nuvola.ply> <uscita.png> [--occhio x,y,z --mira x,y,z] [--fov 60]
                     [--larghezza 1920] [--altezza 1080] [--lato 0.02] [--soffitto 0.35]
Senza --occhio: vista d'insieme dall'alto in diagonale. --soffitto: toglie i punti entro tanti metri
dalla quota massima (al chiuso; 0 = niente taglio). I colori sono quelli del .ply (nuvola_precisa.py:
per quota; postproduzione.py: dalle foto).
"""
import argparse

import numpy as np
from PIL import Image


def leggi_ply(percorso):
    """PLY binario little endian con x y z float e red green blue uchar (altri campi ignorati)."""
    raw = open(percorso, 'rb').read()
    fine = raw.index(b'end_header\n') + len(b'end_header\n')
    tipi = {'float': '<f4', 'uchar': 'u1', 'ushort': '<u2', 'int': '<i4', 'uint': '<u4', 'double': '<f8'}
    campi, n = [], 0
    for riga in raw[:fine].decode().splitlines():
        parole = riga.split()
        if parole[:2] == ['element', 'vertex']:
            n = int(parole[2])
        elif parole[:1] == ['property']:
            campi.append((parole[2], tipi[parole[1]]))
    d = np.frombuffer(raw[fine:], dtype=campi, count=n)
    xyz = np.stack([d['x'], d['y'], d['z']], 1).astype(np.float32)
    rgb = np.stack([d['red'], d['green'], d['blue']], 1) if 'red' in d.dtype.names else np.full((n, 3), 200, np.uint8)
    return xyz, rgb


def disegna(xyz, rgb, occhio, mira, fov, W, H, lato, blocco=3_000_000):
    """Splat quadrati con z-buffer: (immagine float 0-1, profondita' con inf dove vuoto)."""
    avanti = (mira - occhio) / np.linalg.norm(mira - occhio)
    destra = np.cross(avanti, [0, 0, 1.0])
    destra /= np.linalg.norm(destra)
    giu = np.cross(avanti, destra)
    f = (W / 2) / np.tan(np.radians(fov) / 2)
    zbuf = np.full(W * H, np.inf, np.float32)
    col = np.zeros((W * H, 3), np.float32)
    for a in range(0, len(xyz), blocco):
        d = xyz[a:a + blocco] - occhio
        z = d @ avanti
        ok = z > 0.2
        d, z, c = d[ok], z[ok], rgb[a:a + blocco][ok]
        u = W / 2 + f * (d @ destra) / z
        v = H / 2 + f * (d @ giu) / z
        s = np.clip(np.ceil(f * lato / z), 1, 12).astype(np.int32)
        ok = (u > -s) & (u < W + s) & (v > -s) & (v < H + s)
        u, v, z, s, c = u[ok], v[ok], z[ok].astype(np.float32), s[ok], c[ok]
        n = s * s
        rip = np.repeat(np.arange(len(s)), n)
        j = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
        ss = s[rip]
        uu = (u[rip] + j % ss - ss // 2).astype(np.int32)
        vv = (v[rip] + j // ss - ss // 2).astype(np.int32)
        ok = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
        pix = vv[ok] * W + uu[ok]
        zz = z[rip][ok]
        cc = c[rip][ok]
        o = np.lexsort((zz, pix))                 # per pixel il piu' vicino del blocco
        pix, zz, cc = pix[o], zz[o], cc[o]
        primo = np.ones(len(pix), bool)
        primo[1:] = pix[1:] != pix[:-1]
        pix, zz, cc = pix[primo], zz[primo], cc[primo]
        meglio = zz < zbuf[pix]                   # contro quelli dei blocchi prima
        zbuf[pix[meglio]] = zz[meglio]
        col[pix[meglio]] = cc[meglio] / 255.0
    return col.reshape(H, W, 3), zbuf.reshape(H, W)


def edl(zbuf, forza=1.4, raggio=2):
    """Ombreggiatura eye-dome sulla profondita' logaritmica (Boucheny 2009)."""
    pieno = np.isfinite(zbuf)
    lz = np.where(pieno, np.log2(np.where(pieno, zbuf, 1.0)), 0.0)
    somma = np.zeros_like(lz)
    for dy, dx in ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)):
        q = np.roll(np.roll(lz, dy * raggio, 0), dx * raggio, 1)
        qp = np.roll(np.roll(pieno, dy * raggio, 0), dx * raggio, 1)
        # vicino vuoto = sfondo lontano: niente ombra; vicino piu' vicino alla telecamera: ombra
        somma += np.where(qp, np.maximum(0.0, lz - q), 0.0)
    return np.exp(-forza * 300.0 * somma / 8.0) * pieno


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('ply')
    ap.add_argument('uscita')
    ap.add_argument('--occhio', default=None)
    ap.add_argument('--mira', default=None)
    ap.add_argument('--fov', type=float, default=60.0)
    ap.add_argument('--larghezza', type=int, default=1920)
    ap.add_argument('--altezza', type=int, default=1080)
    ap.add_argument('--lato', type=float, default=0.02, help='lato di un punto (m)')
    ap.add_argument('--soffitto', type=float, default=0.0)
    ap.add_argument('--nebbia', type=float, default=60.0, help='distanza (m) a cui la luce cala a 1/e')
    ap.add_argument('--luce', type=float, default=1.7, help='guadagno della luminosita\'')
    a = ap.parse_args()
    xyz, rgb = leggi_ply(a.ply)
    if a.soffitto > 0:
        tieni = xyz[:, 2] < np.percentile(xyz[:, 2], 99.9) - a.soffitto
        xyz, rgb = xyz[tieni], rgb[tieni]
    lo, hi = np.percentile(xyz, 0.5, axis=0), np.percentile(xyz, 99.5, axis=0)
    centro = (lo + hi) / 2
    est = max(hi[0] - lo[0], hi[1] - lo[1])
    occhio = (np.array([float(x) for x in a.occhio.split(',')]) if a.occhio
              else centro + np.array([-0.55, -0.75, 0.62]) * est)
    mira = np.array([float(x) for x in a.mira.split(',')]) if a.mira else centro
    col, zbuf = disegna(xyz, rgb, occhio.astype(np.float32), mira.astype(np.float32), a.fov,
                        a.larghezza, a.altezza, a.lato)
    luce = a.luce * edl(zbuf) * np.exp(-np.where(np.isfinite(zbuf), zbuf, 0.0) / a.nebbia)
    # sfondo: blu notte che sfuma verso il basso
    sfondo = np.linspace([0.02, 0.035, 0.07], [0.0, 0.0, 0.01], a.altezza)[:, None, :]
    img = np.where(np.isfinite(zbuf)[..., None], col * luce[..., None], sfondo)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(a.uscita)
    print(f'[vista] {a.uscita}: {len(xyz)} punti, {100 * np.isfinite(zbuf).mean():.0f}% dell\'immagine', flush=True)


if __name__ == '__main__':
    main()
