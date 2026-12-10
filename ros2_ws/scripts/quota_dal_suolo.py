#!/usr/bin/env python3
"""QUOTA VERA DAL SUOLO DI UNA MISSIONE (9 dicembre 2026): per il volo a quota costante dal suolo
(VOLO_SUOLO), quanto il drone e' stato davvero alla quota voluta sopra il terreno, anche su rampe e
gradini.

Dalla posizione vera del simulatore (vehicle_local_position_groundtruth nel registro di PX4) e dalla
geometria vera del mondo della run (rel_mondo.sdf, geometria_mondo.py): sotto ogni posizione un raggio
verticale trova il suolo (pavimento, rampa, piattaforma), e quota dal suolo = quota vera - suolo.
Riassunto in volo (oltre 0.3 m/s o piu' di 0.5 m dal suolo): mediana, 5 e 95 percentile, minimo, e
lo stesso solo dove il suolo non e' a quota 0 (rampe e piattaforme), contro la quota voluta (--suolo,
di serie dal comando della run).

Uso: quota_dal_suolo.py <cartella run> [...] [--suolo 1.3]
"""
import glob
import os
import re
import sys

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)


def suolo_vero(sdf, xy, z=None):
    """Quota del suolo sotto ogni posizione: raggio verticale verso il basso dal drone (z) o, senza
    z, dall'alto del mondo (sbaglia coi soffitti: cubicle_office e office_small ne hanno uno)."""
    import open3d as o3d
    import geometria_mondo as gm
    geo = gm.carica(sdf)
    V, F = geo.tutti()
    V, F = np.asarray(V, np.float32), np.asarray(F, np.int32)
    m = o3d.t.geometry.TriangleMesh()
    m.vertex.positions = o3d.core.Tensor(V)
    m.triangle.indices = o3d.core.Tensor(F)
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(m)
    alto = float(V[:, 2].max()) + 1.0 if len(V) else 10.0
    raggi = np.zeros((len(xy), 6), np.float32)
    raggi[:, 0:2] = xy
    if z is not None:
        alto = np.asarray(z, np.float32) - 0.05
    raggi[:, 2] = alto
    raggi[:, 5] = -1.0
    t = sc.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
    s = alto - t
    s[~np.isfinite(t)] = 0.0             # nessuna geometria sotto: il piano di terra
    return np.maximum(s, 0.0)


def main():
    args = sys.argv[1:]
    voluta = None
    if '--suolo' in args:
        k = args.index('--suolo')
        voluta = float(args[k + 1])
        del args[k:k + 2]
    from pyulog import ULog
    print(f'{"run":16s} {"voluta":>6s} | in volo: {"med":>5s} {"p5":>5s} {"p95":>5s} {"min":>5s} | '
          f'su rampe/piattaforme: {"med":>5s} {"p5":>5s} {"p95":>5s} {"min":>5s} ({"tempo":>5s})')
    for cartella in args:
        nome = os.path.basename(cartella.rstrip('/'))[:15]
        ulg = sorted(glob.glob(os.path.join(cartella, 'rel_ulog_*.ulg')))
        sdf = os.path.join(cartella, 'rel_mondo.sdf')
        if not ulg or not os.path.exists(sdf):
            print(f'{nome:16s} registro o mondo mancanti')
            continue
        v_run = voluta
        if v_run is None:
            m = re.search(r'VOLO_SUOLO=([0-9.]+)', open(os.path.join(cartella, 'run.txt')).read()) \
                if os.path.exists(os.path.join(cartella, 'run.txt')) else None
            v_run = float(m.group(1)) if m else float('nan')
        u = ULog(ulg[0], ['vehicle_local_position_groundtruth'])
        g = u.data_list[0].data
        # la verita' di PX4 e' relativa alla partenza in NED: posizione nel mondo = partenza + ...
        mondo = open(os.path.join(cartella, 'rel_mondo.json')).read()
        pm = re.search(r'"partenze":\s*\[\s*"([-\d.]+),([-\d.]+),([-\d.]+)', mondo)
        x0, y0, z0 = (float(pm.group(i)) for i in (1, 2, 3)) if pm else (0.0, 0.0, 0.0)
        x = x0 + (g['y'] - g['y'][0])
        y = y0 + (g['x'] - g['x'][0])
        z = z0 - (g['z'] - g['z'][0])
        s = suolo_vero(sdf, np.stack([x, y], 1), z)
        agl = z - s
        v = np.hypot(g['vx'], g['vy'])
        volo = (v > 0.3) | (agl > 0.5)
        volo &= np.cumsum(agl > 1.0) > 0                     # dopo il decollo
        volo &= np.cumsum((agl > 1.0)[::-1])[::-1] > 0       # prima dell'atterraggio
        alto = volo & (s > 0.05)

        def st(a):
            if len(a) == 0:
                return '    -     -     -     -'
            return f'{np.median(a):5.2f} {np.percentile(a, 5):5.2f} {np.percentile(a, 95):5.2f} {a.min():5.2f}'
        dt = np.median(np.diff(g['timestamp'])) / 1e6
        print(f'{nome:16s} {v_run:6.2f} | in volo: {st(agl[volo])} | su rampe/piattaforme: {st(agl[alto])} '
              f'({alto.sum() * dt:4.0f} s)')


if __name__ == '__main__':
    main()
