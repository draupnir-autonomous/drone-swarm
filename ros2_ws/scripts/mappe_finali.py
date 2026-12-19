#!/usr/bin/env python3
"""LE DUE MAPPE FINALI DI UNA MISSIONE (15 dicembre 2026, richiesta dell'utente: "alla fine voglio vedere le
due mappe, con texture e nuvola di punti, e la percentuale di copertura con il tempo impiegato"). Dopo il
volo, sulla run archiviata (POSTPRODUZIONE=1, meglio con RAFFINA=1):
  0. controllo delle pose delle foto (controllo_pose.py, 19 dicembre 2026): quelle a oltre --scarta_pose m dalla
     stima di PX4 (o dal percorso del lidar) restano fuori da nuvola, texture e gemelli ->
     postproduzione/pose_scartate.json;
  1. nuvola di punti colorata dalle foto: con un Python che ha PyTorch e CUDA (PYTHON_GPU, di serie
     ~/.venv/drone_rl/bin/python) colora_gpu.py, TUTTI i punti di tutte le scansioni e tutte le foto sulla scheda
     video -> postproduzione/nuvola_tutti_i_punti.ply (parco 1144: 54 milioni di punti, 8097 foto, 7 minuti);
     senza, postproduzione.py (i punti del lidar a 2 cm, piu' il visore nel browser) -> nuvola_completa.ply;
  2. superficie con texture dalle foto: superficie_texture.py -> postproduzione/superficie_texture/;
     (tutte le foto, anche quelle d'ispezione a 30 al secondo; --dirada_ispezione N per provare con meno;
     con RAFFINA=1 superficie e pose delle foto raffinate, ricostruisci_mappa.superficie_e_pose)
  3. immagini delle due mappe col disegno esatto (disegno_esatto.py; quello di Open3D altera i colori):
     dall'alto e da due angoli -> postproduzione/mappe/;
  4. copertura contro il mondo VERO (simulazione: rel_mondo.sdf): la superficie vera dentro la zona che si
     vede da almeno una posizione di volo raggiungibile (griglia a 2 m, quote 1.2 e 2.0 m, a 0.6 m dagli
     ostacoli, entro 8 m), e quanta parte e' ricostruita (mappa entro 10 cm) e fotografata (vertice della
     mappa colorato dalle foto), per il suolo e per il resto; piu' tempi e strada (riassunto_missioni.py);
  5. postproduzione/riepilogo.json e riepilogo.txt.
Uso: mappe_finali.py <run> [--salta_nuvola] [--salta_texture] [--dirada_ispezione 10] [--scarta_pose 0.10]
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw, ImageFont

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import controllo_pose  # noqa: E402
from disegno_esatto import Disegno, disegna_punti, guarda, intrinseca  # noqa: E402


def esegui(comando, registro):
    t0 = time.time()
    with open(registro, 'w') as f:
        r = subprocess.run(comando, stdout=f, stderr=subprocess.STDOUT)
    return r.returncode, time.time() - t0


def leggi_ply_nuvola(percorso):
    """x y z, rosso verde blu e foto (postproduzione.scrivi_ply)."""
    with open(percorso, 'rb') as f:
        testa = b''
        while not testa.endswith(b'end_header\n'):
            testa += f.readline()
        n = int([r for r in testa.split(b'\n') if r.startswith(b'element vertex')][0].split()[2])
        d = np.fromfile(f, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'),
                                  ('blue', 'u1'), ('foto', 'u1')], count=n)
    return (np.stack([d['x'], d['y'], d['z']], 1), np.stack([d['red'], d['green'], d['blue']], 1),
            d['foto'].astype(bool))


def viste(centro, lato, quota):
    """Dall'alto (quasi ortografica, da lontano) e da due angoli opposti."""
    return {'alto': (centro + np.array([0.0, -0.01, 2.3 * lato]), 28.0),
            'angolo_sud_ovest': (centro + np.array([-0.55, -0.75, 0.45]) * lato + [0, 0, quota], 50.0),
            'angolo_nord_est': (centro + np.array([0.6, 0.7, 0.45]) * lato + [0, 0, quota], 50.0)}


def immagini_mappe(run, uscita, W=2400, H=1500):
    os.makedirs(uscita, exist_ok=True)
    fatte = []
    zona = json.load(open(os.path.join(run, 'rel_mondo.json')))['zona']
    centro = np.array([(zona[0] + zona[2]) / 2, (zona[1] + zona[3]) / 2, 0.5])
    lato = max(zona[2] - zona[0], zona[3] - zona[1])
    obj = os.path.join(run, 'postproduzione', 'superficie_texture', 'superficie.obj')
    if os.path.exists(obj):
        d = Disegno(obj)
        for nome, (occhio, fov) in viste(centro, lato, 1.0).items():
            img, _, _ = d.disegna(intrinseca(fov, W, H), guarda(occhio, centro), W, H)
            p = os.path.join(uscita, f'texture_{nome}.jpg')
            Image.fromarray(img).save(p, quality=92)
            fatte.append(p)
    ply = os.path.join(run, 'postproduzione', 'nuvola_tutti_i_punti.ply')
    if not os.path.exists(ply):
        ply = os.path.join(run, 'postproduzione', 'nuvola_completa.ply')
    if os.path.exists(ply):
        P, C, foto = leggi_ply_nuvola(ply)
        C = np.where(foto[:, None], C, 170).astype(np.uint8)
        # niente punti sopra 6 m (chiome alte, cielo) nella vista dall'alto: coprirebbero il suolo
        for nome, (occhio, fov) in viste(centro, lato, 1.0).items():
            img, _ = disegna_punti(P, C, intrinseca(fov, W, H), guarda(occhio, centro), W, H, lato_px=2)
            p = os.path.join(uscita, f'nuvola_{nome}.jpg')
            Image.fromarray(img).save(p, quality=92)
            fatte.append(p)
    return fatte


def copertura(run, max_dist=8.0, passo=2.0, quote=(1.2, 2.0), entro=0.10, campioni=400000):
    """Superficie vera della zona vista da posizioni di volo raggiungibili: quanta ricostruita e fotografata."""
    import geometria_mondo as gm
    from oggetti import campiona_superficie
    mondo = json.load(open(os.path.join(run, 'rel_mondo.json')))
    x0, y0, x1, y1 = mondo['zona']
    zmax = float(mondo.get('quota_zona', 3.0)) + 2.0
    V, F = gm.carica(os.path.join(run, 'rel_mondo.sdf')).tutti()
    V, F = np.asarray(V, np.float64), np.asarray(F, np.int64)
    base = len(V)        # suolo a quota 0 sulla zona
    V = np.vstack([V, [[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0]]])
    F = np.vstack([F, [[base, base + 1, base + 2], [base, base + 2, base + 3]]])
    S = campiona_superficie(V, F, campioni * 3, np.random.default_rng(0))
    S = S[(S[:, 0] >= x0) & (S[:, 0] <= x1) & (S[:, 1] >= y0) & (S[:, 1] <= y1) & (S[:, 2] <= zmax)]
    S = S[:campioni].astype(np.float32)
    suolo = S[:, 2] < 0.03
    vera = o3d.t.geometry.RaycastingScene()
    vera.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    # posizioni di volo: griglia libera (a 0.6 m dagli ostacoli veri)
    gx, gy = np.meshgrid(np.arange(x0 + 1, x1 - 0.99, passo), np.arange(y0 + 1, y1 - 0.99, passo))
    pos = np.array([[x, y, z] for z in quote for x, y in zip(gx.ravel(), gy.ravel())], np.float32)
    libera = vera.compute_distance(o3d.core.Tensor(pos)).numpy() > 0.6
    pos = pos[libera]
    vis = np.zeros(len(S), bool)
    for p in pos:
        d = S - p
        L = np.linalg.norm(d, axis=1)
        c = np.nonzero((L < max_dist) & ~vis)[0]
        if len(c) == 0:
            continue
        r = np.hstack([np.repeat(p[None], len(c), 0), d[c] / L[c, None]]).astype(np.float32)
        t = vera.cast_rays(o3d.core.Tensor(r))['t_hit'].numpy()
        vis[c[t >= L[c] - 0.02]] = True
    mappa = o3d.io.read_triangle_mesh(os.path.join(run, 'rel_mappa3d_1_1', 'mappa_realistica.ply'))
    sm = o3d.t.geometry.RaycastingScene()
    sm.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mappa))
    q = sm.compute_closest_points(o3d.core.Tensor(S))
    dist = np.linalg.norm(q['points'].numpy() - S, axis=1)
    ricostruita = dist < entro
    # fotografata: il vertice del triangolo piu' vicino della mappa ha il colore delle foto (non il grigio 0.6)
    Cm = np.asarray(mappa.vertex_colors)
    Tm = np.asarray(mappa.triangles)
    grigio = np.all(np.abs(Cm - 0.6) < 2e-3, axis=1)
    tri = q['primitive_ids'].numpy().astype(np.int64)
    fotografata = ricostruita & ~grigio[Tm[tri, 0]]
    area = len(S)
    out = {'campioni': int(area), 'visibile_dal_volo': round(float(vis.mean()), 3), 'entro_cm': 100 * entro,
           'posizioni_di_volo': int(len(pos))}
    for nome, m in (('tutto', np.ones(len(S), bool)), ('suolo', suolo), ('oggetti_e_strutture', ~suolo)):
        mv = m & vis
        out[nome] = {'ricostruita': round(float(ricostruita[mv].mean()), 3) if mv.any() else None,
                     'fotografata': round(float(fotografata[mv].mean()), 3) if mv.any() else None}
    return out


def area_con_texture(run):
    """Superficie della mappa con texture dalle foto: tutta e dentro la zona della missione (le case oltre la
    strada del parco il lidar le vede ma il drone non ci va)."""
    from disegno_esatto import leggi_obj
    obj = os.path.join(run, 'postproduzione', 'superficie_texture', 'superficie.obj')
    if not os.path.exists(obj):
        return None
    V, F, _, _, FM, mat = leggi_obj(obj)
    senza = np.array([m[0] is None for m in mat])[FM]
    P = V[F]
    area = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    c = P.mean(1)
    x0, y0, x1, y1 = json.load(open(os.path.join(run, 'rel_mondo.json')))['zona']
    dentro = (c[:, 0] >= x0) & (c[:, 0] <= x1) & (c[:, 1] >= y0) & (c[:, 1] <= y1)
    return {'m2': round(float(area.sum()), 1), 'con_texture': round(float(area[~senza].sum() / area.sum()), 4),
            'zona_m2': round(float(area[dentro].sum()), 1),
            'zona_con_texture': round(float(area[dentro & ~senza].sum() / max(area[dentro].sum(), 1e-9)), 4)}


def riassunto_missione(run):
    r = subprocess.run([sys.executable, os.path.join(QUI, 'riassunto_missioni.py'), run],
                       capture_output=True, text=True)
    righe = [x for x in r.stdout.splitlines() if x.strip()]
    if len(righe) < 2:
        return {}
    testa, valori = righe[0].split(), righe[-1].split()
    out = {'riga': righe[-1]}
    try:
        out['esplorazione_s'] = float(valori[testa.index('espl') + 1]) if 'espl' in testa else None
    except (ValueError, IndexError):
        pass
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--salta_nuvola', action='store_true')
    ap.add_argument('--salta_texture', action='store_true')
    ap.add_argument('--dirada_ispezione', type=int, default=1,
                    help='foto d\'ispezione usate per le mappe: una ogni N (1 = tutte, l\'utente: non scartarne nessuna)')
    ap.add_argument('--scarta_pose', type=float, default=controllo_pose.SOGLIA,
                    help='foto con la posa a piu\' di tanti m dalla stima di PX4 fuori dalle mappe (0 = tenerle tutte)')
    a = ap.parse_args()
    run = os.path.abspath(a.run.rstrip('/'))
    post = os.path.join(run, 'postproduzione')
    os.makedirs(post, exist_ok=True)
    t0 = time.time()
    riep = {'run': os.path.basename(run)}
    # prima di tutto le foto con la posa sbagliata (controllo_pose.py), qui dove c'e' pyulog per leggere la stima di
    # PX4: colora_gpu.py (Python di PyTorch, senza pyulog), superficie_texture.py e i gemelli leggono questo elenco
    via = controllo_pose.scartate(run, a.scarta_pose, rifai=True)
    riep['pose_scartate'] = {'foto': len(via), 'soglia_m': a.scarta_pose,
                             'riferimenti': json.load(open(os.path.join(run, controllo_pose.FILE)))['riferimenti']}
    py = [sys.executable]
    if not a.salta_nuvola:
        gpu = os.path.expanduser(os.environ.get('PYTHON_GPU', '~/.venv/drone_rl/bin/python'))
        rc = 1
        if os.path.exists(gpu):
            rc, s = esegui([gpu, os.path.join(QUI, 'colora_gpu.py'), run], os.path.join(post, 'nuvola.log'))
            riga = [x for x in open(os.path.join(post, 'nuvola.log')) if x.startswith('[colora_gpu] colore')]
        if rc != 0:          # niente GPU (o niente PyTorch): la versione sulla CPU, coi punti a 2 cm
            rc, s = esegui(py + [os.path.join(QUI, 'postproduzione.py'), run, '--dirada_ispezione',
                                 str(a.dirada_ispezione)], os.path.join(post, 'nuvola.log'))
            riga = [x for x in open(os.path.join(post, 'nuvola.log')) if x.startswith('[postproduzione] colore')]
        riep['nuvola'] = {'uscita': rc, 'secondi': round(s), 'colore': riga[-1].strip() if riga else None}
        print(f'[mappe_finali] nuvola di punti ({round(s)} s): {riep["nuvola"]["colore"]}', flush=True)
    if not a.salta_texture:
        rc, s = esegui(py + [os.path.join(QUI, 'superficie_texture.py'), run, '--dirada_ispezione',
                             str(a.dirada_ispezione)], os.path.join(post, 'texture.log'))
        righe = [x.strip() for x in open(os.path.join(post, 'texture.log')) if x.startswith('[texture]')]
        riep['texture'] = {'uscita': rc, 'secondi': round(s), 'ultima_riga': righe[-1] if righe else None}
        sj = os.path.join(post, 'superficie_texture', 'superficie.json')
        if rc == 0 and os.path.exists(sj):        # quale superficie e quali pose delle foto (raffinate o del volo)
            riep['texture'].update({k: v for k, v in json.load(open(sj)).items()
                                    if k in ('superficie', 'pose', 'foto_scartate')})
        print(f'[mappe_finali] superficie con texture ({round(s)} s): {riep["texture"]["ultima_riga"]}', flush=True)
    riep['texture_area'] = area_con_texture(run)
    if riep['texture_area']:
        t = riep['texture_area']
        print(f"[mappe_finali] texture: {100 * t['con_texture']:.1f}% di {t['m2']:.0f} m2 di mappa; dentro la zona della "
              f"missione {100 * t['zona_con_texture']:.1f}% di {t['zona_m2']:.0f} m2", flush=True)
    immagini = immagini_mappe(run, os.path.join(post, 'mappe'))
    print(f'[mappe_finali] {len(immagini)} immagini in {os.path.join(post, "mappe")}', flush=True)
    if os.path.exists(os.path.join(run, 'rel_mondo.sdf')):
        riep['copertura'] = copertura(run)
        c = riep['copertura']
        print(f"[mappe_finali] copertura: superficie vera della zona visibile dal volo {100 * c['visibile_dal_volo']:.0f}%; "
              f"di questa ricostruita entro 10 cm {100 * c['tutto']['ricostruita']:.1f}% (suolo "
              f"{100 * c['suolo']['ricostruita']:.1f}%, oggetti e strutture {100 * c['oggetti_e_strutture']['ricostruita']:.1f}%), "
              f"fotografata {100 * c['tutto']['fotografata']:.1f}%", flush=True)
    riep['missione'] = riassunto_missione(run)
    riep['secondi_post'] = round(time.time() - t0)
    json.dump(riep, open(os.path.join(post, 'riepilogo.json'), 'w'), indent=1)
    print(f'[mappe_finali] fatto in {riep["secondi_post"]} s -> {post}/riepilogo.json', flush=True)


if __name__ == '__main__':
    main()
