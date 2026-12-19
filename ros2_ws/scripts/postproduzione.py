#!/usr/bin/env python3
"""POST-PRODUZIONE DI UNA RUN (10 dicembre 2026). Dopo il volo, su un computer potente, dai dati grezzi
che la run archivia in <run>/grezzi (POSTPRODUZIONE=1 in run_multi_exploration.sh):
  fotogrammi/   fotogrammi chiave della webcam, con pose e intrinseci in pose.json
  punti.npz     la nuvola completa del lidar a 2 cm (centri, conteggi, direzioni)
fa in <run>/postproduzione/:
  nuvola_completa.ply   TUTTI i punti del lidar col colore delle foto (x y z float, rosso verde blu,
                        foto = 1 se fotografato), per CloudCompare, MeshLab, Blender, Potree
  visore/               la stessa nuvola ridotta a --punti_visore, a blocchi binari, con la
                        traiettoria e i dati della run, e index.html: il visore 3D nel browser
                        (scripts/visore_mappa.html; da un server: python3 -m http.server)
COLORI: un punto prende la media dei fotogrammi che lo inquadrano con la vista libera (raggio
dalla telecamera contro la superficie ricostruita dal volo, rel_mappa3d_1_1/mappa_realistica.ply,
con RAFFINA=1 mappa_realistica_volo.ply; con la tolleranza di ricostruisci_mappa.py), pesata con
l'inverso del quadrato della distanza e con la distanza dal centro dell'immagine (i bordi di un
grandangolo sono i meno affidabili). Niente pale delle eliche (maschera_eliche). In
ricostruisci_mappa.py si colorano i vertici della superficie (~0.6 milioni); qui tutti i punti
(14.5 milioni in cubicle_office).

Uso: postproduzione.py <cartella_run> [--max_dist 8] [--punti_visore 4000000]
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from controllo_pose import scartate  # noqa: E402
from ricostruisci_mappa import dirada_ispezione, maschera_eliche, pose_allo_scatto, superficie_del_volo  # noqa: E402


def scrivi_ply(percorso, xyz, rgb, foto):
    """PLY binario: x y z float32, red green blue uchar, foto uchar (1 = colore dalle foto)."""
    n = len(xyz)
    dati = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                              ('red', 'u1'), ('green', 'u1'), ('blue', 'u1'), ('foto', 'u1')])
    dati['x'], dati['y'], dati['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    dati['red'], dati['green'], dati['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    dati['foto'] = foto
    with open(percorso, 'wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\ncomment postproduzione.py\n'
                 f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\n'
                 'property uchar foto\nend_header\n').encode())
        dati.tofile(f)


def colora_punti(xyz, run, max_dist, eliche=True, cartella_foto=None, superficie=None, ridotta=1, dirada=1):
    """Somma pesata dei colori dei fotogrammi per ogni punto; ritorna (rgb medio, peso).
    ridotta=2: foto decodificate a meta' risoluzione (draft del JPEG, ~3 volte piu' veloce): per i punti
    del gemello basta (a 1.5 m un pixel intero e' 1 mm, i punti stanno a 2-5 mm).
    cartella_foto: fotogrammi e pose.json (di serie <run>/grezzi/fotogrammi; per una nuvola raffinata
    <run>/grezzi/raffinata/fotogrammi, con le pose corrette); superficie: la superficie per la vista
    libera (di serie quella del volo, nella terna dei punti e delle pose di grezzi/:
    ricostruisci_mappa.superficie_del_volo; con RAFFINA=1 la principale e' raffinata, 16 dicembre 2026)."""
    cartella_foto = cartella_foto or os.path.join(run, 'grezzi', 'fotogrammi')
    dati = json.load(open(os.path.join(cartella_foto, 'pose.json')))
    via = scartate(run)                        # foto con la posa sbagliata (controllo_pose.py)
    info, tele = [f for f in dati['fotogrammi'] if f['file'] not in via], dati.get('telecamera', {})
    info, _ = pose_allo_scatto(dirada_ispezione(info, dirada), dati.get('telecamera'))
    eliche = eliche and not tele.get('reale', False)
    mesh = o3d.io.read_triangle_mesh(superficie or superficie_del_volo(run))
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    somma = np.zeros((len(xyz), 3), np.float32)
    peso = np.zeros(len(xyz), np.float32)
    maschere = {}
    # Celle da LATO m: per ogni fotogramma solo i punti delle celle entro max_dist (14.5 milioni di
    # punti per 1300 fotogrammi, altrimenti, solo per le distanze).
    LATO = 2.0
    cella = np.floor(xyz / LATO).astype(np.int64)
    cmin = cella.min(0)
    cella -= cmin
    dim = cella.max(0) + 1
    chiave = (cella[:, 0] * dim[1] + cella[:, 1]) * dim[2] + cella[:, 2]
    ordine = np.argsort(chiave, kind='stable')
    chiavi_ord = chiave[ordine]
    uniche, inizi = np.unique(chiavi_ord, return_index=True)
    fini = np.append(inizi[1:], len(chiavi_ord))
    r = int(np.ceil(max_dist / LATO))
    t0 = time.time()
    for k, f in enumerate(info):
        t = np.asarray(f['t'], np.float32)
        R = np.asarray(f['R'], np.float32)
        c0 = np.floor(t / LATO).astype(np.int64) - cmin
        gx, gy, gz = np.meshgrid(*[np.arange(max(0, c0[i] - r), min(dim[i], c0[i] + r + 1)) for i in range(3)],
                                 indexing='ij')
        if gx.size == 0:
            continue
        cerca = ((gx * dim[1] + gy) * dim[2] + gz).ravel()
        pos = np.searchsorted(uniche, cerca)
        ok = pos < len(uniche)
        pos = pos[ok][uniche[pos[ok]] == cerca[ok]]     # celle che esistono (le chiavi sono uniche)
        if len(pos) == 0:
            continue
        candidati = np.concatenate([ordine[inizi[j]:fini[j]] for j in pos])
        d = xyz[candidati] - t
        dist = np.sqrt(np.einsum('ij,ij->i', d, d))
        dentro_r = dist < max_dist
        vicini = candidati[dentro_r]
        d, dist_v = d[dentro_r], dist[dentro_r]
        if len(vicini) == 0:
            continue
        pc = d @ R                             # terna della telecamera: x avanti, y sinistra, z su
        x = pc[:, 0]
        davanti = x > 0.1
        xs = np.where(davanti, x, 1.0)
        u = f['cx'] - f['fx'] * pc[:, 1] / xs
        v = f['cy'] - f['fy'] * pc[:, 2] / xs
        dentro = davanti & (u >= 0) & (u < f['w'] - 1) & (v >= 0) & (v < f['h'] - 1)
        if eliche:
            chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in maschere:
                maschere[chiave] = maschera_eliche(*chiave, **(
                    {'cam_t': np.array(tele['cam_pos']), 'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                    if 'cam_pos' in tele else {}))
            ok = np.nonzero(dentro)[0]
            dentro[ok] = ~maschere[chiave][v[ok].astype(int), u[ok].astype(int)]
        sel = np.nonzero(dentro)[0]
        if len(sel) == 0:
            continue
        idx = vicini[sel]
        dd = dist_v[sel]
        raggi = np.hstack([np.repeat(t[None, :], len(idx), 0), d[sel] / dd[:, None]]).astype(np.float32)
        colpo = scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
        # vista libera: la superficie non e' davanti al punto (tolleranza di ricostruisci_mappa.py)
        vis = colpo >= dd - (0.04 + 0.03 * dd)
        idx, sel, dd = idx[vis], sel[vis], dd[vis]
        im = Image.open(os.path.join(cartella_foto, f['file']))
        if ridotta > 1:
            im.draft('RGB', (im.size[0] // ridotta, im.size[1] // ridotta))
        img = np.asarray(im.convert('RGB'))
        sx, sy = img.shape[1] / f['w'], img.shape[0] / f['h']
        uu = np.minimum((u[sel] * sx).astype(int), img.shape[1] - 1)
        vv = np.minimum((v[sel] * sy).astype(int), img.shape[0] - 1)
        col = img[vv, uu].astype(np.float32)
        r2 = ((u[sel] - f['cx']) / (f['w'] / 2)) ** 2 + ((v[sel] - f['cy']) / (f['h'] / 2)) ** 2
        w = (1.0 / np.maximum(dd, 0.3) ** 2) * (1.0 - 0.4 * np.minimum(r2, 2.0) / 2.0)
        # ogni punto compare al piu' una volta per fotogramma: somma diretta, niente np.add.at
        somma[idx] += col * w[:, None]
        peso[idx] += w
        if (k + 1) % 100 == 0:
            print(f'[postproduzione] {k + 1}/{len(info)} fotogrammi, {time.time() - t0:.0f} s', flush=True)
    rgb = np.zeros((len(xyz), 3), np.uint8)
    visti = peso > 0
    rgb[visti] = np.clip(somma[visti] / peso[visti, None], 0, 255).astype(np.uint8)
    return rgb, visti


def traiettoria(run):
    """Posizioni del drone agli scatti (pose.json, terna della mappa)."""
    info = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))['fotogrammi']
    p = np.array([f['p_corpo'] for f in info if 'p_corpo' in f], np.float32)
    return p


def esporta_visore(cartella, xyz, rgb, visti, percorso, max_punti, run):
    """Nuvola per il visore: posizioni a 16 bit nel riquadro della mappa, colori a 8 bit, a blocchi
    di 800 mila punti in base64 (.txt, ~10.7 MB): le pagine pubblicate servono solo tipi noti, e un
    .bin no."""
    import base64
    os.makedirs(cartella, exist_ok=True)
    rng = np.random.default_rng(0)
    # in ordine casuale: ogni blocco copre tutta la mappa (che si infittisce man mano che i blocchi
    # arrivano), e con la grafica software il visore ne carica solo una parte
    scelti = rng.permutation(len(xyz))[:max_punti]
    p = xyz[scelti]
    lo, hi = p.min(0), p.max(0)
    q = np.round((p - lo) / np.maximum(hi - lo, 1e-6) * 65535).astype('<u2')
    c = rgb[scelti]
    f = visti[scelti].astype(np.uint8)
    blocchi = []
    per_blocco = 800_000
    for vecchio in os.listdir(cartella):
        if vecchio.startswith('punti_'):
            os.remove(os.path.join(cartella, vecchio))
    for b, i in enumerate(range(0, len(scelti), per_blocco)):
        nome = f'punti_{b}.txt'
        grezzo = (q[i:i + per_blocco].tobytes() +
                  np.hstack([c[i:i + per_blocco], f[i:i + per_blocco, None]]).astype(np.uint8).tobytes())
        with open(os.path.join(cartella, nome), 'wb') as fh:
            fh.write(base64.b64encode(grezzo))
        blocchi.append({'file': nome, 'n': int(min(per_blocco, len(scelti) - i))})
    meta = {'run': os.path.basename(os.path.abspath(run)), 'minimo': lo.tolist(), 'massimo': hi.tolist(),
            'blocchi': blocchi, 'punti_totali': int(len(xyz)), 'punti_visore': int(len(scelti)),
            'fotografati': float(visti.mean()), 'traiettoria': np.round(percorso, 3).tolist()}
    meta.update(dati_run(run, percorso))
    json.dump(meta, open(os.path.join(cartella, 'mappa.json'), 'w'))
    pagina_visore(cartella, meta)
    return meta


def pagina_visore(cartella, meta):
    """index.html del visore (scripts/visore_mappa.html) col titolo della run. La pagina legge
    mappa.json e i blocchi accanto a se': si apre da un server (python3 -m http.server nella
    cartella) o si pubblica; aperta come file il browser blocca la lettura dei dati."""
    modello = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'visore_mappa.html')
    mondo = meta.get('mondo', 'mappa').replace('_', ' ')
    titolo = f"{mondo[:1].upper()}{mondo[1:]}, volo {meta.get('ora', '')}".strip().rstrip(',')
    html = open(modello, encoding='utf-8').read().replace('{{TITOLO}}', titolo)
    open(os.path.join(cartella, 'index.html'), 'w', encoding='utf-8').write(html)
    # vista fissa per i browser senza WebGL: l'anteprima della mappa della run (se non ce n'e' gia' una)
    fissa = os.path.join(cartella, 'anteprima.png')
    run = os.path.dirname(os.path.dirname(os.path.abspath(cartella)))
    origine = os.path.join(run, 'rel_mappa3d_1_1', 'anteprima_prospettiva.png')
    if not os.path.exists(fissa) and os.path.exists(origine):
        import shutil
        shutil.copyfile(origine, fissa)


def dati_run(run, percorso):
    """Le cifre della run per il visore: tempo d'esplorazione, strada, fotogrammi, webcam."""
    import re
    d = {'strada_m': float(np.linalg.norm(np.diff(percorso, axis=0), axis=1).sum()) if len(percorso) > 1 else 0.0}
    expl = os.path.join(run, 'rel_expl_1.log')
    if os.path.exists(expl):
        m = re.findall(r'has finished exploration \(([\d.]+) s dal via\)', open(expl, errors='ignore').read())
        if m:
            d['esplorazione_s'] = float(m[-1])
    pose = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    f0 = pose['fotogrammi'][0] if pose['fotogrammi'] else {}
    d['fotogrammi'] = len(pose['fotogrammi'])
    d['webcam'] = {'larghezza': f0.get('w'), 'altezza': f0.get('h'),
                   'campo_orizzontale_gradi': pose.get('telecamera', {}).get('cam_hfov_gradi')}
    nome = os.path.basename(os.path.abspath(run))
    m = re.match(r'(\d{4}-\d{2}-\d{2})_(\d{2})(\d{2})_(.+?)_(lio|px4)', nome)
    if m:
        d['data'], d['ora'], d['mondo'] = m.group(1), f'{m.group(2)}:{m.group(3)}', m.group(4)
    return d


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--max_dist', type=float, default=8.0,
                    help='oltre questa distanza un fotogramma non colora (m)')
    ap.add_argument('--punti_visore', type=int, default=4_000_000)
    ap.add_argument('--min_conteggio', type=int, default=1, help='voxel visti meno volte si scartano')
    ap.add_argument('--dirada_ispezione', type=int, default=1,
                    help='delle foto d\'ispezione degli oggetti (30 al secondo) una ogni N (1 = tutte)')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    uscita = os.path.join(run, 'postproduzione')
    os.makedirs(uscita, exist_ok=True)
    z = np.load(os.path.join(run, 'grezzi', 'punti.npz'))
    xyz = z['centri'][z['conteggi'] >= a.min_conteggio].astype(np.float32)
    print(f'[postproduzione] {len(xyz)} punti lidar a {float(z["voxel"]) * 100:.0f} cm', flush=True)
    rgb, visti = colora_punti(xyz, run, a.max_dist, dirada=a.dirada_ispezione)
    print(f'[postproduzione] colore dalle foto per {visti.sum()}/{len(xyz)} punti ({100 * visti.mean():.1f}%)',
          flush=True)
    scrivi_ply(os.path.join(uscita, 'nuvola_completa.ply'), xyz, rgb, visti.astype(np.uint8))
    meta = esporta_visore(os.path.join(uscita, 'visore'), xyz, rgb, visti, traiettoria(run), a.punti_visore, run)
    print(f'[postproduzione] {uscita}/nuvola_completa.ply e visore/ ({meta["punti_visore"]} punti, '
          f'{len(meta["blocchi"])} blocchi)', flush=True)


if __name__ == '__main__':
    main()
