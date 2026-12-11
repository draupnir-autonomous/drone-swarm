#!/usr/bin/env python3
"""SUPERFICIE CON TEXTURE DALLE FOTO (11 dicembre 2026). Dopo il volo, dai dati grezzi della run
(POSTPRODUZIONE=1): la superficie ricostruita dal lidar (rel_mappa3d_1_1/mappa_realistica.ply) con una
texture presa dalle foto a ~0.5 cm per pixel, invece di un colore per vertice (~10 cm) o di ~100
milioni di punti. La geometria resta quella del lidar (precisa a ~1 cm); il dettaglio lo da' la
webcam (un pixel copre ~2 mm a 3 m).

Come:
  1. per ogni triangolo le due foto migliori: impronta del pixel piu' piccola (distanza / fx / coseno
     dell'angolo, piu' i bordi dell'immagine), triangolo davanti alla telecamera, vista libera (raggio
     contro la superficie), fuori dalle pale delle eliche; pose allo scatto (pose_allo_scatto);
  2. i triangoli fotografati in riquadri di al piu' --area_riquadro m2, ciascuno con un atlante UV
     (UVAtlas di Open3D) di --lato x --lato pixel;
  3. ogni pixel della texture: punto 3D (raggi sul piano dell'atlante), colore dalla foto migliore
     del suo triangolo (la seconda se ci cade fuori, il colore del vertice se nessuna), bilineare;
  4. superficie.obj + superficie.mtl + texture_<i>.jpg (CloudCompare, MeshLab, Blender).
I triangoli mai fotografati restano grigi, senza texture.

Uso: superficie_texture.py <cartella_run> [--texel 0.005] [--lato 8192] [--max_dist 8]
Esce in <run>/postproduzione/superficie_texture/.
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
from ricostruisci_mappa import maschera_eliche, pose_allo_scatto  # noqa: E402

Image.MAX_IMAGE_PIXELS = None


def carica_superficie(run):
    mesh = o3d.io.read_triangle_mesh(os.path.join(run, 'rel_mappa3d_1_1', 'mappa_realistica.ply'))
    n0 = len(mesh.triangles)
    # UVAtlas vuole una superficie "manifold": via doppioni, degeneri e spigoli condivisi da 3+ triangoli
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_non_manifold_edges()
    mesh.remove_unreferenced_vertices()
    print(f'[texture] superficie: {len(mesh.triangles)} triangoli ({n0 - len(mesh.triangles)} tolti), '
          f'{mesh.get_surface_area():.0f} m2', flush=True)
    return mesh


def migliori_foto(V, T, info, tele, grezzi, max_dist, cos_min, scena):
    """Per triangolo le due foto migliori (indici in info, -1 se nessuna) e la loro impronta (m/pixel)."""
    P = V[T]
    cen = P.mean(1)
    nrm = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    n = len(T)
    k1 = np.full(n, -1, np.int32)
    k2 = np.full(n, -1, np.int32)
    s1 = np.full(n, np.inf, np.float32)
    s2 = np.full(n, np.inf, np.float32)
    eliche = not tele.get('reale', False)
    maschere = {}
    t0 = time.time()
    for k, f in enumerate(info):
        t = np.asarray(f['t'])
        R = np.asarray(f['R'])
        d = cen - t
        dist = np.linalg.norm(d, axis=1)
        c = np.nonzero(dist < max_dist)[0]
        if len(c) == 0:
            continue
        d, dist = d[c], dist[c]
        pc = d @ R                                 # telecamera: x avanti, y sinistra, z su
        x = pc[:, 0]
        ok = x > 0.1
        xs = np.where(ok, x, 1.0)
        u = f['cx'] - f['fx'] * pc[:, 1] / xs
        v = f['cy'] - f['fy'] * pc[:, 2] / xs
        cosa = -np.einsum('ij,ij->i', nrm[c], d) / dist     # normale verso la telecamera
        ok &= (u >= 0) & (u < f['w'] - 1) & (v >= 0) & (v < f['h'] - 1) & (cosa > cos_min)
        if eliche and ok.any():
            chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in maschere:
                maschere[chiave] = maschera_eliche(*chiave, **(
                    {'cam_t': np.array(tele['cam_pos']), 'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                    if 'cam_pos' in tele else {}))
            i = np.nonzero(ok)[0]
            ok[i] = ~maschere[chiave][v[i].astype(int), u[i].astype(int)]
        i = np.nonzero(ok)[0]
        if len(i) == 0:
            continue
        raggi = np.hstack([np.repeat(t[None, :], len(i), 0), d[i] / dist[i, None]]).astype(np.float32)
        colpo = scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
        vis = colpo >= dist[i] - (0.05 + 0.02 * dist[i])
        i = i[vis]
        idx = c[i]
        r2 = ((u[i] - f['cx']) / (f['w'] / 2)) ** 2 + ((v[i] - f['cy']) / (f['h'] / 2)) ** 2
        s = (dist[i] / (f['fx'] * cosa[i]) * (1.0 + 0.5 * r2)).astype(np.float32)
        meglio1 = s < s1[idx]
        a = idx[meglio1]
        s2[a], k2[a] = s1[a], k1[a]
        s1[a], k1[a] = s[meglio1], k
        meglio2 = ~meglio1 & (s < s2[idx])
        b = idx[meglio2]
        s2[b], k2[b] = s[meglio2], k
        if (k + 1) % 100 == 0:
            print(f'[texture] foto migliori: {k + 1}/{len(info)} fotogrammi, {time.time() - t0:.0f} s', flush=True)
    return k1, k2, s1


def riquadri(cen, area, area_max):
    """Bisezione lungo l'asse orizzontale piu' lungo finche' ogni riquadro ha al piu' area_max m2."""
    da_fare, fatti = [np.arange(len(cen))], []
    while da_fare:
        g = da_fare.pop()
        if area[g].sum() <= area_max or len(g) < 2000:
            fatti.append(g)
            continue
        asse = int(np.argmax(np.ptp(cen[g, :2], axis=0)))
        g = g[np.argsort(cen[g, asse])]
        meta = int(np.searchsorted(np.cumsum(area[g]), area[g].sum() / 2))
        da_fare += [g[:meta], g[meta:]]
    return fatti


def atlante(V, T, lato):
    """UV per angolo di triangolo (N, 3, 2) in [0, 1] con UVAtlas, o None se fallisce."""
    usati, inv = np.unique(T, return_inverse=True)
    m = o3d.t.geometry.TriangleMesh()
    m.vertex.positions = o3d.core.Tensor(V[usati].astype(np.float32))
    m.triangle.indices = o3d.core.Tensor(inv.reshape(-1, 3).astype(np.int64))
    try:
        m.compute_uvatlas(size=lato, gutter=2.0, parallel_partitions=8)
    except Exception as e:      # noqa: BLE001 - UVAtlas segnala cosi' le superfici non manifold
        print(f'[texture] UVAtlas non riuscito: {e}', flush=True)
        return None
    return m.triangle.texture_uvs.numpy().astype(np.float64)


def leggi_foto(grezzi, f, cache):
    if f['file'] not in cache:
        if len(cache) > 6:
            cache.pop(next(iter(cache)))
        cache[f['file']] = np.asarray(Image.open(os.path.join(grezzi, 'fotogrammi', f['file'])).convert('RGB'),
                                      np.float32)
    return cache[f['file']]


def campiona(img, u, v):
    """Colore bilineare (u colonne, v righe)."""
    h, w = img.shape[:2]
    u = np.clip(u, 0, w - 1.001)
    v = np.clip(v, 0, h - 1.001)
    x0, y0 = u.astype(np.int64), v.astype(np.int64)
    ax, ay = (u - x0)[:, None], (v - y0)[:, None]
    return ((img[y0, x0] * (1 - ax) + img[y0, x0 + 1] * ax) * (1 - ay)
            + (img[y0 + 1, x0] * (1 - ax) + img[y0 + 1, x0 + 1] * ax) * ay)


def proietta(f, p):
    pc = (p - np.asarray(f['t'])) @ np.asarray(f['R'])
    x = pc[:, 0]
    xs = np.where(x > 0.05, x, 1.0)
    u = f['cx'] - f['fx'] * pc[:, 1] / xs
    v = f['cy'] - f['fy'] * pc[:, 2] / xs
    return u, v, (x > 0.05) & (u >= 0) & (u < f['w'] - 1) & (v >= 0) & (v < f['h'] - 1)


def cuoci(V, T, uv, k1, k2, colori_v, info, grezzi, lato, eliche):
    """Texture lato x lato del riquadro: raggi sul piano dell'atlante -> triangolo e baricentriche ->
    punto 3D -> colore dalla foto migliore (poi la seconda, poi il colore dei vertici)."""
    n = len(T)
    piano = o3d.t.geometry.RaycastingScene()
    pv = np.zeros((n * 3, 3), np.float32)
    pv[:, :2] = (uv.reshape(-1, 2) * lato).astype(np.float32)
    piano.add_triangles(o3d.core.Tensor(pv), o3d.core.Tensor(np.arange(n * 3, dtype=np.uint32).reshape(-1, 3)))
    tex = np.zeros((lato * lato, 3), np.uint8)
    pieno = np.zeros(lato * lato, bool)
    cache = {}
    righe = max(1, 4_000_000 // lato)
    nessuna = np.iinfo(np.uint32).max
    for r0 in range(0, lato, righe):
        r1 = min(lato, r0 + righe)
        yy, xx = np.mgrid[r0:r1, 0:lato]
        o = np.zeros((xx.size, 6), np.float32)
        o[:, 0], o[:, 1], o[:, 2], o[:, 5] = xx.ravel() + 0.5, yy.ravel() + 0.5, 1.0, -1.0
        ris = piano.cast_rays(o3d.core.Tensor(o))
        tri = ris['primitive_ids'].numpy()
        sel = np.nonzero(tri != nessuna)[0]
        if len(sel) == 0:
            continue
        tri = tri[sel].astype(np.int64)
        b = ris['primitive_uvs'].numpy()[sel].astype(np.float64)
        w0 = 1.0 - b[:, 0] - b[:, 1]
        P = V[T[tri]]
        p = P[:, 0] * w0[:, None] + P[:, 1] * b[:, :1] + P[:, 2] * b[:, 1:2]
        col = (colori_v[T[tri, 0]] * w0[:, None] + colori_v[T[tri, 1]] * b[:, :1]
               + colori_v[T[tri, 2]] * b[:, 1:2])
        fatto = np.zeros(len(sel), bool)
        for kk in (k1, k2):
            kt = kk[tri]
            da = np.nonzero(~fatto & (kt >= 0))[0]
            if len(da) == 0:
                continue
            ordine = da[np.argsort(kt[da], kind='stable')]
            ks, inizi = np.unique(kt[ordine], return_index=True)
            for j, k in enumerate(ks):
                g = ordine[inizi[j]:(inizi[j + 1] if j + 1 < len(ks) else len(ordine))]
                f = info[k]
                u, v, ok = proietta(f, p[g])
                if eliche is not None and ok.any():
                    m = eliche.get((f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy']))
                    if m is not None:
                        i = np.nonzero(ok)[0]
                        ok[i] = ~m[v[i].astype(int), u[i].astype(int)]
                g, u, v = g[ok], u[ok], v[ok]
                if len(g):
                    col[g] = campiona(leggi_foto(grezzi, f, cache), u, v)
                    fatto[g] = True
        pix = (yy.ravel()[sel] * lato + xx.ravel()[sel])
        tex[pix] = np.clip(col, 0, 255).astype(np.uint8)
        pieno[pix] = True
    return tex.reshape(lato, lato, 3), pieno.reshape(lato, lato)


def allarga(tex, pieno, passi=6):
    """Riempie i pixel vuoti attorno alle isole dell'atlante (niente bordi neri da lontano)."""
    tex = tex.astype(np.float32)
    for _ in range(passi):
        somma = np.zeros_like(tex)
        quanti = np.zeros(pieno.shape, np.float32)
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            somma += np.roll(np.roll(tex * pieno[..., None], dy, 0), dx, 1)
            quanti += np.roll(np.roll(pieno, dy, 0), dx, 1)
        nuovi = ~pieno & (quanti > 0)
        tex[nuovi] = somma[nuovi] / quanti[nuovi, None]
        pieno = pieno | nuovi
    return tex.astype(np.uint8)


def scrivi_obj(cartella, V, gruppi, grigi):
    """superficie.obj/.mtl: un materiale con texture per riquadro, uno grigio per il resto."""
    with open(os.path.join(cartella, 'superficie.mtl'), 'w') as m:
        for i, _ in enumerate(gruppi):
            m.write(f'newmtl riquadro_{i}\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 1\nmap_Kd texture_{i}.jpg\n\n')
        m.write('newmtl senza_foto\nKa 0.55 0.55 0.55\nKd 0.55 0.55 0.55\nKs 0 0 0\nillum 1\n')
    with open(os.path.join(cartella, 'superficie.obj'), 'w') as o:
        o.write('# superficie_texture.py: superficie del lidar con texture dalle foto\nmtllib superficie.mtl\n')
        np.savetxt(o, V, fmt='v %.4f %.4f %.4f')
        base = 1
        for i, (T, uv) in enumerate(gruppi):
            vt = uv.reshape(-1, 2).copy()
            vt[:, 1] = 1.0 - vt[:, 1]                     # OBJ: v dal basso, immagini dall'alto
            np.savetxt(o, vt, fmt='vt %.6f %.6f')
            o.write(f'usemtl riquadro_{i}\n')
            f = np.empty((len(T), 6), np.int64)
            f[:, 0::2] = T + 1
            f[:, 1::2] = base + np.arange(len(T) * 3).reshape(-1, 3)
            np.savetxt(o, f, fmt='f %d/%d %d/%d %d/%d')
            base += len(T) * 3
        if len(grigi):
            o.write('usemtl senza_foto\n')
            np.savetxt(o, grigi + 1, fmt='f %d %d %d')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--texel', type=float, default=0.005, help='lato di un pixel della texture (m)')
    ap.add_argument('--lato', type=int, default=8192, help='lato di ogni texture (pixel)')
    ap.add_argument('--max_dist', type=float, default=8.0, help='oltre questa distanza una foto non conta (m)')
    ap.add_argument('--angolo_max', type=float, default=75.0, help='angolo massimo fra vista e normale (gradi)')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    grezzi = os.path.join(run, 'grezzi')
    uscita = os.path.join(run, 'postproduzione', 'superficie_texture')
    os.makedirs(uscita, exist_ok=True)
    t0 = time.time()
    dati = json.load(open(os.path.join(grezzi, 'fotogrammi', 'pose.json')))
    tele = dati.get('telecamera', {})
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    mesh = carica_superficie(run)
    V = np.asarray(mesh.vertices)
    T = np.asarray(mesh.triangles).astype(np.int64)
    colori_v = (np.asarray(mesh.vertex_colors) * 255.0 if mesh.has_vertex_colors()
                else np.full((len(V), 3), 140.0))
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    k1, k2, s1 = migliori_foto(V, T, info, tele, grezzi, a.max_dist, np.cos(np.radians(a.angolo_max)), scena)
    foto = np.nonzero(k1 >= 0)[0]
    P = V[T]
    area = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    print(f'[texture] triangoli fotografati {len(foto)}/{len(T)} ({area[foto].sum():.0f} di {area.sum():.0f} m2), '
          f'impronta mediana {1000 * np.median(s1[foto]):.1f} mm/pixel ({time.time() - t0:.0f} s)', flush=True)
    # ~60% dell'atlante e' occupato dalle isole (UVAtlas col margine): area per riquadro
    area_max = 0.6 * (a.lato * a.texel) ** 2
    gruppi_idx = riquadri(P[foto].mean(1), area[foto], area_max)
    eliche = None
    if not tele.get('reale', False):
        eliche = {}
        for f in info:
            chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in eliche:
                eliche[chiave] = maschera_eliche(*chiave, **(
                    {'cam_t': np.array(tele['cam_pos']), 'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                    if 'cam_pos' in tele else {}))
    gruppi, senza = [], [np.setdiff1d(np.arange(len(T)), foto)]
    for i, g in enumerate(gruppi_idx):
        tri = foto[g]
        uv = atlante(V, T[tri], a.lato)
        if uv is None:
            senza.append(tri)
            continue
        tex, pieno = cuoci(V, T[tri], uv, k1[tri], k2[tri], colori_v, info, grezzi, a.lato, eliche)
        tex = allarga(tex, pieno)
        Image.fromarray(tex).save(os.path.join(uscita, f'texture_{len(gruppi)}.jpg'), quality=90)
        gruppi.append((T[tri], uv))
        lato_mm = 1000 * np.sqrt(area[tri].sum() / max(pieno.sum(), 1))
        print(f'[texture] riquadro {i + 1}/{len(gruppi_idx)}: {len(tri)} triangoli, {area[tri].sum():.0f} m2, '
              f'{100 * pieno.mean():.0f}% dell\'atlante, {lato_mm:.1f} mm per pixel ({time.time() - t0:.0f} s)', flush=True)
    grigi = T[np.concatenate(senza)] if senza else np.zeros((0, 3), np.int64)
    scrivi_obj(uscita, V, gruppi, grigi)
    json.dump({'riquadri': len(gruppi), 'lato': a.lato, 'texel_m': a.texel, 'triangoli': int(len(T)),
               'triangoli_con_foto': int(len(foto)), 'area_m2': float(area.sum()),
               'area_con_foto_m2': float(area[foto].sum()),
               'impronta_mediana_mm': float(1000 * np.median(s1[foto]))},
              open(os.path.join(uscita, 'superficie.json'), 'w'), indent=1)
    print(f'[texture] {uscita}/superficie.obj ({len(gruppi)} texture {a.lato}x{a.lato}) in {time.time() - t0:.0f} s',
          flush=True)


if __name__ == '__main__':
    main()
