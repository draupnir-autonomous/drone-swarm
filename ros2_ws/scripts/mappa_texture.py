#!/usr/bin/env python3
"""MAPPA 3D A COLORI CON TEXTURE: la superficie ricostruita dal lidar rivestita con le foto.

ricostruisci_mappa.py colora i VERTICI (media pesata dei fotogrammi che li vedono): il dettaglio
del colore e' quello della mesh (un vertice ogni 2-4 cm) e le medie di foto un po' disallineate
sfocano. Qui si fa il texture mapping, come nei programmi di fotogrammetria:
  1. superficie: la mesh di ricostruisci_mappa.py, ripulita e ridotta (--triangoli);
  2. atlante UV (Open3D compute_uvatlas: UVAtlas, Zhou et al. 2004): la superficie si apre in
     isole piane su un'immagine quadrata (--tex pixel di lato);
  3. per ogni pixel della texture (texel): punto 3D e normale (bake_vertex_attr_textures);
  4. per ogni fotogramma, uno alla volta (memoria limitata: la proiezione di Open3D
     project_images_to_albedo teneva in memoria tutto e ha esaurito 30 GB): profondita' della
     mesh vista dalla telecamera (raggi), texel visibili (davanti, dentro l'immagine, non coperti,
     superficie girata verso la telecamera), colore bilineare dalla foto, peso
     (coseno / distanza)^POTENZA: la vista migliore domina (nitidezza), le altre ammorbidiscono le
     cuciture; somma pesata per texel;
  5. texel mai visti: grigi; bordi delle isole allargati di qualche pixel (niente cuciture nere);
  6. uscite: mappa_texture.glb e .obj (+ .mtl, .png); con --prova una parte dei fotogrammi resta
     fuori e si misura quanto la mappa li riproduce (PSNR sui pixel coperti), per la texture e per
     il colore per vertice di ricostruisci_mappa.py.

Uso: mappa_texture.py <cartella di registra_mappa> [--mesh FILE] [--triangoli 400000]
                      [--tex 8192] [--max_fotogrammi 3000] [--prova 0.05] [--uscita DIR]
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image

# Terna della telecamera di pose.json: x avanti, y a sinistra, z in alto (pc = (v - t) @ R).
# OpenCV/Open3D: x a destra, y in basso, z avanti.
A_OPENCV = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
POTENZA = 4.0          # peso = (coseno / distanza)^POTENZA
PORTATA = 8.0          # m, come la colorazione per vertice
CELLA = 1.0            # m, griglia per trovare i texel vicini a ogni telecamera


def carica_fotogrammi(cartella, max_fotogrammi):
    dati = json.load(open(os.path.join(cartella, 'fotogrammi', 'pose.json')))
    info = dati.get('fotogrammi', [])
    if len(info) > max_fotogrammi:
        info = [info[i] for i in np.linspace(0, len(info) - 1, max_fotogrammi).astype(int)]
    return info


def matrici(f):
    """Intrinseca (3x3) e estrinseca mondo->telecamera OpenCV (4x4) di un fotogramma."""
    K = np.array([[f['fx'], 0.0, f['cx']], [0.0, f['fy'], f['cy']], [0.0, 0.0, 1.0]])
    R = np.array(f['R'])
    t = np.array(f['t'])
    Rcw = A_OPENCV @ R.T
    E = np.eye(4)
    E[:3, :3] = Rcw
    E[:3, 3] = -Rcw @ t
    return K, E


def prepara_mesh(mesh, triangoli):
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_non_manifold_edges()
    if len(mesh.triangles) > triangoli:
        mesh = mesh.simplify_quadric_decimation(target_number_of_triangles=triangoli)
        mesh.remove_degenerate_triangles()
        mesh.remove_non_manifold_edges()
    gruppi, quanti, _ = mesh.cluster_connected_triangles()
    gruppi, quanti = np.asarray(gruppi), np.asarray(quanti)
    mesh.remove_triangles_by_mask(quanti[gruppi] < 50)
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh


def profondita(scena, K, E, w, h):
    """z della telecamera (m) della mesh per ogni pixel (inf dove non c'e' niente)."""
    raggi = o3d.t.geometry.RaycastingScene.create_rays_pinhole(
        o3d.core.Tensor(K, o3d.core.float64), o3d.core.Tensor(E, o3d.core.float64), w, h)
    ris = scena.cast_rays(raggi)
    t = ris['t_hit'].numpy()
    d = raggi.numpy()[..., 3:]
    asse = E[2, :3]                         # asse ottico nel mondo (riga z di Rcw)
    return (t * (d @ asse)).astype(np.float32), ris


def bilineare(img, u, v):
    u0 = np.clip(np.floor(u).astype(np.int32), 0, img.shape[1] - 2)
    v0 = np.clip(np.floor(v).astype(np.int32), 0, img.shape[0] - 2)
    du, dv = (u - u0)[:, None], (v - v0)[:, None]
    return (img[v0, u0] * (1 - du) * (1 - dv) + img[v0, u0 + 1] * du * (1 - dv) +
            img[v0 + 1, u0] * (1 - du) * dv + img[v0 + 1, u0 + 1] * du * dv)


def dilata(tex, valido, passi):
    """Allarga i colori dei texel validi nei vicini vuoti (bordi delle isole), passi volte."""
    tex, valido = tex.copy(), valido.copy()
    for _ in range(passi):
        somma = np.zeros_like(tex)
        n = np.zeros(valido.shape, np.float32)
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            sv = np.roll(valido, (dy, dx), axis=(0, 1))
            somma += np.roll(tex, (dy, dx), axis=(0, 1)) * sv[..., None]
            n += sv
        nuovi = (~valido) & (n > 0)
        tex[nuovi] = somma[nuovi] / n[nuovi, None]
        valido |= nuovi
    return tex


def texture(mesh, cartella, info, tex_size, t0):
    mt = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
    mt.compute_uvatlas(size=tex_size, gutter=2.0,
                       parallel_partitions=max(1, len(mesh.triangles) // 40000))
    print(f'[texture] atlante UV {tex_size}x{tex_size} ({time.time() - t0:.0f} s)', flush=True)
    mt.vertex['posizioni'] = mt.vertex.positions.clone()
    cotti = mt.bake_vertex_attr_textures(tex_size, {'posizioni', 'normals'}, margin=0.0, fill=0.0,
                                         update_material=False)
    pos_tex = cotti['posizioni'].numpy().reshape(-1, 3)
    nor_tex = cotti['normals'].numpy().reshape(-1, 3)
    del cotti
    valido = np.linalg.norm(nor_tex, axis=1) > 0.5
    idx = np.flatnonzero(valido)
    P = pos_tex[idx].astype(np.float32)
    N = nor_tex[idx].astype(np.float32)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    del pos_tex, nor_tex
    print(f'[texture] {len(idx)} texel sulla superficie ({time.time() - t0:.0f} s)', flush=True)
    # griglia per trovare in fretta i texel vicini a una telecamera
    cella = np.floor(P[:, :2] / CELLA).astype(np.int64)
    chiave = cella[:, 0] * 100000 + cella[:, 1]
    ordine = np.argsort(chiave, kind='stable')
    P, N, idx, chiave = P[ordine], N[ordine], idx[ordine], chiave[ordine]
    uniche, inizi = np.unique(chiave, return_index=True)
    fini = np.append(inizi[1:], len(chiave))
    blocchi = {int(k): (int(a), int(b)) for k, a, b in zip(uniche, inizi, fini)}
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(mt)
    somma = np.zeros((len(P), 3), np.float32)
    peso = np.zeros(len(P), np.float32)
    r = int(np.ceil(PORTATA / CELLA))
    for n_f, f in enumerate(info):
        K, E = matrici(f)
        w, h = int(f['w']), int(f['h'])
        t_cam = np.array(f['t'])
        c0 = np.floor(t_cam[:2] / CELLA).astype(np.int64)
        tratti = [blocchi[k] for k in ((c0[0] + dx) * 100000 + (c0[1] + dy)
                                       for dx in range(-r, r + 1) for dy in range(-r, r + 1))
                  if k in blocchi]
        if not tratti:
            continue
        sel = np.concatenate([np.arange(a, b) for a, b in tratti])
        q = P[sel]
        pc = (q - t_cam) @ E[:3, :3].T.astype(np.float32)
        z = pc[:, 2]
        ok = (z > 0.1) & (z < PORTATA)
        u = K[0, 0] * pc[:, 0] / np.where(ok, z, 1) + K[0, 2]
        v = K[1, 1] * pc[:, 1] / np.where(ok, z, 1) + K[1, 2]
        ok &= (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
        verso = t_cam.astype(np.float32) - q
        dist = np.linalg.norm(verso, axis=1)
        coseno = np.einsum('ij,ij->i', N[sel], verso) / np.maximum(dist, 1e-6)
        ok &= coseno > 0.15
        if not ok.any():
            continue
        prof, _ = profondita(scena, K, E, w, h)
        ui, vi = u[ok].astype(np.int32), v[ok].astype(np.int32)
        visibile = np.abs(prof[vi, ui] - z[ok]) < 0.03 + 0.01 * z[ok]
        scelti = np.flatnonzero(ok)[visibile]
        if len(scelti) == 0:
            continue
        img = np.asarray(Image.open(os.path.join(cartella, 'fotogrammi', f['file'])).convert('RGB'),
                         np.float32) / 255.0
        col = bilineare(img, u[scelti], v[scelti])
        wgt = (coseno[scelti] / np.maximum(dist[scelti], 0.5)) ** POTENZA
        dove = sel[scelti]            # texel tutti diversi in un fotogramma: niente np.add.at
        somma[dove] += col * wgt[:, None]
        peso[dove] += wgt
        if (n_f + 1) % 200 == 0:
            print(f'[texture] {n_f + 1}/{len(info)} fotogrammi ({time.time() - t0:.0f} s)', flush=True)
    colorati = peso > 0
    print(f'[texture] texel colorati {100 * colorati.mean():.1f}% ({time.time() - t0:.0f} s)', flush=True)
    tex = np.full((tex_size * tex_size, 3), 0.6, np.float32)
    tex[idx[colorati]] = somma[colorati] / peso[colorati, None]
    pieno = np.zeros(tex_size * tex_size, bool)
    pieno[idx] = True
    tex = dilata(tex.reshape(tex_size, tex_size, 3), pieno.reshape(tex_size, tex_size), 4)
    img = o3d.t.geometry.Image(o3d.core.Tensor((np.clip(tex, 0, 1) * 255).astype(np.uint8)))
    mt.material.set_default_properties()
    mt.material.texture_maps['albedo'] = img
    del mt.vertex['posizioni']
    return mt, img, scena


def rendi_raggi(scena, uv, tex, tri, colv, K, E, w, h, portata=30.0):
    """Immagine della mappa vista da (K, E), con i raggi (senza OpenGL): texture e, se colv non e'
    vuoto, colore per vertice. Pixel senza superficie: neri."""
    prof, ris = profondita(scena, K, E, w, h)
    pid = ris['primitive_ids'].numpy().reshape(-1)
    bar = ris['primitive_uvs'].numpy().reshape(-1, 2)
    colpito = (pid != o3d.t.geometry.RaycastingScene.INVALID_ID) & (prof.reshape(-1) < portata)
    img_t = np.zeros((h * w, 3), np.float32)
    img_v = np.zeros((h * w, 3), np.float32)
    p, b = pid[colpito], bar[colpito]
    pesi = np.stack([1 - b[:, 0] - b[:, 1], b[:, 0], b[:, 1]], 1)
    uvp = np.einsum('nk,nkd->nd', pesi, uv[p])
    # nella texture di Open3D la riga e' 1 - v (verificato su bake_vertex_attr_textures)
    tx = np.clip(uvp[:, 0] * (tex.shape[1] - 1), 0, tex.shape[1] - 1)
    ty = np.clip((1.0 - uvp[:, 1]) * (tex.shape[0] - 1), 0, tex.shape[0] - 1)
    img_t[colpito] = bilineare(tex, tx, ty)
    if len(colv):
        img_v[colpito] = np.einsum('nk,nkd->nd', pesi, colv[tri[p]])
    return img_t.reshape(h, w, 3), img_v.reshape(h, w, 3), colpito.reshape(h, w)


def anteprime(scena, mt, legacy, tex_img, info, cartella, uscita, n=4):
    """Per alcuni fotogrammi: foto vera | mappa con texture | mappa col colore per vertice."""
    tex = np.asarray(tex_img.as_tensor().numpy(), np.float32) / 255.0
    uv = mt.triangle['texture_uvs'].numpy()
    tri = np.asarray(legacy.triangles)
    colv = np.asarray(legacy.vertex_colors)
    scelti = [info[i] for i in np.linspace(0, len(info) - 1, n).astype(int)]
    righe = []
    for f in scelti:
        K, E = matrici(f)
        w, h = int(f['w']), int(f['h'])
        vero = np.asarray(Image.open(os.path.join(cartella, 'fotogrammi', f['file'])).convert('RGB'),
                          np.float32) / 255.0
        it, iv, _ = rendi_raggi(scena, uv, tex, tri, colv, K, E, w, h)
        righe.append(np.hstack([vero, it, iv]))
    Image.fromarray((np.clip(np.vstack(righe), 0, 1) * 255).astype(np.uint8)).save(
        os.path.join(uscita, 'confronto_foto_texture_vertici.png'))


def fedelta(mt_legacy_colori, mt_tex, scena, cartella, tenuti, tex_img):
    """PSNR dei fotogrammi tenuti fuori: mappa con texture e mappa coi colori per vertice."""
    tex = np.asarray(tex_img.as_tensor().numpy(), np.float32) / 255.0
    uv = mt_tex.triangle['texture_uvs'].numpy()          # (n_tri, 3, 2)
    tri = np.asarray(mt_legacy_colori.triangles)
    colv = np.asarray(mt_legacy_colori.vertex_colors)
    risultati = []
    for f in tenuti:
        K, E = matrici(f)
        w, h = int(f['w']), int(f['h'])
        prof, ris = profondita(scena, K, E, w, h)
        pid = ris['primitive_ids'].numpy().reshape(-1)
        bar = ris['primitive_uvs'].numpy().reshape(-1, 2)
        colpito = (pid != o3d.t.geometry.RaycastingScene.INVALID_ID) & (prof.reshape(-1) < PORTATA)
        if colpito.sum() < 1000:
            continue
        p, b = pid[colpito], bar[colpito]
        pesi = np.stack([1 - b[:, 0] - b[:, 1], b[:, 0], b[:, 1]], 1)
        uvp = np.einsum('nk,nkd->nd', pesi, uv[p])
        # nella texture di Open3D la riga e' 1 - v (verificato su bake_vertex_attr_textures)
        tx = np.clip(uvp[:, 0] * (tex.shape[1] - 1), 0, tex.shape[1] - 1)
        ty = np.clip((1.0 - uvp[:, 1]) * (tex.shape[0] - 1), 0, tex.shape[0] - 1)
        resa_tex = bilineare(tex, tx, ty)
        resa_v = np.einsum('nk,nkd->nd', pesi, colv[tri[p]]) if len(colv) else None
        vero = np.asarray(Image.open(os.path.join(cartella, 'fotogrammi', f['file'])).convert('RGB'),
                          np.float32).reshape(-1, 3)[colpito] / 255.0
        p_tex = 10 * np.log10(1.0 / max(((resa_tex - vero) ** 2).mean(), 1e-12))
        p_v = 10 * np.log10(1.0 / max(((resa_v - vero) ** 2).mean(), 1e-12)) if resa_v is not None else np.nan
        risultati.append((p_tex, p_v))
    return np.array(risultati)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cartella')
    ap.add_argument('--mesh', default='', help='di serie <cartella>/mappa_realistica.ply')
    ap.add_argument('--triangoli', type=int, default=400000)
    ap.add_argument('--tex', type=int, default=8192, help='lato della texture in pixel')
    ap.add_argument('--max_fotogrammi', type=int, default=3000)
    ap.add_argument('--prova', type=float, default=0.0,
                    help='frazione di fotogrammi tenuti fuori per misurare la fedelta\' (PSNR)')
    ap.add_argument('--uscita', default='', help='di serie la cartella stessa')
    a = ap.parse_args()
    t0 = time.time()
    uscita = a.uscita or a.cartella
    os.makedirs(uscita, exist_ok=True)
    originale = o3d.io.read_triangle_mesh(a.mesh or os.path.join(a.cartella, 'mappa_realistica.ply'))
    if len(originale.triangles) == 0:
        sys.exit('[texture] mesh vuota o mancante: prima ricostruisci_mappa.py')
    mesh = prepara_mesh(o3d.geometry.TriangleMesh(originale), a.triangoli)
    print(f'[texture] mesh: {len(mesh.vertices)} vertici, {len(mesh.triangles)} triangoli '
          f'({time.time() - t0:.0f} s)', flush=True)
    info = carica_fotogrammi(a.cartella, a.max_fotogrammi)
    rng = np.random.default_rng(0)
    prova = np.zeros(len(info), bool)
    if a.prova > 0:
        prova[rng.choice(len(info), max(1, int(a.prova * len(info))), replace=False)] = True
    usati = [f for f, p in zip(info, prova) if not p]
    tenuti = [f for f, p in zip(info, prova) if p]
    mt, img, scena = texture(mesh, a.cartella, usati, a.tex, t0)
    o3d.t.io.write_image(os.path.join(uscita, 'mappa_texture.png'), img)
    for nome in ('mappa_texture.glb', 'mappa_texture.obj'):
        o3d.t.io.write_triangle_mesh(os.path.join(uscita, nome), mt)
    print(f'[texture] scritti mappa_texture.glb/.obj/.png in {uscita} ({time.time() - t0:.0f} s)',
          flush=True)
    try:
        anteprime(scena, mt, mesh, img, tenuti or usati, a.cartella, uscita)
        print(f'[texture] confronto_foto_texture_vertici.png in {uscita}', flush=True)
    except Exception as e:     # le anteprime non devono far perdere la mappa
        print(f'[texture] anteprime non riuscite: {e}', flush=True)
    if tenuti:
        # la mesh coi colori per vertice, ridotta allo stesso modo, per il confronto
        ris = fedelta(mesh, mt, scena, a.cartella, tenuti, img)
        if len(ris):
            print(f'[texture] fedelta\' su {len(ris)} fotogrammi mai usati per colorare: PSNR mediano '
                  f'texture {np.nanmedian(ris[:, 0]):.1f} dB, colore per vertice '
                  f'{np.nanmedian(ris[:, 1]):.1f} dB', flush=True)


if __name__ == '__main__':
    main()
