#!/usr/bin/env python3
"""GEMELLO DIGITALE DEGLI OGGETTI ISPEZIONATI (14 dicembre 2026, richiesta dell'utente: "appena
riconosce un oggetto fra quelli desiderati ci gira intorno finche' non l'ha scansionato e ricreato un
gemello digitale in alta fedelta'"). Dopo il volo, dai dati grezzi della run (POSTPRODUZIONE=1,
SCANSIONI=1, meglio con SCANSIONI_VOXEL=0.005) e dagli oggetti di rileva_oggetti.py
(rel_oggetti_1.json), per ogni oggetto ispezionato (con --tutti, ogni oggetto confermato):
  1. i punti del lidar di TUTTE le scansioni dentro il suo ingombro piu' --margine, senza il suolo
     (piano trovato nella fascia piu' bassa) e senza i punti isolati, mediati su voxel di --voxel m
     con la direzione da cui sono stati visti (le normali guardano il sensore), poi levigati (ogni
     punto sul piano dei suoi --liscia vicini: via il rumore del lidar);
  2. la nuvola densa colorata dalle foto (vista libera, eliche escluse: postproduzione.colora_punti)
     -> nuvola.ply;
  3. la superficie di Poisson (--profondita) tagliata dove i punti mancano -> superficie_dettaglio.ply
     (geometria fine, colore per vertice); semplificata a ~4 cm2 per triangolo e con la texture dalle
     foto (per ogni pixel la mediana delle --viste foto migliori del suo triangolo) a --texel m per pixel
     -> superficie.obj, superficie.mtl, texture_*.jpg (CloudCompare, MeshLab, Blender);
     Foto: i fotogrammi chiave della mappa e quelli fitti dell'ispezione (registra_mappa.py, una ogni
     ~10 cm durante il giro attorno all'oggetto, 14 dicembre 2026). Telecamera a infrarossi (registrata
     con --ir): dove la mediana a colori e' buia (luminanza sotto --ir_scuro), il pixel prende la
     mediana delle 2 viste a infrarossi migliori, in grigio, se e' piu' luminosa di almeno --ir_margine
     (illuminatore della webcam al buio); in simulazione Gazebo non simula l'infrarosso (la stessa scena in
     grigio), quindi non deve cambiare quasi niente;
  4. anteprima.jpg (quattro viste della superficie con texture) e scheda.json: classe, posizione,
     ingombro orientato (lunghezza, larghezza, altezza), punti, area, foto usate, impronta del
     pixel; in simulazione anche la fedelta' contro la forma VERA del modello (distanza dei vertici
     dalla geometria del mondo, e quanta parte della forma vera il gemello copre entro 2 cm).
Uso: gemello_digitale.py <cartella run> [--oggetti file.json] [--tutti] [--voxel 0.005] [--texel 0.002]
Esce in <run>/gemelli/<id>_<classe>/.
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import open3d as o3d
from PIL import Image

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import superficie_texture as st  # noqa: E402
from superficie_texture import atlante_celle  # noqa: E402
from oggetti import _gruppi, classe_modello  # noqa: E402
from postproduzione import colora_punti  # noqa: E402
from controllo_pose import scartate  # noqa: E402
from ricostruisci_mappa import maschera_eliche, pose_allo_scatto, superficie_del_volo  # noqa: E402


def vicini(dati, domande):
    """Per ogni punto di domande: indice e distanza del punto piu' vicino di dati (Open3D, vettoriale)."""
    nns = o3d.core.nns.NearestNeighborSearch(o3d.core.Tensor(np.ascontiguousarray(dati, np.float32)))
    nns.knn_index()
    idx, d2 = nns.knn_search(o3d.core.Tensor(np.ascontiguousarray(domande, np.float32)), 1)
    return idx.numpy()[:, 0].astype(np.int64), np.sqrt(d2.numpy()[:, 0])


def punti_oggetto(sc, centro, meta_lati, margine):
    """Punti (e direzione verso il sensore) di tutte le scansioni dentro l'ingombro allargato."""
    P = sc['punti']
    lo = (centro - meta_lati - margine).astype(np.float32)
    hi = (centro + meta_lati + margine).astype(np.float32)
    lo[2] = centro[2] - meta_lati[2] - 0.6        # sotto: il suolo serve a trovarne il piano
    dentro = np.nonzero(np.all((P >= lo) & (P <= hi), axis=1))[0]
    scan = np.searchsorted(sc['inizi'], dentro, side='right') - 1
    Q = P[dentro].astype(np.float64)
    d = sc['sensori'][scan].astype(np.float64) - Q
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-6)
    return Q, d


def togli_suolo(Q, d, soglia=0.025, piani=3):
    """Piani orizzontali nella fascia piu' bassa (40 cm) e punti entro soglia da loro (o sotto) via: fino a
    `piani` livelli, perche' un oggetto sul marciapiede ha accanto anche la strada (idrante del parco:
    con un piano solo restavano pezzi di marciapiede attorno alla base, 0.86 m di larghezza invece di 0.41).
    I piani dopo il primo solo se quasi orizzontali (8 gradi) ed entro 25 cm dal primo, al centro
    dell'oggetto (15 dicembre 2026: tolto il suolo, il RANSAC trovava a volte un "piano" fra le gomme e il
    fondo di un'auto e ne cancellava i 40 cm piu' bassi; un marciapiede sta 10-20 cm sopra la strada).
    Ritorna anche il piano piu' basso."""
    trovati = []
    o3d.utility.random.seed(0)          # RANSAC ripetibile: lo stesso gemello a ogni ricostruzione
    xy = Q[:, :2].mean(0)
    for _ in range(piani):
        basso = Q[:, 2] < Q[:, 2].min() + 0.4
        if basso.sum() < 200:
            break
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Q[basso]))
        piano, dentro = pc.segment_plane(distance_threshold=0.02, ransac_n=3, num_iterations=400)
        a, b, c, e = piano
        if abs(c) < (0.95 if not trovati else 0.99) or len(dentro) < 0.15 * basso.sum():
            break
        if c < 0:
            a, b, c, e = -a, -b, -c, -e
        quota = -(a * xy[0] + b * xy[1] + e) / c          # quota del piano al centro dell'oggetto
        if trovati and abs(quota - trovati[0][4]) > 0.25:
            break
        n = np.array([a, b, c]) / np.linalg.norm([a, b, c])
        alt = Q @ n + e / np.linalg.norm([a, b, c])
        # via il piano e cio' che gli sta sotto, ma solo nella fascia bassa (non un tetto piatto)
        tieni = (alt > soglia) | ~basso
        Q, d = Q[tieni], d[tieni]
        trovati.append((a, b, c, e, quota))
    return Q, d, (trovati[0][:4] if trovati else None)


def media_voxel(Q, d, lato):
    k = np.floor(Q / lato).astype(np.int64)
    _, inv, cont = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    somma = np.zeros((len(cont), 3))
    np.add.at(somma, inv, Q)
    dir_ = np.zeros((len(cont), 3))
    np.add.at(dir_, inv, d)
    dir_ /= np.maximum(np.linalg.norm(dir_, axis=1, keepdims=True), 1e-6)
    return somma / cont[:, None], dir_, cont


def tieni_oggetto(P, dir_, cont, min_conteggio):
    """Via i voxel visti troppo poco, i punti isolati e i pezzi staccati piccoli (altri oggetti vicini)."""
    m = cont >= min_conteggio
    P, dir_, cont = P[m], dir_[m], cont[m]
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    _, idx = pc.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.5)
    idx = np.asarray(idx)
    P, dir_, cont = P[idx], dir_[idx], cont[idx]
    et = _gruppi(P, 0.06)
    uniche, quanti = np.unique(et, return_counts=True)
    grandi = uniche[quanti >= 0.1 * quanti.max()]
    m = np.isin(et, grandi)
    return P[m], dir_[m], cont[m]


def ingombro_orientato(P):
    """Lunghezza, larghezza (direzioni principali in pianta) e altezza; angolo dell'asse lungo."""
    xy = P[:, :2] - P[:, :2].mean(0)
    w, v = np.linalg.eigh(np.cov(xy.T))
    asse = v[:, np.argmax(w)]
    ang = np.arctan2(asse[1], asse[0])
    c, s = np.cos(-ang), np.sin(-ang)
    r = xy @ np.array([[c, -s], [s, c]]).T
    lo, hi = np.percentile(r, 0.5, axis=0), np.percentile(r, 99.5, axis=0)
    return float(hi[0] - lo[0]), float(hi[1] - lo[1]), float(np.percentile(P[:, 2], 99.5) - np.percentile(P[:, 2], 0.5)), float(np.degrees(ang))


def liscia(P, k=48, blocco=100000):
    """Ogni punto proiettato sul piano dei suoi k vicini (minimi quadrati mobili di primo grado): toglie
    il rumore del lidar lungo la normale (1-2 cm, che Poisson a 5 mm riproduceva come bozze) e lascia la
    forma; gli spigoli si arrotondano di poco (k=48 a 5 mm: raggio ~2.5 cm)."""
    P32 = np.ascontiguousarray(P, np.float32)
    nns = o3d.core.nns.NearestNeighborSearch(o3d.core.Tensor(P32))
    nns.knn_index()
    out = np.empty_like(P)
    for i in range(0, len(P), blocco):
        q = P[i:i + blocco]
        idx, _ = nns.knn_search(o3d.core.Tensor(P32[i:i + blocco]), k)
        N = P[idx.numpy()]
        c = N.mean(1)
        X = N - c[:, None]
        C = np.einsum('bki,bkj->bij', X, X)
        _, v = np.linalg.eigh(C)
        n = v[:, :, 0]
        d = np.einsum('bi,bi->b', q - c, n)
        out[i:i + blocco] = q - d[:, None] * n
    return out


def superficie(P, dir_, profondita, centro, meta_lati, margine):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.04, max_nn=30))
    N = np.asarray(pc.normals)
    giro = np.sum(N * dir_, axis=1) < 0
    N[giro] *= -1
    pc.normals = o3d.utility.Vector3dVector(N)
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=profondita, scale=1.1,
                                                                             linear_fit=True)
    dens = np.asarray(dens)
    mesh.remove_vertices_by_mask(dens < np.quantile(dens, 0.04))
    # solo dove ci sono punti: vertici a piu' di 3 cm dal punto piu' vicino via
    _, dd = vicini(P, np.asarray(mesh.vertices))
    mesh.remove_vertices_by_mask(dd > 0.03)
    box = o3d.geometry.AxisAlignedBoundingBox(centro - meta_lati - margine, centro + meta_lati + margine)
    mesh = mesh.crop(box)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh


def separa_vertici(mesh):
    """Vertici a farfalla (piu' ventagli di triangoli che si toccano solo li', non-varieta' per UVAtlas):
    una copia del vertice per ogni ventaglio oltre il primo."""
    cattivi = set(np.asarray(mesh.get_non_manifold_vertices()).tolist())
    if not cattivi:
        return mesh
    V = np.asarray(mesh.vertices).copy()
    T = np.asarray(mesh.triangles).copy()
    incidenti = {v: [] for v in cattivi}
    for t, tri in enumerate(T):
        for v in tri:
            if v in incidenti:
                incidenti[v].append(t)
    nuovi = []
    for v, L in incidenti.items():
        padre = {t: t for t in L}

        def radice(t):
            while padre[t] != t:
                padre[t] = padre[padre[t]]
                t = padre[t]
            return t
        altri = {t: set(T[t]) - {v} for t in L}
        for i, a in enumerate(L):
            for b in L[i + 1:]:
                if altri[a] & altri[b]:        # spigolo comune che passa per v
                    padre[radice(a)] = radice(b)
        gruppi = {}
        for t in L:
            gruppi.setdefault(radice(t), []).append(t)
        for g in list(gruppi.values())[1:]:
            k = len(V) + len(nuovi)
            nuovi.append(V[v])
            for t in g:
                T[t][T[t] == v] = k
    if nuovi:
        V = np.vstack([V, np.array(nuovi)])
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(T))
    m.compute_vertex_normals()
    return m


def per_texture(mesh, cm2_per_triangolo=4.0):
    """Copia semplificata e ripulita per la texture: UVAtlas non regge le decine di migliaia di
    triangoli della superficie di Poisson (minuti, poi niente) e rifiuta le superfici non-varieta'
    (spigoli con piu' di due triangoli), che la semplificazione lascia."""
    area = mesh.get_surface_area()
    voluti = int(np.clip(area / (cm2_per_triangolo * 1e-4), 4000, 80000))
    m = mesh.simplify_quadric_decimation(voluti) if len(mesh.triangles) > voluti else o3d.geometry.TriangleMesh(mesh)
    for _ in range(3):
        m.remove_duplicated_vertices()
        m.remove_duplicated_triangles()
        m.remove_degenerate_triangles()
        m.remove_non_manifold_edges()
        m.remove_unreferenced_vertices()
        if m.is_edge_manifold():
            break
    m = separa_vertici(m)
    m.compute_vertex_normals()
    return m


def scena_per_foto(run, mesh, centro, meta_lati, margine):
    """Superficie della run senza la vecchia versione dell'oggetto, piu' il gemello: per la vista libera.
    Quella del volo (16 dicembre 2026): gemello e foto sono nella terna dei dati grezzi del volo, mentre con
    RAFFINA=1 la superficie principale e' raffinata (ricostruisci_mappa.superficie_del_volo)."""
    amb = o3d.io.read_triangle_mesh(superficie_del_volo(run))
    V = np.asarray(amb.vertices)
    T = np.asarray(amb.triangles)
    lo, hi = centro - meta_lati - margine, centro + meta_lati + margine
    dentro = np.all((V >= lo) & (V <= hi), axis=1)
    amb.remove_triangles_by_mask(dentro[T].any(1))
    amb.remove_unreferenced_vertices()
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(amb))
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return scena, amb


def migliori_k(V, T, info, tele, max_dist, cos_min, scena, K):
    """Per triangolo le K foto migliori (impronta del pixel piu' piccola, come
    superficie_texture.migliori_foto: davanti, dentro l'immagine, fuori dalle eliche, vista libera),
    in ordine; -1 dove mancano. Ritorna (indici n x K, impronta della migliore)."""
    P = V[T]
    cen = P.mean(1)
    nrm = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    n = len(T)
    kk = np.full((n, K), -1, np.int32)
    ss = np.full((n, K), np.inf, np.float32)
    eliche = not tele.get('reale', False)
    maschere = {}
    for k, f in enumerate(info):
        t = np.asarray(f['t'])
        R = np.asarray(f['R'])
        d = cen - t
        dist = np.linalg.norm(d, axis=1)
        c = np.nonzero(dist < max_dist)[0]
        if len(c) == 0:
            continue
        d, dist = d[c], dist[c]
        pc = d @ R
        x = pc[:, 0]
        ok = x > 0.1
        xs = np.where(ok, x, 1.0)
        u = f['cx'] - f['fx'] * pc[:, 1] / xs
        v = f['cy'] - f['fy'] * pc[:, 2] / xs
        cosa = -np.einsum('ij,ij->i', nrm[c], d) / dist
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
        sc = (dist[i] / (f['fx'] * cosa[i]) * (1.0 + 0.5 * r2)).astype(np.float32)
        # inserimento ordinato: la foto nuova prende il posto della peggiore se e' migliore
        peggiore = ss[idx, K - 1]
        meglio = sc < peggiore
        idx, sc = idx[meglio], sc[meglio]
        ss[idx, K - 1], kk[idx, K - 1] = sc, k
        ordine = np.argsort(ss[idx], axis=1)
        ss[idx] = np.take_along_axis(ss[idx], ordine, 1)
        kk[idx] = np.take_along_axis(kk[idx], ordine, 1)
    return kk, ss[:, 0]


def cuoci_mediana(V, T, uv, kk, colori_v, info, grezzi, lato, eliche, ir=None):
    """Come superficie_texture.cuoci, ma ogni pixel prende la MEDIANA dei colori delle K foto del suo
    triangolo (dove il punto cade dentro l'immagine e fuori dalle eliche): una foto che vede lo sfondo
    per un errore di posa o un bordo non conta (con le due migliori, ai bordi degli oggetti entrava
    l'erba). ir: {'info', 'kk', 'eliche', 'scuro', 'margine'} delle viste a infrarossi (ripiego dei pixel bui).
    PER FOTO (15 dicembre 2026): prima tutti i pixel della texture col loro punto 3D, poi ogni foto si
    decodifica UNA volta e si campionano tutti i pixel che la usano. Prima si andava per blocchi di righe e
    per posizione fra le K viste, e ogni foto si decodificava fino a K x (blocchi) volte: con le foto fitte
    delle ispezioni (2000 per un'auto) e K = 12 la texture di un SUV durava piu' di mezz'ora.
    Ritorna texture, pixel pieni, pixel presi dall'infrarosso."""
    n = len(T)
    piano = o3d.t.geometry.RaycastingScene()
    pv = np.zeros((n * 3, 3), np.float32)
    pv[:, :2] = (uv.reshape(-1, 2) * lato).astype(np.float32)
    piano.add_triangles(o3d.core.Tensor(pv), o3d.core.Tensor(np.arange(n * 3, dtype=np.uint32).reshape(-1, 3)))
    nessuna = np.iinfo(np.uint32).max
    righe = max(1, 4_000_000 // lato)
    PIX, PUNTI, TRI, COLV = [], [], [], []
    for r0 in range(0, lato, righe):                  # 1. pixel pieni dell'atlante -> punto 3D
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
        PUNTI.append((P[:, 0] * w0[:, None] + P[:, 1] * b[:, :1] + P[:, 2] * b[:, 1:2]).astype(np.float32))
        COLV.append((colori_v[T[tri, 0]] * w0[:, None] + colori_v[T[tri, 1]] * b[:, :1]
                     + colori_v[T[tri, 2]] * b[:, 1:2]).astype(np.float32))
        PIX.append(yy.ravel()[sel] * lato + xx.ravel()[sel])
        TRI.append(tri)
    tex = np.zeros((lato * lato, 3), np.uint8)
    pieno = np.zeros(lato * lato, bool)
    if not PIX:
        return tex.reshape(lato, lato, 3), pieno.reshape(lato, lato), 0
    pix, p, tri, col_v = np.concatenate(PIX), np.concatenate(PUNTI), np.concatenate(TRI), np.concatenate(COLV)
    del PIX, PUNTI, TRI, COLV
    N, K = len(pix), kk.shape[1]

    def campiona_per_foto(kk_, info_, eliche_, chi, canali, coppie=40_000_000):
        """Per ogni (pixel chi[i], vista j) la foto kk_[tri[chi], j]: a blocchi di pixel con al piu' `coppie`
        coppie pixel-vista (a 1 mm per pixel e 12 viste erano mezzo miliardo: memoria esaurita, 15 dicembre
        2026); dentro un blocco ogni foto si decodifica una volta."""
        Kq = kk_.shape[1]
        campioni = np.zeros((len(chi), Kq, canali), np.uint8)
        validi = np.zeros((len(chi), Kq), bool)
        passo = max(1, coppie // Kq)
        for b0 in range(0, len(chi), passo):
            b1 = min(len(chi), b0 + passo)
            kt = kk_[tri[chi[b0:b1]]]                   # (n, Kq)
            ii, jj = np.nonzero(kt >= 0)
            if len(ii) == 0:
                continue
            ii = ii.astype(np.int32)
            jj = jj.astype(np.int8)
            ks = kt[ii, jj].astype(np.int32)
            ordine = np.argsort(ks, kind='stable')
            ii, jj, ks = ii[ordine], jj[ordine], ks[ordine]
            del ordine
            uniche, inizi = np.unique(ks, return_index=True)
            fini = np.append(inizi[1:], len(ks))
            cache = {}
            for k, a0, a1 in zip(uniche, inizi, fini):
                f = info_[k]
                i_, j_ = ii[a0:a1] + b0, jj[a0:a1]
                u, v, ok = st.proietta(f, p[chi[i_]])
                if eliche_ and ok.any():
                    m = eliche_.get((f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy']))
                    if m is not None:
                        q = np.nonzero(ok)[0]
                        ok[q] = ~m[v[q].astype(int), u[q].astype(int)]
                if not ok.any():
                    continue
                img = st.leggi_foto(grezzi, f, cache)
                cache.clear()                           # una foto alla volta: niente riletture nel blocco
                c = st.campiona(img, u[ok], v[ok])
                campioni[i_[ok], j_[ok]] = np.clip(np.rint(c[:, :canali]), 0, 255).astype(np.uint8)
                validi[i_[ok], j_[ok]] = True
        return campioni, validi

    campioni, validi = campiona_per_foto(kk, info, eliche, np.arange(N), 3)   # 2. una lettura per foto
    col = col_v.copy()
    for a0 in range(0, N, 2_000_000):                   # 3. mediana per pixel, a blocchi
        a1 = min(N, a0 + 2_000_000)
        s = campioni[a0:a1].astype(np.float32)
        s[~validi[a0:a1]] = np.nan
        alcuno = validi[a0:a1].any(1)
        if alcuno.any():
            col[a0:a1][alcuno] = np.nanmedian(s[alcuno], axis=1)
    del campioni, validi
    n_ir = 0
    if ir is not None:
        lum = col @ np.array([0.299, 0.587, 0.114], np.float32)
        bui = np.nonzero(lum < ir['scuro'])[0]          # dove manca la foto resta il colore dei punti
        if len(bui):
            grigi, ok_ir = campiona_per_foto(ir['kk'], ir['info'], ir['eliche'], bui, 1)
            valido = ok_ir.any(1)
            if valido.any():
                g = grigi[valido, :, 0].astype(np.float32)
                g[~ok_ir[valido]] = np.nan
                gv = np.nanmedian(g, axis=1)
                b = bui[valido]
                # l'infrarosso vede NETTAMENTE piu' del colore (illuminatore al buio): con "solo piu'
                # luminoso" l'idrante simulato (rosso scuro, infrarosso = la stessa scena in grigio) aveva
                # 363 mila pixel grigi sparsi (parco 1859, 14 dicembre 2026)
                meglio = gv > lum[b] + ir['margine']
                col[b[meglio]] = gv[meglio][:, None]
                n_ir = int(meglio.sum())
    tex[pix] = np.clip(col, 0, 255).astype(np.uint8)
    pieno[pix] = True
    return tex.reshape(lato, lato, 3), pieno.reshape(lato, lato), n_ir


def foto_escluse(info, ident, ogni, dirada=1):
    """Indici delle foto d'ispezione dell'oggetto tenute fuori dalla texture per misurarla su viste mai usate
    (una ogni `ogni`, come fotoconsistenza.py --escludi_ogni) e, con dirada > 1, tutte tranne una ogni
    `dirada` (per misurare quanto valgono le foto fitte)."""
    isp = [i for i, f in enumerate(info) if f.get('ispezione') == ident]
    fuori = set()
    if ogni and ogni >= 2:
        fuori |= {i for k, i in enumerate(isp) if k % ogni == ogni // 2}
    if dirada and dirada >= 2:
        fuori |= {i for k, i in enumerate(isp) if k % dirada != 0}
    return fuori


def applica_pose(info, percorso):
    """Pose raffinate (raffina_pose_foto.py: {file: {t, R}}) al posto di quelle del volo."""
    if not percorso:
        return info, 0
    nuove = json.load(open(percorso))['pose']
    out, n = [], 0
    for f in info:
        if f['file'] in nuove:
            f = dict(f, t=nuove[f['file']]['t'], R=nuove[f['file']]['R'])
            n += 1
        out.append(f)
    return out, n


def texture(run, mesh, scena, uscita, texel, lato, max_dist, angolo_max, colori_v, viste=4, ir_scuro=25.0,
            ir_margine=40.0, ident=None, escludi_ogni=0, pose_raffinate=None, dirada=1):
    grezzi = os.path.join(run, 'grezzi')
    for vecchia in os.listdir(uscita):           # texture di una ricostruzione precedente
        if vecchia.startswith('texture_') and vecchia.endswith('.jpg'):
            os.remove(os.path.join(uscita, vecchia))
    dati = json.load(open(os.path.join(grezzi, 'fotogrammi', 'pose.json')))
    tele = dati.get('telecamera', {})
    # via le foto con la posa sbagliata (controllo_pose.py, 19 dicembre 2026), anche le loro a infrarossi
    via = scartate(run)
    dati['fotogrammi'] = [f for f in dati['fotogrammi'] if f['file'] not in via]
    info, _ = pose_allo_scatto(dati['fotogrammi'], dati.get('telecamera'))
    info, raffinate = applica_pose(info, pose_raffinate)
    escluse = foto_escluse(info, ident, escludi_ogni, dirada)
    if escluse:      # fuori dalla texture: lontanissime, nessun triangolo le sceglie
        info = [dict(f, t=[1e6, 1e6, 1e6]) if i in escluse else f for i, f in enumerate(info)]
    V = np.asarray(mesh.vertices)
    T = np.asarray(mesh.triangles).astype(np.int64)
    kk, s1 = migliori_k(V, T, info, tele, max_dist, np.cos(np.radians(angolo_max)), scena, viste)
    k1 = kk[:, 0]
    # viste a infrarossi (registra_mappa.py --ir): le 2 migliori per triangolo, con la loro maschera delle eliche
    ir = None
    info_ir = [dict(f['ir']) for f in dati['fotogrammi'] if 'ir' in f] if ir_scuro > 0 else []
    if info_ir:
        tele_ir = {'reale': tele.get('reale', False), **tele.get('infrarossi', {})}
        kk_ir, _ = migliori_k(V, T, info_ir, tele_ir, max_dist, np.cos(np.radians(angolo_max)), scena, 2)
        eliche_ir = {}
        if not tele_ir['reale']:
            for f in info_ir:
                chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
                if chiave not in eliche_ir:
                    eliche_ir[chiave] = maschera_eliche(*chiave, **(
                        {'cam_t': np.array(tele_ir['cam_pos']), 'cam_pitch': np.radians(tele_ir['cam_giu_gradi'])}
                        if 'cam_pos' in tele_ir else {}))
        ir = {'info': info_ir, 'kk': kk_ir, 'eliche': eliche_ir, 'scuro': ir_scuro, 'margine': ir_margine}
    foto = np.nonzero(k1 >= 0)[0]
    P = V[T]
    area = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    # per texture al piu' tanti triangoli quanti ne stanno in celle da ~texel per pixel
    lato_medio = float(np.median(np.linalg.norm(P[:, 1] - P[:, 0], axis=1))) if len(T) else 0.01
    per_tex = max(2, int(2 * (lato / max(6.0, lato_medio / texel + 4)) ** 2))
    gruppi_idx = [np.arange(i, min(i + per_tex, len(foto))) for i in range(0, len(foto), per_tex)]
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
    n_ir = 0
    for g in gruppi_idx:
        tri = foto[g]
        uv = atlante_celle(len(tri), lato)
        if uv is None:
            senza.append(tri)
            continue
        tex, pieno, quanti_ir = cuoci_mediana(V, T[tri], uv, kk[tri], colori_v, info, grezzi, lato, eliche,
                                              None if ir is None else {**ir, 'kk': ir['kk'][tri]})
        n_ir += quanti_ir
        tex = st.allarga(tex, pieno)
        Image.fromarray(tex).save(os.path.join(uscita, f'texture_{len(gruppi)}.jpg'), quality=92)
        gruppi.append((T[tri], uv))
    grigi = T[np.concatenate(senza)] if senza else np.zeros((0, 3), np.int64)
    st.scrivi_obj(uscita, V, gruppi, grigi)
    usate = sorted({int(k) for k in kk[foto].ravel() if k >= 0}) if len(foto) else []
    return {'triangoli': int(len(T)), 'triangoli_con_foto': int(len(foto)),
            'area_m2': round(float(area.sum()), 3), 'area_con_foto_m2': round(float(area[foto].sum()), 3),
            'impronta_mediana_mm': round(float(1000 * np.median(s1[foto])), 2) if len(foto) else None,
            'foto_usate': len(usate), 'texture': len(gruppi),
            'foto_ispezione_usate': sum(1 for k in usate if 'ispezione' in info[k]),
            'foto_infrarossi': len(info_ir), 'pixel_da_infrarossi': n_ir,
            'foto_escluse': len(escluse), 'pose_raffinate': raffinate}


def visibili(V, F, S, quote=(1.0, 1.5, 2.0, 3.0, 4.0)):
    """Punti S del modello vero (V, F) che almeno un punto di vista RAGGIUNGIBILE dal drone vede senza che il
    modello stesso li copra: anelli a 1, 2.5 e 4 m dal suo ingombro, alle quote `quote` sopra la sua base
    (il pavimento della fascia di volo e' 1 m), 24 direzioni ciascuno. Interni, fondo, base nel marciapiede
    non li vede nessuno: non devono contare contro il gemello."""
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    c = (V.min(0) + V.max(0)) / 2
    mezzo = float(np.linalg.norm((V.max(0) - V.min(0))[:2])) / 2
    vis = np.zeros(len(S), bool)
    for dist in (1.0, 2.5, 4.0):
        for z in quote:
            for a in np.linspace(0, 2 * np.pi, 24, endpoint=False):
                p = np.array([c[0] + (mezzo + dist) * np.cos(a), c[1] + (mezzo + dist) * np.sin(a),
                              V[:, 2].min() + z], np.float32)
                d = S - p
                L = np.linalg.norm(d, axis=1)
                r = np.hstack([np.repeat(p[None], len(S), 0), d / L[:, None]]).astype(np.float32)
                vis |= sc.cast_rays(o3d.core.Tensor(r))['t_hit'].numpy() >= L - 0.01
    return vis


def forma(V, F, mesh, quote=(1.0, 1.5, 2.0, 3.0, 4.0)):
    """Fedelta' della FORMA, senza la deriva della posizione: il gemello allineato al modello vero con un
    ICP rigido punto-piano, poi errore dei vertici, copertura della superficie visibile da quote raggiungibili
    (tutta, sotto e sopra il 60% dell'altezza) e lo spostamento tolto (deriva di FAST-LIO in quel momento:
    nel parco 1.6-2.9 cm, che nell'errore assoluto pesava piu' della forma; 14 dicembre 2026)."""
    from oggetti import campiona_superficie
    S = campiona_superficie(V, F, 60000, np.random.default_rng(0))
    vera = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(S))
    vera.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.05, max_nn=30))
    Vg = np.asarray(mesh.vertices)
    scelti = np.random.default_rng(1).choice(len(Vg), min(len(Vg), 60000), replace=False)
    g = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Vg[scelti]))
    T = o3d.pipelines.registration.registration_icp(
        g, vera, 0.05, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane()).transformation
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    dv = sc.compute_distance(o3d.core.Tensor((Vg @ T[:3, :3].T + T[:3, 3]).astype(np.float32))).numpy()
    allineato = o3d.geometry.TriangleMesh(mesh)
    allineato.transform(T)
    gs = o3d.t.geometry.RaycastingScene()
    gs.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(allineato))
    S2 = S[S[:, 2] > V[:, 2].min() + 0.03].astype(np.float32)
    dc = gs.compute_distance(o3d.core.Tensor(S2)).numpy()
    vis = visibili(V, F, S2, quote)
    h = S2[:, 2] - V[:, 2].min()
    alto = h > 0.6 * h.max()
    spost = T[:3, 3] + (T[:3, :3] - np.eye(3)) @ Vg.mean(0)
    copre = lambda m: round(float(np.mean(dc[m] < 0.02)), 3) if m.any() else None  # noqa: E731
    return {'forma_mediana_cm': round(float(100 * np.median(dv)), 2),
            'forma_p95_cm': round(float(100 * np.percentile(dv, 95)), 2),
            'spostamento_cm': round(float(100 * np.linalg.norm(spost)), 2),
            'rotazione_gradi': round(float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))), 2),
            'visibile_frazione': round(float(vis.mean()), 3),
            'visibile_coperta_entro_2cm': copre(vis), 'visibile_coperta_bassa': copre(vis & ~alto),
            'visibile_coperta_alta': copre(vis & alto)}


def fedelta(run, verita, mesh, classe=None, centro=None):
    """Simulazione: distanza dei vertici del gemello dalla forma vera e copertura della forma vera (assolute:
    contengono la deriva della posizione) e, dopo l'allineamento rigido, la fedelta' della forma (forma()).
    Il modello vero e' quello del rilevatore di verita' (`verita`) o, con una rete (YOLO), il pezzo del
    mondo della stessa classe piu' vicino al centro del gemello (entro 2 m)."""
    sdf = os.path.join(run, 'rel_mondo.sdf')
    if not os.path.exists(sdf) or not (verita or (classe and centro is not None)):
        return None
    import geometria_mondo as gm
    from oggetti import campiona_superficie
    pezzi = gm.carica(sdf).pezzi
    if not verita:
        vicini = [(float(np.linalg.norm(((V.min(0) + V.max(0)) / 2 - centro)[:2])), nome) for nome, V, _ in pezzi
                  if classe_modello(nome) == classe]
        vicini = [x for x in vicini if x[0] < 2.0]
        if not vicini:
            return None
        verita = min(vicini)[1]
    for nome, V, F in pezzi:
        if nome != verita:
            continue
        vera = o3d.t.geometry.RaycastingScene()
        vera.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
        Vg = np.asarray(mesh.vertices).astype(np.float32)
        d = vera.compute_distance(o3d.core.Tensor(Vg)).numpy()
        gem = o3d.t.geometry.RaycastingScene()
        gem.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        S = campiona_superficie(V, F, 20000, np.random.default_rng(0)).astype(np.float32)
        # la parte che tocca terra non si vede da nessuna parte: si conta la forma sopra 5 cm
        S = S[S[:, 2] > V[:, 2].min() + 0.05]
        dc = gem.compute_distance(o3d.core.Tensor(S)).numpy()
        return {'modello': nome, 'distanza_mediana_cm': round(float(100 * np.median(d)), 2),
                'distanza_p90_cm': round(float(100 * np.percentile(d, 90)), 2),
                'distanza_p95_cm': round(float(100 * np.percentile(d, 95)), 2),
                'vertici_entro_1cm': round(float(np.mean(d < 0.01)), 3),
                'vertici_entro_2cm': round(float(np.mean(d < 0.02)), 3),
                'forma_vera_coperta_entro_2cm': round(float(np.mean(dc < 0.02)), 3),
                'forma_vera_coperta_entro_5cm': round(float(np.mean(dc < 0.05)), 3),
                **forma(V, F, mesh)}
    return None


def anteprima(cartella, centro, raggio, uscita, w=900, h=700):
    """Quattro viste della superficie con texture, disegno esatto (disegno_esatto.py: quello di Open3D rendeva
    le texture piu' scure)."""
    from disegno_esatto import Disegno, guarda, intrinseca
    d = Disegno(os.path.join(cartella, 'superficie.obj'))
    K = intrinseca(45.0, w, h)
    viste = []
    for ang in (30, 120, 210, 300):
        a = np.radians(ang)
        occhio = centro + raggio * np.array([np.cos(a), np.sin(a), 0.55])
        viste.append(d.disegna(K, guarda(occhio, centro), w, h)[0])
    alto = np.concatenate([np.concatenate(viste[:2], 1), np.concatenate(viste[2:], 1)], 0)
    Image.fromarray(alto).save(uscita, quality=90)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--oggetti', default=None, help='di serie <run>/rel_oggetti_1.json')
    ap.add_argument('--tutti', action='store_true', help='anche gli oggetti confermati non ispezionati')
    ap.add_argument('--solo', default=None, help='id degli oggetti, separati da virgole')
    ap.add_argument('--margine', type=float, default=0.25)
    ap.add_argument('--voxel', type=float, default=0.005)
    ap.add_argument('--min_conteggio', type=int, default=1,
                    help='voxel visti meno volte: via (a 5 mm quasi ogni voxel e\' visto una volta sola)')
    ap.add_argument('--profondita', type=int, default=10)
    ap.add_argument('--liscia', type=int, default=120,
                    help='vicini per la levigatura dei punti (0 = niente). 120 dal 15 dicembre 2026 (era 48): forma '
                         'dell\'utilitaria 0.22/0.75 cm contro 0.34/1.17 (mediana/p95), idrante 0.26/0.77 contro '
                         '0.34/1.02; il voxel a 2 mm invece di 5 non aggiungeva niente (0.22/0.76)')
    ap.add_argument('--texel', type=float, default=0.001,
                    help='lato di un pixel della texture (m); 1 mm dal 15 dicembre 2026 (era 2: puntini chiari e mosaico)')
    ap.add_argument('--lato', type=int, default=8192)
    ap.add_argument('--max_dist', type=float, default=8.0)
    ap.add_argument('--angolo_max', type=float, default=75.0)
    ap.add_argument('--viste', type=int, default=12,
                    help='foto per triangolo, mediana per pixel. 12 dal 15 dicembre 2026 (era 4): su foto mai usate '
                         'idrante 10.5 contro 10.9/255, SUV 5.6 contro 6.0/255 di errore medio, spariti i puntini chiari')
    ap.add_argument('--ir_scuro', type=float, default=25.0,
                    help='luminanza (0-255) sotto cui un pixel della texture prende l\'infrarosso, se c\'e\' (0 = mai)')
    ap.add_argument('--ir_margine', type=float, default=40.0,
                    help='il pixel prende l\'infrarosso solo se e\' piu\' luminoso del colore di almeno tanto (0-255)')
    ap.add_argument('--escludi_ogni', type=int, default=0,
                    help='tiene fuori dalla texture una foto d\'ispezione ogni N (per fotoconsistenza.py --escludi_ogni N)')
    ap.add_argument('--dirada', type=int, default=1,
                    help='usa solo una foto d\'ispezione ogni N (prova: quanto valgono le foto fitte)')
    ap.add_argument('--pose_raffinate', default=None,
                    help='pose delle foto raffinate (raffina_pose_foto.py), es. {cartella}/pose_raffinate.json')
    ap.add_argument('--senza_anteprima', action='store_true')
    ap.add_argument('--solo_texture', action='store_true',
                    help="rifa' solo la texture dei gemelli gia' fatti (superficie_dettaglio.ply e nuvola.ply)")
    ap.add_argument('--solo_fedelta', action='store_true',
                    help="rifa' solo il confronto con la forma vera dei gemelli gia' fatti (scheda.json)")
    a = ap.parse_args()
    run = a.run.rstrip('/')
    dati = json.load(open(a.oggetti or os.path.join(run, 'rel_oggetti_1.json')))
    elenco = dati['oggetti'] if isinstance(dati, dict) else dati
    if a.solo:
        voluti = {int(x) for x in a.solo.split(',')}
        elenco = [o for o in elenco if o['id'] in voluti]
    else:
        elenco = [o for o in elenco if o['stato'] == 'ispezionato' or (a.tutti and o['stato'] not in ('visto', 'falso'))]
    if not elenco:
        sys.exit('[gemello] nessun oggetto da ricostruire (ispezionati; --tutti per i confermati)')
    t0 = time.time()
    if a.solo_fedelta:
        for o in elenco:
            cartella = os.path.join(run, 'gemelli', f'{o["id"]:02d}_{o["classe"].replace(" ", "_")}')
            if not os.path.exists(os.path.join(cartella, 'scheda.json')):
                continue
            mesh = o3d.io.read_triangle_mesh(os.path.join(cartella, 'superficie_dettaglio.ply'))
            scheda = json.load(open(os.path.join(cartella, 'scheda.json')))
            fed = fedelta(run, o.get('verita'), mesh, o['classe'], np.asarray(mesh.vertices).mean(0))
            if fed:
                scheda['fedelta'] = fed
                json.dump(scheda, open(os.path.join(cartella, 'scheda.json'), 'w'), indent=1)
            print(f'[gemello] {os.path.basename(cartella)}: ' + (
                f"{fed['modello']}, errore mediano {fed['distanza_mediana_cm']} cm, p95 {fed['distanza_p95_cm']} cm "
                f"(forma {fed['forma_mediana_cm']}/{fed['forma_p95_cm']} cm, spostato {fed['spostamento_cm']} cm), "
                f"superficie visibile coperta {100 * fed['visibile_coperta_entro_2cm']:.0f}% (2 cm; sotto "
                f"{100 * (fed['visibile_coperta_bassa'] or 0):.0f}%, sopra {100 * (fed['visibile_coperta_alta'] or 0):.0f}%)"
                if fed else 'nessun modello vero vicino'), flush=True)
        os._exit(0)
    if a.solo_texture:
        # solo la texture, sulla superficie e sulla nuvola gia' fatte (prove sulla texture: la geometria, con la
        # levigatura su 120 vicini, costa minuti a oggetto)
        for o in elenco:
            cartella = os.path.join(run, 'gemelli', f'{o["id"]:02d}_{o["classe"].replace(" ", "_")}')
            if not os.path.exists(os.path.join(cartella, 'superficie_dettaglio.ply')):
                continue
            centro = np.array(o['centro'], float)
            meta_lati = np.array(o['dimensioni'], float) / 2
            mesh = o3d.io.read_triangle_mesh(os.path.join(cartella, 'superficie_dettaglio.ply'))
            nuv = o3d.io.read_point_cloud(os.path.join(cartella, 'nuvola.ply'))
            P, col = np.asarray(nuv.points), np.asarray(nuv.colors)
            mt = per_texture(mesh)
            idx, _ = vicini(P, np.asarray(mt.vertices))
            scena, _ = scena_per_foto(run, mt, centro, meta_lati, a.margine)
            tx = texture(run, mt, scena, cartella, a.texel, a.lato, a.max_dist, a.angolo_max, col[idx] * 255.0, a.viste,
                         a.ir_scuro, a.ir_margine, o['id'], a.escludi_ogni,
                         a.pose_raffinate and a.pose_raffinate.replace('{cartella}', cartella), a.dirada)
            sch_p = os.path.join(cartella, 'scheda.json')
            scheda = json.load(open(sch_p)) if os.path.exists(sch_p) else {}
            scheda.update(tx)
            scheda.update({'texel_m': a.texel, 'viste_per_pixel': a.viste})
            json.dump(scheda, open(sch_p, 'w'), indent=1)
            print(f'[gemello] {os.path.basename(cartella)}: texture su {tx["area_con_foto_m2"]}/{tx["area_m2"]} m2 da '
                  f'{tx["foto_usate"]} foto, {tx["texture"]} texture ({time.time() - t0:.0f} s)', flush=True)
        os._exit(0)
    sc = dict(np.load(os.path.join(run, 'grezzi', 'scansioni.npz')))
    print(f'[gemello] {len(elenco)} oggetti, {len(sc["punti"])} punti lidar in {len(sc["tempi"])} scansioni '
          f'({time.time() - t0:.0f} s)', flush=True)
    anteprime = []
    for o in elenco:
        nome = f'{o["id"]:02d}_{o["classe"].replace(" ", "_")}'
        uscita = os.path.join(run, 'gemelli', nome)
        os.makedirs(uscita, exist_ok=True)
        centro = np.array(o['centro'], float)
        meta_lati = np.array(o['dimensioni'], float) / 2
        Q, d = punti_oggetto(sc, centro, meta_lati, a.margine)
        Q, d, piano = togli_suolo(Q, d)
        P, dir_, cont = media_voxel(Q, d, a.voxel)
        P, dir_, cont = tieni_oggetto(P, dir_, cont, a.min_conteggio)
        if len(P) < 500:
            print(f'[gemello] {nome}: solo {len(P)} punti, salto', flush=True)
            continue
        if a.liscia > 0:
            P = liscia(P, a.liscia)
        colori, peso = colora_punti(P, run, a.max_dist, ridotta=2)
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
        col = np.where(peso[:, None] > 0, colori, 0.6)
        pc.colors = o3d.utility.Vector3dVector(np.clip(col, 0, 1))
        o3d.io.write_point_cloud(os.path.join(uscita, 'nuvola.ply'), pc)
        mesh = superficie(P, dir_, a.profondita, centro, meta_lati, a.margine)
        # superficie fine (geometria) con il colore del punto piu' vicino a ogni vertice
        idx, _ = vicini(P, np.asarray(mesh.vertices))
        mesh.vertex_colors = o3d.utility.Vector3dVector(np.clip(col[idx], 0, 1))
        o3d.io.write_triangle_mesh(os.path.join(uscita, 'superficie_dettaglio.ply'), mesh)
        # superficie con texture: semplificata (il dettaglio lo da' la texture)
        mt = per_texture(mesh)
        idx, _ = vicini(P, np.asarray(mt.vertices))
        cv = col[idx] * 255.0
        scena, _ = scena_per_foto(run, mt, centro, meta_lati, a.margine)
        tx = texture(run, mt, scena, uscita, a.texel, a.lato, a.max_dist, a.angolo_max, cv, a.viste, a.ir_scuro,
                     a.ir_margine, o['id'], a.escludi_ogni,
                     a.pose_raffinate and a.pose_raffinate.replace('{cartella}', uscita), a.dirada)
        tx['triangoli_dettaglio'] = int(len(mesh.triangles))
        lun, lar, alt, ang = ingombro_orientato(P)
        scheda = {'id': o['id'], 'classe': o['classe'], 'centro': [round(float(x), 3) for x in P.mean(0)],
                  'lunghezza_m': round(lun, 3), 'larghezza_m': round(lar, 3), 'altezza_m': round(alt, 3),
                  'orientamento_gradi': round(ang, 1), 'punti': int(len(P)), 'voxel_m': a.voxel,
                  'punti_colorati': round(float(np.mean(peso > 0)), 3),
                  'vertici': int(len(mesh.vertices)), **tx,
                  'suolo_tolto': piano is not None, 'stato_in_volo': o.get('stato'),
                  'viste_in_volo': o.get('viste')}
        fed = fedelta(run, o.get('verita'), mesh, o['classe'], P.mean(0))
        if fed:
            scheda['fedelta'] = fed
        json.dump(scheda, open(os.path.join(uscita, 'scheda.json'), 'w'), indent=1)
        anteprime.append((uscita, P.mean(0), max(lun, lar, alt)))
        print(f'[gemello] {nome}: {len(P)} punti ({100 * scheda["punti_colorati"]:.0f}% colorati), '
              f'{scheda["vertici"]} vertici, {lun:.2f} x {lar:.2f} x {alt:.2f} m, texture su '
              f'{tx["area_con_foto_m2"]}/{tx["area_m2"]} m2 da {tx["foto_usate"]} foto'
              + (f', errore mediano {fed["distanza_mediana_cm"]} cm, p95 {fed["distanza_p95_cm"]} cm '
                 f'(forma {fed["forma_mediana_cm"]}/{fed["forma_p95_cm"]} cm, spostato {fed["spostamento_cm"]} cm), '
                 f'superficie visibile coperta {100 * fed["visibile_coperta_entro_2cm"]:.0f}% (2 cm)' if fed else '')
              + f' ({time.time() - t0:.0f} s)', flush=True)
    if not a.senza_anteprima:
        for uscita, c, lato in anteprime:
            try:
                anteprima(uscita, c, max(1.5, 1.6 * lato), os.path.join(uscita, 'anteprima.jpg'))
            except Exception as e:  # noqa: BLE001
                print(f'[gemello] anteprima di {uscita}: {e}', flush=True)
    print(f'[gemello] fatto in {time.time() - t0:.0f} s: {os.path.join(run, "gemelli")}', flush=True)
    sys.stdout.flush()
    os._exit(0)     # Open3D fuori schermo: chiudere i renderer all'uscita a volte si blocca


if __name__ == '__main__':
    main()
