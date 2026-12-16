#!/usr/bin/env python3
"""DISEGNO ESATTO DI UNA SUPERFICIE CON TEXTURE (15 dicembre 2026). Il disegno fuori schermo di Open3D
(Filament) non rende i colori com'erano: misurato con una rampa di grigi, una texture a 120 esce 83 e a 255
esce 201 (piu' scura), un colore per vertice a 120 esce 197 (slavato); la mappatura tonale non cambia nulla.
Anteprime, video e confronti con le foto dei gemelli venivano quindi piu' scuri del vero. Qui niente
illuminazione e niente Filament: un raggio per pixel (RaycastingScene, Embree), il triangolo colpito e le
sue coordinate baricentriche danno la UV, il colore e' quello della texture (bilineare), oppure quello dei
vertici interpolato. Basta per superfici senza luci, cioe' colorate dalle foto, che e' il nostro caso.

Uso come modulo:
    d = Disegno(percorso_obj_o_ply)
    img, dentro, profondita = d.disegna(K, E, larghezza, altezza, sfondo=(255, 255, 255))
K: 3x3 (pixel), E: 4x4 mondo -> telecamera nella convenzione di Open3D/OpenCV (x destra, y giu', z avanti).
    E = guarda(occhio, centro, su) per una telecamera che guarda un punto.
"""
import os

import numpy as np
import open3d as o3d


def guarda(occhio, centro, su=(0.0, 0.0, 1.0)):
    """Estrinseca 4x4 (mondo -> telecamera, x destra, y giu', z avanti) di una telecamera in `occhio` che
    guarda `centro`."""
    occhio, centro, su = (np.asarray(x, float) for x in (occhio, centro, su))
    z = centro - occhio
    z /= np.linalg.norm(z)
    x = np.cross(z, su)
    if np.linalg.norm(x) < 1e-9:
        x = np.cross(z, [0.0, 1.0, 0.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    E = np.eye(4)
    E[:3, :3] = np.stack([x, y, z])
    E[:3, 3] = -E[:3, :3] @ occhio
    return E


def intrinseca(campo_verticale_gradi, larghezza, altezza):
    f = 0.5 * altezza / np.tan(np.radians(campo_verticale_gradi) / 2)
    return np.array([[f, 0, larghezza / 2.0], [0, f, altezza / 2.0], [0, 0, 1]])


def leggi_obj(percorso):
    """OBJ con materiali (superficie.obj di gemello_digitale.py, superficie_texture.scrivi_obj): vertici, triangoli,
    UV per angolo (-1 dove la faccia non ne ha) e materiale per triangolo; materiali = (texture RGB o None,
    colore Kd). Il lettore di Open3D butta via TUTTE le UV se alcune facce non ne hanno (gruppo senza_foto)."""
    from PIL import Image
    cartella = os.path.dirname(os.path.abspath(percorso))
    V, VT, F, FT, FM = [], [], [], [], []
    nomi, corrente, mtl = {}, -1, None
    with open(percorso) as fh:
        for riga in fh:
            if riga.startswith('v '):
                V.append([float(x) for x in riga.split()[1:4]])
            elif riga.startswith('vt '):
                VT.append([float(x) for x in riga.split()[1:3]])
            elif riga.startswith('f '):
                parti = riga.split()[1:]
                idx = [p.split('/') for p in parti]
                vv = [int(x[0]) - 1 for x in idx]
                tt = [int(x[1]) - 1 if len(x) > 1 and x[1] else -1 for x in idx]
                for k in range(1, len(vv) - 1):          # ventaglio se la faccia ha piu' di 3 lati
                    F.append([vv[0], vv[k], vv[k + 1]])
                    FT.append([tt[0], tt[k], tt[k + 1]])
                    FM.append(corrente)
            elif riga.startswith('usemtl'):
                nome = riga.split(None, 1)[1].strip()
                corrente = nomi.setdefault(nome, len(nomi))
            elif riga.startswith('mtllib'):
                mtl = os.path.join(cartella, riga.split(None, 1)[1].strip())
    materiali = [(None, np.array([0.7, 0.7, 0.7]))] * max(1, len(nomi))
    if mtl and os.path.exists(mtl):
        corr, tex, kd, defs = None, None, None, {}
        for riga in list(open(mtl)) + ['newmtl __fine__']:
            r = riga.split()
            if not r:
                continue
            if r[0] == 'newmtl':
                if corr is not None:
                    defs[corr] = (tex, kd if kd is not None else np.array([0.7, 0.7, 0.7]))
                corr, tex, kd = r[1], None, None
            elif r[0] == 'map_Kd':
                tex = np.asarray(Image.open(os.path.join(os.path.dirname(mtl), r[1])).convert('RGB'))
            elif r[0] == 'Kd':
                kd = np.array([float(x) for x in r[1:4]])
        materiali = [defs.get(n, (None, np.array([0.7, 0.7, 0.7]))) for n in sorted(nomi, key=nomi.get)] or materiali
    return (np.array(V), np.array(F, np.int64), np.array(VT) if VT else np.zeros((0, 2)),
            np.array(FT, np.int64), np.array(FM, np.int64), materiali)


class Disegno:
    def __init__(self, percorso):
        self.col = None
        if percorso.lower().endswith('.obj'):
            self.V, self.T, self.VT, self.FT, self.FM, self.materiali = leggi_obj(percorso)
        else:                                    # .ply con colori per vertice (superficie_dettaglio.ply)
            m = o3d.io.read_triangle_mesh(percorso)
            self.V, self.T = np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)
            self.col = np.asarray(m.vertex_colors) if m.has_vertex_colors() else None
            self.FM, self.materiali = None, []
        self.scena = o3d.t.geometry.RaycastingScene()
        self.scena.add_triangles(o3d.core.Tensor(self.V.astype(np.float32)),
                                 o3d.core.Tensor(self.T.astype(np.uint32)))

    def centro_e_lato(self):
        lo, hi = self.V.min(0), self.V.max(0)
        return (lo + hi) / 2, float(np.max(hi - lo))

    def disegna(self, K, E, W, H, sfondo=(255, 255, 255)):
        Ri = E[:3, :3].T                       # telecamera -> mondo
        occhio = -Ri @ E[:3, 3]
        yy, xx = np.mgrid[0:H, 0:W]
        d = np.stack([(xx + 0.5 - K[0, 2]) / K[0, 0], (yy + 0.5 - K[1, 2]) / K[1, 1], np.ones_like(xx, float)], -1)
        d = d.reshape(-1, 3) @ Ri.T
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        raggi = np.hstack([np.repeat(occhio[None], len(d), 0), d]).astype(np.float32)
        ris = self.scena.cast_rays(o3d.core.Tensor(raggi))
        t = ris['t_hit'].numpy()
        dentro = np.isfinite(t)
        img = np.empty((W * H, 3), np.uint8)
        img[:] = sfondo
        i = np.nonzero(dentro)[0]
        if len(i):
            tri = ris['primitive_ids'].numpy()[i].astype(np.int64)
            b = ris['primitive_uvs'].numpy()[i].astype(np.float64)
            w0 = 1.0 - b[:, 0] - b[:, 1]
            if self.FM is not None:
                col = np.zeros((len(i), 3))
                mat = self.FM[tri]
                for k, (tx, kd) in enumerate(self.materiali):
                    s_ = np.nonzero(mat == k)[0]
                    if len(s_) == 0:
                        continue
                    ft = self.FT[tri[s_]]
                    if tx is None or (ft < 0).any():
                        col[s_] = 255.0 * kd
                        continue
                    uv = (self.VT[ft[:, 0]] * w0[s_, None] + self.VT[ft[:, 1]] * b[s_, :1]
                          + self.VT[ft[:, 2]] * b[s_, 1:2])
                    h, w = tx.shape[:2]
                    u = np.clip(uv[:, 0] * w - 0.5, 0, w - 1.001)
                    v = np.clip((1.0 - uv[:, 1]) * h - 0.5, 0, h - 1.001)
                    x0, y0 = u.astype(np.int64), v.astype(np.int64)
                    ax, ay = (u - x0)[:, None], (v - y0)[:, None]
                    p = lambda yy_, xx_: tx[yy_, xx_].astype(np.float64)  # noqa: E731
                    col[s_] = ((p(y0, x0) * (1 - ax) + p(y0, x0 + 1) * ax) * (1 - ay)
                               + (p(y0 + 1, x0) * (1 - ax) + p(y0 + 1, x0 + 1) * ax) * ay)
                img[i] = np.clip(col, 0, 255).astype(np.uint8)
            elif self.col is not None:
                c = (self.col[self.T[tri, 0]] * w0[:, None] + self.col[self.T[tri, 1]] * b[:, :1]
                     + self.col[self.T[tri, 2]] * b[:, 1:2])
                img[i] = np.clip(255 * c, 0, 255).astype(np.uint8)
            else:
                img[i] = 180
        prof = np.full(W * H, np.inf)
        prof[i] = t[i] * (d[i] @ E[2, :3])     # profondita' lungo l'asse della telecamera
        return img.reshape(H, W, 3), dentro.reshape(H, W), prof.reshape(H, W)


def disegna_punti(P, C, K, E, W, H, sfondo=(255, 255, 255), lato_px=2):
    """Nuvola di punti P (n x 3) coi colori C (n x 3, 0-255) vista dalla telecamera (K, E): z-buffer in numpy,
    ogni punto un quadrato di lato_px pixel, il piu' vicino vince. Colori com'erano (niente Filament)."""
    pc = P @ E[:3, :3].T + E[:3, 3]
    z = pc[:, 2]
    ok = z > 0.05
    u = K[0, 0] * pc[ok, 0] / z[ok] + K[0, 2]
    v = K[1, 1] * pc[ok, 1] / z[ok] + K[1, 2]
    col, z = np.asarray(C)[ok], z[ok]
    img = np.empty((H * W, 3), np.uint8)
    img[:] = sfondo
    prof = np.full(H * W, np.inf)
    ordine = np.argsort(-z)            # dal piu' lontano: nell'assegnazione l'ultimo (il piu' vicino) vince
    u, v, col, z = u[ordine], v[ordine], col[ordine], z[ordine]
    for dx in range(lato_px):
        for dy in range(lato_px):
            iu, iv = u.astype(np.int64) + dx, v.astype(np.int64) + dy
            dentro = (iu >= 0) & (iu < W) & (iv >= 0) & (iv < H)
            idx = iv[dentro] * W + iu[dentro]
            zz = z[dentro]
            meglio = zz < prof[idx]
            img[idx[meglio]] = col[dentro][meglio]
            prof[idx[meglio]] = zz[meglio]
    return img.reshape(H, W, 3), np.isfinite(prof).reshape(H, W)


if __name__ == '__main__':
    import sys
    from PIL import Image
    d = Disegno(sys.argv[1])
    c, lato = d.centro_e_lato()
    W, H = 1280, 720
    img, _, _ = d.disegna(intrinseca(40, W, H), guarda(c + np.array([1.3, 0.6, 0.7]) * lato, c), W, H)
    Image.fromarray(img).save(sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(sys.argv[1])[0] + '_vista.jpg')
