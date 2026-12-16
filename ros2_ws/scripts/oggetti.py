#!/usr/bin/env python3
"""OGGETTI DA ISPEZIONARE (14 dicembre 2026, richiesta dell'utente: "riconoscere gli oggetti e,
appena ne riconosce uno fra quelli desiderati dalla missione, girarci intorno finche' non l'ha
scansionato tutto e ricreato un gemello digitale ad alta fedelta'").

Parte comune al nodo di volo (rileva_oggetti.py) e alla prova a terra sui dati di una run
(prova_oggetti.py):
  - classi: i nomi inglesi dei rilevatori (COCO, YOLO-World), con i sinonimi italiani che si
    possono scrivere nella missione (auto, idrante, panchina, ...);
  - RilevatoreVerita: in simulazione i riquadri 2D li danno gli oggetti VERI del mondo (geometria
    di collisione letta da geometria_mondo.py) proiettati nella telecamera, quando se ne vede
    abbastanza senza ostacoli davanti. E' un rilevatore perfetto, per provare il comportamento del
    drone senza una rete addestrata (e senza scaricarne una);
  - RilevatoreOnnx: la rete vera, YOLO11n esportato in ONNX, con onnxruntime (TensorRT sulla Jetson,
    CPU limitata sul PC): quella del drone vero;
  - RilevatoreYolo: la rete col pacchetto ultralytics (PyTorch; con un modello YOLO-World le classi
    sono quelle della missione, qualunque nome);
  - localizza(): dal riquadro 2D ai punti 3D dell'oggetto, coi punti del lidar degli ultimi istanti
    (gia' nel mondo) che cadono nel riquadro: tolti il suolo e lo sfondo, resta il gruppo connesso
    in primo piano. E' la stessa strada col rilevatore di verita' e con la rete;
  - Inseguitore: associa le osservazioni della stessa classe vicine nello spazio, accumula i punti
    dell'oggetto (voxel da 5 cm) e lo conferma dopo piu' viste da posizioni diverse.

Telecamera come in registra_mappa.py e ricostruisci_mappa.py: posizione t e rotazione R nel mondo
ENU, asse x in avanti, y a sinistra, z in alto; u = cx - fx y/x, v = cy - fy z/x.
"""
import math
import os
import sys
from collections import deque

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)

# Sinonimi della missione -> nome del rilevatore. Le chiavi si confrontano in minuscolo.
SINONIMI = {
    'auto': 'car', 'macchina': 'car', 'automobile': 'car', 'vettura': 'car',
    'idrante': 'fire hydrant', 'panchina': 'bench', 'panca': 'bench',
    'stop': 'stop sign', 'segnale di stop': 'stop sign', 'cartello stop': 'stop sign',
    'cassetta postale': 'mailbox', 'cassetta delle lettere': 'mailbox',
    'fontana': 'fountain', 'cestino': 'trash can', 'albero': 'tree', 'lampione': 'street lamp',
    'casa': 'house', 'persona': 'person', 'bicicletta': 'bicycle', 'moto': 'motorcycle',
    'camion': 'truck', 'sedia': 'chair', 'tavolo': 'dining table', 'pianta': 'potted plant',
}

# Modelli dei mondi del progetto -> classe (rilevatore di verita'): il nome del modello nel mondo
# comincia con la chiave.
MODELLI = [
    ('utilitaria', 'car'), ('suv', 'car'), ('hatchback', 'car'), ('idrante', 'fire hydrant'),
    ('fire_hydrant', 'fire hydrant'), ('stop', 'stop sign'), ('panchina', 'bench'),
    ('cassetta_postale', 'mailbox'), ('mailbox', 'mailbox'), ('fontana', 'fountain'),
    ('cestino', 'trash can'), ('lampione', 'street lamp'), ('quercia', 'tree'), ('pino', 'tree'),
    ('area_giochi', 'playground'), ('casa', 'house'),
]


def classi_missione(testo):
    """"auto, idrante" -> {'car', 'fire hydrant'}; vuoto -> insieme vuoto."""
    out = set()
    for parola in (testo or '').split(','):
        p = parola.strip().lower()
        if p:
            out.add(SINONIMI.get(p, p))
    return out


def classe_modello(nome):
    n = nome.lower()
    for chiave, classe in MODELLI:
        if n.startswith(chiave):
            return classe
    return None


def proietta(P, t, R, K):
    """Punti Nx3 del mondo -> (u, v, profondita' lungo l'asse della telecamera)."""
    fx, fy, cx, cy = K[:4]
    pc = (P - t) @ R
    x = pc[:, 0]
    xs = np.where(x > 1e-3, x, 1e-3)
    return cx - fx * pc[:, 1] / xs, cy - fy * pc[:, 2] / xs, x


def campiona_superficie(V, F, n, rng):
    """n punti a caso sulla superficie dei triangoli (uniformi sull'area)."""
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    aree = 0.5 * np.linalg.norm(np.cross(B - A, C - A), axis=1)
    if aree.sum() <= 0:
        return V[:n]
    k = rng.choice(len(F), size=n, p=aree / aree.sum())
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    return (1 - s)[:, None] * A[k] + (s * (1 - r2))[:, None] * B[k] + (s * r2)[:, None] * C[k]


class RilevatoreVerita:
    """Rilevatore perfetto per la simulazione: riquadri dagli oggetti veri del mondo."""

    def __init__(self, mondo_sdf, classi, portata=15.0, campioni=800, min_visibili=15,
                 min_frazione=0.12, min_pixel=24):
        import geometria_mondo as gm
        geo = gm.carica(mondo_sdf)
        self.scena = geo.scena(con_terra=True)
        self.portata, self.min_visibili = portata, min_visibili
        self.min_frazione, self.min_pixel = min_frazione, min_pixel
        rng = np.random.default_rng(0)
        self.oggetti = []          # (nome nel mondo, classe, campioni sulla superficie)
        for nome, V, F in geo.pezzi:
            classe = classe_modello(nome)
            if classe is None or (classi and classe not in classi):
                continue
            self.oggetti.append((nome, classe, campiona_superficie(V, F, campioni, rng)))

    def veri(self):
        """Oggetti veri cercati: nome, classe, centro e dimensioni del loro ingombro."""
        out = []
        for nome, classe, P in self.oggetti:
            lo, hi = P.min(0), P.max(0)
            out.append({'nome': nome, 'classe': classe, 'centro': (lo + hi) / 2, 'dimensioni': hi - lo})
        return out

    def rileva(self, t, R, K):
        import open3d as o3d
        w, h = K[4], K[5]
        out = []
        for nome, classe, P in self.oggetti:
            u, v, x = proietta(P, t, R, K)
            dist = np.linalg.norm(P - t, axis=1)
            dentro = (x > 0.2) & (u >= 0) & (u < w) & (v >= 0) & (v < h) & (dist < self.portata)
            idx = np.nonzero(dentro)[0]
            if len(idx) < self.min_visibili:
                continue
            direz = (P[idx] - t) / dist[idx, None]
            raggi = np.hstack([np.repeat(t[None, :], len(idx), 0), direz]).astype(np.float32)
            hit = self.scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
            vis = hit >= dist[idx] - (0.03 + 0.005 * dist[idx])
            if vis.sum() < self.min_visibili or vis.mean() < self.min_frazione:
                continue
            uu, vv = u[idx[vis]], v[idx[vis]]
            box = (float(uu.min()), float(vv.min()), float(uu.max()), float(vv.max()))
            if min(box[2] - box[0], box[3] - box[1]) < self.min_pixel:
                continue
            out.append({'classe': classe, 'box': box, 'punteggio': float(vis.mean()), 'verita': nome})
        return out


class RilevatoreYolo:
    """La rete vera (ultralytics). Con un modello YOLO-World (nome con 'world') le classi sono quelle
    della missione; con un modello COCO (yolo11n.pt ...) si tengono solo quelle richieste."""

    def __init__(self, classi, modello, soglia=0.35, lato=960):
        try:
            from ultralytics import YOLO
        except ImportError:
            sys.exit('[oggetti] rilevatore "yolo": manca il pacchetto ultralytics '
                     '(pip install ultralytics) e il file dei pesi ' + modello)
        self.rete = YOLO(modello)
        if 'world' in os.path.basename(modello).lower():
            self.rete.set_classes(sorted(classi))
        self.classi, self.soglia, self.lato = classi, soglia, lato

    def rileva_immagine(self, img_rgb):
        r = self.rete.predict(np.ascontiguousarray(img_rgb[:, :, ::-1]), conf=self.soglia,
                              imgsz=self.lato, verbose=False)[0]
        out = []
        for b in r.boxes:
            classe = r.names[int(b.cls)]
            if self.classi and classe not in self.classi:
                continue
            x0, y0, x1, y1 = (float(c) for c in b.xyxy[0])
            out.append({'classe': classe, 'box': (x0, y0, x1, y1), 'punteggio': float(b.conf)})
        return out


class RilevatoreOnnx:
    """YOLO esportato in ONNX (modelli_oggetti/yolo11n.onnx, ingresso 384 x 640 come la webcam dritta,
    in orizzontale) con onnxruntime, senza PyTorch: poca RAM, adatto alla Jetson Orin Nano. Motore: TensorRT
    in FP16 se onnxruntime-gpu lo offre (Jetson; il motore compilato si tiene accanto al modello), poi
    CUDA, poi la CPU con al massimo `fili` thread (la CPU serve all'esplorazione). Classi e dimensioni
    d'ingresso dai metadati del modello (Ultralytics)."""

    def __init__(self, classi, modello, soglia=0.35, iou=0.5, fili=2):
        import ast
        import onnxruntime as ort
        disponibili = ort.get_available_providers()
        motori = []
        if 'TensorrtExecutionProvider' in disponibili:
            cache = os.path.join(os.path.dirname(os.path.abspath(modello)), 'trt_cache')
            os.makedirs(cache, exist_ok=True)
            motori.append(('TensorrtExecutionProvider', {'trt_fp16_enable': True, 'trt_engine_cache_enable': True,
                                                         'trt_engine_cache_path': cache}))
        if 'CUDAExecutionProvider' in disponibili:
            motori.append('CUDAExecutionProvider')
        motori.append('CPUExecutionProvider')
        opz = ort.SessionOptions()
        opz.intra_op_num_threads = fili
        opz.inter_op_num_threads = 1
        self.sessione = ort.InferenceSession(modello, opz, providers=motori)
        self.motore = self.sessione.get_providers()[0]
        ingresso = self.sessione.get_inputs()[0]
        self.nome_in = ingresso.name
        self.H, self.W = int(ingresso.shape[2]), int(ingresso.shape[3])
        meta = self.sessione.get_modelmeta().custom_metadata_map
        self.nomi = ast.literal_eval(meta['names']) if 'names' in meta else {}
        self.classi, self.soglia, self.iou = classi, soglia, iou
        voluti = [k for k, nome in self.nomi.items() if not classi or nome in classi]
        self.voluti = np.array(sorted(voluti), int)

    def _prepara(self, pil, w, h):
        """Immagine PIL (anche gia' ridotta dalla decodifica JPEG, vedi rileva_jpeg) di una foto w x h:
        ingresso della rete (bordi grigi) e trasformazione inversa verso i pixel della foto."""
        from PIL import Image
        r = min(self.H / h, self.W / w)
        nh, nw = int(round(h * r)), int(round(w * r))
        dy, dx = (self.H - nh) // 2, (self.W - nw) // 2
        # riduzione a blocchi in C (Image.reduce) prima del bilineare: da 2560x1440 a 640x360 il solo
        # bilineare su tutta la foto costava ~15 ms per fotogramma, a 30 fps mezzo processore
        f = min(pil.size[0] // nw, pil.size[1] // nh)
        if f >= 2:
            pil = pil.reduce(f)
        if pil.size != (nw, nh):
            pil = pil.resize((nw, nh), Image.BILINEAR)
        tela = np.full((self.H, self.W, 3), 114, np.uint8)
        tela[dy:dy + nh, dx:dx + nw] = np.asarray(pil.convert('RGB'))
        x = tela.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        return np.ascontiguousarray(x), r, dx, dy

    @staticmethod
    def _nms(box, punt, iou):
        ordine = np.argsort(-punt)
        tieni = []
        aree = (box[:, 2] - box[:, 0]) * (box[:, 3] - box[:, 1])
        while len(ordine):
            i = ordine[0]
            tieni.append(i)
            if len(ordine) == 1:
                break
            r = ordine[1:]
            ix = np.clip(np.minimum(box[i, 2], box[r, 2]) - np.maximum(box[i, 0], box[r, 0]), 0, None)
            iy = np.clip(np.minimum(box[i, 3], box[r, 3]) - np.maximum(box[i, 1], box[r, 1]), 0, None)
            inter = ix * iy
            ordine = r[inter / (aree[i] + aree[r] - inter + 1e-9) < iou]
        return tieni

    def rileva_immagine(self, img_rgb):
        from PIL import Image
        h, w = img_rgb.shape[:2]
        return self._rileva(Image.fromarray(img_rgb), w, h)

    def rileva_jpeg(self, dati):
        """Foto JPEG (la webcam vera manda MJPEG): decodificata gia' ridotta (draft: 1/2, 1/4, 1/8 nella
        trasformata), 2560x1440 -> 640x360 in pochi ms invece di decodificarla intera."""
        import io
        from PIL import Image
        im = Image.open(io.BytesIO(dati))
        w, h = im.size
        r = min(self.H / h, self.W / w)
        im.draft('RGB', (int(w * r), int(h * r)))
        return self._rileva(im, w, h)

    def _rileva(self, pil, w, h):
        if len(self.voluti) == 0:
            return []
        x, r, dx, dy = self._prepara(pil, w, h)
        uscita = self.sessione.run(None, {self.nome_in: x})[0][0]      # (4 + classi, candidati)
        punteggi = uscita[4:][self.voluti]                              # solo le classi della missione
        k = punteggi.argmax(0)
        p = punteggi[k, np.arange(punteggi.shape[1])]
        sel = np.nonzero(p >= self.soglia)[0]
        if len(sel) == 0:
            return []
        cx, cy, bw, bh = uscita[0, sel], uscita[1, sel], uscita[2, sel], uscita[3, sel]
        box = np.stack([(cx - bw / 2 - dx) / r, (cy - bh / 2 - dy) / r,
                        (cx + bw / 2 - dx) / r, (cy + bh / 2 - dy) / r], 1)
        classe_id = self.voluti[k[sel]]
        out = []
        for c in np.unique(classe_id):
            m = np.nonzero(classe_id == c)[0]
            for i in self._nms(box[m], p[sel][m], self.iou):
                b = box[m][i]
                out.append({'classe': self.nomi[int(c)], 'box': tuple(float(v) for v in b),
                            'punteggio': float(p[sel][m][i])})
        return out


def _gruppi(P, lato):
    """Componenti connesse dei voxel occupati (26 vicini): etichetta per ogni punto."""
    k = np.floor(P / lato).astype(np.int64)
    chiavi, inv = np.unique(k, axis=0, return_inverse=True)
    inv = inv.ravel()
    indice = {tuple(c): i for i, c in enumerate(chiavi)}
    padre = list(range(len(chiavi)))

    def radice(i):
        while padre[i] != i:
            padre[i] = padre[padre[i]]
            i = padre[i]
        return i
    passi = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) > (0, 0, 0)]
    for i, c in enumerate(chiavi):
        for d in passi:
            j = indice.get((c[0] + d[0], c[1] + d[1], c[2] + d[2]))
            if j is not None:
                ri, rj = radice(i), radice(j)
                if ri != rj:
                    padre[ri] = rj
    rad = np.array([radice(i) for i in range(len(chiavi))])
    return rad[inv]


# Dimensioni plausibili per classe (lato orizzontale piu' lungo, altezza), in metri: un gruppo di
# punti fuori da queste non e' l'oggetto (riquadro con lo sfondo dentro, o oggetto senza punti lidar).
DIMENSIONI = {
    'car': ((1.5, 7.0), (0.6, 3.0)), 'truck': ((3.0, 15.0), (1.5, 5.0)),
    'bench': ((0.6, 3.5), (0.3, 1.5)), 'fire hydrant': ((0.15, 1.0), (0.3, 1.5)),
    'stop sign': ((0.15, 1.5), (0.5, 3.5)), 'mailbox': ((0.1, 1.0), (0.4, 1.8)),
    'trash can': ((0.15, 1.5), (0.2, 1.6)), 'fountain': ((0.6, 8.0), (0.4, 5.0)),
    'person': ((0.2, 1.5), (0.8, 2.2)), 'tree': ((0.8, 15.0), (1.5, 25.0)),
}


# Altezza minima dell'ingombro per confermare (14 dicembre 2026, parco 1814 e 1859: un cespuglio preso per
# un'auto, 0.59-0.89 m d'altezza; le auto vere del parco 1.3-1.9 m, quella piu' bassa vista intera).
ALTEZZA_MIN_CONFERMA = {'car': 1.0, 'truck': 1.5, 'bus': 2.0}


def plausibile(classe, P):
    lim = DIMENSIONI.get(classe)
    if lim is None:
        return True
    lato = float((P.max(0) - P.min(0))[:2].max())
    alto = float(P[:, 2].max() - P[:, 2].min())
    # l'altezza vista puo' essere meno di quella vera (base tagliata col suolo, cima fuori campo)
    return lim[0][0] <= lato <= lim[0][1] and alto <= lim[1][1] + 0.3 and alto >= 0.5 * lim[1][0]


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    unione = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / unione if unione > 0 else 0.0


def localizza(box, punti, t, R, K, classe=None, margine=0.06, min_punti=20, lato=0.2, suolo=0.15,
              min_iou=0.25):
    """Punti 3D dell'oggetto nel riquadro: quelli del lidar che vi cadono (riquadro ristretto di
    margine per lato: ai bordi c'e' lo sfondo), senza il suolo (suolo m sopra il punto piu' basso:
    15 cm tolgono anche marciapiedi e cordoli, che con 10 univano idrante e cassetta postale al
    marciapiede), divisi in gruppi connessi. Vince il gruppo il cui riquadro proiettato copre
    meglio quello del rilevatore (IoU), a pari merito (entro il 60% del migliore) il piu' vicino;
    None se nessuno arriva a min_iou o se ha dimensioni impossibili per la classe (un riquadro
    senza punti dell'oggetto, che sta troppo lontano per il lidar, prenderebbe lo sfondo)."""
    x0, y0, x1, y1 = box
    dx, dy = (x1 - x0) * margine, (y1 - y0) * margine
    u, v, x = proietta(punti, t, R, K)
    dentro = (x > 0.3) & (u >= x0 + dx) & (u <= x1 - dx) & (v >= y0 + dy) & (v <= y1 - dy)
    P, d, uu, vv = punti[dentro], x[dentro], u[dentro], v[dentro]
    if len(P) < min_punti:
        return None
    zg = np.percentile(P[:, 2], 2)
    sopra = P[:, 2] > zg + suolo
    P, d, uu, vv = P[sopra], d[sopra], uu[sopra], vv[sopra]
    if len(P) < min_punti:
        return None
    et = _gruppi(P, lato)
    stretto = (x0 + dx, y0 + dy, x1 - dx, y1 - dy)
    gruppi = []
    for e in np.unique(et):
        m = et == e
        if m.sum() < min_punti:
            continue
        gruppi.append((_iou((uu[m].min(), vv[m].min(), uu[m].max(), vv[m].max()), stretto),
                       float(np.median(d[m])), e))
    if not gruppi:
        return None
    migliore = max(g[0] for g in gruppi)
    if migliore < min_iou:
        return None
    _, _, scelto = min((g for g in gruppi if g[0] >= 0.6 * migliore), key=lambda g: g[1])
    Po = P[et == scelto]
    if classe is not None and not plausibile(classe, Po):
        return None
    return Po


class Oggetto:
    def __init__(self, ident, classe, tempo):
        self.id, self.classe = ident, classe
        self.voxel = {}            # chiave del voxel da 5 cm -> [somma dei punti, conteggio]
        self.viste = []            # posizioni della telecamera delle osservazioni
        self.tempi = []            # e i loro istanti
        self.punteggio = 0.0
        self.t0 = self.t1 = tempo
        self.verita = None
        self.stato = 'visto'       # visto -> confermato -> ispezione -> ispezionato

    def aggiungi(self, P, lato=0.05):
        k = np.floor(P / lato).astype(np.int64)
        for c, p in zip(map(tuple, k), P):
            s = self.voxel.get(c)
            if s is None:
                self.voxel[c] = [p.copy(), 1]
            else:
                s[0] += p
                s[1] += 1

    def punti(self, min_conteggio=1):
        sel = [s[0] / s[1] for s in self.voxel.values() if s[1] >= min_conteggio]
        return np.array(sel) if sel else np.zeros((0, 3))

    def fitte_max(self, finestra=2.0):
        """Massimo di viste in una finestra di `finestra` s, al secondo."""
        if not self.tempi:
            return 0.0
        t = np.sort(np.array(self.tempi))
        return float((np.searchsorted(t, t + finestra, side='right') - np.arange(len(t))).max()) / finestra

    def ingombro(self):
        """Centro e dimensioni (percentili 2-98 dei voxel visti piu' volte, se ce ne sono abbastanza)."""
        P = self.punti(2)
        if len(P) < 30:
            P = self.punti(1)
        if len(P) == 0:
            return np.zeros(3), np.zeros(3)
        lo, hi = np.percentile(P, 2, axis=0), np.percentile(P, 98, axis=0)
        return (lo + hi) / 2, hi - lo

    def descrizione(self):
        c, s = self.ingombro()
        return {'id': self.id, 'classe': self.classe, 'centro': [round(float(x), 3) for x in c],
                'dimensioni': [round(float(x), 3) for x in s], 'viste': len(self.viste),
                'punti': len(self.voxel), 'punteggio': round(self.punteggio, 3), 'stato': self.stato,
                'viste_al_secondo_max': round(self.fitte_max(), 1),
                'primo': round(self.t0, 2), 'ultimo': round(self.t1, 2),
                **({'verita': self.verita} if self.verita else {})}


class Inseguitore:
    """Osservazioni -> oggetti: stessa classe e centro entro 0.8 m + meta' del lato piu' lungo.
    Conferma: almeno min_viste viste, min_voxel voxel, telecamera spostata di min_distacco m e, con
    finestra > 0, almeno min_fitte viste negli ultimi `finestra` s (14 dicembre 2026: a 10-30 foto al
    secondo un oggetto vero inquadrato e' riconosciuto in quasi tutte; un cespuglio preso per un'auto nel
    parco aveva 19 viste in 130 s ed e' stato confermato e girato per 47 s)."""

    def __init__(self, min_viste=5, min_distacco=1.0, min_voxel=30, finestra=0.0, min_fitte=8, frazione=0.4):
        self.oggetti = []
        self.min_viste, self.min_distacco, self.min_voxel = min_viste, min_distacco, min_voxel
        self.finestra, self.min_fitte, self.frazione = finestra, min_fitte, frazione
        self.elaborate = deque()   # istanti delle foto elaborate (foto_elaborata), per la frazione
        # numeri sempre nuovi: con len(oggetti) + 1, dopo una fusione (elenco piu' corto) un oggetto nuovo
        # prendeva il numero di uno esistente (prova_oggetti.py, 15 dicembre 2026: "5 car" e "5 fire hydrant"),
        # e il pianificatore riconosce gli oggetti dal numero
        self.prossimo_id = 1

    def aggiorna(self, classe, P, t_cam, tempo, punteggio, verita=None):
        c = (P.min(0) + P.max(0)) / 2
        migliore, dmin = None, None
        for o in self.oggetti:
            if o.classe != classe:
                continue
            co, so = o.ingombro()
            d = float(np.linalg.norm((co - c)[:2]))
            if d < 0.8 + 0.5 * float(max(so[:2].max(), (P.max(0) - P.min(0))[:2].max())) and (dmin is None or d < dmin):
                migliore, dmin = o, d
        if migliore is None:
            migliore = Oggetto(self.prossimo_id, classe, tempo)
            self.prossimo_id += 1
            self.oggetti.append(migliore)
        o = migliore
        o.aggiungi(P)
        o.viste.append(np.asarray(t_cam, float))
        o.tempi.append(float(tempo))
        o.t1 = tempo
        o.punteggio = max(o.punteggio, punteggio)
        if verita:
            o.verita = verita
        o = self._fondi(o)
        if o.stato == 'visto' and self.confermabile(o):
            o.stato = 'confermato'
        return o

    ORDINE_STATI = {'visto': 0, 'confermato': 1, 'ispezione': 2, 'ispezionato': 3}

    def _fondi(self, o):
        """Tracce doppie dello stesso oggetto (visto prima da lontano o di sbieco, con un centro diverso)
        in una sola: stessa classe e centri entro la distanza dell'associazione. Resta il numero piu'
        vecchio, con tutti i punti, le viste e lo stato piu' avanzato (parco con YOLO, 14 dicembre 2026:
        il muso di un SUV confermato come "auto" a parte, a 1.8 m dal suo centro)."""
        co, so = o.ingombro()
        for altro in list(self.oggetti):
            # tolta da una fusione precedente di questo giro (o fuso con una traccia piu' vecchia diventa
            # quella, e la copia dell'elenco ha ancora lui): rileva_oggetti.py si fermava con "list.remove(x):
            # x not in list" in volo, e gli oggetti dopo non si confermavano piu' (parco, 15 dicembre 2026)
            if altro is o or altro.classe != o.classe or not any(x is altro for x in self.oggetti):
                continue
            ca, sa = altro.ingombro()
            if float(np.linalg.norm((ca - co)[:2])) >= 0.8 + 0.5 * float(max(so[:2].max(), sa[:2].max())):
                continue
            tiene, via = (o, altro) if o.id < altro.id else (altro, o)
            for k, (somma, conta) in via.voxel.items():
                s = tiene.voxel.get(k)
                if s is None:
                    tiene.voxel[k] = [somma, conta]
                else:
                    s[0] += somma
                    s[1] += conta
            tiene.viste += via.viste
            tiene.tempi += via.tempi
            tiene.punteggio = max(tiene.punteggio, via.punteggio)
            tiene.t0, tiene.t1 = min(tiene.t0, via.t0), max(tiene.t1, via.t1)
            tiene.verita = tiene.verita or via.verita
            if self.ORDINE_STATI.get(via.stato, 0) > self.ORDINE_STATI.get(tiene.stato, 0):
                tiene.stato = via.stato
            self.oggetti.remove(via)
            o, co, so = tiene, *tiene.ingombro()
        return o

    def foto_elaborata(self, tempo):
        """Una foto passata dal rilevatore (con o senza oggetti): per la frazione di foto in cui un
        oggetto e' riconosciuto."""
        self.elaborate.append(float(tempo))
        while self.elaborate and self.elaborate[0] < tempo - max(self.finestra, 1.0) - 1.0:
            self.elaborate.popleft()

    def confermabile(self, o):
        if len(o.viste) < self.min_viste or len(o.voxel) < self.min_voxel:
            return False
        if self.finestra > 0:
            # riconosciuto in almeno `frazione` delle foto elaborate negli ultimi `finestra` s: il cespuglio
            # preso per un'auto (parco 1859) in ~1 su 4 (5 al secondo su ~21), le auto vere oltre 1 su 2
            t = np.array(o.tempi)
            fitte = int(np.sum(t >= t.max() - self.finestra))
            el = sum(1 for x in self.elaborate if t.max() - self.finestra <= x <= t.max())
            if fitte < max(self.min_fitte, self.frazione * el):
                return False
        _, dim = o.ingombro()
        if dim[2] < ALTEZZA_MIN_CONFERMA.get(o.classe, 0.0):
            return False
        V = np.array(o.viste)
        return float(np.linalg.norm(V.max(0) - V.min(0))) >= self.min_distacco

    def confermati(self):
        return [o for o in self.oggetti if o.stato != 'visto']


def intrinseci(f):
    """K = (fx, fy, cx, cy, larghezza, altezza) da un fotogramma di pose.json."""
    return (f['fx'], f['fy'], f['cx'], f['cy'], f['w'], f['h'])


def distanza_box(a, b):
    """Distanza fra i centri di due ingombri (per i confronti con la verita')."""
    return float(math.dist(a, b))
