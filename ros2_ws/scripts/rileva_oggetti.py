#!/usr/bin/env python3
"""RICONOSCIMENTO DEGLI OGGETTI IN VOLO (14 dicembre 2026, richiesta dell'utente: "appena
riconosce un oggetto fra quelli desiderati dalla missione ci gira intorno finche' non l'ha
scansionato e ricreato un gemello digitale ad alta fedelta'").

Appena puo' (al piu' ogni --periodo s, di serie 1/30: tutti i 30 fps della webcam se il calcolo ci
sta) prende la foto piu' recente che ha gia' la sua posa (odom_world arriva a 10 Hz, ~20 ms dopo
l'istante che descrive: come registra_mappa.py, interpolata a scatto + odom_ritardo) e le nuvole del
lidar degli ultimi --finestra s (gia' nel mondo); il rilevatore da' i riquadri delle classi della missione,
oggetti.localizza() li porta nello spazio coi punti del lidar, l'Inseguitore li fonde e conferma un
oggetto dopo piu' viste da posizioni diverse (oggetti.py, provato a terra con prova_oggetti.py).

Rilevatore (--rilevatore):
  verita  solo simulazione: gli oggetti veri del mondo (--mondo_sdf) proiettati nella telecamera;
          nessuna rete, nessun file da scaricare. La localizzazione 3D usa comunque il lidar.
  onnx    la rete del drone vero: YOLO11n (80 classi COCO) esportato in ONNX
          (modelli_oggetti/yolo11n.onnx, ingresso 736 x 1280 dal 15 dicembre, tools/esporta_yolo.sh), con onnxruntime:
          TensorRT FP16 sulla Jetson, sul PC la CPU con --fili thread (~16 ms a foto 2560x1440 compresa
          la riduzione, 14 dicembre 2026). Con --compresso (webcam vera, MJPEG) la foto si decodifica
          gia' ridotta (pochi ms).
  yolo    la rete col pacchetto ultralytics (PyTorch, pesi --modello): YOLO-World per classi qualsiasi.

Uscite:
  <ns>/oggetti     std_msgs/String, gli oggetti CONFERMATI, una riga ciascuno:
                   "id classe x y z dx dy dz viste stato" (spazi della classe -> '_'), a ogni
                   cambiamento e una volta al secondo. Lo legge il pianificatore (ispezione).
  <out>/oggetti.json alla fine (SIGINT/SIGTERM): tutti gli oggetti, anche non confermati, con le
                   ispezioni ricevute dal pianificatore su <ns>/ispezioni ("id stato tempo").

Uso (a simulazione avviata, con ROS caricato e registra_mappa.py --foto in volo, che fa il ponte
della telecamera):
  rileva_oggetti.py --drone 1 --classi "auto,idrante" --mondo_sdf /tmp/.../mondo.sdf --tempo_sim --out DIR
"""
import argparse
import json
import os
import signal
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, PointCloud2
from std_msgs.msg import String

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
import oggetti as og  # noqa: E402
from registra_mappa import montaggio_dal_modello, posa_telecamera, quat_to_rot, slerp  # noqa: E402


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Riconoscitore(Node):
    def __init__(self, a):
        super().__init__('rileva_oggetti', parameter_overrides=(
            [Parameter('use_sim_time', Parameter.Type.BOOL, True)] if a.tempo_sim else []))
        self.a = a
        ns = f'/drone_{a.drone}'
        self.classi = og.classi_missione(a.classi)
        cam_t, cam_pitch, cam_hfov, lidar_off = montaggio_dal_modello()
        self.cam_t = cam_t if a.cam_pos is None else np.array([float(v) for v in a.cam_pos.split(',')])
        self.cam_pitch = cam_pitch if a.cam_giu is None else np.radians(a.cam_giu)
        self.cam_hfov = cam_hfov if a.cam_hfov is None else np.radians(a.cam_hfov)
        self.lidar_off = lidar_off
        if a.rilevatore == 'verita':
            self.ril = og.RilevatoreVerita(a.mondo_sdf, self.classi)
            self.get_logger().info(f'[oggetti] rilevatore di verita\': {len(self.ril.oggetti)} oggetti '
                                   f'delle classi {sorted(self.classi)} nel mondo')
        elif a.rilevatore == 'onnx':
            self.ril = og.RilevatoreOnnx(self.classi, a.modello, a.soglia, fili=a.fili)
            self.get_logger().info(f'[oggetti] rete {os.path.basename(a.modello)} su {self.ril.motore}, '
                                   f'ingresso {self.ril.H} x {self.ril.W}, classi {sorted(self.classi)}')
        else:
            self.ril = og.RilevatoreYolo(self.classi, a.modello, a.soglia)
        self.ins = og.Inseguitore(a.min_viste, a.min_distacco, finestra=a.finestra_conferma, min_fitte=a.min_fitte,
                                  frazione=a.frazione_conferma)
        self.lock = threading.Lock()
        self.pose = deque(maxlen=600)        # (stamp, posizione, quaternione wxyz) di odom_world
        self.nuvole = deque()                # (stamp, punti Nx3) gia' nel mondo
        self.foto = deque(maxlen=10)         # ultimi fotogrammi della webcam (messaggi), 1/3 s a 30 fps
        self.foto_fatta = None               # stamp dell'ultima foto elaborata
        self.elaborate = 0
        self.ispezioni = []
        self.ultima_pubblicazione = ''
        rel = QoSProfile(depth=10)
        aff = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Odometry, f'{ns}/odom_world', self.su_odom, rel)
        self.create_subscription(PointCloud2, f'{ns}/map_ros/cloud_mappa3d', self.su_nuvola, rel)
        if a.compresso:
            # webcam vera: i fotogrammi MJPEG come arrivano (cattura_webcam.py), niente decodifica intera
            self.create_subscription(CompressedImage, a.camera_topic or '/camera/image_raw/compressed',
                                     self.su_foto, QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                                                              history=HistoryPolicy.KEEP_LAST))
        else:
            self.create_subscription(Image, a.camera_topic or f'{ns}/camera/image', self.su_foto, aff)
        self.create_subscription(String, f'{ns}/ispezioni', self.su_ispezione, rel)
        self.pub = self.create_publisher(String, f'{ns}/oggetti', rel)
        self.create_timer(a.periodo, self.passo)
        self.create_timer(1.0, lambda: self.pubblica(forza=True))
        self.rilevazioni = self.localizzate = 0
        # VERIFICA DA VICINO durante il giro d'ispezione (15 dicembre 2026: un cespuglio preso per un'auto e'
        # passato anche le regole di conferma volando a 5 m): foto in cui l'oggetto e' inquadrato entro 8 m e
        # quante lo riconoscono; sotto il 30% dopo 40 foto e' "falso" e il pianificatore lascia il giro
        self.verifica = {'id': None, 'inquadrate': 0, 'riconosciute': 0}
        self.annunciati = set()
        self.t_calcolo = 0.0

    # ------------------------------------------------------------------ ingressi
    def su_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        with self.lock:
            self.pose.append((stamp(m), np.array([p.x, p.y, p.z]), np.array([q.w, q.x, q.y, q.z])))

    def su_nuvola(self, m):
        campi = {f.name: f.offset for f in m.fields}
        n = m.width * m.height
        if n == 0 or not all(k in campi for k in 'xyz'):
            return
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        P = np.stack([raw[:, campi[k]:campi[k] + 4].copy().view(np.float32).ravel() for k in 'xyz'], 1)
        P = P[np.isfinite(P).all(1)]
        if self.a.voxel > 0 and len(P):
            k = np.floor(P / self.a.voxel).astype(np.int64)
            _, primi = np.unique(k, axis=0, return_index=True)
            P = P[primi]
        t = stamp(m)
        with self.lock:
            self.nuvole.append((t, P))
            while self.nuvole and self.nuvole[0][0] < t - self.a.finestra - 1.0:
                self.nuvole.popleft()

    def su_foto(self, m):
        self.foto.append(m)

    def su_ispezione(self, m):
        parti = m.data.split()
        if len(parti) < 2:
            return
        try:
            ident = int(parti[0])
        except ValueError:
            return
        stato = parti[1]
        tempo = float(parti[2]) if len(parti) > 2 else None
        with self.lock:
            self.ispezioni.append({'id': ident, 'stato': stato, 'tempo': tempo})
            for o in self.ins.oggetti:
                if o.id == ident and o.stato != 'falso':
                    o.stato = {'inizio': 'ispezione', 'fine': 'ispezionato'}.get(stato, stato)
            if stato == 'inizio':
                self.verifica = {'id': ident, 'inquadrate': 0, 'riconosciute': 0}
            elif self.verifica['id'] == ident:
                self.verifica['id'] = None
        self.get_logger().info(f'[oggetti] ispezione dell\'oggetto {ident}: {stato}')
        self.pubblica(forza=True)

    # ------------------------------------------------------------------ posa
    def posa(self, t):
        with self.lock:
            st = list(self.pose)
        if len(st) < 2 or st[-1][0] < t or st[0][0] > t:
            return None
        for i in range(len(st) - 1, 0, -1):
            if st[i - 1][0] <= t:
                (t0, p0, q0), (t1, p1, q1) = st[i - 1], st[i]
                s = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return p0 + s * (p1 - p0), slerp(q0, q1, s)
        return None

    # ------------------------------------------------------------------ ciclo
    def passo(self):
        # Un errore su una foto non deve fermare il riconoscimento per il resto del volo (15 dicembre 2026:
        # un'eccezione nella fusione delle tracce chiudeva il nodo a meta' missione, e gli oggetti dopo non
        # si confermavano piu'): si scrive nel registro e si va avanti.
        try:
            self._passo()
        except Exception:  # noqa: BLE001
            import traceback
            self.errori = getattr(self, 'errori', 0) + 1
            if self.errori <= 5:
                self.get_logger().error('[oggetti] errore su una foto (si continua):\n' + traceback.format_exc())

    def _passo(self):
        # Le foto che hanno gia' la loro posa (le pose arrivano a 10 Hz, ~20 ms dopo), in ordine, una per
        # passo: TUTTE, se il calcolo ci sta. Prima si prendeva solo la piu' recente con la posa, cioe' una
        # per posa arrivata: 9 foto al secondo invece di 30 (parco, 14 dicembre 2026). Rimaste indietro di
        # piu' di --arretrate foto, si salta alla piu' recente.
        with self.lock:
            t_posa = self.pose[-1][0] if self.pose else None
        if t_posa is None:
            return
        pronte = [mm for mm in self.foto
                  if (self.foto_fatta is None or stamp(mm) > self.foto_fatta)
                  and stamp(mm) + self.a.odom_ritardo <= t_posa]
        if not pronte:
            return
        m = pronte[-1] if len(pronte) > self.a.arretrate else pronte[0]
        t_img = stamp(m)
        pq = self.posa(t_img + self.a.odom_ritardo)
        if pq is None:
            return
        self.foto_fatta = t_img
        self.elaborate += 1
        with self.lock:
            self.ins.foto_elaborata(t_img)
        inizio = time.time()
        p, q = pq
        t_cam, r_cam = posa_telecamera(p, quat_to_rot(*q), self.cam_t, self.cam_pitch, self.lidar_off,
                                       self.a.reale)
        if self.a.compresso:
            import io
            from PIL import Image as PILImage
            dati = bytes(m.data)
            w, h = PILImage.open(io.BytesIO(dati)).size       # solo l'intestazione
        else:
            if m.width == 0:
                return
            w, h = m.width, m.height
        fx = (w / 2.0) / np.tan(self.cam_hfov / 2.0)
        K = (fx, fx, w / 2.0, h / 2.0, w, h)
        verifica_id = self.verifica['id']
        riconosciuta = False
        if self.a.rilevatore == 'verita':
            ril = self.ril.rileva(t_cam, r_cam, K)
        elif self.a.compresso and hasattr(self.ril, 'rileva_jpeg'):
            ril = self.ril.rileva_jpeg(dati)
        elif self.a.compresso:
            import io
            from PIL import Image as PILImage
            ril = self.ril.rileva_immagine(np.asarray(PILImage.open(io.BytesIO(dati)).convert('RGB')))
        else:
            img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
            img = img.reshape(m.height, m.width, 3)
            if m.encoding == 'bgr8':
                img = img[:, :, ::-1]
            ril = self.ril.rileva_immagine(img)
        if not ril:
            self.t_calcolo += time.time() - inizio
            self.verifica_foto(verifica_id, t_cam, r_cam, K, False)
            return
        with self.lock:
            sel = [P for t, P in self.nuvole if t_img - self.a.finestra <= t <= t_img + 0.15]
        if not sel:
            return
        P = np.concatenate(sel).astype(np.float64)
        cambiato = False
        for d in ril:
            self.rilevazioni += 1
            Po = og.localizza(d['box'], P, t_cam, r_cam, K, d['classe'])
            if Po is None:
                continue
            self.localizzate += 1
            with self.lock:
                o = self.ins.aggiorna(d['classe'], Po, t_cam, t_img, d['punteggio'], d.get('verita'))
            riconosciuta |= o.id == verifica_id
            if o.stato == 'confermato' and o.id not in self.annunciati:
                self.annunciati.add(o.id)
                c, s = o.ingombro()
                self.get_logger().info(
                    f'[oggetti] confermato {o.id} {o.classe} in ({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f}), '
                    f'{s[0]:.1f} x {s[1]:.1f} x {s[2]:.1f} m, {len(o.viste)} viste')
                cambiato = True
        self.t_calcolo += time.time() - inizio
        self.verifica_foto(verifica_id, t_cam, r_cam, K, riconosciuta)
        if cambiato:
            self.pubblica(forza=True)

    def verifica_foto(self, ident, t_cam, r_cam, K, riconosciuta):
        """Una foto del giro d'ispezione: conta se l'oggetto e' inquadrato (centro dentro l'immagine, a meno di
        8 m) e se in questa foto e' stato riconosciuto; dopo 40 foto inquadrate decide."""
        if ident is None:
            return
        with self.lock:
            o = next((x for x in self.ins.oggetti if x.id == ident), None)
        if o is None or o.stato == 'falso':
            return
        c, _ = o.ingombro()
        pc = (c - t_cam) @ r_cam
        fx, fy, cx, cy, w, h = K
        if pc[0] < 0.5 or np.linalg.norm(pc) > 8.0:
            return
        u, v = cx - fx * pc[1] / pc[0], cy - fy * pc[2] / pc[0]
        if not (0.1 * w < u < 0.9 * w and 0.1 * h < v < 0.9 * h):
            return
        self.verifica['inquadrate'] += 1
        self.verifica['riconosciute'] += int(riconosciuta)
        if self.verifica['inquadrate'] < self.a.verifica_foto:
            return
        quota = self.verifica['riconosciute'] / self.verifica['inquadrate']
        self.verifica['id'] = None
        if quota < self.a.verifica_quota:
            with self.lock:
                o.stato = 'falso'
            self.get_logger().warning(f'[oggetti] oggetto {ident} ({o.classe}) FALSO: da vicino riconosciuto in '
                                      f'{100 * quota:.0f}% delle foto che lo inquadrano: giro interrotto')
            self.pubblica(forza=True)
        else:
            self.get_logger().info(f'[oggetti] oggetto {ident} ({o.classe}) verificato da vicino: riconosciuto in '
                                   f'{100 * quota:.0f}% delle foto che lo inquadrano')

    def pubblica(self, forza=False):
        with self.lock:
            righe = []
            for o in self.ins.confermati():
                c, s = o.ingombro()
                righe.append(f'{o.id} {o.classe.replace(" ", "_")} {c[0]:.3f} {c[1]:.3f} {c[2]:.3f} '
                             f'{s[0]:.3f} {s[1]:.3f} {s[2]:.3f} {len(o.viste)} {o.stato}')
        testo = '\n'.join(righe)
        if righe and (forza or testo != self.ultima_pubblicazione):
            self.pub.publish(String(data=testo))
            self.ultima_pubblicazione = testo

    def salva(self):
        if not self.a.out:
            return
        os.makedirs(self.a.out, exist_ok=True)
        with self.lock:
            dati = {'classi': sorted(self.classi), 'rilevatore': self.a.rilevatore,
                    'rilevazioni': self.rilevazioni, 'localizzate': self.localizzate,
                    'foto_elaborate': self.elaborate,
                    'secondi_di_calcolo': round(self.t_calcolo, 1),
                    'oggetti': [o.descrizione() for o in self.ins.oggetti],
                    'ispezioni': self.ispezioni}
        with open(os.path.join(self.a.out, 'oggetti.json'), 'w') as f:
            json.dump(dati, f, indent=1)
        conf = sum(1 for o in dati['oggetti'] if o['stato'] != 'visto')
        print(f'[rileva_oggetti] {len(dati["oggetti"])} oggetti ({conf} confermati), {self.elaborate} foto '
              f'elaborate, {self.rilevazioni} rilevazioni, {self.localizzate} localizzate, '
              f'{self.t_calcolo:.1f} s di calcolo -> {self.a.out}/oggetti.json', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--drone', type=int, default=1)
    ap.add_argument('--classi', required=True, help='classi della missione, es. "auto,idrante"')
    ap.add_argument('--rilevatore', choices=('verita', 'onnx', 'yolo'), default='verita',
                    help='verita (simulazione), onnx (YOLO11n con onnxruntime: il drone vero), yolo (ultralytics)')
    ap.add_argument('--mondo_sdf', default=None, help='mondo della simulazione (rilevatore di verita\')')
    ap.add_argument('--modello', default=os.path.join(os.path.dirname(os.path.dirname(QUI)), 'modelli_oggetti',
                                                      'yolo11n.onnx'),
                    help='pesi della rete (rilevatori onnx e yolo)')
    ap.add_argument('--fili', type=int, default=4, help='thread della rete sulla CPU (onnx senza GPU; 4 per 736 x 1280)')
    ap.add_argument('--soglia', type=float, default=0.35)
    ap.add_argument('--periodo', type=float, default=1.0 / 30,
                    help='s minimi fra due foto elaborate (di serie 1/30: tutti i fotogrammi della webcam '
                         'a 30 fps, se il calcolo ci sta; si salta sempre alla piu\' recente)')
    ap.add_argument('--finestra', type=float, default=1.0, help='s di nuvole lidar per localizzare')
    ap.add_argument('--voxel', type=float, default=0.03, help='diradamento delle nuvole (m)')
    ap.add_argument('--min_viste', type=int, default=5)
    ap.add_argument('--finestra_conferma', type=float, default=2.0,
                    help='s: per la conferma servono --min_fitte viste in questa finestra (0 = no)')
    ap.add_argument('--min_fitte', type=int, default=8)
    ap.add_argument('--frazione_conferma', type=float, default=0.4,
                    help='frazione minima delle foto elaborate nella finestra in cui l\'oggetto e\' riconosciuto')
    ap.add_argument('--verifica_foto', type=int, default=40,
                    help='foto inquadrate durante il giro prima di decidere se l\'oggetto e\' vero')
    ap.add_argument('--verifica_quota', type=float, default=0.3,
                    help='sotto questa frazione di foto che lo riconoscono, l\'oggetto e\' falso')
    ap.add_argument('--arretrate', type=int, default=6,
                    help='foto in attesa oltre le quali si salta alla piu\' recente')
    ap.add_argument('--min_distacco', type=float, default=1.0)
    ap.add_argument('--odom_ritardo', type=float, default=0.02)
    ap.add_argument('--camera_topic', default='')
    ap.add_argument('--compresso', action='store_true',
                    help='foto JPEG (sensor_msgs/CompressedImage, di serie /camera/image_raw/compressed): '
                         'la webcam vera in MJPEG (cattura_webcam.py)')
    ap.add_argument('--cam_pos', default=None)
    ap.add_argument('--cam_giu', type=float, default=None)
    ap.add_argument('--cam_hfov', type=float, default=None)
    ap.add_argument('--reale', action='store_true')
    ap.add_argument('--tempo_sim', action='store_true')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    if a.rilevatore == 'verita' and not a.mondo_sdf:
        sys.exit('[rileva_oggetti] il rilevatore di verita\' vuole --mondo_sdf')
    rclpy.init(args=['rileva_oggetti'])
    nodo = Riconoscitore(a)
    fine = {'v': False}

    def stop(*_):
        fine['v'] = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not fine['v'] and rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.1)
    finally:
        nodo.salva()


if __name__ == '__main__':
    main()
