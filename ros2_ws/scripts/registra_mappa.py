#!/usr/bin/env python3
"""Raccoglie durante il volo i dati per la MAPPA REALISTICA (vedi ricostruisci_mappa.py).

Due flussi, entrambi gia' allineati al mondo:
  - le nuvole lidar che cloud_transform_bridge pubblica su <ns>/map_ros/cloud_mappa3d (la stessa nuvola senza gli altri droni),
    gia' posate con la posa del loro istante (FAST-LIO senza GPS, PX4
    interpolato col GPS). Si accumulano in una griglia fine (2 cm di default)
    invece dei voxel da 10 cm della mappa di esplorazione: e' la geometria da
    cui nasce la superficie. Per ogni voxel si tiene anche la direzione da cui
    e' stato visto, che serve a orientare le normali verso lo spazio libero;
  - i fotogrammi della telecamera di bordo, salvati come fotogrammi chiave
    (ogni kf_dist metri o kf_ang gradi di movimento) insieme alla posa della
    telecamera all'istante dello scatto, per colorare la superficie.
    WEBCAM A 30 FPS (14 dicembre 2026): di ogni fotogramma chiave si guardano tutti i fotogrammi dei
    --kf_finestra s successivi e si salva il piu' nitido (varianza del laplaciano: col drone vero il
    mosso cambia da un fotogramma all'altro; in simulazione sono tutti nitidi). Durante l'ispezione di
    un oggetto (<ns>/ispezioni, "id inizio" ... "id fine") si salvano TUTTI i fotogrammi (30 al
    secondo; l'utente: "utilizzerei tutte le foto, non ne scarterei nessuna"; --kf_dist_isp e --kf_ang_isp
    per diradarli), marcati con l'oggetto in pose.json: sono le foto del suo gemello digitale
    (gemello_digitale.py, dopo l'atterraggio). La compressione JPEG la fanno tre thread a parte.

E' il ruolo che nel progetto Glob3R avrebbero le immagini; Glob3R non ha
ancora pubblicato il codice (ottobre 2026), quindi la geometria viene dal lidar
e le immagini danno il colore. La cartella prodotta resta utilizzabile da un
metodo basato su immagini quando sara' disponibile: fotogrammi + pose + intrinseci.

Si ferma con SIGINT/SIGTERM e salva tutto in --out:
  punti.npz              centri dei voxel, conteggi, direzione di osservazione
  fotogrammi/NNNNN.jpg   fotogrammi chiave (con piu' droni dN_NNNNN.jpg)
  fotogrammi/pose.json   pose delle telecamere (mondo ENU) e intrinseci

SCIAME (ottobre 2026): --drone accetta un elenco ("1,2,3") e UN SOLO registratore
accumula le nuvole e le foto di tutti i droni nella stessa griglia, cioe' produce
direttamente la mappa 3D FUSA dello sciame. Le nuvole sono gia' tutte nel mondo
condiviso (cloud_transform_bridge le posa con la posa di ogni drone piu' la sua
partenza), quindi fondere e' solo accumulare. Tre registratori separati non ci
stavano nella RAM del Jetson: uno costa ~1.8 GB a fine volo su cubicle_office, e le
zone viste da piu' droni sarebbero state tenute tre volte.

DRONE VERO (--reale, novembre 2026, run_reale_exploration.sh): niente Gazebo. Le foto arrivano
dalla webcam USB (cam2image su /camera/image_raw, QoS best effort come il publisher), marcate
con l'orologio di parete come tutto lo stack; posizione, inclinazione e campo di vista della
webcam e posizione del lidar sono le misure del drone (--cam_pos, --cam_giu, --cam_hfov,
--lidar_offset), non quelle del modello simulato. In pose.json resta anche la posa del drone
a ogni scatto: ricostruisci_mappa.py puo' ricolorare la mappa dopo il volo con misure migliori.

Uso (a simulazione avviata, con ROS caricato):
  registra_mappa.py --world office_small --drone 1 --out /tmp/c2x_mappa_realistica
  registra_mappa.py --world office_small --drone 1,2,3 --tempo_sim --out /tmp/c2x_sciame
  registra_mappa.py --reale --foto --cam_pos 0.1,0,0.05 --cam_giu 10 --cam_hfov 50 \\
                    --lidar_offset 0,0,0.1 --out /tmp/c2x_run_reale/mappa_realistica_drone1
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage, Image, PointCloud2
from std_msgs.msg import String

def montaggio_dal_modello():
    """Telecamera e lidar del modello simulato x500_mid360 (pose dei link rispetto a base_link e
    campo della telecamera), letti come fa il lancio (drone_bringup/esplorazione.launch.py): in
    simulazione il modello e' l'unica fonte. Prima erano scritti qui, e il 1 dicembre 2026, con lidar
    e webcam spostati davanti come sul drone vero, sarebbero rimasti vecchi.
    Restituisce (posizione telecamera, beccheggio verso il basso [rad], campo orizzontale [rad],
    posizione lidar)."""
    import xml.etree.ElementTree as ET
    from ament_index_python.packages import get_package_share_directory
    sdf = os.path.join(get_package_share_directory('c2x_description'), 'models', 'x500_mid360',
                       'model.sdf')
    pose, hfov = {}, None
    for link in ET.parse(sdf).getroot().iter('link'):
        posa = link.find('pose')
        if posa is not None and posa.get('relative_to', 'base_link') == 'base_link':
            v = [float(x) for x in posa.text.split()] + [0.0] * 6
            pose[link.get('name')] = v[:6]
        if link.get('name') == 'camera_link' and link.find('.//horizontal_fov') is not None:
            hfov = float(link.find('.//horizontal_fov').text)
    if 'camera_link' not in pose or 'lidar_sensor_link' not in pose or hfov is None:
        sys.exit(f'[registra_mappa] pose di camera_link/lidar_sensor_link o campo della telecamera '
                 f'non trovati in {sdf}')
    cam = pose['camera_link']
    return np.array(cam[:3]), cam[4], hfov, np.array(pose['lidar_sensor_link'][:3])


def telecamera_ir_dal_modello():
    """Telecamera a infrarossi del modello (camera_ir_link, 14 dicembre 2026): posizione, beccheggio [rad],
    campo orizzontale [rad]; None se il modello non ce l'ha."""
    import xml.etree.ElementTree as ET
    from ament_index_python.packages import get_package_share_directory
    sdf = os.path.join(get_package_share_directory('c2x_description'), 'models', 'x500_mid360', 'model.sdf')
    for link in ET.parse(sdf).getroot().iter('link'):
        if link.get('name') != 'camera_ir_link' or link.find('.//horizontal_fov') is None:
            continue
        v = [float(x) for x in link.find('pose').text.split()] + [0.0] * 6
        return np.array(v[:3]), v[4], float(link.find('.//horizontal_fov').text)
    return None


def quat_to_rot(qw, qx, qy, qz):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def posa_telecamera(p, r_corpo, cam_t, cam_pitch, lidar_off, da_fast_lio):
    """Posizione e orientamento della telecamera nel mondo, dalla posa di odom_world.

    Con la posa di PX4 p e' il punto di riferimento del drone e la telecamera sta a r_corpo @
    cam_t da li'. Con FAST-LIO, invece, odom_world e' partenza + spostamento della terna del
    LIDAR (odometry_bridge; cloud_transform_bridge mette infatti il lidar in p + lidar_off):
    la telecamera sta a cam_t - lidar_off dal lidar, nella terna del corpo. Le due formule
    differiscono di (I - R) lidar_off, zero ruotando attorno a un lidar sulla verticale del
    punto di riferimento. La seconda si usa solo col drone vero (da_fast_lio): le run simulate
    restano come prima. Stessa formula in ricostruisci_mappa.py (ricolorazione)."""
    r_cam = r_corpo @ rot_y(cam_pitch)
    if da_fast_lio:
        return p + lidar_off + r_corpo @ (cam_t - lidar_off), r_cam
    return p + r_corpo @ cam_t, r_cam


def vettore3(testo, nome):
    try:
        v = [float(x) for x in str(testo).split(',')]
    except ValueError:
        v = []
    if len(v) != 3:
        sys.exit(f'[registra_mappa] {nome}="{testo}" non e\' "x,y,z"')
    return np.array(v)


def slerp(q0, q1, s):
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)


class Flusso:
    """Stato di UN drone: storia delle pose e ultimo fotogramma chiave."""

    def __init__(self, drone):
        self.drone = drone
        self.storico = []          # (tempo nodo [s], posizione, quaternione wxyz)
        # foto in attesa della loro posa, (messaggio, ora dello scatto): a 30 fps con le pose a 10 Hz ce
        # n'e' piu' d'una alla volta (con un posto solo la precedente passava con la posa vecchia)
        self.attesa = deque()
        self.ultimo_kf = None
        self.gruppo = None         # fotogramma chiave in scelta: il piu' nitido della finestra
        self.ispezione = None      # id dell'oggetto in ispezione (foto fitte per il gemello)
        self.ir = deque(maxlen=20)  # ultimi fotogrammi a infrarossi (--ir): (marca temporale, messaggio)
        self.foto_ir = 0
        self.scansioni = 0
        self.fotogrammi = 0
        self.foto_ispezione = 0


class Registratore(Node):
    def __init__(self, a):
        # tempo_sim: il nodo legge l'orologio della simulazione, come il resto dello
        # stack lanciato con tempo_sim:=true (vedi multi_drone_exploration.launch.py).
        # L'eta' dei fotogrammi si misura allora direttamente sul proprio orologio.
        super().__init__('registra_mappa', parameter_overrides=(
            [Parameter('use_sim_time', Parameter.Type.BOOL, True)] if a.tempo_sim else []))
        self.a = a
        self.vox = a.voxel
        self.lock = threading.Lock()
        self.flussi = {d: Flusso(d) for d in a.droni}
        # Geometria di telecamera e lidar: di serie quella del modello simulato, col drone vero
        # le misure passate da run_reale_exploration.sh.
        cam_t, cam_pitch, cam_hfov, lidar_off = montaggio_dal_modello()
        self.cam_t = cam_t if a.cam_pos is None else a.cam_pos
        self.cam_pitch = cam_pitch if a.cam_giu is None else math.radians(a.cam_giu)
        self.cam_hfov = cam_hfov if a.cam_hfov is None else math.radians(a.cam_hfov)
        self.lidar_off = lidar_off if a.lidar_offset is None else a.lidar_offset
        # Telecamera a infrarossi (--ir): dal modello in simulazione, dalle misure col drone vero (di
        # serie 2.5 cm a destra della webcam a colori, stessa inclinazione, 72 gradi: da misurare)
        self.ir_montaggio = None
        if a.ir:
            dal_modello = None if a.reale else telecamera_ir_dal_modello()
            if dal_modello is None:
                dal_modello = (self.cam_t + np.array([0.0, -0.025, 0.0]), self.cam_pitch, math.radians(72.0))
            t_ir, giu_ir, hfov_ir = dal_modello
            self.ir_montaggio = (t_ir if a.cam_ir_pos is None else a.cam_ir_pos,
                                 giu_ir if a.cam_ir_giu is None else math.radians(a.cam_ir_giu),
                                 hfov_ir if a.cam_ir_hfov is None else math.radians(a.cam_ir_hfov))
        self.clock = None          # ultimo tempo simulato [s] (solo senza tempo_sim)
        self.buffer = []           # (chiavi, punti, direzioni) delle scansioni non ancora fuse
        # Voxel gia' fusi, in pezzi di dimensione crescente (vedi fondi()).
        self.pezzi = []
        self.chiavi = np.zeros(0, np.int64)
        self.fotogrammi = []
        # compressione e scrittura delle foto fuori dal filo dei messaggi (a 30 fps in ispezione ~25 ms
        # l'una a 2560x1440: da sola prenderebbe quasi tutto il processore del registratore)
        self.scrittori = ThreadPoolExecutor(max_workers=3)
        self.scritture = []
        self.scansioni = 0
        # --scansioni: ogni scansione (punti nel mondo, ridotti a --scansioni_voxel) col suo tempo e
        # la posizione del sensore, per raffina_mappa.py (correzione della deriva dopo il volo)
        self.scan_salvate = []
        os.makedirs(a.out, exist_ok=True)
        if a.foto:
            os.makedirs(os.path.join(a.out, 'fotogrammi'), exist_ok=True)

        q_aff = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                           history=HistoryPolicy.KEEP_LAST)
        for d, fl in self.flussi.items():
            ns = f'/drone_{d}'
            self.create_subscription(Odometry, f'{ns}/odom_world',
                                     lambda m, fl=fl: self.on_odom(m, fl), 50)
            self.create_subscription(PointCloud2, f'{ns}/map_ros/cloud_mappa3d',
                                     lambda m, fl=fl: self.on_cloud(m, fl), q_aff)
            # Telecamera solo con --foto: senza nessuno in ascolto Gazebo non la rende
            # nemmeno (always_on=0), e sul Jetson sono GPU e CPU risparmiate.
            if a.foto:
                self.create_subscription(String, f'{ns}/ispezioni',
                                         lambda m, fl=fl: self.on_ispezione(m, fl), 10)
                if a.compresso:
                    # webcam vera in MJPEG (cattura_webcam.py): i JPEG come arrivano, salvati senza
                    # ricomprimerli
                    q_cam = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                       history=HistoryPolicy.KEEP_LAST)
                    self.create_subscription(CompressedImage, a.camera_topic or '/camera/image_raw/compressed',
                                             lambda m, fl=fl: self.on_image(m, fl), q_cam)
                    continue
                if a.reale:
                    # Webcam del drone vero: cam2image pubblica best effort, e una
                    # sottoscrizione RELIABLE con un publisher best effort non riceve NULLA.
                    q_cam = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                       history=HistoryPolicy.KEEP_LAST)
                    topic = a.camera_topic or '/camera/image_raw'
                else:
                    q_cam, topic = q_aff, a.camera_topic or f'{ns}/camera/image'
                self.create_subscription(Image, topic, lambda m, fl=fl: self.on_image(m, fl), q_cam)
            if a.foto and a.ir:
                q_ir = (QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
                        if a.reale else q_aff)
                self.create_subscription(Image, a.ir_topic or ('/camera_ir/image_raw' if a.reale
                                                               else f'{ns}/camera_ir/image'),
                                         lambda m, fl=fl: fl.ir.append(
                                             (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m)), q_ir)
        # /clock serve solo a datare i fotogrammi (on_image) quando il nodo e' sull'orologio
        # di parete: senza --foto non ci si iscrive. Gazebo lo pubblica a ogni passo di
        # simulazione (centinaia di Hz), e ogni messaggio era una callback Python sul Jetson
        # gia' saturo. Con tempo_sim l'orologio del nodo E' gia' quello della simulazione; sul
        # drone vero non c'e' nessun orologio simulato.
        if a.foto and not a.tempo_sim and not a.reale:
            self.create_subscription(Clock, '/clock', self.on_clock,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def ora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ora_sim(self):
        """Tempo della simulazione [s], o None se non ancora noto. Sul drone vero l'orologio di
        parete del nodo, lo stesso con cui cam2image marca le foto."""
        if self.a.tempo_sim or self.a.reale:
            t = self.ora()
            return t if t > 0.0 else None
        return self.clock

    def on_clock(self, m):
        self.clock = m.clock.sec + m.clock.nanosec * 1e-9

    def on_odom(self, m, fl):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        fl.storico.append((self.ora(), np.array([p.x, p.y, p.z]),
                           np.array([q.w, q.x, q.y, q.z])))
        if len(fl.storico) > 400:
            del fl.storico[:100]
        while fl.attesa and fl.storico[-1][0] >= fl.attesa[0][1] + self.a.odom_ritardo:
            m, t_scatto = fl.attesa.popleft()
            self.fotogramma(m, fl, t_scatto)

    def on_ispezione(self, m, fl):
        """<ns>/ispezioni del pianificatore: "id inizio tempo", "id fine tempo", "id scaduta ...", ..."""
        parti = m.data.split()
        if len(parti) < 2:
            return
        try:
            ident = int(parti[0])
        except ValueError:
            return
        if parti[1] == 'inizio':
            fl.ispezione = ident
            print(f'[registra_mappa] drone {fl.drone}: ispezione dell\'oggetto {ident}, foto fitte', flush=True)
        elif fl.ispezione == ident:
            fl.ispezione = None
            print(f'[registra_mappa] drone {fl.drone}: ispezione dell\'oggetto {ident} finita ({parti[1]}), '
                  f'{fl.foto_ispezione} foto d\'ispezione finora', flush=True)

    @staticmethod
    def posa(st, t):
        """Posa del corpo all'istante t (orologio del nodo), interpolata sulla storia st."""
        if not st:
            return None
        if t >= st[-1][0]:
            return st[-1][1], st[-1][2]
        if t <= st[0][0]:
            return st[0][1], st[0][2]
        for i in range(len(st) - 1, 0, -1):
            a, b = st[i - 1], st[i]
            if a[0] <= t <= b[0]:
                s = (t - a[0]) / max(1e-6, b[0] - a[0])
                return a[1] + s * (b[1] - a[1]), slerp(a[2], b[2], s)
        return st[-1][1], st[-1][2]

    def on_cloud(self, m, fl):
        if not fl.storico:
            return
        campi = {f.name: f.offset for f in m.fields}
        n = m.width * m.height
        if n == 0 or not all(k in campi for k in 'xyz'):
            return
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        pts = np.stack([raw[:, campi[k]:campi[k] + 4].copy().view(np.float32).ravel()
                        for k in 'xyz'], axis=1).astype(np.float64)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if self.a.ritaglio is not None:
            # All'aperto il lidar vede fino a 40 m: fuori dalla zona della missione solo celle
            # (e RAM) in piu' per una mappa che li' resta comunque rada.
            x0, y0, x1, y1 = self.a.ritaglio
            pts = pts[(pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)]
        if len(pts) == 0:
            return
        # Origine del sensore: la nuvola arriva gia' posata, quindi basta la
        # posa piu' recente per sapere da che parte e' stata vista ogni cella.
        pos, q = fl.storico[-1][1], fl.storico[-1][2]
        # Drone vero (FAST-LIO): il lidar sta in pos + offset (vedi posa_telecamera).
        sensore = pos + (self.lidar_off if self.a.reale else quat_to_rot(*q) @ self.lidar_off)
        direz = sensore - pts
        direz /= np.maximum(np.linalg.norm(direz, axis=1, keepdims=True), 1e-6)
        k = np.floor(pts / self.vox).astype(np.int64) + (1 << 20)
        chiavi = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
        if self.a.scansioni:
            if self.a.scansioni_voxel > 0:
                ks = np.floor(pts / self.a.scansioni_voxel).astype(np.int64) + (1 << 20)
                _, primi = np.unique((ks[:, 0] << 42) | (ks[:, 1] << 21) | ks[:, 2], return_index=True)
            else:            # --scansioni_voxel 0 (15 dicembre 2026): tutti i punti della scansione, nessuno scartato
                primi = np.arange(len(pts))
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            ora_sim = self.ora_sim() if hasattr(self, 'ora_sim') else None
            eta = min(max(ora_sim - stamp, 0.0), 2.0) if ora_sim is not None else 0.0
            with self.lock:
                self.scan_salvate.append((self.ora() - eta, sensore.astype(np.float32),
                                          pts[primi].astype(np.float32)))
        with self.lock:
            self.buffer.append((chiavi, pts, direz))
            self.scansioni += 1
            fl.scansioni += 1
            if len(self.buffer) >= 20:
                self.fondi()

    @staticmethod
    def riduci(ch, sm, dr, ct):
        # Accumulatori in PRECISIONE SINGOLA (sciame, ottobre 2026): con tre droni su
        # cubicle_office i voxel da 2 cm sono decine di milioni, e in doppia precisione (64 byte
        # a voxel, piu' i temporanei della fusione) il registratore arrivava a 3.4 GB e salvava in
        # swap con la RAM esaurita. In singola sono 36 byte: le somme delle coordinate restano
        # esatte al decimo di millimetro (al piu' qualche migliaio di colpi a ~15 m).
        uniche, inv = np.unique(ch, return_inverse=True)
        n = len(uniche)
        somme = np.column_stack([np.bincount(inv, weights=sm[:, k], minlength=n)
                                 for k in range(3)]).astype(np.float32)
        direz = np.column_stack([np.bincount(inv, weights=dr[:, k], minlength=n)
                                 for k in range(3)]).astype(np.float32)
        cont = np.bincount(inv, weights=ct, minlength=n).astype(np.int32)
        return uniche, somme, direz, cont

    def fondi(self, tutto=False):
        """Fonde le scansioni in attesa. Prima ogni 20 scansioni si rifondeva TUTTO
        l'accumulato (17 milioni di voxel a fine volo su cubicle_office): il costo
        cresceva col volo e sul Jetson prendeva quasi un core intero. Ora i voxel
        stanno in pezzi di dimensione crescente e si fondono due pezzi solo quando
        l'ultimo e' grande almeno meta' del precedente (come un contatore binario):
        stesso risultato, costo totale ~N log N invece di ~N^2/lotto."""
        if self.buffer:
            self.pezzi.append(self.riduci(
                np.concatenate([b[0] for b in self.buffer]),
                np.concatenate([b[1] for b in self.buffer]),
                np.concatenate([b[2] for b in self.buffer]),
                np.ones(sum(len(b[0]) for b in self.buffer))))
            self.buffer = []
        while len(self.pezzi) >= 2 and (tutto or 2 * len(self.pezzi[-1][0]) >= len(self.pezzi[-2][0])):
            b, a = self.pezzi.pop(), self.pezzi.pop()
            self.pezzi.append(self.riduci(*(np.concatenate([x, y]) for x, y in zip(a, b))))
        if tutto and self.pezzi:
            self.chiavi, self.somme, self.direzioni, self.conteggi = self.pezzi[0]

    def on_image(self, m, fl):
        ora_sim = self.ora_sim()
        if ora_sim is None or not fl.storico:
            return
        # Eta' del fotogramma sull'orologio della simulazione, riportata
        # sull'orologio del nodo (stessa logica di cloud_transform_bridge).
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        # Tetto 2 s (era 0.5): il registratore gira a priorita' bassa (nice 10) su una
        # CPU satura, e un fotogramma elaborato con piu' di 0.5 s di ritardo prendeva
        # la posa di 0.5 s prima, cioe' quella sbagliata. La storia delle pose
        # (storico, 300-400 campioni) copre ben piu' di 2 s.
        # cam_ritardo: lo scatto avviene prima della marca (esposizione e lettura del
        # fotogramma prima che cam2image metta l'ora); in simulazione 0.
        eta = min(max(ora_sim - stamp + self.a.cam_ritardo, 0.0), 2.0)
        t_scatto = self.ora() - eta
        # POSA ALLO SCATTO (11 dicembre 2026): la storia e' datata con l'ora d'ARRIVO di odom_world
        # (il ponte dell'odometria rimarca le pose di FAST-LIO con this->now()); una posa arriva
        # odom_ritardo dopo l'istante che descrive, e arriva a 10 Hz. Prima qui si prendeva la posa
        # arrivata allo scatto, cioe' l'ULTIMA arrivata: in simulazione webcam e lidar scattano
        # sulla stessa griglia di 0.1 s, e quella era la posa della scansione precedente, 100 ms
        # prima della foto (verita' di Gazebo, run 1823, 1904, 2006 del 10 dic: imbardata sbagliata di
        # 4-5 gradi in media, ~9 a piu' di 60 gradi/s; colori sbavati nella mappa). Ora la foto
        # aspetta (al piu' una per drone) la posa arrivata a scatto + odom_ritardo, e la interpola.
        # PROVATO con odom_ritardo 0.1 (run 2026-12-11_0958): posa 81 ms DOPO lo scatto, quindi
        # il ritardo vero e' ~20 ms (100 - 81).
        if fl.storico[-1][0] < t_scatto + self.a.odom_ritardo:
            if len(fl.attesa) >= 12:         # pose ferme da 0.4 s: la piu' vecchia con la migliore che c'e'
                m0, t0 = fl.attesa.popleft()
                self.fotogramma(m0, fl, t0)
            fl.attesa.append((m, t_scatto))
            return
        self.fotogramma(m, fl, t_scatto)

    def immagine(self, m, ridotta=1):
        """Foto RGB (h, w, 3) del messaggio, raddrizzata con --ruota; None se il formato non e' gestito.
        ridotta=4: un quarto per lato (nitidezza); i JPEG si decodificano gia' ridotti."""
        if self.a.compresso:
            import io
            from PIL import Image as PILImage
            im = PILImage.open(io.BytesIO(bytes(m.data)))
            if ridotta > 1:
                im.draft('RGB', (im.size[0] // ridotta, im.size[1] // ridotta))
            img = np.asarray(im.convert('RGB'))
        else:
            if m.encoding not in ('rgb8', 'bgr8') or m.width == 0:
                return None
            img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
            img = img.reshape(m.height, m.width, 3)
            if ridotta > 1:
                img = img[::ridotta, ::ridotta]
            if m.encoding == 'bgr8':
                img = img[:, :, ::-1]
        # --ruota (10 dicembre 2026): la webcam vera montata in verticale manda l'immagine coricata;
        # raddrizzata qui, il resto (pose, intrinseci, ricostruzione) e' come per una webcam dritta.
        if self.a.ruota:
            img = np.ascontiguousarray(np.rot90(img, k=1 if self.a.ruota > 0 else -1))
        return img

    def nitidezza(self, m):
        """Varianza del laplaciano della luminanza a un quarto di risoluzione (pochi ms a 2560x1440):
        col mosso cala di molto."""
        img = self.immagine(m, ridotta=4)
        if img is None:
            return -1.0
        g = img.astype(np.float32).mean(2)
        lap = 4.0 * g[1:-1, 1:-1] - g[:-2, 1:-1] - g[2:, 1:-1] - g[1:-1, :-2] - g[1:-1, 2:]
        return float(lap.var())

    def fotogramma(self, m, fl, t_scatto):
        """Foto con la sua posa allo scatto: apre un fotogramma chiave (mosso abbastanza dal precedente)
        o concorre per quello aperto (vince il piu' nitido della finestra)."""
        pc = self.posa(fl.storico, t_scatto + self.a.odom_ritardo)
        if pc is None:
            return
        p, q = pc
        r_corpo = quat_to_rot(*q)
        t_cam, r_cam = posa_telecamera(p, r_corpo, self.cam_t, self.cam_pitch, self.lidar_off,
                                       self.a.reale)
        isp = fl.ispezione is not None
        finestra = self.a.kf_finestra_isp if isp else self.a.kf_finestra
        g = fl.gruppo
        if g is not None:
            if t_scatto - g['t0'] <= finestra:
                n = self.nitidezza(m)
                if n > g['nitidezza']:
                    g.update(m=m, t_scatto=t_scatto, p=p, q=q, t_cam=t_cam, r_cam=r_cam, nitidezza=n)
                return
            self.salva_gruppo(fl)
        if fl.ultimo_kf is not None:
            t0, r0 = fl.ultimo_kf
            ang = math.degrees(math.acos(min(1.0, max(-1.0, (np.trace(r0.T @ r_cam) - 1) / 2))))
            dmin, amin = (self.a.kf_dist_isp, self.a.kf_ang_isp) if isp else (self.a.kf_dist, self.a.kf_ang)
            if np.linalg.norm(t_cam - t0) < dmin and ang < amin:
                return
        fl.gruppo = dict(m=m, t0=t_scatto, t_scatto=t_scatto, p=p, q=q, t_cam=t_cam, r_cam=r_cam,
                         nitidezza=self.nitidezza(m), ispezione=fl.ispezione)
        if finestra <= 0:
            self.salva_gruppo(fl)

    def salva_gruppo(self, fl):
        """Salva il fotogramma scelto del gruppo aperto (il piu' nitido) con la sua posa."""
        g, fl.gruppo = fl.gruppo, None
        if g is None:
            return
        m = g['m']
        # Un drone solo: nomi di prima (00012.jpg). Sciame: prefisso del drone.
        nome = (f'{fl.fotogrammi:05d}.jpg' if len(self.flussi) == 1
                else f'd{fl.drone}_{fl.fotogrammi:05d}.jpg')
        percorso = os.path.join(self.a.out, 'fotogrammi', nome)
        from PIL import Image as PILImage
        if self.a.compresso and not self.a.ruota:
            import io
            dati = bytes(m.data)                 # il JPEG della webcam com'e': niente ricompressione
            larg_img, alt_img = PILImage.open(io.BytesIO(dati)).size
            with open(percorso, 'wb') as f:
                f.write(dati)
        else:
            img = self.immagine(m)
            if img is None:
                return
            alt_img, larg_img = img.shape[:2]
            self.scritture.append(self.scrittori.submit(
                lambda img=np.ascontiguousarray(img), percorso=percorso:
                PILImage.fromarray(img).save(percorso, quality=92)))
            if len(self.scritture) > 200:
                self.scritture = [f for f in self.scritture if not f.done()]
        fx = (larg_img / 2.0) / math.tan(self.cam_hfov / 2.0)
        voce = {'file': nome, 'drone': fl.drone, 't': g['t_cam'].tolist(),
                'R': g['r_cam'].tolist(), 'w': larg_img, 'h': alt_img,
                'fx': fx, 'fy': fx, 'cx': larg_img / 2.0, 'cy': alt_img / 2.0,
                # posa del drone allo scatto (odom_world, quaternione wxyz):
                # con questa ricostruisci_mappa.py ricalcola la posa della
                # telecamera se le misure si correggono dopo il volo
                'p_corpo': g['p'].tolist(), 'q_corpo': g['q'].tolist(),
                # stesso orologio delle scansioni (raffina_mappa.py)
                'tempo': g['t_scatto'], 'nitidezza': round(g['nitidezza'], 1)}
        if g['ispezione'] is not None:
            voce['ispezione'] = g['ispezione']
            fl.foto_ispezione += 1
        if self.ir_montaggio is not None and fl.ir:
            ir = self.salva_ir(fl, m, g, nome)
            if ir is not None:
                voce['ir'] = ir
        with self.lock:
            self.fotogrammi.append(voce)
        fl.fotogrammi += 1
        fl.ultimo_kf = (g['t_cam'], g['r_cam'])

    def salva_ir(self, fl, m, g, nome):
        """Il fotogramma a infrarossi piu' vicino nel tempo a quello a colori (entro 40 ms), salvato in PNG
        accanto a lui con la posa della telecamera a infrarossi al suo scatto."""
        t_rgb = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        t_ir, mi = min(fl.ir, key=lambda x: abs(x[0] - t_rgb))
        if abs(t_ir - t_rgb) > 0.04 or mi.encoding not in ('mono8', '8UC1') or mi.width == 0:
            return None
        pc = self.posa(fl.storico, g['t_scatto'] + (t_ir - t_rgb) + self.a.odom_ritardo)
        if pc is None:
            return None
        p, q = pc
        cam_t, cam_pitch, hfov = self.ir_montaggio
        t_cam, r_cam = posa_telecamera(p, quat_to_rot(*q), cam_t, cam_pitch, self.lidar_off, self.a.reale)
        img = np.frombuffer(mi.data, dtype=np.uint8).reshape(mi.height, mi.step)[:, :mi.width]
        from PIL import Image as PILImage
        file_ir = 'ir_' + os.path.splitext(nome)[0] + '.png'
        PILImage.fromarray(np.ascontiguousarray(img)).save(os.path.join(self.a.out, 'fotogrammi', file_ir))
        fx = (mi.width / 2.0) / math.tan(hfov / 2.0)
        fl.foto_ir += 1
        return {'file': file_ir, 't': t_cam.tolist(), 'R': r_cam.tolist(), 'w': mi.width, 'h': mi.height,
                'fx': fx, 'fy': fx, 'cx': mi.width / 2.0, 'cy': mi.height / 2.0,
                'tempo': g['t_scatto'] + (t_ir - t_rgb)}

    def salva(self):
        for fl in self.flussi.values():          # fotogramma chiave ancora in scelta
            self.salva_gruppo(fl)
        self.scrittori.shutdown(wait=True)       # foto ancora da scrivere
        with self.lock:
            self.fondi(tutto=True)
            if not self.pezzi:
                print('[registra_mappa] nessuna scansione registrata', flush=True)
                return
            centri = self.somme / np.maximum(self.conteggi, 1).astype(np.float32)[:, None]
            dirs = self.direzioni / np.maximum(np.linalg.norm(self.direzioni, axis=1,
                                                              keepdims=True), 1e-6)
            # Scrittura su un file temporaneo e poi rinomina (ottobre 2026): run_multi_exploration.sh
            # ricostruisce la mappa appena questo processo esce o dopo un'attesa massima, e con
            # 16 milioni di voxel savez_compressed sul Jetson superava l'attesa: la ricostruzione
            # leggeva un file a meta' e falliva in silenzio. Senza compressione e' molto piu'
            # veloce (il file resta in /tmp, non va nell'archivio della run).
            finale = os.path.join(self.a.out, 'punti.npz')
            parziale = finale + '.parziale.npz'
            np.savez(parziale, centri=centri.astype(np.float32), conteggi=self.conteggi,
                     direzioni=dirs.astype(np.float32), voxel=self.vox)
            os.replace(parziale, finale)
            if self.scan_salvate:
                quanti = np.array([len(x[2]) for x in self.scan_salvate])
                np.savez(os.path.join(self.a.out, 'scansioni.npz'),
                         tempi=np.array([x[0] for x in self.scan_salvate]),
                         sensori=np.stack([x[1] for x in self.scan_salvate]),
                         punti=np.concatenate([x[2] for x in self.scan_salvate]),
                         inizi=np.concatenate([[0], np.cumsum(quanti)[:-1]]), voxel=self.a.scansioni_voxel)
                print(f'[registra_mappa] {len(quanti)} scansioni salvate per raffina_mappa.py '
                      f'({quanti.sum()} punti)', flush=True)
        per_drone = ', '.join(f'drone {d}: {fl.scansioni} scansioni, {fl.fotogrammi} foto'
                              + (f' ({fl.foto_ispezione} d\'ispezione)' if fl.foto_ispezione else '')
                              + (f', {fl.foto_ir} a infrarossi' if fl.foto_ir else '')
                              for d, fl in self.flussi.items())
        if not self.a.foto:
            print(f'[registra_mappa] salvati {len(self.chiavi)} voxel da {self.scansioni} scansioni '
                  f'(telecamera spenta) in {self.a.out} ({per_drone})', flush=True)
            return
        with open(os.path.join(self.a.out, 'fotogrammi', 'pose.json'), 'w') as f:
            json.dump({'convenzione': 'mondo ENU; telecamera con asse x in avanti, y a '
                                      'sinistra, z in alto (convenzione Gazebo)',
                       # misure con cui sono state calcolate t, R e fx (reale: drone vero, le
                       # eliche del modello simulato non c'entrano: niente maschera in
                       # ricostruisci_mappa.py)
                       'telecamera': {'reale': bool(self.a.reale),
                                      'cam_pos': [float(v) for v in self.cam_t],
                                      'cam_giu_gradi': math.degrees(self.cam_pitch),
                                      'cam_hfov_gradi': math.degrees(self.cam_hfov),
                                      'cam_ritardo': self.a.cam_ritardo,
                                      # presente = pose gia' allo scatto (ricostruisci_mappa.py
                                      # corregge solo le run di prima, senza questo campo)
                                      'odom_ritardo': self.a.odom_ritardo,
                                      **({'infrarossi': {'cam_pos': [float(v) for v in self.ir_montaggio[0]],
                                                         'cam_giu_gradi': math.degrees(self.ir_montaggio[1]),
                                                         'cam_hfov_gradi': math.degrees(self.ir_montaggio[2])}}
                                         if self.ir_montaggio is not None else {}),
                                      'lidar_offset': [float(v) for v in self.lidar_off]},
                       'fotogrammi': self.fotogrammi}, f)
        print(f'[registra_mappa] salvati {len(self.chiavi)} voxel da {self.scansioni} scansioni '
              f'e {len(self.fotogrammi)} fotogrammi chiave in {self.a.out} ({per_drone})', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='office_small')
    # Uno o piu' droni ("1" oppure "1,2,3"): con piu' droni una sola mappa fusa.
    ap.add_argument('--drone', default='1')
    ap.add_argument('--out', default='/tmp/c2x_mappa_realistica')
    ap.add_argument('--voxel', type=float, default=0.02)
    ap.add_argument('--scansioni', action='store_true',
                    help='salva anche ogni scansione (scansioni.npz) per raffina_mappa.py')
    ap.add_argument('--scansioni_voxel', type=float, default=0.04,
                    help='voxel di ogni scansione salvata (m); 0 = tutti i punti grezzi')
    ap.add_argument('--kf_dist', type=float, default=0.3)
    ap.add_argument('--kf_ang', type=float, default=10.0)
    ap.add_argument('--kf_finestra', type=float, default=0.12,
                    help='s dopo un fotogramma chiave in cui si cerca il piu\' nitido (0 = il primo)')
    ap.add_argument('--kf_dist_isp', type=float, default=0.0,
                    help='durante l\'ispezione di un oggetto: fotogramma chiave ogni ... m (0 = tutti i '
                         'fotogrammi, di serie dal 14 dicembre 2026 sera; prima 0.08)')
    ap.add_argument('--kf_ang_isp', type=float, default=0.0, help='... o gradi (prima 2.5)')
    ap.add_argument('--kf_finestra_isp', type=float, default=0.0)
    ap.add_argument('--ir', action='store_true',
                    help='registra anche la telecamera a infrarossi (14 dicembre 2026): a ogni fotogramma chiave '
                         'il fotogramma a infrarossi piu\' vicino (ir_NNNNN.png, posa in pose.json)')
    ap.add_argument('--ir_topic', default='',
                    help='di serie /drone_N/camera_ir/image (simulazione) o /camera_ir/image_raw (--reale)')
    ap.add_argument('--cam_ir_pos', default=None, help='x,y,z della telecamera a infrarossi [m]')
    ap.add_argument('--cam_ir_giu', type=float, default=None, help='sua inclinazione verso il basso [gradi]')
    ap.add_argument('--cam_ir_hfov', type=float, default=None, help='suo campo orizzontale [gradi]')
    ap.add_argument('--compresso', action='store_true',
                    help='foto JPEG (sensor_msgs/CompressedImage, di serie /camera/image_raw/compressed): '
                         'la webcam vera in MJPEG (cattura_webcam.py), salvate senza ricomprimerle')
    ap.add_argument('--senza_ponte', action='store_true',
                    help='simulazione rigiocata dalla registrazione del volo (dal_volo.sh): telecamere e nuvole '
                         'arrivano da ros2 bag play, nessun ponte verso Gazebo')
    # --foto: fotogrammi chiave della telecamera per colorare la mappa 3D (lo passa
    # run_multi_exploration.sh con FOTO=1, di serie dal 17 ottobre 2026). Senza, mappa
    # 3D grigia dalla sola geometria del lidar.
    ap.add_argument('--foto', action='store_true')
    # --tempo_sim: orologio della simulazione (lo stack gira con tempo_sim:=true).
    ap.add_argument('--tempo_sim', action='store_true')
    # Drone vero (run_reale_exploration.sh): webcam USB, orologio di parete, misure del drone.
    ap.add_argument('--reale', action='store_true',
                    help='drone vero: niente Gazebo, foto da --camera_topic (best effort), '
                         'orologio di parete')
    ap.add_argument('--camera_topic', default='',
                    help='di serie /drone_N/camera/image (simulazione) o /camera/image_raw (--reale)')
    ap.add_argument('--cam_pos', default=None,
                    help='x,y,z della telecamera dal punto di riferimento del drone, x avanti, '
                         'y sinistra, z su [m] (di serie il modello simulato)')
    ap.add_argument('--cam_giu', type=float, default=None,
                    help='inclinazione della telecamera verso il basso [gradi]')
    ap.add_argument('--cam_hfov', type=float, default=None,
                    help='campo di vista orizzontale della telecamera [gradi]')
    ap.add_argument('--cam_ritardo', type=float, default=0.0,
                    help='ritardo fra scatto e marca temporale del fotogramma [s]')
    ap.add_argument('--odom_ritardo', type=float, default=0.02,
                    help='ritardo con cui arrivano le pose di odom_world rispetto all\'istante che '
                         'descrivono [s]: ~0.02 misurato in simulazione l\'11 dicembre 2026 (pose delle '
                         'foto contro la verita\' di Gazebo); sul drone vero da rimisurare')
    ap.add_argument('--ruota', type=int, default=0, choices=(0, 90, -90),
                    help='webcam montata girata (in verticale): fotogrammi ruotati di 90 gradi '
                         '(antiorario) o -90 (orario) prima di usarli; --cam_hfov e\' allora il campo '
                         'orizzontale DOPO la rotazione (TOALLIN 2K in verticale: 53.8)')
    ap.add_argument('--lidar_offset', default=None,
                    help='x,y,z del lidar dal punto di riferimento [m] (di serie 0,0,0.25 del modello)')
    ap.add_argument('--ritaglio', default=None,
                    help='xmin,ymin,xmax,ymax in coordinate mondo: si tengono solo i punti dentro')
    a = ap.parse_args()
    if a.ritaglio is not None:
        try:
            a.ritaglio = [float(v) for v in a.ritaglio.split(',')]
            assert len(a.ritaglio) == 4 and a.ritaglio[0] < a.ritaglio[2] and a.ritaglio[1] < a.ritaglio[3]
        except (ValueError, AssertionError):
            sys.exit(f'[registra_mappa] --ritaglio "{a.ritaglio}" non e\' "xmin,ymin,xmax,ymax"')
    a.droni = [int(v) for v in str(a.drone).split(',') if v.strip()]
    if a.cam_pos is not None:
        a.cam_pos = vettore3(a.cam_pos, '--cam_pos')
    if a.cam_ir_pos is not None:
        a.cam_ir_pos = vettore3(a.cam_ir_pos, '--cam_ir_pos')
    if a.lidar_offset is not None:
        a.lidar_offset = vettore3(a.lidar_offset, '--lidar_offset')
    if a.reale and len(a.droni) != 1:
        sys.exit('[registra_mappa] --reale vuole un drone solo (una webcam sola)')

    # Ponte Gazebo -> ROS delle sole telecamere (uno per tutti i droni): il sensore ha
    # always_on=0, quindi Gazebo la rende solo finche' qualcuno e' in ascolto, cioe'
    # finche' gira questo registratore con --foto. Sul drone vero nessun Gazebo.
    ponte = None
    if a.foto and not a.reale and not a.senza_ponte:
        argomenti, rinomine = [], []
        for d in a.droni:
            gz_topic = (f'/world/{a.world}/model/x500_mid360_{d - 1}'
                        f'/link/camera_link/sensor/front_camera/image')
            argomenti.append(f'{gz_topic}@sensor_msgs/msg/Image[gz.msgs.Image')
            rinomine += ['-r', f'{gz_topic}:=/drone_{d}/camera/image']
            if a.ir:     # telecamera a infrarossi del modello: Gazebo la disegna solo se qualcuno ascolta
                gz_ir = (f'/world/{a.world}/model/x500_mid360_{d - 1}'
                         f'/link/camera_ir_link/sensor/ir_camera/image')
                argomenti.append(f'{gz_ir}@sensor_msgs/msg/Image[gz.msgs.Image')
                rinomine += ['-r', f'{gz_ir}:=/drone_{d}/camera_ir/image']
        ponte = subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *argomenti,
             '--ros-args', *rinomine],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    rclpy.init(args=['registra_mappa'])
    nodo = Registratore(a)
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
        if ponte is not None:
            ponte.terminate()
            try:
                ponte.wait(timeout=5)
            except subprocess.TimeoutExpired:
                ponte.kill()
        nodo.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
