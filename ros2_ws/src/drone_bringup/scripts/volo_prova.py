#!/usr/bin/env python3
"""VOLO DI PROVA: un "pianificatore" finto con un percorso fisso (30 novembre 2026).

Serve finche' il pianificatore vero (PIANO_EPIC_RL.md) non c'e': fa volare il drone dentro lo
stack di sempre (ponti, FAST-LIO, PX4, mappa 3D) per provare stima e mappa, per esempio col
lidar inclinato di 45 gradi (fase 1). Rispetta lo stesso contratto del pianificatore, scritto
nel punto PIANIFICATORE di esplorazione.launch.py, quindi run_multi_exploration.sh lo tratta
come una missione qualsiasi:

  - pubblica exploration_ready (pronto) dopo il decollo e il giro iniziale (volo_pronto);
  - al via (/move_base_simple/goal) scrive "WAIT_TRIGGER to PLAN_TRAJ" e parte;
  - manda position_cmd a 50 Hz: posizione, velocita', accelerazione, imbardata;
  - a percorso finito scrive "has finished exploration", poi "[Rientro] Drone N arrivato" e
    chiede l'atterraggio (land_request);
  - accumula la nuvola in terna mondo (map_ros/cloud_mappa3d) in voxel e la salva come
    /tmp/c2x_explored_map_drone<N>.pcd quando lo script chiama sdf_map/save_map: la mappa che
    le analisi (analisi_campagna.py) confrontano col mondo vero.

PERCORSO (relativo alla posa al via, nella direzione della prua): due quadrati di lato `lato`
a quota `quota_bassa` e `quota_alta` (il secondo nel verso opposto), con un giro completo su se
stessi a meta' e il ritorno alla partenza. Ogni tratto e' una curva a jerk minimo da fermo a
fermo; agli angoli il drone si ferma e ruota verso il tratto successivo. Muove tutto quello che
conta per una stima lidar-inerziale: traslazioni lungo i tre assi, rotazioni d'imbardata,
accelerazioni e frenate. `verso` = +1 quadrato a sinistra della prua, -1 a destra.

Nessun controllo degli ostacoli: il percorso deve stare nello spazio libero del mondo (resta il
filtro di sicurezza del ponte dei comandi). In empty_room dalla partenza tarata c'e' spazio.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Trigger

from c2x_msgs.msg import ExplorationReady, PositionCommand


def gradino_jerk_minimo(tau):
    """Profilo 0 -> 1 a jerk minimo e le sue derivate rispetto a tau, con tau in [0, 1]."""
    tau = min(max(tau, 0.0), 1.0)
    s = tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2)
    ds = 30.0 * tau ** 2 * (1.0 - tau) ** 2
    dds = 60.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau)
    return s, ds, dds


class Tratto:
    """Da (p0, yaw0) a (p1, yaw1), da fermo a fermo, a jerk minimo."""

    def __init__(self, p0, p1, yaw0, yaw1, v_max, a_max, w_max):
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        self.yaw0, self.yaw1 = yaw0, yaw1
        lung = float(np.linalg.norm(self.p1 - self.p0))
        rot = abs(yaw1 - yaw0)
        # Picchi del profilo a jerk minimo: velocita' 1.875 L/T, accelerazione 5.77 L/T^2.
        self.durata = max(0.5, 1.875 * lung / v_max, math.sqrt(5.774 * lung / a_max),
                          1.875 * rot / w_max)

    def valuta(self, t):
        s, ds, dds = gradino_jerk_minimo(t / self.durata)
        d = self.p1 - self.p0
        p = self.p0 + s * d
        v = ds / self.durata * d
        a = dds / self.durata ** 2 * d
        yaw = self.yaw0 + s * (self.yaw1 - self.yaw0)
        yaw_dot = ds / self.durata * (self.yaw1 - self.yaw0)
        return p, v, a, yaw, yaw_dot


def angolo_vicino(a, rif):
    """a riportato nell'intervallo di 2 pi greco centrato su rif (rotazione piu' corta)."""
    return rif + math.remainder(a - rif, 2.0 * math.pi)


class VoloProva(Node):
    def __init__(self):
        super().__init__('volo_prova')
        self.drone_id = self.declare_parameter('drone_id', 1).value
        self.v_max = float(self.declare_parameter('max_vel', 1.0).value)
        self.a_max = float(self.declare_parameter('max_acc', 1.5).value)
        self.w_max = float(self.declare_parameter('max_yaw_rate', 0.6).value)
        self.lato = float(self.declare_parameter('lato', 3.0).value)
        self.verso = 1.0 if float(self.declare_parameter('verso', 1.0).value) >= 0 else -1.0
        self.quota_bassa = float(self.declare_parameter('quota_bassa', 1.2).value)
        self.quota_alta = float(self.declare_parameter('quota_alta', 1.8).value)
        self.voxel = float(self.declare_parameter('voxel_mappa', 0.1).value)
        self.pcd = self.declare_parameter(
            'percorso_mappa', f'/tmp/c2x_explored_map_drone{self.drone_id}.pcd').value

        self.odom = None
        self.volo_pronto = False
        self.terminato = False
        self.stato = 'ATTESA'
        self.tratti, self.indice, self.t_inizio = [], 0, None
        self.chiavi, self.chiavi_nuove, self.nuvole = None, [], 0

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(PositionCommand, 'position_cmd', 50)
        self.pub_pronto = self.create_publisher(ExplorationReady, 'exploration_ready', latched)
        self.pub_atterra = self.create_publisher(Empty, 'land_request', 1)
        self.create_subscription(Odometry, 'odom_world', self.su_odom, 25)
        self.create_subscription(Bool, 'volo_pronto', self.su_volo_pronto, latched)
        self.create_subscription(Empty, 'flight_terminated', self.su_terminato, latched)
        # Il via: lo stesso topic assoluto e la stessa QoS del pubblicatore dello script.
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self.su_via, latched)
        self.create_subscription(PointCloud2, 'map_ros/cloud_mappa3d', self.su_nuvola,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(Trigger, 'sdf_map/save_map', self.salva_mappa)
        self.create_timer(0.02, self.ciclo)
        self.create_timer(1.0, self.annuncia)
        self.get_logger().info(
            f'[volo_prova] Drone {self.drone_id}: INIT to WAIT_TRIGGER (quadrati di {self.lato} m a '
            f'{self.quota_bassa}/{self.quota_alta} m, {self.v_max} m/s)')

    # ------------------------------------------------------------------ ingressi
    def su_odom(self, m):
        self.odom = m

    def su_volo_pronto(self, m):
        self.volo_pronto = self.volo_pronto or m.data

    def su_terminato(self, _):
        if not self.terminato:
            self.terminato = True
            self.get_logger().error(f'[volo_prova] Drone {self.drone_id}: volo terminato dal ponte, '
                                    'smetto di mandare riferimenti')

    def su_via(self, _):
        if self.stato != 'ATTESA' or self.odom is None or not self.volo_pronto:
            return
        self.tratti = self.percorso()
        self.indice, self.t_inizio = 0, self.adesso()
        self.stato = 'VOLO'
        durata = sum(tr.durata for tr in self.tratti)
        self.get_logger().info(f'[volo_prova] Drone {self.drone_id}: from WAIT_TRIGGER to PLAN_TRAJ '
                               f'({len(self.tratti)} tratti, {durata:.0f} s)')

    def su_nuvola(self, m):
        campi = {f.name: f.offset for f in m.fields}
        if not all(k in campi for k in 'xyz') or m.width * m.height == 0:
            return
        n = m.width * m.height
        dati = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.stack([dati[:, campi[k]:campi[k] + 4].copy().view(np.float32).ravel()
                        for k in 'xyz'], axis=1)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        k = np.floor(xyz / self.voxel).astype(np.int64) + 2 ** 20
        self.chiavi_nuove.append(np.unique((k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]))
        self.nuvole += 1
        if len(self.chiavi_nuove) >= 20:
            self.compatta()

    def compatta(self):
        parti = self.chiavi_nuove + ([self.chiavi] if self.chiavi is not None else [])
        self.chiavi = np.unique(np.concatenate(parti)) if parti else None
        self.chiavi_nuove = []

    def salva_mappa(self, _richiesta, risposta):
        self.compatta()
        if self.chiavi is None or len(self.chiavi) == 0:
            risposta.success, risposta.message = False, 'nessuna nuvola ricevuta'
            return risposta
        m = (1 << 21) - 1
        k = np.stack([(self.chiavi >> 42) & m, (self.chiavi >> 21) & m, self.chiavi & m], axis=1)
        punti = ((k - 2 ** 20).astype(np.float64) + 0.5) * self.voxel
        with open(self.pcd, 'wb') as f:
            f.write(('# .PCD v0.7 - mappa del volo di prova (voxel %.2f m)\nVERSION 0.7\n'
                     'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\n'
                     'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'
                     % (self.voxel, len(punti), len(punti))).encode())
            f.write(punti.astype(np.float32).tobytes())
        risposta.success = True
        risposta.message = f'{len(punti)} voxel da {self.nuvole} nuvole in {self.pcd}'
        self.get_logger().info(f'[volo_prova] mappa salvata: {risposta.message}')
        return risposta

    # ------------------------------------------------------------------ percorso
    def percorso(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw0 = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw0), math.sin(yaw0)
        origine = np.array([p.x, p.y, p.z])

        def punto(avanti, sinistra, quota):
            return np.array([origine[0] + c * avanti - s * sinistra,
                             origine[1] + s * avanti + c * sinistra, quota])

        L, v = self.lato, self.verso
        angoli = [(L, 0.0), (L, v * L), (0.0, v * L), (0.0, 0.0)]
        tappe = [(punto(0, 0, self.quota_bassa), None)]
        tappe += [(punto(a, b, self.quota_bassa), None) for a, b in angoli]
        tappe += [(punto(0, 0, self.quota_alta), 'giro')]
        tappe += [(punto(a, b, self.quota_alta), None) for a, b in reversed(angoli[:-1])]
        tappe += [(punto(0, 0, self.quota_alta), None), (punto(0, 0, origine[2]), None)]

        tratti, pos, yaw = [], origine, yaw0
        for meta, azione in tappe:
            d = meta - pos
            if np.linalg.norm(d[:2]) > 0.05:
                rotta = angolo_vicino(math.atan2(d[1], d[0]), yaw)
                if abs(rotta - yaw) > 0.05:
                    tratti.append(Tratto(pos, pos, yaw, rotta, self.v_max, self.a_max, self.w_max))
                    yaw = rotta
            tratti.append(Tratto(pos, meta, yaw, yaw, self.v_max, self.a_max, self.w_max))
            pos = meta
            if azione == 'giro':
                tratti.append(Tratto(pos, pos, yaw, yaw + 2.0 * math.pi, self.v_max, self.a_max,
                                     self.w_max))
                yaw += 2.0 * math.pi
        fine = angolo_vicino(yaw0, yaw)
        if abs(fine - yaw) > 0.05:
            tratti.append(Tratto(pos, pos, yaw, fine, self.v_max, self.a_max, self.w_max))
        return tratti

    # ------------------------------------------------------------------ ciclo
    def adesso(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def annuncia(self):
        if self.stato != 'ATTESA':
            return
        m = ExplorationReady()
        m.drone_id = int(self.drone_id)
        m.odom_ok = self.odom is not None
        m.map_ok = self.nuvole > 0
        m.num_frontiers = 1
        m.ready = m.odom_ok and m.map_ok and self.volo_pronto
        self.pub_pronto.publish(m)

    def ciclo(self):
        if self.stato != 'VOLO' or self.terminato:
            return
        t = self.adesso() - self.t_inizio
        while self.indice < len(self.tratti) and t > self.tratti[self.indice].durata:
            t -= self.tratti[self.indice].durata
            self.t_inizio += self.tratti[self.indice].durata
            self.indice += 1
        if self.indice >= len(self.tratti):
            self.pubblica(*self.tratti[-1].valuta(self.tratti[-1].durata))
            self.stato = 'FINITO'
            self.get_logger().info(f'[volo_prova] Drone {self.drone_id} has finished exploration')
            self.get_logger().info(f'[Rientro] Drone {self.drone_id} arrivato alla partenza: atterraggio')
            self.pub_atterra.publish(Empty())
            return
        self.pubblica(*self.tratti[self.indice].valuta(t))

    def pubblica(self, p, v, a, yaw, yaw_dot):
        m = PositionCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.position.x, m.position.y, m.position.z = (float(x) for x in p)
        m.velocity.x, m.velocity.y, m.velocity.z = (float(x) for x in v)
        m.acceleration.x, m.acceleration.y, m.acceleration.z = (float(x) for x in a)
        m.yaw = float(math.remainder(yaw, 2.0 * math.pi))
        m.yaw_dot = float(yaw_dot)
        m.trajectory_id = 1
        m.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        self.pub_cmd.publish(m)


def main():
    rclpy.init()
    nodo = VoloProva()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
