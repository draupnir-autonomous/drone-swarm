#!/usr/bin/env python3
"""Ambiente di addestramento (fase 4 di PIANO_EPIC_RL.md): il drone salta da meta a meta.

Riproduce, in piccolo e senza Gazebo/PX4, quello che fa il nodo `esploratore` in volo:
  - mappa del drone a voxel (sconosciuto / libero / occupato) aggiornata dal Mid-360 inclinato di 45°;
  - superfici fotografate dalla webcam (90°, 8 m), come la mappa 3D colorata;
  - CANDIDATI fra cui scegliere la meta, come nel nodo: un punto di vista per ogni ammasso di
    frontiere (EPIC: cilindri 1.5-4 m attorno all'ammasso) e i punti di vista della webcam
    (strato_foto.cpp: zone non fotografate a blocchi di 2 m, le piu' vicine a gruppi di 8, copertura
    golosa fino a 6 punti, persistenza, abbandono quando si e' sul punto e la zona resta);
  - volo lungo il percorso (A* 2D nella fascia di volo, 0.6 m dagli ostacoli), con l'imbardata che
    insegue la direzione del moto a yaw_max_vel, lidar e fotogrammi lungo la strada; la meta si
    abbandona a meta' strada se sparisce (frontiera vista, zona fotografata), come quando EPIC
    ripianifica.

La scelta della meta la fa chi usa l'ambiente: i maestri classici (maestri.py, come l'ATSP di EPIC)
o la politica ad attenzione. passo(k) vola verso il candidato k e ritorna (ricompensa, finito).
"""
import math
import os
import sys
from dataclasses import dataclass

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(QUI, 'build'))
from nucleo_esplorazione import Esplorazione  # noqa: E402  (compila.sh)


@dataclass
class Parametri:
    # moto. RITARATI il 12 dicembre 2026 sul drone di oggi (VEL_MAX 2 con MaxTiltAngle 0.2: 1.22-1.37 m/s
    # di media in moto in Gazebo; IMBARDATA_MAX 1.5). Prima (1 dic): 0.85 m/s e 0.6 rad/s.
    vel: float = 1.3                  # m/s di crociera
    vel_imbardata: float = 1.5        # rad/s (yaw_max_vel)
    sosta: float = 0.6                # s persi a ogni meta raggiunta (frenata e ripartenza)
    sovrapposizione: float = 1.5      # s di rotazione finale fatti gia' nell'avvicinamento
    passo_volo: float = 0.25          # m fra due campioni lungo il percorso
    margine_volo: float = 0.6         # m dagli ostacoli per i percorsi (safe_distance di EPIC)
    quota_decollo: float = 1.0
    # sensori
    lidar_ogni: float = 0.5           # m di strada (o 0.3 rad d'imbardata) fra due scansioni
    foto_ogni: float = 0.3            # m (o 10 gradi) fra due fotogrammi, come i fotogrammi chiave
    portata_lidar: float = 25.0
    portata_foto: float = 8.0
    # webcam a bordo: (imbardata relativa, beccheggio verso il basso, campo orizzontale), gradi.
    # Di serie quella del drone (avanti, 8.6 in giu', 90). Prove del 3 dic 2026 (esperimenti.py tc*).
    telecamere: tuple = ((0.0, 8.6, 53.8),)
    # TOALLIN 2K montata in VERTICALE (12 dic 2026, modello x500_mid360): 53.8 x 84.1 gradi -> rapporto
    # tan(v/2)/tan(h/2) = 1.78 e raggi 27 x 48; prima (webcam 4:3 orizzontale) 0.75 e 48 x 36
    aspetto_camera: float = 1.78
    raggi_camera: tuple = (27, 48)
    # FOTO IN VOLO (prova del 3 dic 2026): nei trasferimenti la prua si gira fino a yaw_foto gradi
    # dalla direzione del moto verso le superfici non ancora fotografate (il lidar inclinato tollera
    # 75 gradi: controllo "cieco" del nodo). 0 = prua sul moto, come EPIC.
    yaw_foto: float = 60.0            # come foto_in_volo.deviazione delle missioni (dic 2026)
    # frontiere (EPIC)
    blocco: float = 2.0               # m, lato dei blocchi di ammassi e zone
    min_frontiera: int = 15           # voxel di frontiera sotto cui un ammasso non conta (piccoli)
    vp_raggi: tuple = (1.5, 2.75, 4.0)
    vp_quote: tuple = (1.1, 1.45, 1.8)
    # webcam (strato_foto.cpp)
    min_zona: int = 20                # voxel di superficie (~6 celle da 0.4 m del nodo)
    campioni_zona: int = 8
    max_zone: int = 16                # come foto.max_zone / foto.max_viste di esploratore.yaml (dic 2026)
    max_viste: int = 16
    min_copertura: int = 3
    raggi_foto: tuple = (2.0, 3.5)
    quote_foto: tuple = (1.1, 1.8)
    distanza_ostacoli_foto: float = 1.0
    # politica
    k_osservati: int = 30             # candidati che la rete vede (i piu' vicini per percorso)
    ricompensa: str = 'tempo'         # 'tempo' (-secondi/100) o 'copertura' (la prima prova)
    # RIENTRO (12 dicembre 2026): alla fine dell'episodio anche il tempo per tornare alla partenza
    # (A* / vel) pesato cosi' (0 = come prima): la missione vera finisce a casa, e senza questo la
    # rete chiudeva lontano (in Gazebo il rientro e' il 7-14% della strada).
    peso_rientro: float = 1.0
    # fine
    tempo_max: float = 1500.0         # s


def differenza(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class Ambiente:
    def __init__(self, mondo, par=None, seme=0):
        self.m = mondo
        self.par = par or Parametri()
        self.rng = np.random.default_rng(seme)
        self.n = Esplorazione(mondo.occupato, mondo.origine, mondo.ris)
        self.n.imposta_lidar(150, 32, math.radians(-7), math.radians(52), (0.17, 0, 0.01),
                             math.radians(45), 0.5, self.par.portata_lidar)
        self._cam_attiva = None
        self._imposta_camera(0)
        self.libero = mondo.libero_2d(self.par.margine_volo)
        self.libero_foto = mondo.libero_2d(self.par.distanza_ostacoli_foto)
        self.superficie = self.n.superficie().astype(bool)
        r = mondo.ris
        nz = mondo.occupato.shape[2]
        zc = mondo.origine[2] + (np.arange(nz) + 0.5) * r
        self.fascia_frontiere = (zc >= 0.0) & (zc <= mondo.quota_max + 0.2)
        self.reset()

    # ------------------------------------------------------------------ stato
    def reset(self):
        self.n.azzera()
        p = self.par
        self.pos = np.array([self.m.partenza[0], self.m.partenza[1], p.quota_decollo])
        self.yaw = 0.0
        self.t = 0.0
        self.percorso_m = 0.0
        self.giri = 0.0
        self.mete = 0
        self.abbandonati = np.zeros(self.m.occupato.shape, bool)   # voxel ignorati (frontiere/zone)
        self.viste_foto = []          # persistenza dei punti di vista della webcam
        self.storia = []              # (t, foto%, vista)
        # giro iniziale di 360 gradi a quota di decollo (lo fa lo stack prima del via: non conta)
        for k in range(36):
            yaw = k * math.pi / 18
            if k % 3 == 0:
                self.n.lidar(self.pos.tolist(), yaw)
            self._scatta(yaw)
        self._aggiorna()
        return self.osserva()

    def conteggi(self):
        vista, foto, vera = self.n.conteggi()
        return vista, foto, vera

    def foto_percento(self):
        vista, foto, _ = self.conteggi()
        return 100.0 * foto / max(vista, 1)

    # ------------------------------------------------------------- candidati
    def _aggiorna(self):
        """Frontiere, zone, candidati e costi dal drone (una Dijkstra)."""
        self.stato = self.n.stato()
        self.foto = self.n.foto().astype(bool)
        if self.par.yaw_foto > 0:
            # centri dei voxel di superficie vista e non fotografata, per la prua nei trasferimenti
            self._da_foto = self._centro(np.argwhere(self.superficie & (self.stato == 2) & ~self.foto))
        self.dist = Esplorazione.dijkstra(self.libero, self.m.origine[:2], self.m.ris, self.pos[:2].tolist())
        self.candidati = self._frontiere() + self._viste_foto()

    def _blocchi(self, idx):
        """Raggruppa indici di voxel (n, 3) per blocchi di par.blocco m."""
        b = np.floor(idx * self.m.ris / self.par.blocco).astype(int)
        chiavi = (b[:, 0] * 1000 + b[:, 1]) * 1000 + b[:, 2]
        ordine = np.argsort(chiavi, kind='stable')
        chiavi = chiavi[ordine]
        tagli = np.flatnonzero(np.diff(chiavi)) + 1
        return [idx[g] for g in np.split(ordine, tagli)]

    def _centro(self, idx):
        return self.m.origine + (idx + 0.5) * self.m.ris

    def _raggiungibile(self, p, libero=None):
        c = self.m.cella(p)
        nx, ny = self.dist.shape
        if c[0] < 0 or c[1] < 0 or c[0] >= nx or c[1] >= ny:
            return math.inf
        if libero is not None and not libero[c[0], c[1]]:
            return math.inf
        return self.dist[c[0], c[1]]

    def _frontiere(self):
        """Voxel liberi visti accanto a sconosciuti (nella fascia delle frontiere), a blocchi; per
        ogni ammasso il punto di vista sul cilindro da cui se ne vedono di piu'."""
        st, p = self.stato, self.par
        libero = st == 1
        sconosciuto = st == 0
        vicino = np.zeros_like(libero)
        for ax in range(3):
            for s in (1, -1):
                vicino |= np.roll(sconosciuto, s, axis=ax)
        front = libero & vicino & ~self.abbandonati
        front[:, :, ~self.fascia_frontiere] = False
        front[[0, -1], :, :] = False
        front[:, [0, -1], :] = False
        idx = np.argwhere(front)
        cand = []
        if len(idx) == 0:
            return cand
        for g in self._blocchi(idx):
            if len(g) < p.min_frontiera:
                continue
            P = self._centro(g)
            c = P.mean(axis=0)
            campioni = P[np.linspace(0, len(P) - 1, min(16, len(P))).astype(int)]
            migliore, chiave = None, None
            for r in p.vp_raggi:
                for a in np.arange(8) * math.pi / 4:
                    for h in p.vp_quote:
                        q = np.array([c[0] + r * math.cos(a), c[1] + r * math.sin(a), h])
                        d = self._raggiungibile(q, self.libero)
                        if not math.isfinite(d):
                            continue
                        vis = self.n.visibili(q.tolist(), campioni, 0.3)
                        if vis == 0:
                            continue
                        k = (vis, -d)
                        if chiave is None or k > chiave:
                            chiave, migliore = k, q
            if migliore is None:
                continue
            cand.append({'tipo': 0, 'p': migliore, 'yaw': math.atan2(c[1] - migliore[1], c[0] - migliore[0]),
                         'guadagno': float(len(g)), 'voxel': g, 'campioni': campioni,
                         'costo': self._raggiungibile(migliore)})
        return cand

    def _viste_foto(self):
        """Come strato_foto.cpp: zone di superficie vista non fotografata, punti di vista golosi."""
        p = self.par
        da_fotografare = self.superficie & (self.stato == 2) & ~self.foto & ~self.abbandonati
        idx = np.argwhere(da_fotografare)
        self.zone = []
        if len(idx):
            for g in self._blocchi(idx):
                if len(g) < p.min_zona:
                    continue
                P = self._centro(g)
                self.zone.append({'centro': P.mean(axis=0), 'voxel': g,
                                  'campioni': P[np.linspace(0, len(P) - 1, min(p.campioni_zona, len(P))).astype(int)]})
        self.zone.sort(key=lambda z: np.linalg.norm(z['centro'] - self.pos))
        precedenti, nuove = self.viste_foto, []
        usate = [False] * len(precedenti)

        def costo(q, yaw):
            d = q - self.pos
            arrivo = math.atan2(d[1], d[0]) if np.hypot(d[0], d[1]) > 0.5 else self.yaw
            return np.linalg.norm(d) / p.vel + abs(differenza(yaw, arrivo)) / p.vel_imbardata

        for z0 in range(0, len(self.zone), p.max_zone):
            if len(nuove) >= p.max_viste:
                break
            gruppo = self.zone[z0:z0 + p.max_zone]
            camp = np.concatenate([z['campioni'] for z in gruppo])
            zona_di = np.concatenate([[z0 + i] * len(z['campioni']) for i, z in enumerate(gruppo)])
            cand = []   # (p, yaw, visti, costo, indice_precedente)
            for i, pv in enumerate(precedenti):
                if usate[i]:
                    continue
                visti = np.flatnonzero(self._inquadrati(pv['p'].tolist(), np.array([pv['yaw']]), camp)[0])
                if len(visti) >= p.min_copertura:
                    cand.append((pv['p'], pv['yaw'], visti, costo(pv['p'], pv['yaw']), i))
            for z in gruppo:
                c = z['centro']
                for r in p.raggi_foto:
                    for a in np.arange(8) * math.pi / 4:
                        for h in p.quote_foto:
                            q = np.array([c[0] + r * math.cos(a), c[1] + r * math.sin(a), h])
                            if not math.isfinite(self._raggiungibile(q, self.libero_foto)):
                                continue
                            yaws = np.append(np.arange(8) * math.pi / 4, math.atan2(c[1] - q[1], c[0] - q[0]))
                            M = self._inquadrati(q.tolist(), yaws, camp)
                            for y, riga in zip(yaws, M):
                                visti = np.flatnonzero(riga)
                                if len(visti) >= p.min_copertura:
                                    cand.append((q, y, visti, costo(q, y), -1))
            coperto = np.zeros(len(camp), bool)
            for fase in (0, 1):
                while len(nuove) < p.max_viste:
                    migliore, chiave = None, None
                    for c in cand:
                        if fase == 0 and c[4] < 0:
                            continue
                        n = int((~coperto[c[2]]).sum())
                        k = (n, -c[3])
                        if n >= p.min_copertura and (chiave is None or k > chiave):
                            chiave, migliore = k, c
                    if migliore is None:
                        break
                    if migliore[4] >= 0:
                        usate[migliore[4]] = True
                    nuovi = [s for s in migliore[2] if not coperto[s]]
                    coperto[nuovi] = True
                    nuove.append({'p': migliore[0], 'yaw': migliore[1], 'punti': camp[nuovi],
                                  'zone': sorted({int(zona_di[s]) for s in nuovi})})
        self.viste_foto = nuove
        cand = []
        for v in nuove:
            zone_vox = np.concatenate([self.zone[z]['voxel'] for z in v['zone']])
            cand.append({'tipo': 1, 'p': v['p'], 'yaw': v['yaw'], 'guadagno': float(len(v['punti'])),
                         'voxel': zone_vox, 'campioni': v['punti'], 'costo': self._raggiungibile(v['p']),
                         'vista': v})
        return cand

    def _valido(self, c):
        """La meta c'e' ancora? Frontiera: almeno meta' dei campioni ancora accanto a sconosciuto;
        foto: almeno min_copertura campioni ancora da fotografare."""
        if c['tipo'] == 0:
            g = c['voxel']
            st = self.n.stato()
            ancora = 0
            for v in g[np.linspace(0, len(g) - 1, min(16, len(g))).astype(int)]:
                x, y, z = v
                vic = st[max(x - 1, 0):x + 2, max(y - 1, 0):y + 2, max(z - 1, 0):z + 2]
                ancora += st[x, y, z] == 1 and (vic == 0).any()
            return ancora * 2 >= min(16, len(g))
        foto = self.n.foto()
        resto = 0
        for q in c['campioni']:
            i = np.floor((q - self.m.origine) / self.m.ris).astype(int)
            resto += not foto[i[0], i[1], i[2]]
        return resto >= self.par.min_copertura

    # ------------------------------------------------------------ osservazione
    def osserva(self):
        """Caratteristiche dei candidati per la politica: SOLO grandezze che il nodo ha anche in volo
        (planGlobalPath, strato_foto.cpp), cosi' la rete addestrata qui si puo' usare la'.
        Per candidato: dx, dy nella terna del drone (/10 m), dz (/2 m), lunghezza del percorso / vel
        (/30 s), rotazione alla partenza e all'arrivo (/pi), tipo (frontiera / foto), guadagno
        RELATIVO al massimo fra i candidati dello stesso tipo (le scale delle frontiere qui e in EPIC
        sono diverse: voxel liberi accanto a sconosciuti contro superfici osservate male), distanza
        dalla partenza (/20 m). Contesto: frazione fotografata della superficie vista (statoFoto del
        nodo), numero di candidati (/50), tempo dal via (/600 s)."""
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        # come il maestro ATSP (e il giro del nodo, che ne ha 10-30): i k_osservati candidati piu'
        # vicini per percorso; passo_osservato(j) vola verso il j-esimo di questi
        ordine = np.argsort([k['costo'] for k in self.candidati], kind='stable')[:self.par.k_osservati]
        self.indici_osservati = [int(i) for i in ordine]
        scelti = [self.candidati[i] for i in self.indici_osservati]
        massimo = {0: 1e-9, 1: 1e-9}
        for k in scelti:
            massimo[k['tipo']] = max(massimo[k['tipo']], k['guadagno'])
        righe = []
        for k in scelti:
            d = k['p'] - self.pos
            dx, dy = c * d[0] - s * d[1], s * d[0] + c * d[1]
            costo = k['costo'] / self.par.vel if math.isfinite(k['costo']) else 99.0
            prua = math.atan2(d[1], d[0]) if np.hypot(d[0], d[1]) > 0.5 else self.yaw
            righe.append([dx / 10, dy / 10, d[2] / 2, min(costo, 99.0) / 30,
                          abs(differenza(prua, self.yaw)) / math.pi,
                          abs(differenza(k['yaw'], prua)) / math.pi,
                          1.0 - k['tipo'], float(k['tipo']), k['guadagno'] / massimo[k['tipo']],
                          np.linalg.norm(k['p'][:2] - self.m.partenza) / 20])
        vista, foto, _ = self.conteggi()
        contesto = [foto / max(vista, 1), len(self.candidati) / 50.0, self.t / 600.0]
        return np.array(righe, np.float32).reshape(-1, 10), np.array(contesto, np.float32)

    # ------------------------------------------------------------------- passo
    def finito(self):
        return not self.candidati or self.t >= self.par.tempo_max

    def passo_osservato(self, j):
        """passo() verso il j-esimo candidato dell'ultima osserva()."""
        return self.passo(self.indici_osservati[j])

    def passo(self, k):
        """Vola verso il candidato k. Ritorna (ricompensa, finito)."""
        p = self.par
        c = self.candidati[k]
        vista0, foto0, _ = self.conteggi()
        t0 = self.t
        meta = c['p']
        if not math.isfinite(c['costo']):
            self._abbandona(c)
            self._aggiorna()
            return -1.0, self.finito()
        lung, perc = Esplorazione.astar(self.libero, self.m.origine[:2], self.m.ris,
                                        self.pos[:2].tolist(), meta[:2].tolist())
        arrivato = True
        if math.isfinite(lung) and len(perc) >= 2:
            arrivato = self._vola(perc, meta[2], c)
        if arrivato:
            # frenata sulla meta; l'imbardata comincia a girare durante l'avvicinamento
            # (YawTrajOpt di EPIC: verso la finale negli ultimi secondi)
            self._ruota(c['yaw'], p.sovrapposizione)
            self.t += p.sosta
            # sul punto di vista e la meta c'e' ancora: abbandonata (come strato_foto e EPIC)
            if self._valido(c):
                self._abbandona(c)
        self.mete += 1
        self._aggiorna()
        vista1, foto1, vera = self.conteggi()
        self.storia.append((self.t, 100.0 * foto1 / max(vista1, 1), vista1))
        dt = self.t - t0
        if p.ricompensa == 'copertura':
            # premio alle superfici nuove: col tempo che pesava 1/16 la rete (PPO) imparava a
            # girovagare per fotografare di piu' (99.5% di foto in 1.7 volte il tempo dell'ATSP)
            ricompensa = ((foto1 - foto0) + 0.5 * (vista1 - vista0)) / 200.0 - 0.05 * dt
        else:
            # solo il tempo: l'episodio finisce quando frontiere e zone sono esaurite (viste,
            # fotografate o abbandonate sul posto), quindi minimizzarlo e' finire la missione prima
            ricompensa = -dt / 100.0
        if p.peso_rientro > 0.0 and self.finito():
            ricompensa -= p.peso_rientro * self.tempo_rientro() / 100.0
        return ricompensa, self.finito()

    def tempo_rientro(self):
        """Secondi per tornare alla partenza a velocita' di crociera (A* nella fascia di volo)."""
        lung, _ = Esplorazione.astar(self.libero, self.m.origine[:2], self.m.ris, self.pos[:2].tolist(),
                                     [float(self.m.partenza[0]), float(self.m.partenza[1])])
        return lung / self.par.vel if math.isfinite(lung) else 0.0

    def _abbandona(self, c):
        g = c['voxel']
        self.abbandonati[g[:, 0], g[:, 1], g[:, 2]] = True
        if c['tipo'] == 1:
            self.viste_foto = [v for v in self.viste_foto if v is not c.get('vista')]

    def _vola(self, perc, z_meta, c):
        """Lungo il percorso 2D (campioni ogni passo_volo m), quota lineare fino a z_meta,
        imbardata che insegue il moto a vel_imbardata. Ritorna False se la meta sparisce a meta'."""
        p = self.par
        tratti = np.diff(perc, axis=0)
        lung = np.hypot(tratti[:, 0], tratti[:, 1])
        tot = lung.sum()
        if tot < 1e-6:
            return True
        cum = np.concatenate([[0], np.cumsum(lung)])
        s_lidar = s_foto = 0.0
        yaw_lidar = yaw_foto = self.yaw
        z0 = self.pos[2]
        s = 0.0
        while s < tot - 1e-9:
            s_nuovo = min(s + p.passo_volo, tot)
            q = np.array([np.interp(s_nuovo, cum, perc[:, 0]), np.interp(s_nuovo, cum, perc[:, 1]),
                          z0 + (z_meta - z0) * s_nuovo / tot])
            d = q - self.pos
            ds = float(np.linalg.norm(d))
            # direzione del moto un metro avanti (come yaw_time_fwd di EPIC, in piccolo)
            s_av = min(s_nuovo + 1.0, tot)
            av = np.array([np.interp(s_av, cum, perc[:, 0]), np.interp(s_av, cum, perc[:, 1])]) - self.pos[:2]
            prua = math.atan2(av[1], av[0]) if np.hypot(*av) > 0.05 else self.yaw
            if p.yaw_foto > 0 and s_foto + ds >= p.foto_ogni:
                prua = self._prua_foto(prua)
            err = differenza(prua, self.yaw)
            dt = max(ds / p.vel, 1e-3)
            # l'imbardata non fa in tempo: il volo rallenta (come il controllo "cieco" del nodo)
            dt = max(dt, (abs(err) - math.radians(75)) / p.vel_imbardata) if abs(err) > math.radians(75) else dt
            dyaw = max(-p.vel_imbardata * dt, min(p.vel_imbardata * dt, err))
            self.yaw += dyaw
            self.giri += abs(dyaw) / (2 * math.pi)
            self.pos = q
            self.t += dt
            self.percorso_m += ds
            s_lidar += ds
            s_foto += ds
            if s_lidar >= p.lidar_ogni or abs(differenza(self.yaw, yaw_lidar)) > 0.3:
                self.n.lidar(self.pos.tolist(), self.yaw)
                s_lidar, yaw_lidar = 0.0, self.yaw
            if s_foto >= p.foto_ogni or abs(differenza(self.yaw, yaw_foto)) > math.radians(10):
                self._scatta()
                s_foto, yaw_foto = 0.0, self.yaw
                if not self._valido(c):
                    return False
            s = s_nuovo
        return True

    def _prua_foto(self, prua):
        """Fra le prue entro yaw_foto gradi da quella del moto, quella che inquadra piu' superficie
        non ancora fotografata (a parita', la piu' vicina al moto)."""
        P = getattr(self, '_da_foto', None)
        if P is None or len(P) == 0:
            return prua
        d = np.linalg.norm(P - self.pos, axis=1)
        vicini = P[(d > 0.5) & (d < self.par.portata_foto)]
        if len(vicini) == 0:
            return prua
        if len(vicini) > 120:
            vicini = vicini[np.linspace(0, len(vicini) - 1, 120).astype(int)]
        lim = math.radians(self.par.yaw_foto)
        prue = prua + np.linspace(-lim, lim, 7)
        conta = self._inquadrati(self.pos.tolist(), prue, vicini).sum(axis=1)
        migliori = np.flatnonzero(conta == conta.max())
        if conta.max() == 0:
            return prua
        return float(prue[migliori[np.argmin(np.abs(migliori - 3))]])

    def _imposta_camera(self, k):
        if self._cam_attiva == k:
            return
        _, giu, hfov = self.par.telecamere[k]
        self.n.imposta_camera(math.radians(hfov), self.par.raggi_camera[0], self.par.raggi_camera[1],
                              self.par.aspetto_camera, (0.16, 0, -0.05), math.radians(giu),
                              self.par.portata_foto)
        self._cam_attiva = k

    def _scatta(self, yaw=None):
        yaw = self.yaw if yaw is None else yaw
        for k, (dyaw, _, _) in enumerate(self.par.telecamere):
            self._imposta_camera(k)
            self.n.camera(self.pos.tolist(), yaw + math.radians(dyaw))

    def _inquadrati(self, q, yaws, camp):
        """Campioni inquadrati da almeno una webcam, per ogni imbardata del drone (righe)."""
        M = None
        for k, (dyaw, _, _) in enumerate(self.par.telecamere):
            self._imposta_camera(k)
            Mk = self.n.inquadrati_yaw(q, np.asarray(yaws) + math.radians(dyaw), camp).astype(bool)
            M = Mk if M is None else (M | Mk)
        return M

    def _ruota(self, yaw_meta, sovrapposizione=0.0):
        """Rotazione sul posto verso yaw_meta; i primi `sovrapposizione` s sono gia' passati durante
        l'avvicinamento."""
        p = self.par
        err = differenza(yaw_meta, self.yaw)
        passi = max(1, int(abs(err) / math.radians(10)))
        for i in range(passi):
            self.yaw += err / passi
            self._scatta()
            if i % 3 == 2:
                self.n.lidar(self.pos.tolist(), self.yaw)
        self.t += max(0.0, abs(err) / p.vel_imbardata - sovrapposizione)
        self.giri += abs(err) / (2 * math.pi)
