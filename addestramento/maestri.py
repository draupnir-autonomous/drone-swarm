#!/usr/bin/env python3
"""Maestri classici per l'ambiente di addestramento: la scelta della meta che fa oggi il nodo.

  vicino  il candidato col percorso piu' breve dal drone
  atsp    come EPIC (fast_exploration_manager.cpp, planGlobalPath): giro aperto sui candidati con
          costo = (lunghezza del percorso + meta' del dislivello) / (v/2), piu' il costo di
          direzione dalla partenza (w_vdir) e il "trucco" che preferisce finire lontano; la meta e'
          il primo del giro. Il giro lo risolve EPIC con LKH; qui vicino-piu'-prossimo + 2-opt.

Uso: maestri.py <mondo> [--maestro atsp|vicino] [--semi 3]
     (mondo: nome di un mondo Gazebo del progetto o "casuale")
"""
import argparse
import math
import time

import numpy as np

from ambiente import Ambiente, Parametri, differenza
from nucleo_esplorazione import Esplorazione


def maestro_vicino(amb):
    costi = [k['costo'] for k in amb.candidati]
    return int(np.argmin(costi))


def matrice_costi(amb, scelti, w_vdir=1.2, w_yaw=0.0, ritorno='lontano'):
    """Costi come EPIC: indice 0 = drone, 1..n = candidati `scelti` (indici in amb.candidati).
    w_yaw > 0: piu' il tempo di rotazione all'arrivo (|imbardata della meta - direzione d'arrivo| /
    yaw_max_vel), come global_planning/w_yawdir del nodo dal 2 dicembre 2026."""
    p = amb.par
    cand = [amb.candidati[k] for k in scelti]
    n = len(cand)
    C = np.full((n + 1, n + 1), 0.0)
    for i, c in enumerate(cand):
        d = c['costo'] if math.isfinite(c['costo']) else 2e3
        dz = abs(c['p'][2] - amb.pos[2])
        C[0, i + 1] = (d + 0.5 * dz) / (p.vel / 2)
        # direzione: dalla prua attuale verso il candidato (w_vdir, estimiateVdirCost di EPIC)
        dir_ = c['p'] - amb.pos
        if np.hypot(dir_[0], dir_[1]) > 0.1:
            C[0, i + 1] += w_vdir * abs(differenza(math.atan2(dir_[1], dir_[0]), amb.yaw)) / p.vel_imbardata
    for i, c in enumerate(cand):
        D = Esplorazione.dijkstra(amb.libero, amb.m.origine[:2], amb.m.ris, c['p'][:2].tolist())
        for j, cj in enumerate(cand):
            if i == j:
                continue
            cel = amb.m.cella(cj['p'])
            d = D[cel[0], cel[1]] if (0 <= cel[0] < D.shape[0] and 0 <= cel[1] < D.shape[1]) else math.inf
            d = d if math.isfinite(d) else 2e3
            C[i + 1, j + 1] = (d + 0.5 * abs(cj['p'][2] - c['p'][2])) / (p.vel / 2)
    if w_yaw > 0:
        pos = [amb.pos] + [c['p'] for c in cand]
        for i in range(n + 1):
            for j in range(1, n + 1):
                if i == j:
                    continue
                d = pos[j] - pos[i]
                arrivo = math.atan2(d[1], d[0]) if np.hypot(d[0], d[1]) > 0.3 else amb.yaw
                C[i, j] += w_yaw * abs(differenza(cand[j - 1]['yaw'], arrivo)) / p.vel_imbardata
    # Fine del giro (3 dic 2026): 'lontano' (di serie) = il "trucco 往远走" di EPIC, tornare al drone
    # costa meno dai candidati lontani; 'aperto' = dove capita; 'casa' = col costo vero del ritorno
    # alla partenza, che a fine missione si fa comunque.
    if ritorno == 'lontano':
        for i, c in enumerate(cand):
            C[i + 1, 0] = 2e3 - 0.2 * np.linalg.norm(c['p'] - amb.pos)
    elif ritorno == 'casa':
        D = getattr(amb, '_dist_casa', None)
        if D is None:
            D = Esplorazione.dijkstra(amb.libero, amb.m.origine[:2], amb.m.ris, list(amb.m.partenza[:2]))
            amb._dist_casa = D
        for i, c in enumerate(cand):
            cel = amb.m.cella(c['p'])
            d = D[cel[0], cel[1]] if (0 <= cel[0] < D.shape[0] and 0 <= cel[1] < D.shape[1]) else math.inf
            C[i + 1, 0] = (d if math.isfinite(d) else 2e3) / (p.vel / 2)
    return C


def giro(C):
    """Giro chiuso da 0 (vicino piu' prossimo + 2-opt per costi ASIMMETRICI); ritorna l'ordine dei
    nodi 1..n. Rovesciare il tratto i..j cambia i due archi ai bordi e il verso di quelli interni:
    con le somme cumulate dei costi in avanti e all'indietro lungo il giro ogni mossa costa O(1)."""
    n = len(C)
    if n <= 2:
        return list(range(1, n))
    resto, ordine = set(range(1, n)), [0]
    while resto:
        j = min(resto, key=lambda k: C[ordine[-1], k])
        ordine.append(j)
        resto.remove(j)
    o = np.array(ordine)
    for _ in range(20 * n):
        avanti = np.concatenate([[0.0], np.cumsum(C[o[:-1], o[1:]])])     # avanti[k] = somma 0..k
        indietro = np.concatenate([[0.0], np.cumsum(C[o[1:], o[:-1]])])
        migliorato = False
        for i in range(1, n - 1):
            j = np.arange(i + 1, n)
            dopo = o[(j + 1) % n]
            interni = (indietro[j] - indietro[i]) - (avanti[j] - avanti[i])
            delta = C[o[i - 1], o[j]] + C[o[i], dopo] - C[o[i - 1], o[i]] - C[o[j], dopo] + interni
            k = int(np.argmin(delta))
            if delta[k] < -1e-9:
                jj = j[k]
                o[i:jj + 1] = o[i:jj + 1][::-1]
                migliorato = True
                break                       # somme cumulate da rifare
        if not migliorato:
            break
    return list(o[1:])


def maestro_atsp(amb, k_max=30, w_yaw=0.0, ritorno='lontano'):
    """Giro sui k_max candidati piu' vicini (per percorso): la meta e' il primo."""
    scelti = list(np.argsort([k['costo'] for k in amb.candidati])[:k_max])
    o = giro(matrice_costi(amb, scelti, w_yaw=w_yaw, ritorno=ritorno))
    return int(scelti[o[0] - 1])


def maestro_atsp_yaw(amb):
    return maestro_atsp(amb, w_yaw=1.0)


MAESTRI = {'vicino': maestro_vicino, 'atsp': maestro_atsp, 'atsp_yaw': maestro_atsp_yaw}


def episodio(amb, scelta, verbose=False):
    amb.reset()
    t0 = time.time()
    while not amb.finito():
        amb.passo(scelta(amb))
        if verbose and amb.mete % 20 == 0:
            print(f'  t {amb.t:6.0f} s  foto {amb.foto_percento():5.1f}%  candidati {len(amb.candidati)}')
    vista, foto, vera = amb.conteggi()
    return {'tempo': amb.t, 'rientro': amb.tempo_rientro(), 'foto': 100.0 * foto / max(vista, 1),
            'vista': 100.0 * vista / vera,
            'percorso': amb.percorso_m, 'giri': amb.giri, 'mete': amb.mete,
            'calcolo': time.time() - t0, 'storia': list(amb.storia)}


def tempo_a(storia, soglia):
    """Primo istante in cui la foto% raggiunge la soglia (None se mai)."""
    for t, f, _ in storia:
        if f >= soglia:
            return t
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mondo')
    ap.add_argument('--maestro', default='atsp', choices=list(MAESTRI))
    ap.add_argument('--semi', type=int, default=1)
    ap.add_argument('--verbose', action='store_true')
    a = ap.parse_args()
    import mondi
    for seme in range(a.semi):
        m = mondi.genera_ufficio(np.random.default_rng(seme)) if a.mondo == 'casuale' else mondi.da_gazebo(a.mondo)
        amb = Ambiente(m, Parametri(), seme)
        r = episodio(amb, MAESTRI[a.maestro], a.verbose)
        t97 = tempo_a(r['storia'], 97.0)
        print(f"{m.nome} seme {seme} {a.maestro}: fine {r['tempo']:.0f} s, foto {r['foto']:.1f}%, "
              f"97% a {t97 if t97 is None else round(t97)} s, superficie vista {r['vista']:.1f}%, "
              f"percorso {r['percorso']:.0f} m, giri {r['giri']:.1f}, mete {r['mete']}, "
              f"calcolo {r['calcolo']:.1f} s")


if __name__ == '__main__':
    main()
