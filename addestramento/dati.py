#!/usr/bin/env python3
"""Esempi per l'imitazione (prima fase dell'addestramento): episodi del maestro ATSP (di serie col
tempo d'imbardata nel giro, come il nodo dal 2 dicembre 2026) su uffici
generati a caso, in parallelo; per ogni decisione si salvano le caratteristiche dei candidati, il
contesto e la scelta del maestro.

Uso: dati.py --episodi 2000 --processi 24 --uscita dati/imitazione
     (un file .npz ogni 50 episodi: candidati concatenati, inizio di ogni decisione, contesto, scelta)

I mondi Gazebo del progetto (cubicle_office, office_small) NON si usano qui: sono i mondi "mai
visti" su cui si misura la rete (fase 4: la rete deve battere l'ATSP su mondi mai visti).
"""
import argparse
import os
import time
from multiprocessing import Pool

import numpy as np


MAESTRO = 'atsp_yaw'


def un_episodio(seme):
    import mondi
    from ambiente import Ambiente, Parametri
    from maestri import MAESTRI
    maestro_atsp = MAESTRI[MAESTRO]
    m = mondi.genera_ufficio(np.random.default_rng(seme))
    amb = Ambiente(m, Parametri(), seme)
    righe, inizi, contesti, scelte = [], [], [], []
    amb.reset()
    n = 0
    while not amb.finito():
        X, c = amb.osserva()
        k = maestro_atsp(amb)
        # ETICHETTA = posizione fra i candidati OSSERVATI (12 dicembre 2026): osserva() da' solo i
        # k_osservati piu' vicini, mentre il maestro ritorna l'indice nella lista completa. Salvando
        # quello, nei dati rigenerati il 12 dic il 60% delle scelte cadeva fuori dalle righe salvate e
        # l'imitazione non imparava (perdita ferma a 2.99, accordo 10.9%). Scelte fuori dagli
        # osservati: il passo si fa, l'esempio no.
        if k in amb.indici_osservati:
            inizi.append(n)
            righe.append(X)
            contesti.append(c)
            scelte.append(amb.indici_osservati.index(k))
            n += len(X)
        amb.passo(k)
    vista, foto, _ = amb.conteggi()
    return (np.concatenate(righe), np.array(inizi), np.array(contesti), np.array(scelte),
            amb.t, 100.0 * foto / max(vista, 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodi', type=int, default=200)
    ap.add_argument('--processi', type=int, default=max(1, os.cpu_count() - 4))
    ap.add_argument('--uscita', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dati', 'imitazione'))
    ap.add_argument('--seme0', type=int, default=1000)
    ap.add_argument('--per_file', type=int, default=50)
    ap.add_argument('--maestro', default='atsp_yaw', help='atsp_yaw (giro col tempo d\'imbardata) o atsp')
    a = ap.parse_args()
    global MAESTRO
    MAESTRO = a.maestro
    os.makedirs(a.uscita, exist_ok=True)
    t0 = time.time()
    semi = list(range(a.seme0, a.seme0 + a.episodi))
    with Pool(a.processi) as pool:
        for f in range(0, len(semi), a.per_file):
            blocco = pool.map(un_episodio, semi[f:f + a.per_file])
            X, I, C, K, T, F = [], [], [], [], [], []
            base = 0
            for x, i, c, k, t, fo in blocco:
                X.append(x); I.append(i + base); C.append(c); K.append(k); T.append(t); F.append(fo)
                base += len(x)
            nome = os.path.join(a.uscita, f'imit_{semi[f]:06d}.npz')
            np.savez_compressed(nome, X=np.concatenate(X), inizi=np.concatenate(I), contesto=np.concatenate(C),
                                scelta=np.concatenate(K), tempo=np.array(T), foto=np.array(F))
            print(f'{nome}: {len(np.concatenate(K))} decisioni, tempo medio {np.mean(T):.0f} s, '
                  f'foto {np.mean(F):.1f}% ({time.time() - t0:.0f} s)', flush=True)


if __name__ == '__main__':
    main()
