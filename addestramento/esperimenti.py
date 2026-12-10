#!/usr/bin/env python3
"""Prove veloci di varianti della scelta classica (maestro ATSP) nell'ambiente, prima di portarle in
Gazebo: stessi mondi (cubicle_office, office_small e uffici a caso coi semi della valutazione),
episodi in parallelo, medie di tempo al 97% di foto, tempo totale, foto% finale, percorso, giri.

Uso: esperimenti.py [--varianti base,yaw1,viste10] [--casuali 6] [--processi 16]

Varianti (nome: modifiche):
  base      parametri di serie, giro senza costo d'imbardata (come EPIC: w_yawdir 0)
  yawK      rotazione all'arrivo nel costo del giro con peso K (EPIC: w_yawdir, oggi 0); yaw0 = stesso
            risolutore del giro (2-opt sul costo intero) senza rotazione, per confronto
  visteN    al massimo N punti di vista della webcam per giro (max_viste, di serie 6)
  copN      punti di vista della webcam con almeno N campioni nuovi (min_copertura, di serie 3)
  zoneN     zone a gruppi di N (max_zone, di serie 8)
  imbN      velocita' d'imbardata N rad/s (yaw_max_vel, di serie 0.6)
  velN      velocita' di crociera N m/s nell'ambiente (di serie 0.85, cioe' ~VEL_MAX 1.0 in Gazebo)
  sostaN    secondi persi a ogni meta raggiunta (frenata e ripartenza, di serie 0.6)
  camN      N webcam distribuite a 360 gradi in imbardata (di serie 1)
  tcNOME    webcam di TELECAMERE (base, dietro, lati, 360, alto, grand, grandalto)
  yfN       foto in volo: prua fino a N gradi dal moto verso il non fotografato (di serie 0)
  ritNOME   fine del giro: ritlontano (di serie, EPIC), ritaperto, ritcasa (costo del rientro)
Si combinano con "_": es. yaw1_viste10.
"""
import argparse
import math
import re
from multiprocessing import Pool

import numpy as np


# Webcam a bordo per le prove (imbardata relativa, beccheggio in giu', campo orizzontale; gradi).
TELECAMERE = {
    'base': ((0.0, 8.6, 90.0),),                                   # il drone di oggi
    'dietro': ((0.0, 8.6, 90.0), (180.0, 8.6, 90.0)),
    'lati': ((0.0, 8.6, 90.0), (90.0, 8.6, 90.0), (-90.0, 8.6, 90.0)),
    '360': ((0.0, 8.6, 90.0), (90.0, 8.6, 90.0), (180.0, 8.6, 90.0), (-90.0, 8.6, 90.0)),
    'alto': ((0.0, 8.6, 90.0), (0.0, -30.0, 90.0)),                # seconda webcam 30 gradi in su
    'grand': ((0.0, 8.6, 120.0),),                                 # una sola grandangolare
    'grandalto': ((0.0, 8.6, 120.0), (0.0, -35.0, 120.0)),
}


def parametri(variante):
    from ambiente import Parametri
    p, w_yaw = Parametri(), None
    p.ritorno = 'lontano'
    for pezzo in variante.split('_'):
        m = re.fullmatch(r'([a-z]+)([0-9.]*)', pezzo)
        nome, val = m.group(1), m.group(2)
        if nome == 'base':
            continue
        if nome == 'yaw':
            w_yaw = float(val)
        elif nome == 'viste':
            p.max_viste = int(val)
        elif nome == 'cop':
            p.min_copertura = int(val)
        elif nome == 'zone':
            p.max_zone = int(val)
        elif nome == 'imb':
            p.vel_imbardata = float(val)
        elif nome == 'vel':
            p.vel = float(val)
        elif nome == 'sosta':
            p.sosta = float(val)
        elif nome.startswith('rit'):
            p.ritorno = nome[3:]
        elif nome == 'yf':
            p.yaw_foto = float(val)
        elif nome == 'cam':
            n = int(val)
            p.telecamere = tuple((360.0 * k / n, 8.6, 90.0) for k in range(n))
        elif nome.startswith('tc'):
            p.telecamere = TELECAMERE[nome[2:] + val]
        else:
            raise ValueError(f'variante sconosciuta: {pezzo}')
    return p, w_yaw


def maestro_atsp_yaw(w_yaw, k_max=30):
    """ATSP come maestri.maestro_atsp, piu' la rotazione all'arrivo (|yaw del punto di vista -
    direzione d'arrivo| / yaw_max_vel) con peso w_yaw. Il costo diventa asimmetrico: 2-opt col
    costo intero del giro."""
    from ambiente import differenza
    from maestri import matrice_costi

    def f(amb):
        scelti = list(np.argsort([k['costo'] for k in amb.candidati])[:k_max])
        C = matrice_costi(amb, scelti)
        if w_yaw > 0:
            cand = [amb.candidati[k] for k in scelti]
            pos = [amb.pos] + [c['p'] for c in cand]
            for i in range(len(pos)):
                for j in range(1, len(pos)):
                    if i == j:
                        continue
                    d = pos[j] - pos[i]
                    arrivo = math.atan2(d[1], d[0]) if np.hypot(d[0], d[1]) > 0.3 else amb.yaw
                    C[i, j] += w_yaw * abs(differenza(cand[j - 1]['yaw'], arrivo)) / amb.par.vel_imbardata
        n = len(C)
        if n <= 2:
            return int(scelti[0])
        resto, o = set(range(1, n)), [0]
        while resto:
            j = min(resto, key=lambda k: C[o[-1], k])
            o.append(j)
            resto.remove(j)

        def costo(o):
            return sum(C[o[i], o[(i + 1) % n]] for i in range(n))

        migliore = costo(o)
        for _ in range(20):
            migliorato = False
            for i in range(1, n - 1):
                for j in range(i + 1, n):
                    nuovo = o[:i] + o[i:j + 1][::-1] + o[j + 1:]
                    c = costo(nuovo)
                    if c < migliore - 1e-9:
                        o, migliore, migliorato = nuovo, c, True
            if not migliorato:
                break
        return int(scelti[o[1] - 1])
    return f


def un_caso(arg):
    variante, mondo = arg
    import mondi
    from ambiente import Ambiente
    from maestri import episodio, maestro_atsp, tempo_a
    p, w_yaw = parametri(variante)
    m = mondi.da_gazebo(mondo) if not mondo.startswith('ufficio_') else \
        mondi.genera_ufficio(np.random.default_rng(int(mondo.split('_')[1])))
    scelta = lambda amb: maestro_atsp(amb, w_yaw=w_yaw or 0.0, ritorno=p.ritorno)
    amb = Ambiente(m, p, 0)
    r = episodio(amb, scelta)
    # rientro alla partenza a fine esplorazione (la missione vera lo fa sempre)
    from nucleo_esplorazione import Esplorazione
    D = Esplorazione.dijkstra(amb.libero, m.origine[:2], m.ris, list(m.partenza[:2]))
    cel = m.cella(amb.pos)
    rientro = D[cel[0], cel[1]] / p.vel if math.isfinite(D[cel[0], cel[1]]) else 0.0
    return variante, mondo, tempo_a(r['storia'], 97.0), r['tempo'] + rientro, r['foto'], r['percorso'], r['giri']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--varianti', default='base,yaw1,viste10,cop5')
    ap.add_argument('--casuali', type=int, default=6)
    ap.add_argument('--mondi', default='cubicle_office,office_small',
                    help='mondi di Gazebo (gli uffici a caso si aggiungono con --casuali)')
    ap.add_argument('--processi', type=int, default=16)
    a = ap.parse_args()
    varianti = a.varianti.split(',')
    mondi_ = a.mondi.split(',') + [f'ufficio_{900000 + s}' for s in range(a.casuali)]
    casi = [(v, m) for v in varianti for m in mondi_]
    with Pool(a.processi) as pool:
        ris = pool.map(un_caso, casi)
    base = {m: r for v, m, *r in ris if v == varianti[0]}
    print(f'{"variante":16s} {"97% (s)":>8s} {"fine+rientro":>12s} {"foto":>6s} {"percorso":>8s} {"giri":>5s}   '
          f'{"97% / " + varianti[0]:>14s}  dettaglio cubicle / office_small')
    for v in varianti:
        r = [x for x in ris if x[0] == v]
        t97 = [x[2] for x in r if x[2] is not None]
        rapp = [x[2] / base[x[1]][0] for x in r if x[2] and base[x[1]][0]]
        det = ' / '.join(f'{x[2]:.0f}' if x[2] else '-' for x in r if x[1] in ('cubicle_office', 'office_small'))
        print(f'{v:16s} {np.mean(t97):8.0f} {np.mean([x[3] for x in r]):12.0f} {np.mean([x[4] for x in r]):5.1f}% '
              f'{np.mean([x[5] for x in r]):7.0f} m {np.mean([x[6] for x in r]):5.1f}   {np.mean(rapp):14.3f}  {det}'
              f'   (97% mai raggiunto: {sum(x[2] is None for x in r)})')


if __name__ == '__main__':
    main()
