#!/usr/bin/env python3
"""CONTROLLO DELLE POSE DELLE FOTO (19 dicembre 2026, l'utente: "fai un controllo sulle pose. se si discostano
di molto scarti quelle foto e basta"). Nel parco 1345 141 foto su 21054 avevano la posa sbagliata di oltre 20 cm
contro la verita' di Gazebo (fino a 2.1 m), a raffiche di 0.1-0.9 s: la posa della foto restava indietro e poi
saltava in avanti, oppure la stima di FAST-LIO usciva di strada per un secondo (scansioni comprese). La stima di
PX4 (EKF2: FAST-LIO piu' la IMU, coi salti scartati) restava entro 5-6 cm dal vero. Qui la posa di ogni foto
(p_corpo, all'istante che descrive) si confronta con un riferimento indipendente:
  1. la stima di PX4 nel registro della run (rel_ulog_1_<drone-1>.ulg, vehicle_local_position, NED -> ENU),
     sugli stessi tempi (in simulazione il tempo simulato), traslata sulle foto (mediana);
  2. senza registro (o se non si allinea, o senza pyulog come nel Python di colora_gpu.py): il percorso del
     sensore nelle scansioni (grezzi/scansioni.npz, SCANSIONI=1), sullo stesso orologio delle foto.
Distanza ORIZZONTALE (sul drone vero la quota di PX4 viene dal barometro). Oltre --soglia la foto si scarta da
tutte le mappe: superficie con texture, nuvola colorata (colora_gpu.py, postproduzione.py) e gemelli.
Parco 1345 contro la verita', soglia 10 cm: con PX4 240 foto scartate (1.1%), 132 delle 141 sbagliate di oltre
20 cm (210 delle 273 oltre 10 cm) e nessuna di quelle giuste entro 5 cm; fra le tenute l'errore massimo scende da
214 a 22 cm. Con le scansioni 154 scartate, 113 delle 141, 5 giuste; tenute fino a 102 cm. Piu' del 10% delle
foto oltre la soglia: riferimento sospetto, non si scarta niente (avviso).
Scrive <run>/postproduzione/pose_scartate.json, che gli altri programmi leggono (se manca lo calcolano);
mappe_finali.py lo rifa' all'inizio.

Uso: controllo_pose.py <run> [--soglia 0.10]
"""
import argparse
import json
import os

import numpy as np

SOGLIA = 0.10          # m in orizzontale: "di molto" contro i ~2 cm normali (mediana del parco 1345)
MAX_FRAZIONE = 0.10    # oltre: riferimento sospetto, nessuna foto scartata
FILE = os.path.join('postproduzione', 'pose_scartate.json')


def rot(q):
    """Quaternione wxyz -> matrice (ricostruisci_mappa.quat_to_rot, qui senza importare Open3D)."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def ritardo(tele):
    """La posa salvata con la foto descrive l'istante 'tempo' - ritardo (come ricostruisci_mappa.pose_allo_scatto:
    0.02 - odom_ritardo, 0.1 s per le foto registrate prima dell'11 dicembre; drone vero 0)."""
    if not tele or tele.get('reale', False):
        return 0.0
    return 0.02 - tele['odom_ritardo'] if 'odom_ritardo' in tele else 0.1


def stima_px4(run, drone):
    """(tempi, posizioni ENU) della stima di PX4 del drone, o None."""
    percorso = os.path.join(run, f'rel_ulog_1_{drone - 1}.ulg')
    if not os.path.exists(percorso):
        return None
    try:
        from pyulog import ULog
        d = ULog(percorso, ['vehicle_local_position']).data_list[0].data
    except Exception:  # noqa: BLE001 - niente pyulog, registro troncato o senza la stima
        return None
    return d['timestamp'] / 1e6, np.c_[d['y'], d['x'], -d['z']].astype(float)


def scarti(p, t, rt, rp):
    """Distanza orizzontale di ogni posa dal riferimento all'istante t, tolta la traslazione fra le terne (mediana,
    rifatta sul 90% piu' vicino); nan fuori dal tratto coperto dal riferimento."""
    o = np.argsort(rt)
    rt, rp = rt[o], rp[o]
    s = np.full(len(t), np.nan)
    dentro = (t >= rt[0]) & (t <= rt[-1])
    if dentro.sum() < 10:
        return s
    d = p[:, :2] - np.c_[np.interp(t, rt, rp[:, 0]), np.interp(t, rt, rp[:, 1])]
    e = np.linalg.norm(d - np.median(d[dentro], 0), axis=1)
    vicine = dentro & (e <= np.percentile(e[dentro], 90))
    s[dentro] = np.linalg.norm(d[dentro] - np.median(d[vicine], 0), axis=1)
    return s


def allineato(s):
    """Il riferimento copre le foto (90%) e combacia con le pose giuste (scarto mediano entro 5 cm)?"""
    return np.isfinite(s).mean() >= 0.9 and np.nanmedian(s) <= 0.05


def calcola(run, soglia=SOGLIA):
    """Controlla le pose di grezzi/fotogrammi/pose.json: il contenuto di pose_scartate.json."""
    pose = os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')
    dati = json.load(open(pose)) if os.path.exists(pose) else {'fotogrammi': []}
    tele = dati.get('telecamera') or {}
    foto = [f for f in dati['fotogrammi'] if all(k in f for k in ('p_corpo', 'q_corpo', 'tempo'))]
    out = {'soglia_m': soglia, 'foto': len(dati['fotogrammi']), 'controllate': 0, 'riferimenti': {}, 'scartate': {}}
    if soglia <= 0 or not foto:
        return out
    off = np.asarray(tele.get('lidar_offset', [0.0, 0.0, 0.0]), float)
    scansioni = os.path.join(run, 'grezzi', 'scansioni.npz')
    for drone in sorted({f.get('drone', 1) for f in foto}):
        ff = [f for f in foto if f.get('drone', 1) == drone]
        t = np.array([f['tempo'] for f in ff]) - ritardo(tele)
        p = np.array([f['p_corpo'] for f in ff], float)
        s, nome = None, None
        rif = stima_px4(run, drone)
        if rif is not None:
            s, nome = scarti(p, t, *rif), f'stima di PX4 (rel_ulog_1_{drone - 1}.ulg)'
        if (s is None or not allineato(s)) and drone == 1 and os.path.exists(scansioni):
            z = np.load(scansioni)
            # il sensore come in registra_mappa.on_cloud: col drone vero in p + offset, in simulazione ruotato
            sens = p + (off if tele.get('reale', False)
                        else np.einsum('nij,j->ni', np.array([rot(f['q_corpo']) for f in ff]), off))
            s, nome = scarti(sens, t, z['tempi'].astype(float), z['sensori'].astype(float)), \
                'percorso del lidar (grezzi/scansioni.npz)'
        if s is None or not allineato(s):
            out['riferimenti'][str(drone)] = None
            continue
        via = s > soglia                                       # nan (fuori dal riferimento): tenute
        r = {'nome': nome, 'scarto_mediano_m': round(float(np.nanmedian(s)), 4), 'oltre_soglia': int(via.sum())}
        out['riferimenti'][str(drone)] = r
        out['controllate'] += int(np.isfinite(s).sum())
        if via.mean() > MAX_FRAZIONE:
            r['sospetto'] = True
            continue
        out['scartate'].update({f['file']: round(float(x), 3) for f, x, v in zip(ff, s, via) if v})
    return out


def riassunto(d):
    rif = [r for r in d['riferimenti'].values() if r]
    if d['soglia_m'] <= 0:
        return '[pose] controllo delle pose delle foto spento (soglia 0)'
    if not d['riferimenti']:
        return f'[pose] nessuna foto con la posa da controllare ({d["foto"]} foto)'
    if not rif:
        return '[pose] ATTENZIONE: nessun riferimento per controllare le pose delle foto (ne\' registro di PX4 ne\' scansioni)'
    testo = (f'[pose] {len(d["scartate"])} foto scartate su {d["foto"]} ({100 * len(d["scartate"]) / max(d["foto"], 1):.2f}%): '
             f'posa a oltre {100 * d["soglia_m"]:.0f} cm dal riferimento, ' + ', '.join(
                 f'{r["nome"]} (scarto mediano {100 * r["scarto_mediano_m"]:.1f} cm)' for r in rif))
    if any(r.get('sospetto') for r in rif):
        testo += f'; ATTENZIONE: oltre il {100 * MAX_FRAZIONE:.0f}% fuori soglia, riferimento sospetto: nessuna scartata'
    return testo


def scartate(run, soglia=None, rifai=False):
    """File delle foto da scartare (insieme). Legge <run>/postproduzione/pose_scartate.json; lo calcola e lo scrive se
    manca, con rifai, o se chiesto con una soglia diversa da quella del file."""
    percorso = os.path.join(run, FILE)
    d = None
    if not rifai and os.path.exists(percorso):
        d = json.load(open(percorso))
        if soglia is not None and abs(d.get('soglia_m', -1.0) - soglia) > 1e-9:
            d = None
    if d is None:
        d = calcola(run, SOGLIA if soglia is None else soglia)
        os.makedirs(os.path.dirname(percorso), exist_ok=True)
        json.dump(d, open(percorso, 'w'), indent=1)
    print(riassunto(d), flush=True)
    return set(d['scartate'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--soglia', type=float, default=SOGLIA, help='m in orizzontale (0 = nessun controllo)')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    scartate(run, a.soglia, rifai=True)
    d = json.load(open(os.path.join(run, FILE)))
    peggiori = sorted(d['scartate'].items(), key=lambda x: -x[1])[:10]
    if peggiori:
        print('[pose] le piu\' lontane: ' + ', '.join(f'{f} {100 * x:.0f} cm' for f, x in peggiori), flush=True)


if __name__ == '__main__':
    main()
