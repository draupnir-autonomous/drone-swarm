#!/usr/bin/env python3
"""CONFRONTO FRA I DATI DI BORDO E QUELLI RIFATTI SUL PC (15 dicembre 2026, fase 1 di PIANO_DRONE_PC.md).

<volo> e' la run della missione (registra_mappa.py in volo), <pc> quella che dal_volo.sh ha rifatto dalla sola
registrazione del volo. Criterio della fase 1: stesse foto, stesse pose, stesse scansioni, stesse mappe e
stessi gemelli. Confronta:
  - foto: quante, quali (per istante di scatto), se i JPEG sono identici (byte per byte, su un campione) e di
    quanto differiscono le pose della telecamera (posizione in cm, rotazione in gradi);
  - scansioni (scansioni.npz): quante, quanti punti, posizione del sensore alle stesse scansioni;
  - risultati, se ci sono in entrambe: copertura e texture delle mappe (postproduzione/riepilogo.json) e i
    gemelli (gemelli/*/scheda.json: forma, superficie coperta, foto usate).
Scrive <pc>/dal_volo/confronto.json.

Uso: confronta_voli.py <volo> <pc> [--campione 200]
"""
import argparse
import glob
import json
import os

import numpy as np


def foto(run):
    d = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    return {round(f['tempo'], 3): f for f in d['fotogrammi'] if 'tempo' in f}


def angolo(R1, R2):
    c = (np.trace(np.asarray(R1).T @ np.asarray(R2)) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def stessi_byte(a, b):
    with open(a, 'rb') as fa, open(b, 'rb') as fb:
        return fa.read() == fb.read()


def confronta_foto(volo, pc, campione):
    fv, fp = foto(volo), foto(pc)
    comuni = sorted(set(fv) & set(fp))
    r = {'volo': len(fv), 'pc': len(fp), 'comuni': len(comuni),
         'solo_volo': len(set(fv) - set(fp)), 'solo_pc': len(set(fp) - set(fv))}
    if not comuni:
        return r
    dp = np.array([100 * np.linalg.norm(np.subtract(fv[t]['t'], fp[t]['t'])) for t in comuni])
    da = np.array([angolo(fv[t]['R'], fp[t]['R']) for t in comuni])
    r.update({'posizione_cm_mediana': round(float(np.median(dp)), 2), 'posizione_cm_p95': round(float(np.percentile(dp, 95)), 2),
              'posizione_cm_max': round(float(dp.max()), 2), 'rotazione_gradi_mediana': round(float(np.median(da)), 3),
              'rotazione_gradi_p95': round(float(np.percentile(da, 95)), 3), 'rotazione_gradi_max': round(float(da.max()), 3)})
    scelte = [comuni[i] for i in np.linspace(0, len(comuni) - 1, min(campione, len(comuni))).astype(int)]
    uguali = sum(stessi_byte(os.path.join(volo, 'grezzi', 'fotogrammi', fv[t]['file']),
                             os.path.join(pc, 'grezzi', 'fotogrammi', fp[t]['file'])) for t in scelte)
    r['jpeg_identici'] = f'{uguali}/{len(scelte)}'
    isp_v = sum('ispezione' in f for f in fv.values())
    isp_p = sum('ispezione' in f for f in fp.values())
    r['foto_ispezione'] = {'volo': isp_v, 'pc': isp_p}
    return r


def confronta_scansioni(volo, pc):
    pv, pp = (os.path.join(x, 'grezzi', 'scansioni.npz') for x in (volo, pc))
    if not (os.path.exists(pv) and os.path.exists(pp)):
        return None
    zv, zp = np.load(pv), np.load(pp)
    r = {'scansioni': {'volo': int(len(zv['tempi'])), 'pc': int(len(zp['tempi']))},
         'punti': {'volo': int(len(zv['punti'])), 'pc': int(len(zp['punti']))}}
    tv = {round(float(t), 3): i for i, t in enumerate(zv['tempi'])}
    coppie = [(tv[round(float(t), 3)], j) for j, t in enumerate(zp['tempi']) if round(float(t), 3) in tv]
    if coppie:
        i, j = np.array(coppie).T
        d = 100 * np.linalg.norm(zv['sensori'][i] - zp['sensori'][j], axis=1)
        r['sensore_cm'] = {'comuni': len(coppie), 'mediana': round(float(np.median(d)), 2),
                           'p95': round(float(np.percentile(d, 95)), 2), 'max': round(float(d.max()), 2)}
    return r


def confronta_risultati(volo, pc):
    r = {}
    rv, rp = (os.path.join(x, 'postproduzione', 'riepilogo.json') for x in (volo, pc))
    if os.path.exists(rv) and os.path.exists(rp):
        r['mappe'] = {'volo': json.load(open(rv)), 'pc': json.load(open(rp))}
    gemelli = {}
    for s in sorted(glob.glob(os.path.join(pc, 'gemelli', '*', 'scheda.json'))):
        nome = os.path.basename(os.path.dirname(s))
        sv = os.path.join(volo, 'gemelli', nome, 'scheda.json')
        if not os.path.exists(sv):
            continue
        g = {}
        for chi, p in (('volo', sv), ('pc', s)):
            d = json.load(open(p))
            f = d.get('fedelta') or {}
            g[chi] = {'foto_usate': d.get('foto_usate'), 'area_m2': d.get('area_m2'),
                      'forma_mediana_cm': f.get('forma_mediana_cm'), 'forma_p95_cm': f.get('forma_p95_cm'),
                      'visibile_coperta_entro_2cm': f.get('visibile_coperta_entro_2cm')}
        gemelli[nome] = g
    if gemelli:
        r['gemelli'] = gemelli
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('volo')
    ap.add_argument('pc')
    ap.add_argument('--campione', type=int, default=200, help='coppie di foto confrontate byte per byte')
    a = ap.parse_args()
    volo, pc = a.volo.rstrip('/'), a.pc.rstrip('/')
    esito = {'foto': confronta_foto(volo, pc, a.campione), 'scansioni': confronta_scansioni(volo, pc),
             **confronta_risultati(volo, pc)}
    f = esito['foto']
    print(f"foto: volo {f['volo']}, PC {f['pc']}, stesse foto {f['comuni']} (solo in volo {f['solo_volo']}, "
          f"solo sul PC {f['solo_pc']})")
    if f['comuni']:
        print(f"  pose della telecamera, PC contro volo: {f['posizione_cm_mediana']} cm mediana, {f['posizione_cm_p95']} "
              f"al 95%, {f['posizione_cm_max']} max; {f['rotazione_gradi_mediana']} gradi mediana, "
              f"{f['rotazione_gradi_p95']} al 95%, {f['rotazione_gradi_max']} max")
        print(f"  JPEG identici byte per byte: {f['jpeg_identici']}; foto d'ispezione: {f['foto_ispezione']}")
    s = esito['scansioni']
    if s:
        print(f"scansioni: volo {s['scansioni']['volo']}, PC {s['scansioni']['pc']}; punti: volo {s['punti']['volo']}, "
              f"PC {s['punti']['pc']}")
        if 'sensore_cm' in s:
            c = s['sensore_cm']
            print(f"  posizione del sensore alle stesse scansioni ({c['comuni']}): {c['mediana']} cm mediana, "
                  f"{c['p95']} al 95%, {c['max']} max")
    for nome, g in esito.get('gemelli', {}).items():
        print(f"gemello {nome}: " + '; '.join(f"{chi} forma {v['forma_mediana_cm']}/{v['forma_p95_cm']} cm, coperta "
                                              f"{v['visibile_coperta_entro_2cm']}, {v['foto_usate']} foto"
                                              for chi, v in g.items()))
    os.makedirs(os.path.join(pc, 'dal_volo'), exist_ok=True)
    json.dump(esito, open(os.path.join(pc, 'dal_volo', 'confronto.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
