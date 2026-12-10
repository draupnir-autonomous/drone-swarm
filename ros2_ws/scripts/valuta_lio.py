#!/usr/bin/env python3
"""ERRORE 3D DI UNA STIMA DI FAST-LIO CONTRO LA VERITA' DEL SIMULATORE (9 dicembre 2026).

confronta_stima.py misura la stima come arriva a PX4 (vehicle_visual_odometry, posa del corpo,
tempi d'arrivo); qui si misura la stima di FAST-LIO stessa, coi tempi delle scansioni: quella
registrata nella bag della missione (BAG_LIO=1) o quella di un rigioco (rigioca_fastlio.py), cosi'
le varianti di FAST-LIO si confrontano sullo stesso volo e alla stessa scala del centimetro.

Verita': posizione e assetto veri del corpo dal registro di PX4 (vehicle_local_position_groundtruth,
vehicle_attitude_groundtruth, 50 Hz), portati al centro del SENSORE col montaggio del lidar
(--montaggio, di serie quello del modello x500_mid360: 0.17 avanti, 0.01 su). FAST-LIO stima la
posa del sensore nella terna del mondo che nasce all'avvio: il corpo a terra, supposto in piano
(mapping.rot_iniziale), con l'origine nel sensore.

Tre misure, in volo (dal decollo all'appoggio):
  - ASSOLUTO: la terna di FAST-LIO messa su quella vera con la posizione e l'imbardata all'avvio,
    e nient'altro (come la usano i ponti verso PX4): contiene ogni deriva e ogni inclinazione;
  - FORMA: dopo il miglior allineamento rigido (6 gradi di liberta') su tutto il volo: quanto la
    traiettoria stimata e' deformata, tolto cio' che nasce all'avvio;
  - 10 s: dopo l'allineamento rigido di ogni finestra di 10 s: l'errore locale (rumore, salti).
I tempi della bag (simulatore) e del registro di PX4 differiscono di uno scarto costante: si
cerca sul decollo e poi si affina minimizzando l'errore (passi di 2 ms).

Uso: valuta_lio.py <cartella run> [stima.csv ...]   (senza csv: la stima registrata nella bag)
     --montaggio 0.17,0,0.01
"""
import glob
import os
import sys

import numpy as np

MONTAGGIO = (0.17, 0.0, 0.01)


def matrici_q(q):
    """Matrici di rotazione da quaternioni (w, x, y, z) per riga."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - w * z); R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y); R[:, 2, 1] = 2 * (y * z + w * x); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def kabsch(A, B):
    """R, t che minimizzano |R A + t - B| (righe = punti)."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def verita(cartella, montaggio=MONTAGGIO):
    """(tempi PX4 in s, posizione vera del sensore ENU, rotazione vera corpo FLU -> ENU)."""
    from pyulog import ULog
    ulg = sorted(glob.glob(os.path.join(cartella, 'rel_ulog_*.ulg')))
    if not ulg:
        return None
    u = ULog(ulg[0], ['vehicle_local_position_groundtruth', 'vehicle_attitude_groundtruth'])
    d = {m.name: m.data for m in u.data_list}
    g, a = d.get('vehicle_local_position_groundtruth'), d.get('vehicle_attitude_groundtruth')
    if g is None or a is None:
        return None
    t = g['timestamp'] / 1e6
    p = np.c_[g['y'], g['x'], -g['z']].astype(float)              # NED -> ENU
    ta = a['timestamp'] / 1e6
    Rned = matrici_q(np.c_[a['q[0]'], a['q[1]'], a['q[2]'], a['q[3]']].astype(float))
    T = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])             # NED -> ENU
    D = np.diag([1.0, -1, -1])                                      # FLU -> FRD
    Renu = T @ Rned @ D
    j = np.clip(np.searchsorted(ta, t), 0, len(ta) - 1)
    Renu = Renu[j]
    ps = p + Renu @ np.asarray(montaggio, float)
    return t, ps, Renu


def errore(cartella, stima, montaggio=MONTAGGIO, ver=None):
    """Errori della stima (array t, x, y, z, qw, qx, qy, qz coi tempi della bag) contro la verita'.
    Ritorna un dizionario (metri) o None."""
    ver = ver or verita(cartella, montaggio)
    if ver is None or len(stima) < 50:
        return None
    tv, pv, Rv = ver
    ts, ps = stima[:, 0], stima[:, 1:4]
    # decollo: primo istante a piu' di 0.3 m sopra la quota iniziale, in entrambe
    kv, ks = np.argmax(pv[:, 2] > pv[0, 2] + 0.3), np.argmax(ps[:, 2] > ps[0, 2] + 0.3)
    if pv[kv, 2] <= pv[0, 2] + 0.3 or ps[ks, 2] <= ps[0, 2] + 0.3:
        return None
    scarto0 = tv[kv] - ts[ks]
    # appoggio: ultimo istante a piu' di 0.3 m (nella verita')
    kf = len(pv) - 1 - np.argmax(pv[::-1, 2] > pv[0, 2] + 0.3)
    # avvio: la stima a terra prima del decollo (ultimo secondo) e la verita' allo stesso istante
    fermo = (ts > ts[ks] - 3.0) & (ts < ts[ks] - 1.0)
    if fermo.sum() < 3:
        fermo = ts < ts[ks]

    def allinea(scarto):
        i0 = np.searchsorted(tv, ts[fermo].mean() + scarto)
        i0 = min(max(i0, 0), len(tv) - 1)
        R0 = Rv[i0]
        yaw0 = np.arctan2(R0[1, 0], R0[0, 0])
        Rz = np.array([[np.cos(yaw0), -np.sin(yaw0), 0], [np.sin(yaw0), np.cos(yaw0), 0], [0, 0, 1]])
        p0s = ps[fermo].mean(0)
        volo = (ts + scarto > tv[kv]) & (ts + scarto < tv[kf])
        vera = np.c_[[np.interp(ts[volo] + scarto, tv, pv[:, k]) for k in range(3)]].T
        stim = (ps[volo] - p0s) @ Rz.T + pv[i0]
        return volo, vera, stim

    # scarto dei tempi: decollo, poi minimo dell'errore orizzontale (la forma, non l'avvio)
    migliore = None
    for passo, ampiezza in ((0.02, 1.0), (0.002, 0.03)):
        centro = scarto0 if migliore is None else migliore[1]
        for s in np.arange(centro - ampiezza, centro + ampiezza + 1e-9, passo):
            volo, vera, stim = allinea(s)
            if volo.sum() < 50:
                continue
            R, t = kabsch(stim, vera)
            c = np.median(np.linalg.norm(stim @ R.T + t - vera, axis=1))
            if migliore is None or c < migliore[0]:
                migliore = (c, s)
    if migliore is None:
        return None
    scarto = migliore[1]
    volo, vera, stim = allinea(scarto)
    e_ass = stim - vera
    R, t = kabsch(stim, vera)
    e_forma = stim @ R.T + t - vera
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    tvolo = ts[volo]
    loc = []
    for a0 in np.arange(tvolo[0], tvolo[-1] - 10.0, 5.0):
        k = (tvolo >= a0) & (tvolo < a0 + 10.0)
        if k.sum() < 30:
            continue
        Rk, tk = kabsch(stim[k], vera[k])
        loc.append(np.linalg.norm(stim[k] @ Rk.T + tk - vera[k], axis=1))
    loc = np.concatenate(loc) if loc else np.zeros(1)
    xy_a, z_a = np.hypot(e_ass[:, 0], e_ass[:, 1]), np.abs(e_ass[:, 2])
    xy_f, z_f = np.hypot(e_forma[:, 0], e_forma[:, 1]), np.abs(e_forma[:, 2])
    return dict(n=int(volo.sum()), volo_s=float(tvolo[-1] - tvolo[0]), scarto=float(scarto),
                xy_med=np.median(xy_a), xy_p95=np.percentile(xy_a, 95), z_med=np.median(z_a),
                z_p95=np.percentile(z_a, 95), fine=float(np.linalg.norm(e_ass[-1])),
                fxy_med=np.median(xy_f), fxy_p95=np.percentile(xy_f, 95), fz_med=np.median(z_f),
                fz_p95=np.percentile(z_f, 95), rot_forma=float(ang),
                loc_med=np.median(loc), loc_p95=np.percentile(loc, 95))


def riga(nome, r):
    if r is None:
        return f'{nome:30s} confronto non riuscito'
    return (f'{nome:30s} {r["volo_s"]:4.0f}s | assoluto xy {100 * r["xy_med"]:4.1f} ({100 * r["xy_p95"]:4.1f}) '
            f'z {100 * r["z_med"]:4.1f} ({100 * r["z_p95"]:4.1f}) fine {100 * r["fine"]:4.1f} | forma xy '
            f'{100 * r["fxy_med"]:4.1f} ({100 * r["fxy_p95"]:4.1f}) z {100 * r["fz_med"]:4.1f} ({100 * r["fz_p95"]:4.1f}) '
            f'rot {r["rot_forma"]:.2f} gr | 10 s {100 * r["loc_med"]:4.1f} ({100 * r["loc_p95"]:4.1f})  [cm, mediana (p95)]')


def main():
    args = sys.argv[1:]
    montaggio = MONTAGGIO
    if '--montaggio' in args:
        k = args.index('--montaggio')
        montaggio = tuple(float(v) for v in args[k + 1].split(','))
        del args[k:k + 2]
    if not args:
        sys.exit(__doc__)
    cartella, csv = args[0], args[1:]
    ver = verita(cartella, montaggio)
    if ver is None:
        sys.exit('verita\' mancante nel registro di PX4')
    if not csv:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from rigioca_fastlio import leggi_odometria_bag, ODOM
        rif = os.path.join(cartella, 'rel_bag_lio.txt')
        bag = open(rif).read().strip() if os.path.exists(rif) else cartella
        print(riga('stima registrata', errore(cartella, leggi_odometria_bag(bag, ODOM), montaggio, ver)))
    for f in csv:
        print(riga(os.path.splitext(os.path.basename(f))[0], errore(cartella, np.loadtxt(f, delimiter=',', skiprows=1), montaggio, ver)))


if __name__ == '__main__':
    main()
