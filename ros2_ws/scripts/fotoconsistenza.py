#!/usr/bin/env python3
"""FOTOCONSISTENZA DEL GEMELLO (15 dicembre 2026): quanto la superficie con texture riproduce le foto VERE.
Per un campione di foto d'ispezione dell'oggetto (pose.json, 'ispezione' = id) il gemello (superficie.obj,
senza luci) si disegna dalla posa e con gli intrinseci della foto (disegno_esatto.py: il disegno di Open3D
altera i colori) e si confronta con la foto sui pixel dove il gemello c'e': errore medio assoluto (0-255) e
PSNR (dB, piu' alto = piu' fedele). Le foto con
--escluse (una ogni N, quelle che gemello_digitale.py --escludi_ogni N ha tenuto fuori dalla texture) sono
il confronto onesto: viste che la texture non ha mai usato.

Uso: fotoconsistenza.py <run> <id_oggetto> [--cartella <run>/gemelli/<id>_<classe>] [--campioni 24]
                         [--escludi_ogni 0] [--lato 960]
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
from PIL import Image

QUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, QUI)
from controllo_pose import scartate  # noqa: E402
from disegno_esatto import Disegno  # noqa: E402
from ricostruisci_mappa import pose_allo_scatto  # noqa: E402

# Terna della telecamera del progetto: x avanti, y sinistra, z su (Gazebo). Open3D: x destra, y giu', z avanti.
DA_NOSTRA_A_O3D = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def estrinseca(f):
    """Mondo -> telecamera Open3D (4x4) dalla posa della foto (t, R: colonne = assi della telecamera)."""
    R = np.asarray(f['R'])
    t = np.asarray(f['t'])
    E = np.eye(4)
    E[:3, :3] = DA_NOSTRA_A_O3D @ R.T
    E[:3, 3] = -E[:3, :3] @ t
    return E


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('oggetto', type=int)
    ap.add_argument('--cartella', default=None)
    ap.add_argument('--campioni', type=int, default=24)
    ap.add_argument('--escludi_ogni', type=int, default=0,
                    help='solo le foto d\'ispezione che gemello_digitale.py --escludi_ogni ha tenuto fuori')
    ap.add_argument('--lato', type=int, default=960, help='larghezza del confronto in pixel')
    ap.add_argument('--pose_raffinate', default=None, help='pose raffinate delle foto (raffina_pose_foto.py)')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    cartella = a.cartella or glob.glob(os.path.join(run, 'gemelli', f'{a.oggetto:02d}_*'))[0]
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    # le stesse foto del gemello (gemello_digitale.texture): via quelle con la posa sbagliata, cosi' le escluse
    # (una ogni N fra quelle d'ispezione) restano le stesse
    via = scartate(run)
    info, _ = pose_allo_scatto([f for f in dati['fotogrammi'] if f['file'] not in via], dati.get('telecamera'))
    if a.pose_raffinate:
        from gemello_digitale import applica_pose
        info, _ = applica_pose(info, a.pose_raffinate.replace('{cartella}', cartella))
    isp = [i for i, f in enumerate(info) if f.get('ispezione') == a.oggetto]
    if a.escludi_ogni > 1:
        isp = [i for k, i in enumerate(isp) if k % a.escludi_ogni == a.escludi_ogni // 2]
    if not isp:
        sys.exit(f'[fotoconsistenza] nessuna foto d\'ispezione dell\'oggetto {a.oggetto}')
    scelte = [isp[int(k)] for k in np.linspace(0, len(isp) - 1, min(a.campioni, len(isp)))]
    disegno = Disegno(os.path.join(cartella, 'superficie.obj'))
    f0 = info[scelte[0]]
    W = a.lato
    H = int(round(W * f0['h'] / f0['w']))
    s = W / f0['w']
    errori, psnr, copertura = [], [], []
    for i in scelte:
        f = info[i]
        K = np.array([[f['fx'] * s, 0, f['cx'] * s], [0, f['fy'] * s, f['cy'] * s], [0, 0, 1]])
        img, dentro, _ = disegno.disegna(K, estrinseca(f), W, H)
        img = img.astype(np.float32)
        if dentro.sum() < 500:
            continue
        foto = np.asarray(Image.open(os.path.join(run, 'grezzi', 'fotogrammi', f['file'])).convert('RGB')
                          .resize((W, H), Image.BILINEAR)).astype(np.float32)
        d = np.abs(img[dentro] - foto[dentro])
        mse = float(np.mean(d ** 2))
        errori.append(float(d.mean()))
        psnr.append(10 * np.log10(255.0 ** 2 / max(mse, 1e-6)))
        copertura.append(float(dentro.mean()))
    if not errori:
        sys.exit('[fotoconsistenza] il gemello non compare in nessuna delle foto scelte')
    ris = {'foto': len(errori), 'errore_medio': round(float(np.mean(errori)), 2),
           'psnr_db': round(float(np.mean(psnr)), 2), 'frazione_immagine': round(float(np.mean(copertura)), 3),
           'escluse': a.escludi_ogni > 1}
    print(f'[fotoconsistenza] {os.path.basename(cartella)}: {ris["foto"]} foto, errore medio '
          f'{ris["errore_medio"]}/255, PSNR {ris["psnr_db"]} dB', flush=True)
    sch = os.path.join(cartella, 'scheda.json')
    if os.path.exists(sch):
        d = json.load(open(sch))
        d['fotoconsistenza'] = ris
        json.dump(d, open(sch, 'w'), indent=1)
    sys.stdout.flush()


if __name__ == '__main__':
    main()
