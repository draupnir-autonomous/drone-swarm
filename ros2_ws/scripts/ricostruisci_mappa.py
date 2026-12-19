#!/usr/bin/env python3
"""MAPPA REALISTICA: superficie 3D continua e colorata dell'ambiente esplorato.

Parte dalla cartella prodotta da registra_mappa.py durante il volo:
  1. geometria: i punti lidar accumulati a 2 cm (gia' posati con la posa del loro
     istante) diventano una superficie continua con la ricostruzione di Poisson.
     Le normali sono orientate verso il lato da cui il lidar ha visto ogni punto,
     cioe' verso lo spazio libero. Le parti che Poisson inventa per chiudere i
     buchi (zone mai viste) si tagliano via: si tengono solo i triangoli a pochi
     centimetri da un punto misurato;
  2. colore: ogni vertice viene proiettato nei fotogrammi chiave della
     telecamera di bordo e prende il colore medio dei fotogrammi da cui e'
     DAVVERO visibile (controllo di occlusione con un raggio dalla telecamera al
     vertice contro la superficie stessa). I vertici che la telecamera non ha mai
     visto restano grigi;
  3. uscite: mappa_realistica.ply (superficie colorata), nuvola_colorata.ply
     (punti colorati), anteprime PNG (dall'alto e in prospettiva).

Uso: ricostruisci_mappa.py [cartella] [--depth 9] [--max_triangoli 1500000]

DRONE VERO (novembre 2026): i fotogrammi della webcam (registra_mappa.py --reale) dicono in
pose.json con quali misure e' stata calcolata la posa della telecamera; la maschera delle eliche
(modello simulato) non si applica. Se dopo il volo i colori risultano spostati, le misure della
webcam si correggono senza rivolare: --cam_pos, --cam_giu, --cam_hfov ricalcolano la posa di
ogni foto dalla posa del drone salvata allo scatto. L'archivio della run tiene punti e foto:
  ricostruisci_mappa.py risultati_prova/<run>/rel_mappa3d_1_1 --cam_giu 12 --cam_hfov 48
"""
import argparse
import json
import os
import platform
import sys

import numpy as np
import open3d as o3d


def carica_punti(cartella, min_conteggio):
    d = np.load(os.path.join(cartella, 'punti.npz'))
    m = d['conteggi'] >= min_conteggio
    return d['centri'][m].astype(np.float64), d['direzioni'][m].astype(np.float64)


def superficie(punti, direzioni, depth, taglio, max_triangoli):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(punti))
    # Raggio 15 cm: con 8 cm le superfici viste da lontano (pochi punti) non
    # avevano abbastanza vicini per una normale affidabile.
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.15, max_nn=30))
    n = np.asarray(pc.normals)
    # Normale rivolta verso il lato da cui il punto e' stato osservato.
    capovolgi = np.einsum('ij,ij->i', n, direzioni) < 0
    n[capovolgi] *= -1
    pc.normals = o3d.utility.Vector3dVector(n)
    # Jetson (aarch64, Open3D 0.20): Poisson multi-thread abortiva ogni volta con
    # "Failed to close loop" (FEMTree.IsoSurface) e la mappa 3D non usciva mai. Con
    # un solo thread no. Sul PC x86 resta multi-thread come prima.
    mesh, _densita = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        pc, depth=depth, linear_fit=True,
        n_threads=1 if platform.machine() in ('aarch64', 'arm64') else -1)
    # NIENTE taglio per densita': toglieva il 2% dei vertici meno sostenuti, cioe'
    # proprio le pareti viste da lontano o di sbieco (copertura delle superfici
    # osservabili 93.6% -> 98.1% senza, precisione invariata al 100% entro 15 cm).
    # Le parti inventate le toglie gia' il taglio per distanza qui sotto.
    # Via cio' che Poisson ha inventato: vertici lontani da ogni punto misurato.
    vertici = o3d.geometry.PointCloud(mesh.vertices)
    distanze = np.asarray(vertici.compute_point_cloud_distance(pc))
    mesh.remove_vertices_by_mask(distanze > taglio)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    # LEVIGATURA: il rumore del lidar (1 cm) ricostruito a pochi centimetri
    # rende le pareti "bitorzolute". Taubin appiattisce le superfici senza
    # restringere la forma, a differenza della media semplice.
    mesh = mesh.filter_smooth_taubin(number_of_iterations=10)
    # SEMPLIFICAZIONE: a 2 cm la prima prova aveva 9.2 milioni di triangoli e un
    # file da 354 MB, che il motore di anteprima non riusciva nemmeno a disegnare
    # (immagine nera). Le superfici di un interno sono quasi tutte piane, quindi
    # la decimazione toglie triangoli senza perdere forma.
    if len(mesh.triangles) > max_triangoli:
        mesh = mesh.simplify_quadric_decimation(target_number_of_triangles=max_triangoli)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh, pc


from eliche import (ELICHE_CAM_PITCH, ELICHE_CAM_T, ELICHE_MOZZI, ELICHE_QUOTE,  # noqa: E402,F401
                    ELICHE_RAGGIO, maschera_eliche)


def quat_to_rot(qw, qx, qy, qz):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def ricalcola_pose(info, tele, cam_pos=None, cam_giu=None, cam_hfov=None):
    """Nuova posa e ottica di ogni foto con misure della telecamera corrette dopo il volo, dalla
    posa del drone salvata allo scatto (p_corpo, q_corpo). Stessa formula di
    registra_mappa.posa_telecamera: col drone vero (FAST-LIO) il lidar sta in p + lidar_offset."""
    if any('p_corpo' not in f for f in info):
        sys.exit('[ricostruisci] i fotogrammi non hanno la posa del drone (registrati prima del '
                 'novembre 2026): le misure della telecamera non si possono correggere')
    t_cam = np.array(cam_pos if cam_pos is not None else tele['cam_pos'])
    giu = np.radians(cam_giu if cam_giu is not None else tele['cam_giu_gradi'])
    hfov = np.radians(cam_hfov if cam_hfov is not None else tele['cam_hfov_gradi'])
    off = np.array(tele['lidar_offset'])
    r_giu = np.array([[np.cos(giu), 0, np.sin(giu)], [0, 1, 0], [-np.sin(giu), 0, np.cos(giu)]])
    for f in info:
        p, r = np.array(f['p_corpo']), quat_to_rot(*f['q_corpo'])
        t = p + off + r @ (t_cam - off) if tele['reale'] else p + r @ t_cam
        f['t'], f['R'] = t.tolist(), (r @ r_giu).tolist()
        f['fx'] = f['fy'] = (f['w'] / 2.0) / np.tan(hfov / 2.0)
        f['cx'], f['cy'] = f['w'] / 2.0, f['h'] / 2.0
    print(f'[ricostruisci] pose delle foto ricalcolate: telecamera in {t_cam.tolist()} m, '
          f'{np.degrees(giu):.1f} gradi in giu\', campo {np.degrees(hfov):.1f} gradi', flush=True)
    return info


def slerp_wxyz(q0, q1, s):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + s * (q1 - q0)
    else:
        a = np.arccos(d)
        q = (np.sin((1 - s) * a) * q0 + np.sin(s * a) * q1) / np.sin(a)
    return q / np.linalg.norm(q)


# Ritardo delle pose di odom_world rispetto all'istante che descrivono, in simulazione (misurato l'11
# dicembre 2026; registra_mappa.py --odom_ritardo), e ritardo delle pose delle foto registrate PRIMA:
# l'ultima posa arrivata allo scatto, che in simulazione (webcam e lidar sulla stessa griglia di
# 0.1 s) e' quella della scansione precedente.
ODOM_RITARDO_SIM = 0.02
RITARDO_POSE_VECCHIE_SIM = 0.1


def dirada_ispezione(info, ogni):
    """Le foto della mappa tutte, quelle delle ispezioni degli oggetti (registra_mappa.py: tutti i 30 fps
    durante il giro, 'ispezione' = id) una ogni `ogni` per oggetto. Per le MAPPE (15 dicembre 2026): sono
    viste quasi uguali dello stesso oggetto, ~10 mila in una missione nel parco, e colorare la mappa intera
    con tutte durava ore; i gemelli le usano tutte."""
    if not ogni or ogni < 2:
        return info
    conta = {}
    tenute = []
    for f in info:
        o = f.get('ispezione')
        if o is None:
            tenute.append(f)
            continue
        k = conta.get(o, 0)
        conta[o] = k + 1
        if k % ogni == 0:
            tenute.append(f)
    return tenute


def pose_allo_scatto(info, tele, ritardo=None):
    """Pose delle foto allo SCATTO. Prima dell'11 dicembre 2026 registra_mappa.py dava a ogni foto
    l'ultima posa arrivata, in simulazione quella di 100 ms prima (imbardata sbagliata di 4-5 gradi
    in media contro la verita' di Gazebo, colori sbavati); la run 2026-12-11_0958, registrata con
    --odom_ritardo 0.1 invece di 0.02, ha la posa 80 ms dopo lo scatto. Le pose salvate sono
    campioni della traiettoria agli istanti tempo - ritardo: la posa allo scatto si interpola fra due
    di loro (per drone), poi la telecamera si ricalcola come in ricalcola_pose. Solo simulazione
    (sul drone vero il ritardo vecchio dipendeva dalla fase fra webcam e lidar); run registrate col
    ritardo giusto e foto senza posa del drone: invariate. Ritorna (fotogrammi, ritardo corretto)."""
    if (tele is None or not all(k in tele for k in ('reale', 'cam_pos', 'cam_giu_gradi', 'cam_hfov_gradi',
                                                    'lidar_offset'))
            or any('p_corpo' not in f or 'tempo' not in f for f in info)):
        return info, 0.0
    if ritardo is None:
        if tele['reale']:
            return info, 0.0
        ritardo = (ODOM_RITARDO_SIM - tele['odom_ritardo'] if 'odom_ritardo' in tele
                   else RITARDO_POSE_VECCHIE_SIM)
    if abs(ritardo) < 0.005:
        return info, 0.0
    nuovi = [dict(f) for f in info]
    for d in sorted({f.get('drone', 1) for f in info}):
        idx = sorted((i for i, f in enumerate(info) if f.get('drone', 1) == d), key=lambda i: info[i]['tempo'])
        T = np.array([info[i]['tempo'] for i in idx]) - ritardo     # istanti veri delle pose salvate
        P = np.array([info[i]['p_corpo'] for i in idx])
        Q = np.array([info[i]['q_corpo'] for i in idx])
        for i in idx:
            j = np.searchsorted(T, info[i]['tempo'], side='right') - 1
            if j < 0 or j + 1 >= len(T):
                continue                                          # all'ultima foto resta la sua
            s = (info[i]['tempo'] - T[j]) / max(T[j + 1] - T[j], 1e-6)
            nuovi[i]['p_corpo'] = (P[j] + s * (P[j + 1] - P[j])).tolist()
            nuovi[i]['q_corpo'] = slerp_wxyz(Q[j], Q[j + 1], s).tolist()
    nuovi = ricalcola_pose(nuovi, tele)
    print(f'[ricostruisci] pose delle foto portate allo scatto ({ritardo * 1000:+.0f} ms)', flush=True)
    return nuovi, ritardo


def superficie_e_pose(run):
    """Superficie della mappa di una run archiviata e pose delle foto NELLA SUA TERNA (16 dicembre 2026).
    Con RAFFINA=1 la superficie principale, rel_mappa3d_1_1/mappa_realistica.ply, e' quella raffinata
    (raffina_mappa.py sposta scansioni e foto con la stessa correzione nel tempo), ma grezzi/fotogrammi/pose.json
    ha le pose del volo: superficie_texture.py stendeva le foto con quelle e ogni foto finiva spostata della
    correzione del suo istante (parco 1345: texture spostata di 2.7 cm in mediana sulla superficie, 5.9 al
    95%; sull'auto ispezionata ruota doppia, 1-1.5 dB in meno contro le foto). Le pose della superficie sono
    quelle archiviate accanto a lei, rel_mappa3d_1_1/pose_fotogrammi.json, che run_multi_exploration.sh e
    dal_volo.sh copiano dalla stessa cartella della superficie (raffinata o del volo); le foto restano in
    grezzi/fotogrammi/. Superficie raffinata (c'e' mappa_realistica_volo.ply) ma pose accanto del volo: la
    superficie del volo con le pose del volo.
    Ritorna (percorso della superficie, contenuto del pose.json, 'raffinate' o 'del volo')."""
    cartella = os.path.join(run, 'rel_mappa3d_1_1')
    accanto = os.path.join(cartella, 'pose_fotogrammi.json')
    if os.path.exists(accanto):
        dati = json.load(open(accanto))
        if 'raffinata' in dati:
            return os.path.join(cartella, 'mappa_realistica.ply'), dati, 'raffinate'
    dati = json.load(open(os.path.join(run, 'grezzi', 'fotogrammi', 'pose.json')))
    volo = os.path.join(cartella, 'mappa_realistica_volo.ply')
    if os.path.exists(volo):
        print('[ricostruisci] ATTENZIONE: superficie raffinata senza le pose raffinate delle foto accanto: '
              'uso quella del volo (mappa_realistica_volo.ply)', flush=True)
        return volo, dati, 'del volo'
    return os.path.join(cartella, 'mappa_realistica.ply'), dati, 'del volo'


def superficie_del_volo(run):
    """La superficie nella terna dei dati grezzi del volo (grezzi/: punti, scansioni e pose delle foto), per la
    vista libera di chi lavora su quelli (postproduzione.colora_punti, gemello_digitale.py): con RAFFINA=1 e'
    mappa_realistica_volo.ply, perche' la principale e' raffinata (vedi superficie_e_pose)."""
    cartella = os.path.join(run, 'rel_mappa3d_1_1')
    volo = os.path.join(cartella, 'mappa_realistica_volo.ply')
    return volo if os.path.exists(volo) else os.path.join(cartella, 'mappa_realistica.ply')


def colora(mesh, cartella, max_dist, max_fotogrammi, eliche=True, correzioni=None):
    # Senza fotogrammi (registra_mappa.py di serie non salva piu' la telecamera)
    # la superficie resta grigia.
    pose = os.path.join(cartella, 'fotogrammi', 'pose.json')
    dati = json.load(open(pose)) if os.path.exists(pose) else {}
    info = dati.get('fotogrammi', [])
    tele = dati.get('telecamera')
    v = np.asarray(mesh.vertices)
    somma = np.zeros((len(v), 3))
    peso = np.zeros(len(v))
    if not info:
        return np.full((len(v), 3), 0.6), 0
    info, _ = pose_allo_scatto(info, tele)
    if correzioni and any(x is not None for x in correzioni):
        if tele is None:
            sys.exit('[ricostruisci] pose.json senza le misure della telecamera: niente correzioni')
        info = ricalcola_pose(info, tele, *correzioni)
    if eliche and tele and tele.get('reale'):
        # La maschera descrive le eliche del modello simulato viste dalla sua telecamera.
        print('[ricostruisci] foto del drone vero: nessuna maschera delle eliche', flush=True)
        eliche = False
    if len(info) > max_fotogrammi:
        info = [info[i] for i in np.linspace(0, len(info) - 1, max_fotogrammi).astype(int)]
    scena = o3d.t.geometry.RaycastingScene()
    scena.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    from PIL import Image
    maschere = {}
    for f in info:
        img = np.asarray(Image.open(os.path.join(cartella, 'fotogrammi', f['file'])).convert('RGB'))
        t, R = np.array(f['t']), np.array(f['R'])
        pc = (v - t) @ R              # coordinate nella terna della telecamera (x avanti)
        x = pc[:, 0]
        davanti = x > 0.1
        u = f['cx'] - f['fx'] * pc[:, 1] / np.where(davanti, x, 1)
        w = f['cy'] - f['fy'] * pc[:, 2] / np.where(davanti, x, 1)
        dist = np.linalg.norm(v - t, axis=1)
        dentro = davanti & (u >= 0) & (u < f['w'] - 1) & (w >= 0) & (w < f['h'] - 1) & (dist < max_dist)
        if eliche:
            chiave = (f['w'], f['h'], f['fx'], f['fy'], f['cx'], f['cy'])
            if chiave not in maschere:
                maschere[chiave] = maschera_eliche(*chiave, **(
                    {'cam_t': np.array(tele['cam_pos']), 'cam_pitch': np.radians(tele['cam_giu_gradi'])}
                    if tele and 'cam_pos' in tele else {}))
            ok = np.nonzero(dentro)[0]
            dentro[ok] = ~maschere[chiave][w[ok].astype(int), u[ok].astype(int)]
        idx = np.nonzero(dentro)[0]
        if len(idx) == 0:
            continue
        direz = (v[idx] - t) / dist[idx, None]
        raggi = np.hstack([np.repeat(t[None, :], len(idx), 0), direz]).astype(np.float32)
        hit = scena.cast_rays(o3d.core.Tensor(raggi))['t_hit'].numpy()
        # Tolleranza che cresce con la distanza: superfici viste lontane e di
        # sbieco (il pavimento a 3-6 m) venivano scartate per i piccoli dossi
        # della superficie ricostruita lungo il raggio (+0.7% di mappa colorata).
        visibili = hit >= dist[idx] - (0.04 + 0.03 * dist[idx])
        idx = idx[visibili]
        col = img[w[idx].astype(int), u[idx].astype(int)] / 255.0
        pw = 1.0 / np.maximum(dist[idx], 0.3) ** 2
        np.add.at(somma, idx, col * pw[:, None])
        np.add.at(peso, idx, pw)
    colori = np.full((len(v), 3), 0.6)
    visti = peso > 0
    colori[visti] = somma[visti] / peso[visti, None]
    return colori, int(visti.sum())


def anteprime_opengl(mesh, centro, viste, cartella, larghezza=1600, altezza=1200):
    """Anteprime col visualizzatore OpenGL classico di Open3D (lo stesso della
    finestra di mostra_mappa.py), in una finestra nascosta. Sul Jetson il renderer
    fuori schermo (Filament su Vulkan) restituiva immagini tutte nere in ogni run,
    anche con la mesh ridotta (17 ottobre 2026); questo disegna la mesh intera.
    None se non c'e' un display o se le immagini escono comunque vuote: si ripiega
    sul renderer fuori schermo."""
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        return None
    vis = o3d.visualization.Visualizer()
    if not vis.create_window(width=larghezza, height=altezza, visible=False):
        return None
    try:
        opt = vis.get_render_option()
        opt.background_color = np.array([1.0, 1.0, 1.0])
        opt.mesh_show_back_face = True
        vis.add_geometry(mesh)
        ctr = vis.get_view_control()
        uscite = []
        for nome, (occhio, su, zoom) in viste.items():
            davanti = np.asarray(occhio, float) - np.asarray(centro, float)
            ctr.set_lookat(centro)
            ctr.set_front(davanti / np.linalg.norm(davanti))
            ctr.set_up(su)
            ctr.set_zoom(zoom)
            for _ in range(3):
                vis.poll_events()
                vis.update_renderer()
            img = np.asarray(vis.capture_screen_float_buffer(True))
            # Vuota = tutta dello sfondo bianco (o nera): il disegno non e' riuscito.
            if img.size == 0 or img.min() > 0.99 or img.max() < 0.01:
                return None
            p = os.path.join(cartella, f'anteprima_{nome}.png')
            o3d.io.write_image(p, o3d.geometry.Image((img * 255).astype(np.uint8)))
            uscite.append(p)
        return uscite
    finally:
        vis.destroy_window()


def anteprime(mesh, cartella):
    bb = mesh.get_axis_aligned_bounding_box()
    centro = bb.get_center()
    est = bb.get_extent()
    # Il soffitto coprirebbe tutto nella vista dall'alto: lo si toglie per l'anteprima.
    v = np.asarray(mesh.vertices)
    senza_soffitto = o3d.geometry.TriangleMesh(mesh)
    senza_soffitto.remove_vertices_by_mask(v[:, 2] > bb.max_bound[2] - 0.35)
    senza_soffitto.compute_vertex_normals()
    # (occhio, alto dell'immagine, zoom del visualizzatore OpenGL)
    viste = {
        'alto': ([centro[0], centro[1], centro[2] + max(est[0], est[1]) * 1.1], [0, 1, 0], 0.62),
        'prospettiva': ([centro[0] - est[0] * 0.7, centro[1] - est[1] * 0.9,
                         centro[2] + max(est[0], est[1]) * 0.6], [0, 0, 1], 0.58),
    }
    arm = platform.machine() in ('aarch64', 'arm64')
    if arm:
        uscite = anteprime_opengl(senza_soffitto, centro, viste, cartella)
        if uscite:
            return uscite
    # Jetson: il renderer fuori schermo (Filament su Vulkan) restituisce immagini
    # tutte nere con la mesh intera (1.2 M triangoli) e oltre 1280x720 circa: per
    # l'anteprima si riduce la mesh e la risoluzione (vedi video_demo.py). Sul
    # Jetson e' la riserva del visualizzatore OpenGL qui sopra, ma nei voli veri,
    # lanciati via SSH senza DISPLAY, e' l'unica strada.
    # 8 nov 2026, volo reale (mesh da 875k triangoli ridotta a 250k): a 1280x960
    # con 3 tentativi le due anteprime uscivano TUTTE NERE e venivano salvate come
    # buone; a 1280x720 la stessa mesh rende al 2o-4o tentativo (6 viste su 6).
    if arm and len(senza_soffitto.triangles) > 250000:
        senza_soffitto = senza_soffitto.simplify_quadric_decimation(250000)
        senza_soffitto.compute_vertex_normals()
    r = o3d.visualization.rendering.OffscreenRenderer(*((1280, 720) if arm else (1600, 1200)))
    mat = o3d.visualization.rendering.MaterialRecord()
    mat.shader = 'defaultLit'
    r.scene.set_background([1, 1, 1, 1])
    r.scene.add_geometry('mappa', senza_soffitto, mat)
    uscite = []
    for nome, (occhio, su, _) in viste.items():
        r.setup_camera(55.0, centro, occhio, su)
        p = os.path.join(cartella, f'anteprima_{nome}.png')
        # Un fotogramma tutto nero si riprova (Jetson): i primi escono neri finche'
        # il motore non ha caricato la geometria sulla GPU. 30 come in video_demo.rendi.
        for _ in range(30):
            img = r.render_to_image()
            if np.asarray(img).max() > 0:
                break
        else:
            # Meglio nessuna anteprima che una nera presa per buona; e via quella di
            # una run precedente rimasta nella cartella, che verrebbe archiviata con questa.
            if os.path.exists(p):
                os.remove(p)
            print(f'[ricostruisci] anteprima {nome}: ancora nera dopo 30 tentativi, non salvata',
                  flush=True)
            continue
        o3d.io.write_image(p, img)
        uscite.append(p)
    return uscite


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cartella', nargs='?', default='/tmp/c2x_mappa_realistica')
    ap.add_argument('--depth', type=int, default=9,
                    help='profondita\' di Poisson: 9 = celle di ~4 cm su una scena di 20 m')
    ap.add_argument('--max_triangoli', type=int, default=1500000)
    # 1 (era 2): le pareti viste solo da lontano o di sbieco hanno celle da 2 cm
    # colpite UNA volta sola, e scartarle bucava proprio le parti alte delle
    # pareti. Con FAST-LIO a 0.2 m e le scansioni che non si perdono piu' il
    # rumore isolato e' sparito: su 3 run (V15) copertura delle superfici
    # visibili 98.7-99.7% -> 99.97-100%, precisione invariata al 100% entro 15 cm
    # e leggermente migliore entro 5 cm.
    ap.add_argument('--min_conteggio', type=int, default=1,
                    help='voxel osservati meno volte di cosi\' sono considerati rumore')
    # 10 cm: con 6 cm la superficie fra punti radi (pareti lontane, spaziatura
    # dei raggi > 12 cm) veniva bucata.
    ap.add_argument('--taglio', type=float, default=0.10,
                    help='distanza massima (m) di un vertice dal punto misurato piu\' vicino')
    ap.add_argument('--max_dist', type=float, default=8.0,
                    help='oltre questa distanza un fotogramma non colora (troppo poco dettaglio)')
    # 1000 e non 250: con la fase fotografica una run ne salva ~400, e prenderne
    # 250 a intervalli regolari buttava proprio quelli delle ultime zone.
    ap.add_argument('--max_fotogrammi', type=int, default=1000)
    # Pixel dove passano le pale delle eliche anteriori esclusi dal colore (vedi
    # maschera_eliche); --con_eliche torna al comportamento di prima.
    ap.add_argument('--con_eliche', action='store_true')
    # Misure della telecamera corrette dopo il volo (vedi ricalcola_pose).
    ap.add_argument('--cam_pos', default=None, help='x,y,z della telecamera dal punto di riferimento [m]')
    ap.add_argument('--cam_giu', type=float, default=None, help='inclinazione verso il basso [gradi]')
    ap.add_argument('--cam_hfov', type=float, default=None, help='campo di vista orizzontale [gradi]')
    a = ap.parse_args()
    if a.cam_pos is not None:
        try:
            a.cam_pos = [float(x) for x in a.cam_pos.split(',')]
            assert len(a.cam_pos) == 3
        except (ValueError, AssertionError):
            sys.exit(f'[ricostruisci] --cam_pos "{a.cam_pos}" non e\' "x,y,z"')

    punti, direz = carica_punti(a.cartella, a.min_conteggio)
    try:   # lato delle celle salvato da registra_mappa.py (all'aperto 5 cm, VOXEL_MAPPA)
        voxel = float(np.load(os.path.join(a.cartella, 'punti.npz'))['voxel'])
    except (KeyError, ValueError, OSError):
        voxel = 0.02
    print(f'[ricostruisci] {len(punti)} punti lidar a {100 * voxel:.0f} cm', flush=True)
    mesh, pc = superficie(punti, direz, a.depth, a.taglio, a.max_triangoli)
    print(f'[ricostruisci] superficie: {len(mesh.vertices)} vertici, {len(mesh.triangles)} triangoli',
          flush=True)
    colori, visti = colora(mesh, a.cartella, a.max_dist, a.max_fotogrammi, eliche=not a.con_eliche,
                           correzioni=(a.cam_pos, a.cam_giu, a.cam_hfov))
    mesh.vertex_colors = o3d.utility.Vector3dVector(colori)
    print(f'[ricostruisci] colore dalle foto per {visti}/{len(colori)} vertici '
          f'({100.0 * visti / max(1, len(colori)):.0f}%)', flush=True)
    o3d.io.write_triangle_mesh(os.path.join(a.cartella, 'mappa_realistica.ply'), mesh)
    nuvola = o3d.geometry.PointCloud(mesh.vertices)
    nuvola.colors = mesh.vertex_colors
    o3d.io.write_point_cloud(os.path.join(a.cartella, 'nuvola_colorata.ply'), nuvola)
    try:
        for p in anteprime(mesh, a.cartella):
            print(f'[ricostruisci] anteprima {p}', flush=True)
    except Exception as e:  # rendering non disponibile: la mesh resta comunque salvata
        print(f'[ricostruisci] anteprime non generate: {e}', flush=True)
    print(f'[ricostruisci] mappa realistica: {os.path.join(a.cartella, "mappa_realistica.ply")}',
          flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
