#!/usr/bin/env python3
"""Maschera delle pale delle eliche nelle foto della webcam (solo numpy e Pillow: la usa anche colora_gpu.py,
nell'ambiente con PyTorch e senza Open3D). Spostata qui da ricostruisci_mappa.py il 15 dicembre 2026."""
import numpy as np

# ELICHE NELL'INQUADRATURA (code review, ottobre 2026, verificato sui fotogrammi): la
# telecamera frontale (0.10, 0, 0.12 dal centro, 8.6 gradi in giu', 90 gradi di campo)
# vede le pale delle due eliche anteriori (mozzi a +-0.174 m, pale da 10" a ~5 cm di
# quota) come tratti scuri negli angoli in basso dell'immagine, che finivano come strisce
# scure sul pavimento della mappa colorata. La telecamera e' fissa sul corpo, quindi la
# zona dove le pale possono passare e' sempre la stessa: la proiezione dei due dischi
# delle eliche (raggio 0.13 m, a 0.044 e 0.06 m), ~20% dell'immagine. Quei pixel non
# colorano: il pavimento li' attorno lo vedono comunque altri fotogrammi.
# Dal 1 dicembre 2026 la maschera si calcola dalla posa della telecamera salvata con le foto
# (pose.json, scritta da registra_mappa.py dal modello): con la webcam sotto il lidar, davanti e
# sotto il piano delle eliche, le pale escono dall'inquadratura e la maschera resta vuota. Questi
# due valori servono solo per le registrazioni senza posa della telecamera.
ELICHE_CAM_T = np.array([0.10, 0.0, 0.12])
ELICHE_CAM_PITCH = 0.15
ELICHE_MOZZI = ((0.174, 0.174), (0.174, -0.174))   # solo le anteriori: le altre stanno dietro
ELICHE_RAGGIO = 0.13
ELICHE_QUOTE = (0.044, 0.06)


def maschera_eliche(w, h, fx, fy, cx, cy, cam_t=ELICHE_CAM_T, cam_pitch=ELICHE_CAM_PITCH):
    """Pixel (h x w, True) in cui possono comparire le pale delle eliche anteriori, viste dalla
    telecamera in cam_t (terna del corpo) inclinata di cam_pitch [rad] verso il basso."""
    from PIL import Image, ImageDraw
    a = cam_pitch
    r = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    img = Image.new('L', (int(w), int(h)), 0)
    disegno = ImageDraw.Draw(img)
    for z in ELICHE_QUOTE:
        for mx, my in ELICHE_MOZZI:
            punti = []
            for th in np.linspace(0, 2 * np.pi, 360):
                p = np.array([mx + ELICHE_RAGGIO * np.cos(th), my + ELICHE_RAGGIO * np.sin(th), z])
                pc = r.T @ (p - cam_t)
                if pc[0] < 0.02:
                    continue
                punti.append((cx - fx * pc[1] / pc[0], cy - fy * pc[2] / pc[0]))
            if len(punti) > 2:
                disegno.polygon(punti, fill=255)
    return np.asarray(img) > 0
