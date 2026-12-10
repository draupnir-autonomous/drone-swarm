---
name: postproduzione-mappe
description: Mappe dopo il volo - post-produzione, programmi per guardarle dal desktop remoto, LingBot-Map valutato, limiti dei voxel da 0.5 cm, mondi senza texture, sfasamento foto-posa
metadata:
  type: project
---

Stato al 10 dicembre 2026 sera (pc-frasco). Richieste dell'utente: risultati "sensazionali" in
post-produzione su un PC potente, tutti i dati della run salvati, un programma che usi la GPU.

- DATI: POSTPRODUZIONE=1 (di serie) archivia <run>/grezzi/ (fotogrammi JPEG 92 + pose.json, punti.npz
  = voxel lidar 2 cm con centri/conteggi/direzioni, scansioni.npz a 4 cm). scripts/postproduzione.py ->
  postproduzione/nuvola_completa.ply e visore/ (three.js); scripts/video_nuvola.py -> volo.mp4
  (Open3D fuori schermo: oltre 2-3 M punti da' nero, di serie la superficie).
- DESKTOP REMOTO: l'utente lavora in xrdp, niente GPU ne' WebGL nella sessione. Soluzione proposta
  (10 dic, da installare dall'utente con sudo): CloudCompare (apt, 2.11.3, 30 MB; lo snap e' 2.11.1
  da 214 MB) + VirtualGL 3.1.5 (.deb da github.com/VirtualGL/virtualgl, 1.7 MB) col back end EGL:
  `vglrun -d /dev/dri/card1 CloudCompare <ply>` (card1 = NVIDIA, card2 = grafica del Ryzen; piero e'
  nei gruppi video e render). Prova: `vglrun -d /dev/dri/card1 /opt/VirtualGL/bin/glxspheres64`.
- LINGBOT-MAP (proposta dell'utente, 10 dic): v2.0 del 26 nov 2026, github.com/Robbyant/lingbot-map-v2,
  pesi huggingface robbyant/lingbot-map-v2-base-streaming (model.safetensors 4.63 GB, ~1.2 G
  parametri). Solo immagini: NON accetta pose ne' intrinseci, scala arbitraria, deriva (ATE 6-17 m
  sulle loro sequenze lunghe), lavora a ~512x288 (multipli di 16), --low-vram (cache su CPU) per la
  RTX 5070 da 12 GB, vuole FlashInfer (0.7.7 PyPI 104 MB + dipendenze CUDA; qui niente nvcc).
  Licenza CC BY-NC 4.0 (niente uso commerciale). Utile solo come complemento (riempire cio' che il
  lidar non raggiunge, allineata alle nostre pose); IN ATTESA del permesso dell'utente a scaricare.
- VOXEL 0.5 cm: la geometria no (rumore lidar 1 cm in simulazione, 2-3 cm sul Mid-360); il colore si'
  (pixel di 2 mm a 3 m). Prova: scripts/confronto_voxel_fine.py, risultati in
  risultati_prova/2026-12-10_voxel_fine/LEGGIMI.txt.
- MONDI: cubicle_office, rampe e office_small NON hanno texture (grigi uniformi): colore fine e reti
  che guardano solo immagini li' non servono. Il parco si' (auto, asfalto, giochi, alberi).
- SFASAMENTO FOTO-POSA (ipotesi aperta): nel parco il fotogramma 282, scattato a 83-97 gradi/s
  d'imbardata, e' ruotato di ~10 gradi rispetto alla mappa (~0.1 s = mezzo periodo della webcam a
  5 Hz; cam_ritardo 0.0). Sbava i colori di tutte le mappe colorate quando il drone gira veloce.

**Why:** l'utente vuole mostrare mappe da Elios 3 e le guarda da un desktop remoto senza GPU.
**How to apply:** prima di colorare a risoluzione piu' fine sistemare lo sfasamento foto-posa; non
scaricare LingBot ne' installare programmi senza il suo si'. Vedi [[esplorazione-epic-rl]],
[[simulazioni-dell-utente]].
