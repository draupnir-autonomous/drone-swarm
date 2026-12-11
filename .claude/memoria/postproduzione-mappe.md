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
- DESKTOP REMOTO: l'utente lavora in xrdp, niente GPU ne' WebGL nella sessione. L'11 dic (richiesta
  dell'utente, sudo con password: niente apt) CloudCompare 2.11.3 e VirtualGL 3.1.5 sono stati estratti
  dai pacchetti ufficiali in ~/.local/opt (comandi ~/.local/bin/CloudCompare e vglrun, voce nel menu):
  CloudCompare nel desktop remoto passa da VirtualGL (-d /dev/dri/card1 = NVIDIA) e disegna la RTX 5070.
  Dettagli in CLAUDE.local.md (vale solo su pc-frasco).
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
- SUPERFICIE CON TEXTURE (11 dic, richiesta dell'utente): scripts/superficie_texture.py (foto migliore
  per triangolo, atlanti UVAtlas 8192 per riquadri di ~1000 m2, OBJ+MTL+JPG) e anteprime_texture.py.
  Parco 2006: 1353 m2 fotografati su 3329, 3.9 mm per pixel, 118 s; molto meglio del colore per
  vertice. Trappole: UVAtlas vuole indici int64; Open3D fuori schermo si ferma se si distrugge un
  renderer e se ne crea un altro (tenerli tutti vivi e uscire con os._exit); i colori dei vertici il
  renderer li prende lineari (**2.2 per vederli giusti). OpenCV qui non si importa (numpy 2).
- NUVOLA PRECISA (11 dic, l'utente vuole "una nuvola di punti estremamente precisa" come Elios 3):
  raffina_mappa (grafo, gdl 4) + nuvola_precisa.py (piani locali su celle da 2 cm separate per lato,
  proiezione dove e' piano, via i voxel visti una volta) -> run 1823: mediana 0.48 cm, p95 1.72 cm
  dalla geometria vera (prima 1.20 / 4.18). vista_nuvola.py disegna tutti i punti (z-buffer, EDL,
  colori per quota). raffina_mappa ora corregge anche p_corpo/q_corpo (prima pose_allo_scatto
  rimetteva le pose non raffinate). Limite: voxel da 2 cm da scansioni salvate a 4 cm, da vicino a
  quadretti. DENSA (stesso giorno): SCANSIONI_VOXEL=0.005 (run_multi) -> run 1116, 61 M punti salvati;
  raffina_mappa --voxel 0.005 + nuvola_precisa --min_conteggio 1: 54.5 M punti, mediana 0.34 cm, p95
  2.16 cm; disegnata con vista_nuvola sembra un rilievo lidar vero. Misura di 54 M punti: lanciare
  precisione_mappa3d.py direttamente (con systemd-run --pipe l'uscita si perdeva).
- MONDI: cubicle_office, rampe e office_small NON hanno texture (grigi uniformi): colore fine e reti
  che guardano solo immagini li' non servono. Il parco si' (auto, asfalto, giochi, alberi).
- SFASAMENTO FOTO-POSA (trovato e corretto l'11 dic): ogni foto aveva la posa del drone di 100 ms
  PRIMA dello scatto. odom_world arriva ~20 ms dopo l'istante che descrive (odometry_bridge rimarca le
  pose di FAST-LIO con this->now()) e a 10 Hz; registra_mappa.py prendeva l'ULTIMA posa arrivata, e in
  simulazione webcam e lidar scattano sulla stessa griglia di 0.1 s: era quella della scansione
  precedente. Misura: pose di pose.json (q_corpo, tempo) contro la verita' del .ulg (stessa base: tempo
  simulato). Rimedio: registra_mappa.py --odom_ritardo 0.02 (la foto aspetta la posa arrivata a scatto
  + 0.02 s e la interpola; pose.json segna telecamera.odom_ritardo); per le run gia' fatte
  ricostruisci_mappa.pose_allo_scatto (interpola fra le pose salvate; usata da ricostruisci_mappa,
  postproduzione, confronto_voxel_fine). Imbardata contro verita': media 3.8-5.1 -> 0.6-0.8 gradi, a
  >60 gradi/s 8.7-9.7 -> 0.5-0.8. PROVATO odom_ritardo 0.1 (run 2026-12-11_0958): posa 81 ms DOPO lo
  scatto (corretta poi a -80 ms da pose_allo_scatto). Sul drone vero il ritardo va rimisurato.

**Why:** l'utente vuole mostrare mappe da Elios 3 e le guarda da un desktop remoto senza GPU.
**How to apply:** per misurare tempi fra foto, pose e verita' in simulazione usare il .ulg
(vehicle_attitude_groundtruth, tempo = tempo simulato come 'tempo' di pose.json); non scaricare
LingBot ne' installare programmi senza il suo si'. Vedi [[esplorazione-epic-rl]],
[[simulazioni-dell-utente]].
