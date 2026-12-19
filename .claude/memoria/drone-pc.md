---
name: drone-pc
description: "15 dic 2026 - il drone registra i dati grezzi, il PC (pc-frasco) produce mappe e gemelli: BAG_COMPLETO, comprimi_camera, dal_volo.sh, confronta_voli; lezioni del rigioco; decisioni in sospeso (SSD, rete, Tailscale, gsplat)"
metadata:
  node_type: memory
  type: project
  originSessionId: a2d3a687-8e4f-4885-8e43-28b1fcad6e94
  modified: 2026-12-15T16:02:38.278Z
---

Richiesta dell'utente del 15 dicembre 2026: "il drone raccoglie i dati e il computer produce tutti i
risultati", senza scartare foto ne' punti del lidar. Piano in PIANO_DRONE_PC.md (fasi 1-5, sezione Stato).

- FASE 1 (fatta il 15 dic, provata su volo corto): BAG_COMPLETO=1 (run_multi, un drone) registra in
  <run>/volo/ (MCAP a pezzi da 1 GB) /drone_1/lidar/points (nuvola di Gazebo PRIMA dell'adattatore), IMU,
  foto JPEG (comprimi_camera.py: telecamera di Gazebo -> JPEG qualita' 92, byte per byte uguali a quelli
  che salvava registra_mappa), ispezioni, oggetti, stime di bordo; volo.yaml dice come rifarlo. In volo
  registra_mappa e rileva_oggetti usano le foto JPEG (--compresso), come sul drone.
- scripts/dal_volo.sh <run>: rigioca la registrazione nella catena di bordo (esplorazione.launch.py
  parte:=rigioco = adattatore, FAST-LIO, odometry_bridge, cloud_transform_bridge; registra_mappa.py
  --senza_ponte) in dominio ROS 90, poi mappe_finali + gemelli in <run>_pc. confronta_voli.py confronta.
- LEZIONE: il rigioco vuole fastdds_profilo.xml (FASTRTPS/FASTDDS_DEFAULT_PROFILES_FILE) come le missioni:
  senza, le scansioni da ~1 MB passano su UDP a frammenti e FAST-LIO (best effort) ne perde un quarto.
- LEZIONE: dal_volo.sh senza "set -u" (setup.bash di ROS usa variabili non definite).
- Esito sul volo corto (run 2026-12-15_1546): JPEG identici, scansioni 1682/1684 col sensore entro 0.08 cm,
  pose delle foto entro 0.11 cm da quelle di bordo e contro la verita' 4.42 cm contro 4.45 (il PC non ha
  l'errore di 60 cm che il bordo aveva a 141.7 s). 25 foto in meno all'inizio (FAST-LIO si inizializza).
  Verita' di posizione dal .ulg: vehicle_local_position_groundtruth e' gia' nel mondo (x nord = y mondo),
  solo la quota ha uno scarto (+0.24 m dal primo campione).
- In sospeso con l'utente: SSD per la Jetson, rete al campo, Tailscale sulla Jetson. gsplat (Gaussian splatting,
  Apache 2.0) per texture di mappa e gemelli: scaricato col permesso il 16 dic (gsplat 1.5.3,
  nvidia-cuda-nvcc-cu12 12.9.86, cccl in ~/.venv/drone_rl) ma NON si compila: il pacchetto nvcc di PyPI ha solo
  ptxas/nvvm e i gsplat precompilati sono per Python 3.10 / torch <= 2.4. Serve nvcc da altrove (conda-forge
  cuda-nvcc o toolkit CUDA 12.8 nella home): nuovo download, da chiedere. Moving Atoms (YC 2026, scan to BIM)
  e' diventato l'obiettivo dei rilievi: [[rilievi]].

**Why:** il drone vero (Jetson) non ha la potenza per mappe e gemelli; il volo non deve dipendere dal
collegamento.
**How to apply:** per provare la catena del drone vero in simulazione usare BAG_COMPLETO=1 e dal_volo.sh;
vedi anche [[postproduzione-mappe]] e [[esplorazione-epic-rl]].
