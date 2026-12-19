# Passaggio di consegne

> **Aggiornato:** 2026-12-19 11:40 · **macchina:** pc-frasco (`ms-7e59`, x86_64, Ryzen 9 9950X, RTX 5070 12 GB,
> 30 GB RAM) · **cartella:** `~/Documents/Drone_AI_30-11-2026` · **ramo:** `lavoro-2026-12-11` (`main` resta al
> 22 nov e non si tocca). Lo riscrive Claude con `/consegne` e lo legge con `/riprendi`. Resta sotto ~120 righe.

## Obiettivo in corso
1. **Rilievi come Moving Atoms** (16 dic, l'utente): "mandare il drone in un cantiere o in industrie e fare dei
   rilievi per avere l'output che ottengono loro... cantieri, gallerie, industrie, dighe". `PIANO_RILIEVI.md` (R1-R6).
2. **Il drone raccoglie, il PC produce** (`PIANO_DRONE_PC.md`): la Jetson vola e registra, pc-frasco fa mappe, gemelli,
   rilievi. Fase 1 fatta in simulazione; fase 4 (registrazione sul drone vero e trasferimento) da fare.
3. **La Jetson deve far girare tutto** (l'utente, 19 dic): aggiornarsi da GitHub, compilare, provare con missioni
   SIMULATE (prompt dato all'utente il 19 dic; vedi "Per la Jetson" sotto).

## Dove eravamo rimasti
- **R1 edifici** (`rilievo.py`): cubicle_office 1116 -> IFC4 valido (IfcOpenShell 0.9), DXF, scostamenti, computo;
  pareti vere ritrovate 89% dove visto, spessore -1.2 cm, 91% dei punti entro 2.5 cm.
- **R2 galleria**: `mondo_galleria.py` (60 x 6 x 5 m, 5 difetti noti, 2 nicchie, rugosita' dello spritz-beton,
  impianti di cantiere: condotta, passerella con mensole, tubazione, armadi, cartelli, cumuli, carro di
  perforazione) e `galleria.py` (sviluppata degli scostamenti, difetti, sezioni DXF/PNG/CSV, convergenze, volumi,
  IFC con sagoma, rivestimento e difetti; quote riferite al pavimento). `sviluppata_foto.py` (GPU): rivestimento
  srotolato ricoperto con le foto.
  - Volo 1 (`2026-12-19_1034`, galleria LISCIA): FAST-LIO non vedeva l'avanzamento lungo l'asse; il drone e' uscito
    dall'imbocco e ha volato all'aperto fino a 206 m credendosi dentro, 11 urti, controllo di salute muto.
  - Volo 2 (`2026-12-19_1055`, galleria con rugosita' e impianti): stima entro 3-7 cm, esplorazione completata in
    93 s (151 m). Rilievo: tutti e 5 i difetti ritrovati (sovrascavo +20.4/+20, sottoscavo -14.1/-12, sovrascavo
    +14.0/+10 a 1.2 m, convergenza -5.9/-6, sottoscavo -5.7/-5), nicchie 2/2, 10 zone piccole non spiegate (quasi
    tutte vicino al carro). Deriva in quota della nuvola -2.3...-8.6 cm lungo la galleria, tolta riferendo le quote
    al pavimento. Sviluppata fotografica coperta 78.5% ma il rivestimento era BIANCO nelle foto (Gazebo non
    applicava la texture del .mtl) e la chiave quasi mai inquadrata (la webcam guarda avanti e in basso).
  - Corretto DOPO il volo 2: il mondo ora ha tre mesh con materiali PBR (`albedo_map`) e prepara_mondo risolve anche
    i percorsi delle texture. NON ancora verificato in volo.
- **gsplat 1.5.3 compilato** (19 dic, 26 s) con nvcc 12.8 di conda-forge in `~/.local/opt/cuda-nvcc` (micromamba in
  `~/.local/opt/micromamba`): servono `CUDA_HOME`, `CPATH` con le intestazioni di cublas/cusparse/cusolver/curand/
  cufft/nvtx del venv e `TORCH_CUDA_ARCH_LIST=12.0` (ricetta nel prossimo passo 3). Ora non serve piu': e' in cache.
- Drone-PC fase 1 (15 dic): `BAG_COMPLETO=1`, `comprimi_camera.py`, `dal_volo.sh`, `confronta_voli.py` provati.

## Prossimi passi
1. Volo 3 in galleria (stesso comando del volo 2, in fondo) per verificare la texture del rivestimento nelle foto;
   poi `galleria.py` e `sviluppata_foto.py` (`~/.venv/drone_rl/bin/python`). Per la chiave: decidere con l'utente
   una telecamera che guardi in alto (o un gimbal) sul drone vero.
2. Sicurezza nelle gallerie: usare `l1` di `/lio_salute` (oggi lo legge solo la diagnostica) per fermare il drone
   quando la stima perde una direzione; proposta all'utente: sensore di flusso ottico + telemetro (in attesa di si').
3. Texture con gsplat (Gaussian splatting) su mappa e gemelli: script da scrivere. Ambiente:
   `CUDA_HOME=~/.local/opt/cuda-nvcc PATH=$CUDA_HOME/bin:$PATH TORCH_CUDA_ARCH_LIST=12.0` e CPATH con
   `$CUDA_HOME/targets/x86_64-linux/include` + `<venv>/site-packages/nvidia/{cublas,cusparse,cusolver,curand,cufft,nvtx}/include`.
4. R3 impianto, R4 cantiere, R5 diga, R6 confronto fra rilievi; R1 verso i criteri.
5. Drone-PC: missione intera con oggetti e `BAG_COMPLETO=1` + `dal_volo.sh` + `confronta_voli.py`; fase 4 sulla Jetson.
6. Da prima: correzione della caduta nel parco (ponte + suoloCella); decisioni SSD/rete/Tailscale; LingBot-Map.

Comando del volo 2 (da `ros2_ws`, dopo il controllo):
`setsid nohup bash -c 'echo N | env SLOT=1 PF_MIN_RAM_GB=3 MOSTRA_MAPPA=0 ODOM_SOURCE=lio PIANIFICATORE=epic VEL_MAX=1.5 IMBARDATA_MAX=1.0 EPIC_PARAMETRI="MaxTiltAngle=0.2,foto_in_volo.deviazione=60.0,foto.raggio_max=6.0,foto.max_zone=16,foto.min_copertura=5,cieco.cono=60.0,meta.copia=true" SCANSIONI=1 SCANSIONI_VOXEL=0 GIRO_INIZIALE=0.5 GPU_EGL=1 PX4_VEL_MAX=1.80 PX4_TILT_MAX=30 RAFFINA=1 VOLO_SUOLO=0 FOTO_TUTTE=1 MAX_FLIGHT_Z=3.5 BAG_COMPLETO=1 ./scripts/run_multi_exploration.sh galleria 1' > <log> 2>&1 &`

## Per la Jetson (19 dic)
L'utente ha avuto un prompt per il Claude della Jetson: aggiornarsi, `setup_macchina.sh --dipendenze --compila` (EPIC
mai compilato su aarch64), provare SOLO IN SIMULAZIONE (stima ferma, volo di prova con `BAG_COMPLETO=1`, EPIC in
cubicle_office, parco con oggetti; galleria facoltativa, va generata), misurare RTF/CPU/RAM, NON fare post-produzione
pesante sulla Jetson (la fa il PC con `dal_volo.sh`), consegne e push. Mai volare col drone vero in esplorazione.

## Attenzione
- **Non volare col drone vero in esplorazione.** Il parco solo con `VOLO_SUOLO=0` e `VEL_MAX <= 1.5`.
- Prima di ogni missione, in un comando A PARTE: `ps -eo cmd | grep -E "^/bin/bash ./scripts/(run_multi|serie)|gz sim" | grep -v grep`
  e `systemctl --user list-units 'voli-*'`.
- Il mondo galleria NON e' in git: `python3 ros2_ws/scripts/mondo_galleria.py` (2 s) prima di volarci.
- Gazebo: collisioni da mesh solo in STL; texture delle mesh come materiale PBR nell'SDF, non dal .mtl.
- FAST-LIO in una galleria liscia perde l'asse senza che il controllo di salute se ne accorga.
- La scipy di sistema non si importa (numpy 2 in `~/.local`).
- Il compito "Align map texture poses with refined surface" (16 dic, altra sessione) ha toccato `dal_volo.sh`:
  controllare cosa ha cambiato prima di modificare superficie_texture/mappe_finali/dal_volo.

## Stato della macchina che ha scritto queste consegne
- Nessuna simulazione in corso. Solo qui: grezzi e bag delle run 10-19 dic, il mondo galleria generato, CloudCompare e
  VirtualGL, nvcc in `~/.local/opt/cuda-nvcc`, gsplat compilato nel venv `~/.venv/drone_rl`.
