# Passaggio di consegne

> **Aggiornato:** 2026-12-19 10:35 · **macchina:** pc-frasco (`ms-7e59`, x86_64, Ryzen 9 9950X, RTX 5070 12 GB,
> 30 GB RAM) · **cartella:** `~/Documents/Drone_AI_30-11-2026` · **ramo:** `lavoro-2026-12-11` (`main` resta al
> 22 nov e non si tocca) · ultimo commit prima di questo: `d10d547` (tutto il lavoro 12-16 dic).
> Lo riscrive Claude con `/consegne` a fine lavoro e lo legge con `/riprendi`. Resta sotto ~120 righe.

## Obiettivo in corso
1. **Rilievi come Moving Atoms** (16 dic, parole dell'utente): "il mio scopo e' mandare il drone in un cantiere o
   in industrie e fare dei rilievi per avere l'output che ottengono loro; non e' obbligatorio Revit... prendi in
   considerazione cantieri, gallerie, industrie, dighe". Piano con fasi R1-R6 e criteri: `PIANO_RILIEVI.md`.
2. **Il drone raccoglie, il PC produce** (`PIANO_DRONE_PC.md`): fase 1 fatta, mancano il confronto su una missione
   intera e le fasi 2-5.
3. Da prima: texture della mappa al 99% (fatto nella zona), gemelli "al 100% dove possibile".

## Dove eravamo rimasti
- **R1 fatta** (`ros2_ws/scripts/rilievo.py <run>`, con `rilievo_ifc.py` e `rilievo_dxf.py`; uscite in
  `<run>/rilievo/`): su cubicle_office (run `2026-12-11_1116`, 54.5 M punti raffinati) 300 pareti, 5 pilastri,
  pavimento e soffitto in IFC4 (VALIDO per IfcOpenShell 0.9 con le regole dello schema, 307 elementi con
  geometria), pianta DXF (ezdxf: 0 errori), mappa e colori degli scostamenti, computo CSV, rapporto, confronto
  con la verita'. Impronta delle pareti vere ritrovata 89.4% dove il lidar e' arrivato, modello giusto 79.7%,
  spessore -1.2 cm mediano, punti entro 2.5 cm 91.3% (criterio R1: 95%), entro 5 cm 99.0%; 37 s.
- **R2 galleria in corso**: `ros2_ws/scripts/mondo_galleria.py` genera la galleria (60 m, 6 x 5 m, piedritti +
  calotta, texture di calcestruzzo con giunti e fessure, luci) con 5 difetti noti (sovrascavi +20 e +10 cm,
  sottoscavi -12 e -5 cm, convergenza -6 cm), 2 nicchie: verita' in `worlds/galleria/verita.json`. `galleria`
  e' fra i mondi TARATI di `prepara_mondo.py`. `ros2_ws/scripts/galleria.py <run>` (sviluppata degli
  scostamenti, difetti, sezioni DXF/PNG/CSV, convergenze, volumi, confronto col vero) provato su una nuvola
  SINTETICA dalla mesh con 1 cm di rumore: tutti e 5 i difetti e le 2 nicchie ritrovati (posizione entro 0.3 m,
  ampiezza entro 1.5 cm); poi corretti due errori (fronte di scavo contato come sottoscavo, indice fuori misura
  nelle sezioni): NON rieseguito dopo la correzione.
- **Primo volo in galleria fallito** (19 dic): Gazebo in crash (segfault in DART/ODE, OdeMesh::fillArrays) sulla
  collisione in OBJ senza materiale. Ora la collisione e' STL binario (`collisione.stl`): `gz sim` col mondo
  preparato resta su 60 s senza errori. Il volo NON e' ancora stato rifatto.
- **Drone-PC fase 1** (15 dic): `BAG_COMPLETO=1`, `comprimi_camera.py`, `dal_volo.sh` (`parte:=rigioco`),
  `confronta_voli.py`. Volo corto `2026-12-15_1546_parco_lio_v1.0_s1` e la sua `_pc`: JPEG identici, 1682/1684
  scansioni, pose entro 0.11 cm; contro la verita' 4.42 cm il PC e 4.45 il bordo. Post-produzione dal PC ok (600 s).
- **Parco con tetto a 5 m** (`2026-12-15_1345_parco_lio_v1.5_s1`): 645 s, 569 m, 0 urti; texture 99.2% della
  zona; nuvola 70 M punti; 5 gemelli (l'auto 05 senza un fianco: a 0.9 m dal bordo zona; il 06 e' il cespuglio).
- **Scaricati col permesso dell'utente** (16 dic): ifcopenshell 0.9.0.post1, ezdxf 1.4.5, shapely 2.2.0, isodate in
  `~/.local`; gsplat 1.5.3, nvidia-cuda-nvcc-cu12 12.9.86, nvidia-cuda-cccl-cu12 e piccole dipendenze in
  `~/.venv/drone_rl`. MA gsplat non si compila: il pacchetto nvcc di PyPI 12.9 ha solo ptxas/nvvm, non `nvcc`, e
  i gsplat precompilati esistono solo per Python 3.10 / torch <= 2.4.

## Prossimi passi
1. **Volo in galleria** (prima il controllo in un comando a parte, vedi Attenzione), da `ros2_ws`:
   `setsid nohup bash -c 'echo N | env SLOT=1 PF_MIN_RAM_GB=3 MOSTRA_MAPPA=0 ODOM_SOURCE=lio PIANIFICATORE=epic VEL_MAX=1.5 IMBARDATA_MAX=1.0 EPIC_PARAMETRI="MaxTiltAngle=0.2,foto_in_volo.deviazione=60.0,foto.raggio_max=6.0,foto.max_zone=16,foto.min_copertura=5,cieco.cono=60.0,meta.copia=true" SCANSIONI=1 SCANSIONI_VOXEL=0 GIRO_INIZIALE=0.5 GPU_EGL=1 PX4_VEL_MAX=1.80 PX4_TILT_MAX=30 RAFFINA=1 VOLO_SUOLO=0 FOTO_TUTTE=1 MAX_FLIGHT_Z=3.5 BAG_COMPLETO=1 ./scripts/run_multi_exploration.sh galleria 1' > <log> 2>&1 &`
   Da vedere: FAST-LIO in una galleria tutta uguale (scivola lungo l'asse?), luce nelle foto, chiusura
   dell'esplorazione all'imbocco. Poi `python3 scripts/galleria.py ../risultati_prova/<run>`.
2. Rieseguire `galleria.py` sulla nuvola sintetica (`mondo_galleria.py`, poi campionare `rivestimento.obj`) dopo
   le correzioni; poi la **sviluppata fotografica** (foto proiettate sul rivestimento: fessure, umidita').
3. R3 impianto (tubi, serbatoi, carpenteria), R4 cantiere (avanzamento e volumi), R5 diga (volo di facciata),
   R6 confronto fra rilievi (PIANO_RILIEVI.md).
4. R1 verso i criteri: spessori delle pareti viste da un lato, planarita' del pavimento (deriva residua).
5. gsplat: serve `nvcc` da altrove. Chiedere all'utente (download NUOVO): conda-forge `cuda-nvcc` 12.8 con
   micromamba (~150 MB) o il toolkit CUDA 12.8 in un runfile installato nella home (~5 GB).
6. Drone-PC: missione intera con oggetti e `BAG_COMPLETO=1`, `dal_volo.sh`, `confronta_voli.py` (stessi gemelli?);
   fase 2: colorazione dei gemelli sulla GPU (oggi ~1 h per 5 gemelli sulla CPU).
7. Da prima: correzione della caduta nel parco (ponte + suoloCella, approvata e mai scritta); Jetson
   (`git switch lavoro-2026-12-11`, `setup_macchina.sh --dipendenze --compila`, EPIC mai compilato su aarch64);
   LingBot-Map (permesso); decisioni drone-PC (SSD, rete al campo, Tailscale sulla Jetson).

## Attenzione
- **Non volare col drone vero in esplorazione.** Il parco solo con `VOLO_SUOLO=0` e `VEL_MAX <= 1.5`.
- Prima di ogni missione, in un comando A PARTE: `ps -eo cmd | grep -E "^/bin/bash ./scripts/(run_multi|serie)|gz sim" | grep -v grep`
  e `systemctl --user list-units 'voli-*'`.
- **Il mondo galleria e' generato e NON e' in git**: su una macchina nuova `python3 ros2_ws/scripts/mondo_galleria.py`
  (2 s, deterministico) prima di volarci o di usare `galleria.py` (legge `worlds/galleria/verita.json`).
- Gazebo: collisioni da mesh SOLO in STL (un OBJ senza materiale manda in crash DART/ODE).
- La scipy di sistema non si importa (numpy 2 in `~/.local`): negli script numpy e Open3D.
- Il 16 dic l'utente ha avviato in un'altra sessione il compito "Align map texture poses with refined surface"
  (superficie raffinata + pose delle foto non raffinate in superficie_texture/mappe_finali): esito da controllare
  nel suo ramo/worktree prima di toccare quei file.
- Lavori pesanti con `systemd-run --user ... --property=MemoryMax=...`; niente rendering GPU durante i voli.

## Stato della macchina che ha scritto queste consegne
- Nessuna simulazione ne' lavoro in corso. Il PC si e' riavviato da solo il 16 e il 19 dic.
- Solo qui (non in git): grezzi, bag (`volo/`), mappe, gemelli e rilievi delle run del 10-15 dic; il mondo
  galleria generato; CloudCompare e VirtualGL in `~/.local/opt`; `~/.venv/drone_rl` con gsplat non compilato.
