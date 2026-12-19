#!/bin/bash
# Missione di esplorazione in simulazione, con N droni:
#   N x PX4 SITL (un solo mondo Gazebo) -> agente Micro XRCE-DDS ->
#   drone_bringup/esplorazione.launch.py (ponti, FAST-LIO, pianificatore per drone)
#   -> via -> attesa -> mappe salvate -> mappa 3D colorata.
#
# PIANIFICATORE: dal 30 novembre 2026 C2-Explorer e' tolto (tag git c2x-explorer-finale); il
# nuovo e' EPIC (pacchetto esploratore, PIANIFICATORE=epic, fase 2 di PIANO_EPIC_RL.md). Di
# serie vola ancora il VOLO DI PROVA (PIANIFICATORE=volo_prova: due quadrati e un giro su se stessi, vedi
# drone_bringup/scripts/volo_prova.py), con lo stesso contratto: run, mappa 3D e archivio
# funzionano come in una missione. PIANIFICATORE=nessuno: decollo, giro e hovering, e lo
# script si ferma all'attesa di prontezza. Il quadrato (VOLO_PROVA_LATO, di serie 3 m, e
# VOLO_PROVA_VERSO, +1 a sinistra della prua) deve stare nello spazio libero: empty_room va bene.
#
# Usage: ./run_multi_exploration.sh [mondo] [drone_num]
#   mondo:     QUALSIASI mondo Gazebo: il nome di uno dei mondi del progetto
#              (src/c2x_worlds/worlds: empty_room, cubicle_office, office_small,
#              open_field, parco) o di PX4 (Tools/simulation/gz/worlds), oppure il
#              percorso di un file .sdf. scripts/prepara_mondo.py lo prepara: zona da
#              esplorare, partenza libera, recinto se e' aperto (vedi li'). Default
#              empty_room. SPAWN="x,y[,yaw];..." e BOX="xmin,ymin,xmax,ymax" per
#              scegliere a mano partenze e zona.
#   drone_num: number of UAVs (default 3)
#
# Il risultato di ogni missione, su qualunque mondo, e' la MAPPA 3D (superficie
# colorata dalla telecamera, mostrata a fine run e archiviata in risultati_prova/).
#
# Drone i <-> PX4 SITL instance i-1 <-> Gazebo model x500_mid360_<i-1> <->
# ROS namespace /drone_i. Instance 0 keeps PX4's bare /fmu topics; instance k>0
# is namespaced /px4_k by PX4 itself.

SCENARIO="${1:-empty_room}"
# Sorgente della posa: px4 (EKF con GPS simulato) oppure lio (FAST-LIO su
# lidar+IMU). Con lio parte anche un nodo FAST-LIO per drone.
#   ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh office_small 1
ODOM_SOURCE="${ODOM_SOURCE:-px4}"
# Volo senza GPS: con ODOM_SOURCE=lio si spegne anche il GNSS dentro PX4 e
# l'autopilota si regge sulla visione esterna. Si puo' forzare separatamente per
# provare le due cose in isolamento (PX4_GPS_DENIED=0 tiene il GPS acceso pur
# usando FAST-LIO per l'esplorazione).
if [ "$ODOM_SOURCE" = "lio" ]; then
  PX4_GPS_DENIED="${PX4_GPS_DENIED:-1}"
else
  PX4_GPS_DENIED="${PX4_GPS_DENIED:-0}"
fi
export PX4_GPS_DENIED
DRONE_NUM="${2:-3}"

ROS2_SETUP=/opt/ros/jazzy/setup.bash
# MicroXRCEAgent e' installato in ~/.local/bin (compilato senza sudo).
export PATH="$HOME/.local/bin:$PATH"
# Percorsi RELATIVI alla posizione di questo script: il progetto si puo'
# spostare o copiare su un'altra macchina senza toccare nulla.
#   <progetto>/ros2_ws/scripts/<questo file>
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Trasporto DDS: memoria condivisa con segmento grande, cosi' le scansioni lidar
# (~650 KB) non vengono spezzate in frammenti UDP e perse a raffica. Vedi il
# commento in fastdds_profilo.xml. Vale per tutti i processi lanciati da qui.
export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_profilo.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_profilo.xml"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
PROJECT_DIR="$(cd "$WS_DIR/.." && pwd)"
WS_SETUP=$WS_DIR/install/setup.bash
PX4_DIR=$PROJECT_DIR/PX4-Autopilot
PX4_BUILD=$PX4_DIR/build/px4_sitl_default
LOG_DIR=/tmp/c2x_run_multi
# MISSIONI IN PARALLELO (12 dicembre 2026, richiesta dell'utente: la macchina ha 32 thread). SLOT=1..9
# da' alla run un "posto" isolato dagli altri: dominio ROS 2 (40+SLOT), partizione di Gazebo, porta
# dell'agente XRCE (8888+10*SLOT) e porte MAVLink di PX4 (+20*SLOT, px4-rc.mavlink), cartelle di lavoro
# (/tmp/c2x_run_multi_s<SLOT>, anche per LKH e la diagnostica di EPIC: C2X_TMP) e istanze PX4
# (rootfs/posto<SLOT>); l'archivio prende _s<SLOT>; la pulizia tocca solo i processi della run
# (C2X_RUN_ID nell'ambiente). Senza SLOT tutto come prima. Lanciatore: scripts/serie_parallele.sh.
SLOT="${SLOT:-}"
PX4_ROOTFS="$PX4_BUILD/rootfs"
PX4_ISTANZA_BASE=0
if [ -n "$SLOT" ]; then
  export ROS_DOMAIN_ID=$((40 + SLOT))
  export GZ_PARTITION="c2x_posto$SLOT"
  export PX4_UXRCE_DDS_PORT=$((8888 + 10 * SLOT))
  # PX4 tiene un socket per numero d'istanza (/tmp/px4-sock-<i>): istanze 10*SLOT+i, con modello
  # Gazebo e spazio dei nomi DDS della loro istanza locale i (PX4_GZ_SUFFISSO, PX4_UXRCE_DDS_NS)
  PX4_ISTANZA_BASE=$((10 * SLOT))
  LOG_DIR=/tmp/c2x_run_multi_s$SLOT
  export C2X_TMP="$LOG_DIR"
  PX4_ROOTFS="$PX4_BUILD/rootfs/posto$SLOT"
  mkdir -p "$LOG_DIR" "$PX4_ROOTFS"
fi
export C2X_RUN_ID="run_${SLOT:-0}_$$"
C2X_TMP_DIR="${C2X_TMP:-/tmp}"
# Archivio automatico: a fine run tutto quello che serve a rivederla si copia in
# risultati_prova/<data_ora>_<scenario>_<odom>_v<VEL_MAX>/, nel formato rel_*
# delle campagne (video_replay3d.py, video_demo.py, analisi_campagna.py la leggono
# cosi' com'e'). /tmp/c2x_run_multi viene sovrascritta dalla run successiva e i
# .ulg vengono potati da preflight.sh dopo un giorno: senza archivio una run
# andava persa. ARCHIVIA=0 lo spegne (reliability_campaign.sh archivia per conto suo).
ARCHIVIA="${ARCHIVIA:-1}"
RISULTATI_DIR="$PROJECT_DIR/risultati_prova"
RUN_INIZIO=$(date +%Y-%m-%d_%H%M)
RUN_T0=$(date +%s)
ARCHIVIATA=0
# Mappa realistica (superficie 3D colorata dalla telecamera): vedi
# scripts/registra_mappa.py e scripts/ricostruisci_mappa.py. MAPPA_REALISTICA=0
# la disattiva (la telecamera non viene nemmeno resa da Gazebo).
MAPPA_REALISTICA="${MAPPA_REALISTICA:-1}"
# SOLO_STIMA=1 (collaudo, ottobre 2026): Gazebo, PX4, sensori, stimatore e ponte della
# stima verso PX4, nient'altro (ne' pianificatore ne' ponte dei comandi ne' mappa 3D). Lo
# usa scripts/collaudo/avvia_collaudo.sh sim: a comandare PX4 e' collaudo.py.
SOLO_STIMA="${SOLO_STIMA:-0}"
if [ "$SOLO_STIMA" = "1" ]; then
  MAPPA_REALISTICA=0
  if [ "$ODOM_SOURCE" != "lio" ]; then
    echo "SOLO_STIMA=1 serve con ODOM_SOURCE=lio."; exit 1
  fi
fi
# Telecamera per colorare la mappa 3D: di serie SI' (richiesta, 17 ottobre 2026),
# ma solo per questo. registra_mappa.py tiene un fotogramma chiave ogni 0.3 m o 10
# gradi in /tmp/c2x_run_multi/mappa_realistica_drone<N>/fotogrammi, che
# ricostruisci_mappa.py usa per colorare la superficie: sono file di lavoro, non
# si archiviano in risultati_prova/ e la run successiva li sovrascrive. Nessun video
# (lo streaming di PX4, GstCameraSystem, e' tolto da server.config).
# FOTO=0 = mappa 3D grigia, telecamera mai resa da Gazebo.
FOTO="${FOTO:-1}"
# Giro di 360 gradi a quota di decollo prima del via, in rad/s (0 = nessun
# giro): vedi initial_spin_rate in position_command_bridge.
GIRO_INIZIALE="${GIRO_INIZIALE:-0.5}"
# Finestra interattiva sulla mappa 3D a fine run (ruotabile col mouse): vedi
# scripts/mostra_mappa.py. MOSTRA_MAPPA=0 la disattiva (le campagne lo fanno).
MOSTRA_MAPPA="${MOSTRA_MAPPA:-1}"
# Velocita' massima del pianificatore in m/s (tutti i moduli insieme).
# 0.9 dalla campagna V14 (3 run per valore, senza GPS, office_small):
#   0.6 -> volo 136-148 s, margine minimo dalle pareti 0.82-0.85 m
#   0.9 -> volo  74-90 s,  margine 0.80-0.85 m, copertura 3D 99.7%
#   1.2 -> volo  66-74 s,  margine 0.65-0.70 m, velocita' vera fino a 1.7 m/s
# 0.9 dimezza il volo senza perdere nulla; 1.2 toglie altri 8 s ma avvicina il
# drone alle pareti e supera il tetto di velocita' di PX4.
# Col planner corretto (V15): 0.9 -> missione 88-91 s, margine 0.60-0.81 m;
# 1.2 -> 74-82 s, margine 0.40-0.70 m. 1.0 su richiesta (5 ottobre 2026), misurata
# nelle campagne V29-V30: 8/8 run pulite fra office_small e cubicle_office.
VEL_MAX="${VEL_MAX:-1.0}"
# PROFILO VELOCE (3 dicembre 2026): con VEL_MAX oltre 1 m/s salgono anche i tetti di PX4 (airframe
# 22000: 1.2 m/s e 20 gradi senza GPS), altrimenti PX4 resta indietro alla traiettoria e taglia le
# curve. Il ponte dei comandi e EPIC scalano i loro limiti dagli stessi valori (lancio). Solo
# simulazione: il drone vero ha i suoi profili (run_reale_exploration.sh).
if awk "BEGIN{exit !($VEL_MAX > 1.0)}"; then
  export PX4_VEL_MAX="${PX4_VEL_MAX:-$(awk "BEGIN{printf \"%.2f\", 1.2 * $VEL_MAX}")}"
  export PX4_TILT_MAX="${PX4_TILT_MAX:-30}"
fi
PIANIFICATORE="${PIANIFICATORE:-volo_prova}"
# TEMPO SIMULATO per tutto lo stack (sciame, ottobre 2026): vedi tempo_sim nel launch.
# Con tre droni il Jetson tiene la simulazione sotto RTF 0.4 e lo stack a orologio di
# parete correva 2-3 volte piu' veloce della fisica. 0 = comportamento di prima (solo
# FAST-LIO a tempo simulato). Tutti i tempi di missione delle pagelle sono comunque
# tempi SIMULATI (registro di volo di PX4), cioe' quelli che avrebbe il volo vero.
TEMPO_SIM="${TEMPO_SIM:-1}"
REGISTRATORI=()
BAG_DIR=""     # bag di FAST-LIO in corso (BAG_LIO=1), vedi piu' sotto
# Quanto si aspetta il "finished exploration" prima di salvare le mappe e uscire.
# Era 900 s, e siccome agisce indipendentemente dal tetto della campagna,
# all'esplorazione non sono mai stati concessi piu' di 900 s: ogni run finiva a
# ~972 s (900 + avvio) con finiti=0/3, e sembrava che l'esplorazione non
# completasse mai quando in realta' non le era mai stato dato il tempo di
# provarci. cubicle_office e' 31x31 m percorsi a 0.6 m/s da tre droni.
FINISH_TIMEOUT_S="${FINISH_TIMEOUT_S:-2400}"
WARMUP_S="${WARMUP_S:-0}"
                       # Azzerato: l'handshake di prontezza verifica la
                       # condizione VERA (ogni drone dichiara odometria, mappa e
                       # frontiere viste), quindi non resta niente da
                       # approssimare con un cronometro.
                       # Era 30 s fissi, ed erano il 33% della finestra di
                       # missione: i droni stavano fermi ad accumulare la prima
                       # scansione perche' altrimenti il primo controllo delle
                       # frontiere non trovava nulla e l'automa concludeva
                       # "niente da esplorare". Ora quel caso e' gestito nel
                       # codice - triggerCallback non conclude piu' su zero
                       # frontiere e il ramo IDLE ha un periodo di grazia
                       # (min_explore_time_) - quindi qui basta il tempo di far
                       # arrivare la prima nuvola.
STALE_WARN_S=30
MAX_TRIGGER_ATTEMPTS=5
# Quanto si aspetta che TUTTI i droni raggiungano WAIT_TRIGGER, a partire dal
# lancio dello stack di esplorazione. Misurato: i nodi impiegano 9-11 s: non e'
# l'allocazione della mappa a pesare, ma l'attesa della prima odometria da PX4,
# che dipende da quanto e' carica la macchina. Erano 45 s fissi e su open_field
# la run veniva abortita prima di cominciare; 60 s sono cinque volte il tempo
# misurato senza allungare inutilmente ogni run di una campagna.
# 120 s: la prontezza ora comprende anche decollo e giro iniziale (~25 s).
READY_TIMEOUT_S="${READY_TIMEOUT_S:-120}"

if ! [[ "$DRONE_NUM" =~ ^[0-9]+$ ]] || [ "$DRONE_NUM" -lt 1 ]; then
  echo "drone_num non valido: $DRONE_NUM (serve un intero >= 1)"
  exit 1
fi
# JETSON=1 (10 dicembre 2026): ritmi del pianificatore per la Jetson Orin Nano (6 core A78AE a 1.5
# GHz, ~5 volte piu' lenti di un core del Ryzen 9950X): 3 thread OpenMP, giro globale ogni 0.5 s, una
# nuvola su 2 per mappa, frontiere e foto (esploratore/cpu.hpp, CloudOdomCallback). Di serie sulle
# macchine aarch64; sul PC si prova con scripts/emula_jetson.sh (cubicle_office, 99.8% delle foto in
# 360 s col giro ogni 0.5 s, 388 s ogni 0.3: il nodo ha un solo thread e il giro lo blocca).
JETSON="${JETSON:-$([ "$(uname -m)" = aarch64 ] && echo 1 || echo 0)}"
if [ "$JETSON" = "1" ]; then
  export FILI_PIANIFICATORE="${FILI_PIANIFICATORE:-3}" PERIODO_GIRO="${PERIODO_GIRO:-0.5}" NUVOLA_OGNI="${NUVOLA_OGNI:-2}"
fi
# POSTPRODUZIONE=1 (di serie, 10 dicembre 2026): la run archivia anche i dati grezzi della mappa in
# risultati_prova/<run>/grezzi (non in git), per ricostruire dopo il volo, su un computer potente,
# qualcosa di meglio della mappa fatta qui (scripts/postproduzione.py): i fotogrammi chiave della
# webcam con pose e intrinseci (fotogrammi/pose.json), la nuvola completa del lidar a 2 cm
# (punti.npz) e le scansioni una per una (scansioni.npz, SCANSIONI=1: di serie sul PC, non sul
# Jetson per la RAM). ~1 GB in cubicle_office. POSTPRODUZIONE=0: solo le mappe finite, come prima.
# SCANSIONI_VOXEL (m, 11 dicembre 2026): voxel di ogni scansione salvata (di serie 0.04 di
# registra_mappa.py); 0.005 = praticamente i punti grezzi del lidar, per la nuvola densa e precisa
# (raffina_mappa.py --voxel 0.005, poi nuvola_precisa.py).
POSTPRODUZIONE="${POSTPRODUZIONE:-1}"
# OGGETTI (14 dicembre 2026): classi degli oggetti da ispezionare, es. OGGETTI="auto,idrante" (nomi
# inglesi dei rilevatori o sinonimi italiani, scripts/oggetti.py). Con FOTO=1 parte
# scripts/rileva_oggetti.py (RILEVATORE: "verita", di serie, solo simulazione: gli oggetti veri del
# mondo; "onnx": YOLO11n con onnxruntime, la rete del drone vero, modelli_oggetti/yolo11n.onnx; "yolo":
# ultralytics, pesi in MODELLO_OGGETTI) sui fotogrammi della webcam fino a 30 al secondo; appena ne
# conferma uno il pianificatore lascia la mappa e ci gira intorno su due anelli, basso e alto
# (esploratore, ispezione.h), con le foto fitte (registra_mappa.py), poi riprende la mappa. Dopo
# l'atterraggio (14 dicembre 2026, l'utente: "salvare tutto il necessario e farlo al momento
# dell'atterraggio") la run archivia gli oggetti (rel_oggetti_1.json) e, con POSTPRODUZIONE=1, ne fa i
# gemelli digitali (scripts/gemello_digitale.py, in <run>/gemelli/) e il video di ognuno (giro.mp4).
OGGETTI="${OGGETTI:-}"
RILEVATORE="${RILEVATORE:-verita}"
# IR=1 (14 dicembre 2026): registra anche la telecamera a infrarossi del modello (camera_ir_link,
# registra_mappa.py --ir): a ogni fotogramma chiave quello a infrarossi piu' vicino, che il gemello usa dove
# le foto a colori sono buie. Gazebo non simula l'infrarosso (disegna la stessa scena in grigio): serve a
# provare il percorso dei dati del drone vero, non migliora i gemelli simulati.
IR="${IR:-0}"
# FOTO_TUTTE=1 (15 dicembre 2026, l'utente: "non scartare nessuna foto"): registra_mappa.py salva TUTTI i
# fotogrammi della webcam, 30 al secondo, per tutta la missione (di serie solo durante le ispezioni; fuori, uno
# ogni 0.3 m o 10 gradi, il piu' nitido). ~15 mila foto e ~6 GB a missione nel parco: la post-produzione dura
# di piu'.
FOTO_TUTTE="${FOTO_TUTTE:-0}"
# MAX_FLIGHT_Z (m, 15 dicembre 2026): tetto di volo del riferimento e dei punti di vista (di serie 2.0, il
# valore del lancio). Nel parco con 2 m la webcam (54 gradi di campo verticale, 8.6 verso il basso) non vede
# le chiome e le pareti fra 2 e 6 m: senza texture 236 dei 277 m2 mancanti dentro la zona (run 1144).
MAX_FLIGHT_Z="${MAX_FLIGHT_Z:-2.0}"
[ "$MAX_FLIGHT_Z" != "2.0" ] && export QUOTA_ZONA="$MAX_FLIGHT_Z"   # zona alta quanto il volo (prepara_mondo.py)
# BAG_COMPLETO=1 (15 dicembre 2026, fase 1 di PIANO_DRONE_PC.md, l'utente: "il drone raccoglie i dati e il
# computer produce tutti i risultati"): la missione registra in <run>/volo/ (rosbag2 MCAP a pezzi da 1 GB, non
# in git) i dati grezzi che registrerebbe il drone vero: la nuvola del lidar com'e' uscita da Gazebo (prima
# dell'adattatore: l'equivalente di /livox/lidar), l'IMU, le foto JPEG della webcam, gli infrarossi con IR=1,
# ispezioni e oggetti, e le stime di bordo (FAST-LIO e odom_world) per il confronto. Le foto le comprime
# scripts/comprimi_camera.py come la webcam TOALLIN, e registratore della mappa e riconoscimento degli oggetti
# usano quelle, come sul drone. scripts/dal_volo.sh rifa' tutto sul PC partendo solo dalla registrazione.
# Un drone solo, con MAPPA_REALISTICA=1 e FOTO=1. ~25 MB/s, una ventina di GB per una missione nel parco.
BAG_COMPLETO="${BAG_COMPLETO:-0}"
if [ "$BAG_COMPLETO" = "1" ] && [ "$DRONE_NUM" -gt 1 ]; then
  echo "ATTENZIONE: BAG_COMPLETO=1 vale per un drone solo: registrazione completa spenta."
  BAG_COMPLETO=0
fi
CAMERA_JPEG=/drone_1/camera/image/compressed   # foto JPEG della webcam simulata (comprimi_camera.py)
if [ "$POSTPRODUZIONE" = "1" ] && [ "$JETSON" != "1" ]; then SCANSIONI="${SCANSIONI:-1}"; fi
# Le attese qui sotto sono in secondi di PARETE, mentre lo stack (con TEMPO_SIM=1) e i
# suoi tetti di tempo (fsm.max_explore_time, fase di visita) contano secondi SIMULATI: con
# N droni il Jetson simula a ~1/N della velocita' di un drone solo, quindi le attese di
# serie crescono con N. Restano solo reti di sicurezza contro un blocco: la fine vera la
# segnalano i droni nel registro.
if [ "$DRONE_NUM" -gt 1 ] && [ "$TEMPO_SIM" = "1" ]; then
  FINISH_TIMEOUT_S="${FINISH_TIMEOUT_S_SCIAME:-$((FINISH_TIMEOUT_S * DRONE_NUM))}"
  READY_TIMEOUT_S="${READY_TIMEOUT_S_SCIAME:-$((READY_TIMEOUT_S * DRONE_NUM))}"
fi
# Registratore della mappa 3D: uno solo, anche per lo sciame (mappa FUSA, vedi
# registra_mappa.py). Un drone: la cartella di sempre.
if [ "$DRONE_NUM" -gt 1 ]; then
  MAPPA_DIR="$LOG_DIR/mappa_realistica_sciame"
else
  MAPPA_DIR="$LOG_DIR/mappa_realistica_drone1"
fi

mkdir -p "$LOG_DIR"
# Copia di tutto quello che lo script scrive a terminale: finisce nell'archivio
# come rel_run_1.log (il formato delle campagne). tee ignora Ctrl+C: se morisse
# con lo script, la prima riga scritta dalla pulizia ucciderebbe lo script (SIGPIPE)
# a meta' pulizia, lasciando PX4 e Gazebo accesi. Esce da solo a fine script.
exec > >(trap '' INT TERM; exec tee "$LOG_DIR/run.log") 2>&1

# Archivia la run in risultati_prova/ (vedi ARCHIVIA in cima). Senza punti.npz,
# la nuvola lidar grezza da 100-400 MB: la mappa 3D finita (.ply) basta per
# guardarla e per i video; serve solo a rifare la ricostruzione, e in quel caso va
# copiata a mano da /tmp/c2x_run_multi/mappa_realistica_drone<N>/ prima della run
# successiva. $1 = suffisso del nome ("_interrotta" se la run non e' arrivata alla fine).
archivia_run() {
  [ "$ARCHIVIA" = "1" ] && [ "$ARCHIVIATA" = "0" ] || return 0
  [ -s "$LOG_DIR/exploration.log" ] || return 0
  ARCHIVIATA=1
  local nome="${RUN_INIZIO}_${MONDO_NOME:-mondo}_${ODOM_SOURCE}_v${VEL_MAX}${SLOT:+_s$SLOT}"
  [ "$DRONE_NUM" -gt 1 ] && nome="${nome}_${DRONE_NUM}droni"
  local dst="$RISULTATI_DIR/${nome}$1"
  [ -e "$dst" ] && dst="${dst}_$(date +%S)"
  mkdir -p "$dst" || { echo "    ATTENZIONE: archivio non creato in $dst"; return 1; }
  cp "$LOG_DIR/exploration.log" "$dst/rel_expl_1.log"
  RUN_ARCHIVIO="$dst"
  # Oggetti riconosciuti e ispezioni (OGGETTI)
  cp "$LOG_DIR/oggetti_drone1/oggetti.json" "$dst/rel_oggetti_1.json" 2>/dev/null
  cp "$LOG_DIR/rileva_oggetti.log" "$dst/rel_oggetti_1.log" 2>/dev/null
  # Bag di FAST-LIO (BAG_LIO=1): resta fuori dall'archivio, col nome della run
  if [ -n "$BAG_DIR" ] && [ -d "$BAG_DIR" ]; then
    local bag_finale="$(dirname "$BAG_DIR")/$(basename "$dst")"
    mv "$BAG_DIR" "$bag_finale" && echo "$bag_finale" > "$dst/rel_bag_lio.txt"
  fi
  # Registrazione completa del volo (BAG_COMPLETO=1): nell'archivio, in volo/, con volo.yaml (cio' che serve a
  # dal_volo.sh per rifare tutto sul PC)
  if [ -d "$LOG_DIR/volo" ]; then
    mv "$LOG_DIR/volo" "$dst/volo" && cp "$LOG_DIR/volo.yaml" "$dst/volo/" 2>/dev/null
    cp "$LOG_DIR/bag_volo.log" "$LOG_DIR/comprimi_camera.log" "$dst/volo/" 2>/dev/null
  fi
  # Il mondo come e' stato volato: descrizione (origine, partenze, zona), mondo
  # normalizzato e configurazione dello stack.
  cp "$LOG_DIR/mondo/mondo.json" "$dst/rel_mondo.json" 2>/dev/null
  cp "$LOG_DIR/mondo/config.yaml" "$dst/rel_config.yaml" 2>/dev/null
  cp "$LOG_DIR/mondo/$MONDO_NOME.sdf" "$dst/rel_mondo.sdf" 2>/dev/null
  # Mappa del planner (drone 1 senza suffisso, come in reliability_campaign.sh).
  cp "$C2X_TMP_DIR/c2x_explored_map_drone1.pcd" "$dst/rel_map_1.pcd" 2>/dev/null
  local d i src ulg
  for d in $(seq 2 "$DRONE_NUM"); do
    cp "$C2X_TMP_DIR/c2x_explored_map_drone$d.pcd" "$dst/rel_map_1_$d.pcd" 2>/dev/null
  done
  # Mappa 3D: un drone -> rel_mappa3d_1_1 come sempre; sciame -> la mappa FUSA di tutti i
  # droni in rel_mappa3d_1_sciame.
  if [ -d "$MAPPA_DIR" ]; then
    local dmappa="$dst/rel_mappa3d_1_1"
    [ "$DRONE_NUM" -gt 1 ] && dmappa="$dst/rel_mappa3d_1_sciame"
    mkdir -p "$dmappa"
    cp "$MAPPA_DIR"/anteprima_*.png "$MAPPA_DIR"/mappa_realistica.ply "$MAPPA_DIR"/nuvola_colorata.ply \
      "$dmappa/" 2>/dev/null
    # I fotogrammi della telecamera NON si archiviano: servono solo a colorare la
    # mappa 3D, gia' fatta qui sopra (vedi FOTO in cima). Le loro pose si' (piccole):
    # dicono quale drone ha fotografato cosa.
    cp "$MAPPA_DIR/fotogrammi/pose.json" "$dmappa/pose_fotogrammi.json" 2>/dev/null
    # POSTPRODUZIONE=1: anche i dati grezzi (vedi in cima), per scripts/postproduzione.py
    if [ "$POSTPRODUZIONE" = "1" ]; then
      mkdir -p "$dst/grezzi"
      cp -r "$MAPPA_DIR/fotogrammi" "$dst/grezzi/" 2>/dev/null
      cp "$MAPPA_DIR"/punti.npz "$MAPPA_DIR"/scansioni.npz "$dst/grezzi/" 2>/dev/null
    fi
    # RAFFINA=1: la mappa raffinata e' quella principale, quella del volo resta accanto. pose_fotogrammi.json e'
    # sempre nella terna di mappa_realistica.ply (qui le pose raffinate): superficie_texture.py le usa con le foto
    # di grezzi/fotogrammi, dove le pose sono del volo (ricostruisci_mappa.superficie_e_pose, 16 dicembre 2026)
    if [ -f "$MAPPA_DIR/raffinata/mappa_realistica.ply" ]; then
      mv "$dmappa/mappa_realistica.ply" "$dmappa/mappa_realistica_volo.ply" 2>/dev/null
      cp "$MAPPA_DIR"/raffinata/anteprima_*.png "$MAPPA_DIR/raffinata/mappa_realistica.ply" \
        "$MAPPA_DIR/raffinata/nuvola_colorata.ply" "$dmappa/" 2>/dev/null
      cp "$MAPPA_DIR/raffinata/fotogrammi/pose.json" "$dmappa/pose_fotogrammi.json" 2>/dev/null
    fi
  fi
  for i in $(seq 0 $((DRONE_NUM - 1))); do
    cp "$LOG_DIR/px4_$i.log" "$dst/rel_px4_1_$i.log" 2>/dev/null
    # Registro di volo: il piu' recente dell'istanza, ma solo se scritto durante
    # QUESTA run (altrimenti, se PX4 non ha registrato, si archivierebbe quello
    # di una run precedente).
    ulg=$(find "$PX4_ROOTFS/instance_$i/log" -name '*.ulg' -newermt "@$RUN_T0" \
            -printf '%T@ %p\n' 2>/dev/null | sort -n | tail -1 | cut -d' ' -f2-)
    [ -n "$ulg" ] && cp "$ulg" "$dst/rel_ulog_1_$i.ulg"
  done
  local cpu_min cpu_max
  cpu_min=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_min_freq 2>/dev/null)
  cpu_max=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null)
  {
    echo "inizio:          $(date -d "@$RUN_T0" '+%Y-%m-%d %H:%M:%S')"
    echo "fine:            $(date '+%Y-%m-%d %H:%M:%S')${1:+  (run interrotta)}"
    echo "comando:         ODOM_SOURCE=$ODOM_SOURCE PIANIFICATORE=$PIANIFICATORE${VOLO_PROVA_LATO:+ VOLO_PROVA_LATO=$VOLO_PROVA_LATO}${VOLO_PROVA_VERSO:+ VOLO_PROVA_VERSO=$VOLO_PROVA_VERSO}${VOLO_PROVA_ACC:+ VOLO_PROVA_ACC=$VOLO_PROVA_ACC}${VOLO_PROVA_IMB:+ VOLO_PROVA_IMB=$VOLO_PROVA_IMB} VEL_MAX=$VEL_MAX${IMBARDATA_MAX:+ IMBARDATA_MAX=$IMBARDATA_MAX}${PESO_IMBARDATA_GIRO:+ PESO_IMBARDATA_GIRO=$PESO_IMBARDATA_GIRO}${EPIC_PARAMETRI:+ EPIC_PARAMETRI=\"$EPIC_PARAMETRI\"}${FASTLIO_PARAMETRI:+ FASTLIO_PARAMETRI=\"$FASTLIO_PARAMETRI\"}${SCANSIONI:+ SCANSIONI=$SCANSIONI}${SCANSIONI_VOXEL:+ SCANSIONI_VOXEL=$SCANSIONI_VOXEL} GIRO_INIZIALE=$GIRO_INIZIALE MAPPA_REALISTICA=$MAPPA_REALISTICA FOTO=$FOTO TEMPO_SIM=$TEMPO_SIM${GPU_EGL:+ GPU_EGL=$GPU_EGL}${PX4_VEL_P_ACC:+ PX4_VEL_P_ACC=$PX4_VEL_P_ACC}${PX4_VEL_MAX:+ PX4_VEL_MAX=$PX4_VEL_MAX}${PX4_TILT_MAX:+ PX4_TILT_MAX=$PX4_TILT_MAX}${SALTO_RIFERIMENTO:+ SALTO_RIFERIMENTO=$SALTO_RIFERIMENTO}${QUOTA_MINIMA:+ QUOTA_MINIMA=$QUOTA_MINIMA}${BAG_LIO:+ BAG_LIO=$BAG_LIO}${RAFFINA:+ RAFFINA=$RAFFINA} POSTPRODUZIONE=$POSTPRODUZIONE JETSON=$JETSON${PAVIMENTO_PIATTO:+ PAVIMENTO_PIATTO=$PAVIMENTO_PIATTO}${VOLO_SUOLO:+ VOLO_SUOLO=$VOLO_SUOLO}${SPAWN:+ SPAWN=\"$SPAWN\"}${BOX:+ BOX=\"$BOX\"}${OGGETTI:+ OGGETTI=\"$OGGETTI\" RILEVATORE=$RILEVATORE}$([ "$IR" = 1 ] && echo " IR=1")$([ "$FOTO_TUTTE" = 1 ] && echo " FOTO_TUTTE=1")$([ "$MAX_FLIGHT_Z" != "2.0" ] && echo " MAX_FLIGHT_Z=$MAX_FLIGHT_Z")$([ "$BAG_COMPLETO" = 1 ] && echo " BAG_COMPLETO=1") ./scripts/run_multi_exploration.sh $SCENARIO $DRONE_NUM"
    echo "droni:           $DRONE_NUM"
    echo "RTF medio:       $( [ -s "$LOG_DIR/rtf.txt" ] && awk '{s+=$1; n++} END {if (n) printf "%.2f (%d campioni)", s/n, n}' "$LOG_DIR/rtf.txt" || echo '-')"
    echo "mondo:           $MONDO_NOME ($MONDO_ORIGINE)"
    echo "GPS in PX4:      $([ "$PX4_GPS_DENIED" = 1 ] && echo spento || echo acceso)"
    echo "GUI di Gazebo:   ${SHOW_GUI:-n}"
    echo "macchina:        $(uname -m), clock CPU fissati: $([ -n "$cpu_min" ] && [ "$cpu_min" = "$cpu_max" ] && echo si || echo no)"
    echo "esplorazione finita: $(grep -c 'has finished expl' "$LOG_DIR/exploration.log")/$DRONE_NUM droni"
    echo "crash rilevati:      $(grep -c 'CRASH DETECTED' "$LOG_DIR/exploration.log")"
    echo "divergenze FAST-LIO: $(grep -c 'DIVERGENZA FAST-LIO' "$LOG_DIR/exploration.log")"
  } > "$dst/run.txt"
  cp "$LOG_DIR/run.log" "$dst/rel_run_1.log" 2>/dev/null
  echo "    Run archiviata in $dst ($(du -sh "$dst" | cut -f1))"
}

# All pkill/rm on /dev/shm below only ever run either before anything is
# launched, or in the EXIT trap after everything has been asked to die - never
# while the stack is live. Cleaning DDS shared-memory segments out from under
# still-running nodes corrupts their discovery state.

PIDS=()
cleanup() {
  echo ""
  echo "[cleanup] Arresto di tutti i processi..."
  # registrazione del volo (BAG_COMPLETO=1) ancora aperta (run interrotta): SIGINT, che chiude i file MCAP
  # col loro indice; uccisa con -9 andrebbe reindicizzata (ros2 bag reindex)
  if [ -n "$BAG_VOLO_PID" ] && kill -0 "$BAG_VOLO_PID" 2>/dev/null; then
    kill -INT "$BAG_VOLO_PID" 2>/dev/null
    for i in 1 2 3 4 5; do kill -0 "$BAG_VOLO_PID" 2>/dev/null || break; sleep 1; done
  fi
  for pid in "${PIDS[@]}"; do
    kill -9 "$pid" 2>/dev/null
  done
  if [ -n "$SLOT" ]; then
    # posto: solo i processi di QUESTA run (hanno C2X_RUN_ID nell'ambiente, anche gli orfani)
    local p
    for p in $(grep -lsa "C2X_RUN_ID=$C2X_RUN_ID" /proc/[0-9]*/environ 2>/dev/null | cut -d/ -f3); do
      [ "$p" != "$$" ] && kill -9 "$p" 2>/dev/null
    done
    # memoria condivisa DDS dei processi appena chiusi: solo i segmenti zombie (fastdds shm clean lascia
    # quelli degli altri posti); senza, 16 GB in /dev/shm dopo un pomeriggio di batterie (14 dic 2026)
    sleep 1
    ( source "$ROS2_SETUP" >/dev/null 2>&1; fastdds shm clean >/dev/null 2>&1 )
  else
    pkill -9 -f "MicroXRCEAgent" 2>/dev/null
    pkill -9 -f "bin/px4" 2>/dev/null
    pkill -9 -f "gz sim" 2>/dev/null
    pkill -9 -f "parameter_bridge" 2>/dev/null
    pkill -9 -f "c2x_px4_bridge" 2>/dev/null
    pkill -9 -f "esploratore" 2>/dev/null   # il pianificatore nuovo (PIANO_EPIC_RL.md)
    pkill -9 -f "fastlio_mapping" 2>/dev/null
    pkill -9 -f "registra_mappa.py" 2>/dev/null
    pkill -9 -f "rileva_oggetti.py" 2>/dev/null
    pkill -9 -f "comprimi_camera.py" 2>/dev/null
  fi
  # Run chiusa a meta' (Ctrl+C in volo, errore): se lo stack era partito si
  # archivia quello che c'e'. A fine run normale e' gia' archiviata.
  # Le sessioni di collaudo (SOLO_STIMA=1) non sono missioni: niente archivio in risultati_prova.
  [ -n "$EXPL_PID" ] && [ "$SOLO_STIMA" != "1" ] && archivia_run "_interrotta"
}
# Con Ctrl+C o SIGTERM a meta' run, dopo la pulizia si ESCE (ottobre 2026): prima il trap
# ripuliva e poi lo script riprendeva il ciclo di attesa in cui si trovava, girando a vuoto
# fino ai tetti di tempo (fino a 2400 s con PX4 e Gazebo gia' spenti). La pulizia e'
# idempotente (l'archivio e' protetto da ARCHIVIATA), quindi il secondo giro su EXIT non nuoce.
trap cleanup EXIT
trap 'cleanup; exit 130' INT TERM

# Fattore di tempo reale di Gazebo (simulato/parete), un campione: va in rtf.txt e nel
# riepilogo della run. Con piu' droni dice quanto piu' lenta del vero e' la simulazione
# (e quindi quanto dura in parete una missione di N secondi simulati).
campiona_rtf() {
  local rtf
  rtf=$(timeout 5 gz topic -e -n 1 -t "/world/$PX4_GZ_WORLD/stats" 2>/dev/null |
        awk '/real_time_factor/ {print $2; exit}')
  [ -n "$rtf" ] && echo "$rtf" >> "$LOG_DIR/rtf.txt" && echo "$rtf"
}

print_progress() {
  local log_mtime now stale_s
  for d in $(seq 1 "$DRONE_NUM"); do
    local last_line
    last_line=$(grep -E "drone_$d\]|Drone $d " "$LOG_DIR/exploration.log" 2>/dev/null |
      grep -E "\[FSM\]:|Triggered|finished exploration|No coverable frontier|CRASH DETECTED" |
      tail -1)
    [ -z "$last_line" ] && last_line="(nessuna attivita registrata ancora)"
    echo "  [drone $d] ${last_line}"
  done
  log_mtime=$(stat -c %Y "$LOG_DIR/exploration.log" 2>/dev/null || echo 0)
  now=$(date +%s)
  stale_s=$((now - log_mtime))
  if [ "$stale_s" -ge "$STALE_WARN_S" ]; then
    echo "    ATTENZIONE: nessuna nuova riga di log da ${stale_s}s - potrebbe essersi bloccato"
    echo "    (o e' semplicemente impegnato a ricalcolare la mappa su una scena complessa)."
  fi
}

echo "=== C2-Explorer multi-UAV: avvio (mondo: $SCENARIO, droni: $DRONE_NUM) ==="
read -r -p "Vuoi vedere la GUI 3D di Gazebo? (y/N - no e' piu' leggero per la CPU e per la reattivita' del planner): " SHOW_GUI
SHOW_GUI=${SHOW_GUI:-n}

# --- Il mondo: qualsiasi .sdf, preparato da prepara_mondo.py ---
# Scrive in $LOG_DIR/mondo il mondo normalizzato, la configurazione dello stack e
# mondo.env (nome, percorsi, pose di partenza "x,y,z,roll,pitch,yaw"). Per i mondi
# gia' tarati (cubicle_office, parco, ...) pose e configurazione sono quelle misurate
# nelle campagne, per gli altri si ricavano dalla geometria del mondo.
# QUOTA DI PARTENZA 0.227 m in tutte le pose: e' l'altezza a cui sta il corpo
# dell'x500 appoggiato sui pattini (pattini 0.2195 + 0.0075 sotto base_link, vedi
# x500_base/model.sdf). La stessa z va ai ponti come origine della terna locale nel
# mondo. Prima era 0.1 (quota di lancio, con i pattini 13 cm sotto il pavimento:
# Gazebo faceva rimbalzare il modello fino a 0.227) e tutta la mappa, col GPS e
# senza, risultava 12.7 cm piu' bassa del vero.
rm -rf "$LOG_DIR/mondo"
if ! PATH=/usr/bin:$PATH /usr/bin/python3 "$SCRIPT_DIR/prepara_mondo.py" "$SCENARIO" \
       --droni "$DRONE_NUM" --uscita "$LOG_DIR/mondo"; then
  echo "Mondo non utilizzabile: non avvio la simulazione."
  exit 1
fi
# shellcheck disable=SC1091
source "$LOG_DIR/mondo/mondo.env"
PX4_GZ_WORLD="$MONDO_NOME"
# VOLO A QUOTA COSTANTE DAL SUOLO (9 dicembre 2026, richiesta dell'utente: sempre 1.3 m da terra,
# anche su salite e discese): di serie col pianificatore EPIC, VOLO_SUOLO=0 lo spegne (quote
# assolute come prima). Vedi PROVENIENZA.md 29 in src/esploratore. In cubicle_office e' anche piu'
# veloce: 204 s invece di 293 (2 run), foto 96-98% invece di 100.
if [ "$PIANIFICATORE" = "epic" ]; then VOLO_SUOLO="${VOLO_SUOLO:-1.3}"; fi
if [ -n "${VOLO_SUOLO:-}" ] && [ "$VOLO_SUOLO" != "0" ]; then export VOLO_SUOLO; else unset VOLO_SUOLO; fi
# VINCOLO DI PAVIMENTO PIATTO di FAST-LIO (nota 5 in c2x_sim.yaml): di serie nei mondi col pavimento
# piano, dove toglie lo scivolamento di quota (da 47 a 2 cm); mai dove il suolo non e' piano (rampe,
# parco: la piattaforma dei giochi sembrerebbe pavimento). PAVIMENTO_PIATTO=0 lo spegne.
case "$MONDO_NOME" in
  cubicle_office|office_small|office_small_texture|empty_room) PAVIMENTO_PIATTO="${PAVIMENTO_PIATTO:-1}" ;;
esac
if [ "${PAVIMENTO_PIATTO:-0}" = "1" ]; then export PAVIMENTO_PIATTO; else unset PAVIMENTO_PIATTO; fi
# Modelli del mondo (accanto al file, del progetto, di PX4, ...): Gazebo li trova da
# qui, senza rete per quelli gia' presenti.
export GZ_SIM_RESOURCE_PATH="$MONDO_RISORSE${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
# GPU_EGL=1: sensori di Gazebo disegnati dalla GPU NVIDIA anche senza la sessione al monitor
# (desktop remoto xrdp, ssh). /dev/dri e' solo dell'utente seduto al monitor e Gazebo ripiegava
# su llvmpipe (CPU, mondo caricato in oltre 60 s); /dev/nvidia* invece e' di tutti, e l'EGL di
# NVIDIA in modalita' headless lo usa direttamente (pc-frasco, 1 dicembre 2026). La bandiera
# --headless-rendering passa da PX4_GZ_SIM_RENDER_ENGINE, che px4-rc.gzsim aggiunge senza
# virgolette alla riga di gz sim (niente modifiche a PX4).
if [ "${GPU_EGL:-0}" = 1 ]; then
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
fi

# Preparazione: eliminazione dei residui, potatura dei registri, verifica di
# risorse, file e allineamento dei binari ai sorgenti. Vedi scripts/preflight.sh
# per il guasto reale dietro ognuno dei controlli.
#
# Sostituisce una pulizia che uccideva i figli ma NON lo script di run: quello
# restava vivo e ne riavviava altri, ed e' cosi' che sono arrivate a convivere
# quattro simulazioni, una delle quali da 8 ore. Ora, se la macchina non si
# riesce a sgomberare, la run non parte affatto invece di misurare rumore.
# shellcheck source=preflight.sh
source "$SCRIPT_DIR/preflight.sh"
if ! preflight "$MONDO_SDF" "$DRONE_NUM"; then
  echo "Preparazione fallita: non avvio la simulazione."
  exit 1
fi

# Il demone ROS va riavviato dopo la pulizia della memoria condivisa, altrimenti
# conserva riferimenti a nodi che non esistono piu'.
# Tetto di 20 s (19 ottobre 2026): due volte "ros2 daemon stop" e' rimasto fermo per 6 e 46
# minuti, e la run con lui.
timeout 20 bash -c "source $ROS2_SETUP; ros2 daemon stop" >/dev/null 2>&1
timeout 20 bash -c "source $ROS2_SETUP; ros2 daemon start" >/dev/null 2>&1
sleep 1

# --- 1. PX4 SITL instances (the first one also brings up the Gazebo world) ---
echo "[1/6] Avvio di $DRONE_NUM istanze PX4 SITL + Gazebo (mondo: $PX4_GZ_WORLD)..."
# Ambiente di Gazebo per PX4: px4-rc.gzsim legge ../gz_env.sh dalla cartella
# dell'istanza. Quello scritto dalla build di PX4 contiene percorsi ASSOLUTI della
# macchina su cui e' stata fatta la build (e la cartella dei mondi di PX4): lo si
# riscrive a ogni run dai percorsi di QUESTA copia del progetto, con la cartella del
# mondo preparato. Cosi' il progetto si sposta o si copia senza toccare nulla.
MODELLI_PX4="$PX4_DIR/Tools/simulation/gz/models"
MODELLI_RUN="$MODELLI_PX4"
cat > "$PX4_ROOTFS/gz_env.sh" <<GZENV
#!/usr/bin/env bash
# SCRITTO DA scripts/run_multi_exploration.sh a ogni run (percorsi di questa copia).
export PX4_GZ_MODELS=$MODELLI_RUN
export PX4_GZ_WORLDS=$LOG_DIR/mondo
export PX4_GZ_PLUGINS=$PX4_BUILD/src/modules/simulation/gz_plugins
export PX4_GZ_SERVER_CONFIG=$PX4_DIR/src/modules/simulation/gz_bridge/server.config

export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:\$PX4_GZ_MODELS:$MODELLI_PX4:\$PX4_GZ_WORLDS
export GZ_SIM_SYSTEM_PLUGIN_PATH=\$GZ_SIM_SYSTEM_PLUGIN_PATH:\$PX4_GZ_PLUGINS
export GZ_SIM_SERVER_CONFIG_PATH=\$PX4_GZ_SERVER_CONFIG
GZENV
for d in $(seq 1 "$DRONE_NUM"); do
  inst=$((d - 1))
  pose="${SPAWN_POSES[$inst]}"
  : > "$LOG_DIR/px4_$inst.log"
  # Each instance needs its own working directory (dataman/parameter/log files),
  # and px4-rc.gzsim sources ../gz_env.sh relative to it - hence a subdirectory
  # of rootfs/, where the build puts that file. Same layout as PX4's own
  # Tools/simulation/sitl_multiple_run.sh.
  inst_dir="$PX4_ROOTFS/instance_$inst"
  mkdir -p "$inst_dir"
  # PX4 SALVA I PARAMETRI SU FILE E LI RILEGGE AL RIAVVIO. Sembra un dettaglio
  # e invece rende le run non riproducibili: l'airframe 22000 imposta i
  # parametri del volo senza GPS dentro un "if", ma non ha un ramo "else" che
  # li ripristini, quindi una run con PX4_GPS_DENIED=0 EREDITA la
  # configurazione senza GPS della run precedente.
  # E' gia' successo: una prova di controllo che doveva volare COL GPS e'
  # partita con EKF2_GPS_CTRL=0 ereditato, il drone non si e' nemmeno armato e
  # la prova non misurava quello che credevo.
  # Cancellare il file qui e' piu' solido di un ramo "else": non serve
  # conoscere i valori predefiniti di ogni parametro, e ogni run riparte
  # esattamente dalla definizione dell'airframe.
  rm -f "$inst_dir"/parameters.bson "$inst_dir"/parameters_backup.bson
  (
    # Niente source di ROS2 qui: su Jazzy il setup mette in testa al PATH il
    # 'gz' ridotto di gz_tools_vendor (solo transport/msgs, senza 'gz sim'), e
    # px4-rc.gzsim concluderebbe "Gazebo gz sim not found". PX4 parla con ROS
    # tramite l'agente XRCE, l'ambiente ROS non gli serve.
    cd "$inst_dir" || exit 1
    # Librerie di PX4 e dei suoi plugin Gazebo (libOpticalFlow.so per il plugin del
    # flusso ottico): dalla build di QUESTA copia. I binari hanno scritto dentro il
    # percorso ASSOLUTO della build originale (RUNPATH), e da una copia del progetto
    # Gazebo caricava la libreria della cartella vecchia (visto in /proc/<pid>/maps);
    # LD_LIBRARY_PATH viene cercato prima del RUNPATH.
    export LD_LIBRARY_PATH="$PX4_BUILD/OpticalFlow/install/lib:$PX4_BUILD/external/Install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export PX4_SYS_AUTOSTART=22000
    export PX4_SIM_MODEL=gz_x500_mid360
    export PX4_GZ_WORLD
    export PX4_GZ_MODEL_POSE="$pose"
    if [ -n "$SLOT" ]; then
      export PX4_GZ_SUFFISSO="$inst"
      if [ "$inst" -eq 0 ]; then export PX4_UXRCE_DDS_NS=""; else export PX4_UXRCE_DDS_NS="px4_$inst"; fi
    fi
    # Volo senza GPS: la legge l'airframe 22000 per spegnere il GNSS e
    # accendere la fusione della visione esterna. Va riesportata QUI dentro
    # insieme alle altre: la prima prova senza GPS e' volata col GPS acceso
    # proprio perche' mancava, e me ne sono accorto solo leggendo i parametri
    # nel registro di volo (EKF2_GPS_CTRL valeva 7 invece di 0).
    export PX4_GPS_DENIED="${PX4_GPS_DENIED:-0}"
    # Collaudo (SOLO_STIMA=1): l'airframe 22000 applica i limiti di collaudo_px4.params.
    export PX4_COLLAUDO="$SOLO_STIMA"
    # Instance 0 starts the gz server (and the GUI if asked); the later ones
    # find the world already running and just spawn their model into it.
    if [[ "$SHOW_GUI" =~ ^[Yy] ]] && [ "$inst" -eq 0 ]; then
      "$PX4_BUILD/bin/px4" -i "$((PX4_ISTANZA_BASE + inst))" -d "$PX4_BUILD/etc" > "$LOG_DIR/px4_$inst.log" 2>&1
    else
      HEADLESS=1 "$PX4_BUILD/bin/px4" -i "$((PX4_ISTANZA_BASE + inst))" -d "$PX4_BUILD/etc" \
        > "$LOG_DIR/px4_$inst.log" 2>&1
    fi
  ) &
  PIDS+=($!)

  # Wait for this instance before starting the next: instance 0 has to have the
  # world up before the others probe for it, and staggering the spawns keeps
  # them from racing on the same /world/<w>/create service.
  # PX4_AVVIO_MAX (s, di serie 60): senza accesso alla GPU (sessione remota, 1 dicembre 2026)
  # Gazebo disegna con la CPU e carica il mondo molto piu' lentamente.
  for i in $(seq 1 "${PX4_AVVIO_MAX:-60}"); do
    grep -q "Startup script returned successfully" "$LOG_DIR/px4_$inst.log" 2>/dev/null && break
    sleep 1
  done
  if ! grep -q "Startup script returned successfully" "$LOG_DIR/px4_$inst.log" 2>/dev/null; then
    echo "ERRORE: l'istanza PX4 $inst non e' partita entro ${PX4_AVVIO_MAX:-60}s. Controlla $LOG_DIR/px4_$inst.log"
    exit 1
  fi
  echo "    OK - istanza $inst pronta (modello x500_mid360_$inst, pose $pose)."
done

# --- 2. Micro XRCE-DDS Agent (one agent serves every instance) ---
echo "[2/6] Avvio Micro XRCE-DDS Agent..."
(MicroXRCEAgent udp4 -p "${PX4_UXRCE_DDS_PORT:-8888}" > "$LOG_DIR/xrce.log" 2>&1) &
PIDS+=($!)
for i in $(seq 1 20); do
  # One session per PX4 instance.
  [ "$(grep -ci "session established" "$LOG_DIR/xrce.log" 2>/dev/null)" -ge "$DRONE_NUM" ] && break
  sleep 1
done
echo "    OK - $(grep -ci 'session established' "$LOG_DIR/xrce.log" 2>/dev/null) sessioni PX4 connesse."

# --- 3-5. The whole ROS2 side in one launch ---
echo "[3/6] Avvio ponti + stima + pianificatore (zona: $MONDO_CONFIG)..."

# The launch file needs the same spawn poses PX4 was given: PX4's local position
# is relative to each vehicle's own spawn point, so odometry_bridge has to add
# the offset back to land every drone in one shared world frame. Reformat
# "x,y,z,roll,pitch,yaw" (PX4) into the "x,y,z,yaw;..." list the launch expects.
SPAWN_POSES_ARG=""
for d in $(seq 1 "$DRONE_NUM"); do
  IFS=',' read -r px py pz _proll _ppitch pyaw <<< "${SPAWN_POSES[$((d - 1))]}"
  SPAWN_POSES_ARG+="${px},${py},${pz},${pyaw:-0};"
done

EXPL_PID=""
launch_exploration_stack() {
  : > "$LOG_DIR/exploration.log"
  (
    source "$ROS2_SETUP"; source "$WS_SETUP"
    export C2X_SOLO_STIMA="$SOLO_STIMA"
    ros2 launch drone_bringup esplorazione.launch.py \
      odom_source:="${ODOM_SOURCE:-px4}" \
      tempo_sim:="$([ "$TEMPO_SIM" = 1 ] && echo true || echo false)" \
      drone_num:="$DRONE_NUM" zona_config:="$MONDO_CONFIG" world:="$PX4_GZ_WORLD" \
      pianificatore:="$PIANIFICATORE" \
      spawn_poses:="$SPAWN_POSES_ARG" initial_spin_rate:="$GIRO_INIZIALE" max_vel:="$VEL_MAX" \
      max_flight_z:="$MAX_FLIGHT_Z" \
      > "$LOG_DIR/exploration.log" 2>&1
  ) &
  EXPL_PID=$!
  PIDS+=($EXPL_PID)
  [ "$SOLO_STIMA" = "1" ] && return 0   # nessun pianificatore da aspettare
  # Handshake esplicito: si aspetta che ogni drone DICHIARI di essere pronto.
  #
  # Prima si leggevano i log con grep, contando le occorrenze di "wait for
  # trigger" - che ogni drone ripete finche' non parte. Un solo drone che lo
  # stampava 62 volte soddisfaceva la soglia di 3, e le run partivano con un
  # drone mai avviato. Contare i droni distinti ha tolto quel difetto, ma
  # restava una verifica indiretta: il log dice che il nodo e' vivo, non che ha
  # mappa ed e' in grado di esplorare.
  # Ora ogni drone pubblica su exploration_ready le proprie precondizioni
  # (odometria, mappa, frontiere viste) e il coordinatore riferisce QUALE manca
  # e PERCHE'.
  # Sottoshell con l'ambiente ROS: questa parte dello script non lo ha
  # (le sorgenti vengono caricate solo nella sottoshell che lancia ros2), e
  # senza rclpy il coordinatore non parte nemmeno.
  if ! ( source "$ROS2_SETUP"; source "$WS_SETUP"; \
         python3 "$SCRIPT_DIR/wait_ready.py" --drones "$DRONE_NUM" \
                 --timeout "$READY_TIMEOUT_S" ); then
    echo "ERRORE: handshake di prontezza fallito. Controlla $LOG_DIR/exploration.log"
    exit 1
  fi
}

stop_exploration_stack() {
  [ -n "$EXPL_PID" ] && kill -9 "$EXPL_PID" 2>/dev/null
  if [ -n "$SLOT" ]; then
    # posto (missioni in parallelo): solo i processi di questa run (C2X_RUN_ID), non quelli degli altri
    local p
    for p in $(grep -lsa "C2X_RUN_ID=$C2X_RUN_ID" /proc/[0-9]*/environ 2>/dev/null | cut -d/ -f3); do
      grep -qaE "esploratore|c2x_px4_bridge|parameter_bridge" "/proc/$p/cmdline" 2>/dev/null && kill -9 "$p" 2>/dev/null
    done
  else
    pkill -9 -f "esploratore" 2>/dev/null
    pkill -9 -f "c2x_px4_bridge" 2>/dev/null
    pkill -9 -f "parameter_bridge" 2>/dev/null
  fi
  sleep 3
}

# Registratore della mappa realistica, uno per drone: accumula le nuvole lidar
# gia' posate e i fotogrammi della telecamera, e salva tutto quando riceve
# SIGINT (al salvataggio delle mappe, piu' sotto).
# Parte PRIMA dello stack di esplorazione, non dopo il via: cosi' registra anche
# il decollo e il giro iniziale di 360 gradi, che e' proprio il momento in cui la
# telecamera frontale fotografa tutto l'intorno della partenza.
if [ "$MAPPA_REALISTICA" = "1" ]; then
  rm -rf "$LOG_DIR"/mappa_realistica_drone* "$LOG_DIR/mappa_realistica_sciame"
  # A priorita' bassa (nice 10): non serve al volo, e sul Jetson la CPU e' satura
  # (12% libera in volo su cubicle_office, Gazebo scendeva a RTF 0.87 mentre da
  # solo tiene 1.0). Cosi' cede CPU a Gazebo, PX4, FAST-LIO e pianificazione e si
  # prende quella che resta; per il suo ~35% di un core basta.
  # UN SOLO registratore per tutti i droni (sciame, ottobre 2026): la mappa esce gia'
  # fusa e la RAM non si triplica (vedi registra_mappa.py).
  ( source "$ROS2_SETUP"; source "$WS_SETUP"
    exec nice -n 10 python3 "$SCRIPT_DIR/registra_mappa.py" --world "$PX4_GZ_WORLD" \
      --drone "$(seq -s, 1 "$DRONE_NUM")" --out "$MAPPA_DIR" \
      $([ "$FOTO" = 1 ] && echo --foto) $([ "$TEMPO_SIM" = 1 ] && echo --tempo_sim) \
      $([ "$FOTO" = 1 ] && [ "$IR" = 1 ] && echo --ir) \
      $([ "$FOTO" = 1 ] && [ "$FOTO_TUTTE" = 1 ] && echo --kf_dist 0 --kf_ang 0 --kf_finestra 0) \
      $([ "$FOTO" = 1 ] && [ "$BAG_COMPLETO" = 1 ] && echo --compresso --camera_topic "$CAMERA_JPEG") \
      $([ "${SCANSIONI:-0}" = 1 ] && echo --scansioni) \
      ${SCANSIONI_VOXEL:+--scansioni_voxel "$SCANSIONI_VOXEL"} \
    ) > "$LOG_DIR/registra_mappa.log" 2>&1 &
  REGISTRATORI+=($!)
  # Riconoscimento degli oggetti (OGGETTI, vedi in cima): stessa telecamera (il ponte Gazebo -> ROS lo
  # apre registra_mappa.py --foto), stesse nuvole; si ferma e salva con loro (SIGINT).
  if [ -n "$OGGETTI" ] && [ "$FOTO" = "1" ]; then
    rm -rf "$LOG_DIR/oggetti_drone1"
    ( source "$ROS2_SETUP"; source "$WS_SETUP"
      exec nice -n 10 python3 "$SCRIPT_DIR/rileva_oggetti.py" --drone 1 --classi "$OGGETTI" \
        --rilevatore "$RILEVATORE" --mondo_sdf "$LOG_DIR/mondo/$MONDO_NOME.sdf" \
        ${MODELLO_OGGETTI:+--modello "$MODELLO_OGGETTI"} \
        $([ "$BAG_COMPLETO" = 1 ] && echo --compresso --camera_topic "$CAMERA_JPEG") \
        $([ "$TEMPO_SIM" = 1 ] && echo --tempo_sim) --out "$LOG_DIR/oggetti_drone1"
    ) > "$LOG_DIR/rileva_oggetti.log" 2>&1 &
    REGISTRATORI+=($!)
    echo "    Riconoscimento degli oggetti avviato ($OGGETTI, rilevatore $RILEVATORE)."
  fi
  echo "    Registrazione della mappa realistica avviata ($([ "$FOTO" = 1 ] && echo "telecamera + lidar" || echo "solo lidar, telecamera spenta")$([ "$DRONE_NUM" -gt 1 ] && echo ", mappa fusa di $DRONE_NUM droni"))."
fi
# Registrazione completa del volo (BAG_COMPLETO=1, vedi in cima): la webcam simulata (JPEG come la TOALLIN)
# e la bag dei dati grezzi, piu' volo.yaml con cio' che serve a dal_volo.sh per rifare tutto sul PC.
# Parte prima dello stack, come il registratore, cosi' prende anche il decollo.
if [ "$BAG_COMPLETO" = "1" ] && { [ "$MAPPA_REALISTICA" != "1" ] || [ "$FOTO" != "1" ]; }; then
  echo "    ATTENZIONE: BAG_COMPLETO=1 vuole MAPPA_REALISTICA=1 e FOTO=1 (la telecamera la apre il registratore)."
elif [ "$BAG_COMPLETO" = "1" ]; then
  rm -rf "$LOG_DIR/volo"
  cat > "$LOG_DIR/volo.yaml" << EOF
# Registrazione completa del volo (run_multi_exploration.sh BAG_COMPLETO=1): cio' che serve a
# scripts/dal_volo.sh per rifare sul PC stima, foto con le loro pose, mappe e gemelli.
inizio: "$RUN_INIZIO"
mondo: "$MONDO_NOME"
spawn_poses: "$SPAWN_POSES_ARG"
odom_source: "${ODOM_SOURCE:-px4}"
tempo_sim: $TEMPO_SIM
fastlio_parametri: "${FASTLIO_PARAMETRI:-}"
pavimento_piatto: ${PAVIMENTO_PIATTO:-0}
max_flight_z: $MAX_FLIGHT_Z
foto_tutte: $FOTO_TUTTE
ir: $IR
scansioni: ${SCANSIONI:-0}
scansioni_voxel: "${SCANSIONI_VOXEL:-}"
raffina: ${RAFFINA:-0}
oggetti: "$OGGETTI"
camera_jpeg: "$CAMERA_JPEG"
EOF
  ( source "$ROS2_SETUP"; source "$WS_SETUP"
    exec nice -n 5 python3 "$SCRIPT_DIR/comprimi_camera.py" --ingresso /drone_1/camera/image --uscita "$CAMERA_JPEG"
  ) > "$LOG_DIR/comprimi_camera.log" 2>&1 &
  PIDS+=($!)
  ( source "$ROS2_SETUP"; source "$WS_SETUP"
    exec nice -n 5 ros2 bag record --use-sim-time -s mcap --max-bag-size 1000000000 -o "$LOG_DIR/volo" \
      /drone_1/lidar/points /drone_1/lidar/imu "$CAMERA_JPEG" $([ "$IR" = 1 ] && echo /drone_1/camera_ir/image) \
      /drone_1/ispezioni /drone_1/oggetti /drone_1/lio/odometry /drone_1/odom_world
  ) > "$LOG_DIR/bag_volo.log" 2>&1 &
  BAG_VOLO_PID=$!
  REGISTRATORI+=($BAG_VOLO_PID)
  echo "    Registrazione completa del volo avviata ($LOG_DIR/volo): lidar, IMU, foto JPEG$([ "$IR" = 1 ] && echo ", infrarossi"), eventi."
fi
# BAG_LIO=1 (9 dicembre 2026): bag di lidar (dopo l'adattatore), IMU e odometria di FAST-LIO del
# drone 1, col tempo simulato, per rigiocare FAST-LIO dopo il volo con impostazioni diverse
# (scripts/rigioca_fastlio.py): una missione che fa scivolare la stima si studia in minuti invece
# di rifare voli da 10. Su disco in addestramento/dati/bag (non in git, ~6 MB/s); all'archiviazione
# prende il nome della run. Si ferma con SIGINT insieme al registratore della mappa.
if [ "${BAG_LIO:-0}" = "1" ]; then
  BAG_DIR="$(dirname "$WS_DIR")/addestramento/dati/bag/in_corso_$$"
  rm -rf "$BAG_DIR"; mkdir -p "$(dirname "$BAG_DIR")"
  ( source "$ROS2_SETUP"; source "$WS_SETUP"
    exec nice -n 5 ros2 bag record --use-sim-time -s mcap -o "$BAG_DIR" \
      /drone_1/lidar/points_lio /drone_1/lidar/imu /drone_1/lio/odometry
  ) > "$LOG_DIR/bag_lio.log" 2>&1 &
  REGISTRATORI+=($!)
  echo "    Registrazione della bag di FAST-LIO avviata ($BAG_DIR)."
fi

launch_exploration_stack
if [ "$SOLO_STIMA" = "1" ]; then
  echo "    Pronto per il collaudo: PX4 e FAST-LIO attivi, nessun pianificatore."
  echo "    (scripts/collaudo/collaudo.py --sim; questo script si chiude con SIGTERM o Ctrl+C)"
  wait "$EXPL_PID"
  exit 0
fi
echo "    OK - tutti i droni pronti al trigger."

# --- 6a. Warm-up ---
echo "[4/6] Riscaldamento (accumulo scansione iniziale, ${WARMUP_S}s)..."
w=0
while [ $w -lt $WARMUP_S ]; do
  echo "    ...${w}/${WARMUP_S}s"
  sleep 5
  w=$((w + 5))
done

send_trigger() {
  (
    source "$ROS2_SETUP"
    # /move_base_simple/goal is the one absolute topic in the stack, so this
    # single publication starts every drone. The goal pose itself is ignored by
    # the FSM (it triggers off each drone's own current position).
    # transient_local + reliable come la sottoscrizione dell'FSM, e pubblicatore vivo
    # 20 s (erano 6): con tre droni sulla CPU satura la scoperta DDS di questo processo
    # nuovo poteva non completarsi in tempo per tutti (sciame, ottobre 2026); cosi' un
    # drone che si accoppia in ritardo riceve comunque l'ultimo messaggio. Il ciclo qui
    # sotto lo interrompe appena tutti sono partiti.
    exec timeout 20 ros2 topic pub /move_base_simple/goal geometry_msgs/msg/PoseStamped \
      "{header: {frame_id: 'world'}, pose: {position: {x: 0.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}" \
      -r 2 --qos-durability transient_local --qos-reliability reliable >> "$LOG_DIR/trigger.log" 2>&1
  ) &
  local pid=$! k started finished
  for k in $(seq 1 10); do
    sleep 2
    started=$(grep -c "WAIT_TRIGGER to PLAN_TRAJ" "$LOG_DIR/exploration.log" 2>/dev/null)
    finished=$(grep -c "WAIT_TRIGGER to FINISH" "$LOG_DIR/exploration.log" 2>/dev/null)
    [ $((started + finished)) -ge "$DRONE_NUM" ] && break
  done
  kill "$pid" 2>/dev/null
  wait "$pid" 2>/dev/null
}

echo "[5/6] Trigger esplorazione..."
TRIGGER_OK=0
for attempt in $(seq 1 $MAX_TRIGGER_ATTEMPTS); do
  echo "Invio trigger (tentativo $attempt/$MAX_TRIGGER_ATTEMPTS)..."
  send_trigger
  sleep 1

  started=$(grep -c "WAIT_TRIGGER to PLAN_TRAJ" "$LOG_DIR/exploration.log" 2>/dev/null)
  finished=$(grep -c "WAIT_TRIGGER to FINISH" "$LOG_DIR/exploration.log" 2>/dev/null)
  # Serve che TUTTI abbiano lasciato WAIT_TRIGGER, non almeno uno: il trigger e'
  # un messaggio istantaneo, e un nodo che si iscrive dopo la pubblicazione non
  # lo ricevera' mai piu'. Uscendo al primo drone partito, uno che fosse ancora
  # indietro nell'avvio restava a terra per l'intera run - successo davvero: il
  # drone 1 e' rimasto in WAIT_TRIGGER per 682 s con zero cicli di pianificazione
  # mentre gli altri due esploravano.
  if [ $((started + finished)) -ge "$DRONE_NUM" ]; then
    echo "    OK - $started/$DRONE_NUM droni hanno iniziato a esplorare (${finished} senza frontiere)."
    TRIGGER_OK=1
    break
  fi

  if [ "$finished" -ge "$DRONE_NUM" ]; then
    if [ "$attempt" -ge "$MAX_TRIGGER_ATTEMPTS" ]; then
      echo "    ATTENZIONE: nessuna frontiera trovata dalla scansione iniziale dopo"
      echo "    $MAX_TRIGGER_ATTEMPTS tentativi. Le mappe saranno minime."
      break
    fi
    echo "    Nessuna frontiera alla prima scansione (FSM in FINISH, stato terminale)"
    echo "    - riavvio lo stack di esplorazione e riprovo..."
    stop_exploration_stack
    launch_exploration_stack
    continue
  fi

  echo "    Nessuna conferma nel log, riprovo l'invio del trigger..."
done

if [ "$TRIGGER_OK" -ne 1 ]; then
  echo "    ATTENZIONE: nessuna conferma di avvio esplorazione."
fi

# --- 6b. Wait for exploration to finish (or crash) ---
echo ""
echo "=== Esplorazione in corso... aspetto il completamento (timeout ${FINISH_TIMEOUT_S}s) ==="
ELAPSED=0
while [ $ELAPSED -lt $FINISH_TIMEOUT_S ]; do
  done_cnt=$(grep -c "has finished exploration" "$LOG_DIR/exploration.log" 2>/dev/null)
  if [ "$done_cnt" -ge "$DRONE_NUM" ]; then
    echo "Esplorazione completata da tutti i droni!"
    break
  fi
  if grep -q "CRASH DETECTED" "$LOG_DIR/exploration.log" 2>/dev/null; then
    echo "Almeno un drone si e' capovolto (crash fisico):"
    grep "CRASH DETECTED" "$LOG_DIR/exploration.log" | tail -3
    break
  fi
  # Volo finito senza conclusione dell'esplorazione: disarmo in volo, stima di
  # FAST-LIO divergente (in entrambi i casi e' gia' stato chiesto l'atterraggio),
  # oppure lo stack ROS spento da un nodo critico terminato (PX4 atterra da solo
  # per perdita del collegamento offboard). Aspettare il timeout non servirebbe.
  if grep -qE "VOLO INTERROTTO|DIVERGENZA FAST-LIO" "$LOG_DIR/exploration.log" 2>/dev/null; then
    echo "Volo interrotto prima della fine dell'esplorazione:"
    grep -E "VOLO INTERROTTO|DIVERGENZA FAST-LIO|DISARMATO IN VOLO" "$LOG_DIR/exploration.log" | tail -3
    break
  fi
  if [ -n "$EXPL_PID" ] && ! kill -0 "$EXPL_PID" 2>/dev/null; then
    echo "Lo stack ROS si e' fermato (nodo critico terminato): PX4 atterra per perdita del collegamento."
    grep -E "process has died|nodo critico" "$LOG_DIR/exploration.log" | tail -3
    break
  fi
  echo "[$(date +%H:%M:%S)] completati: $done_cnt/$DRONE_NUM  (RTF $(campiona_rtf || echo '?'))"
  print_progress
  sleep 15
  ELAPSED=$((ELAPSED + 15))
done
if [ $ELAPSED -ge $FINISH_TIMEOUT_S ]; then
  echo "Timeout raggiunto, procedo comunque a salvare le mappe allo stato attuale."
fi

# --- Seconda fase: il RIENTRO ---
#
# Il ciclo qui sopra esce appena tutti i droni hanno DICHIARATO conclusa
# l'esplorazione, ma quel messaggio precede la partenza per il rientro. Senza
# questa attesa lo script salvava le mappe e uccideva tutto mentre i droni erano
# appena partiti verso casa: misurato, 1 volo su 6 tornava davvero, gli altri
# venivano interrotti a meta' strada. Non e' che i droni non rientrassero - li
# si interrompeva.
# Le due fasi restano separate anche nel conteggio: il tempo di ESPLORAZIONE e'
# quello sopra e resta confrontabile con tutte le misure precedenti, il rientro
# si somma a parte.
# 450 s (era 120): fra la fine delle frontiere e il rientro c'e' ora la fase
# fotografica (fsm.photo_completion_time, fino a 300 s). Con 120 s due run su
# tre della campagna V26 venivano chiuse a meta' rientro, a 3 cm da casa.
RETURN_TIMEOUT_S="${RETURN_TIMEOUT_S:-450}"
# Sciame a tempo simulato: la fase di visita (fino a 300 s SIMULATI) e il rientro durano
# in parete ~N volte di piu' (vedi FINISH_TIMEOUT_S).
if [ "$DRONE_NUM" -gt 1 ] && [ "$TEMPO_SIM" = "1" ]; then
  RETURN_TIMEOUT_S="${RETURN_TIMEOUT_S_SCIAME:-$((RETURN_TIMEOUT_S * DRONE_NUM + 300))}"
fi
echo "=== Rientro alla partenza (timeout ${RETURN_TIMEOUT_S}s) ==="
R_ELAPSED=0
while [ $R_ELAPSED -lt $RETURN_TIMEOUT_S ]; do
  # Droni DISTINTI che hanno concluso il rientro (atterraggio chiesto a casa, fuori tempo o
  # gia' alla partenza). Contare le righe con "atterra" non bastava: il ponte ne scrive una
  # sua per lo stesso atterraggio ("[Casa] ... atterraggio verticale"), e con tre droni il
  # conteggio arrivava a 3 quando ne erano atterrati due (ottobre 2026).
  landed=$(grep -oE "\[Rientro\] Drone [0-9]+ (arrivato|tempo scaduto|gia' alla partenza)" \
             "$LOG_DIR/exploration.log" 2>/dev/null | grep -oE "Drone [0-9]+" | sort -u | wc -l)
  if [ "$landed" -ge "$DRONE_NUM" ]; then
    echo "    Tutti i droni sono rientrati e atterrati (${R_ELAPSED}s)."
    break
  fi
  echo "    rientrati: $landed/$DRONE_NUM (${R_ELAPSED}s, RTF $(campiona_rtf || echo '?'))"
  sleep 10
  R_ELAPSED=$((R_ELAPSED + 10))
done
[ $R_ELAPSED -ge $RETURN_TIMEOUT_S ] && echo "    Rientro incompleto allo scadere del tempo."


# --- Save each drone's map ---
echo ""
echo "=== Salvataggio mappe ==="
# Prima si ferma il registratore della mappa realistica, mentre lo stack e'
# ancora vivo: alla ricezione di SIGINT salva voxel e fotogrammi.
for pid in "${REGISTRATORI[@]}"; do kill -INT "$pid" 2>/dev/null; done
# Fino a 300 s (erano 60): con 15-16 milioni di voxel il salvataggio sul Jetson ne
# richiedeva di piu', e la mappa 3D partiva su dati scritti a meta' (ottobre 2026).
for pid in "${REGISTRATORI[@]}"; do
  for i in $(seq 1 300); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -0 "$pid" 2>/dev/null && echo "    ATTENZIONE: il registratore della mappa ($pid) non ha finito di salvare in 300 s"
done
PCD_PATHS=()
for d in $(seq 1 "$DRONE_NUM"); do
  # Tetto di 60 s: se il nodo di esplorazione e' morto (crash) il servizio non arriva mai e
  # la chiamata aspettava per sempre ("waiting for service to become available...").
  timeout 60 bash -c "source $ROS2_SETUP; source $WS_SETUP; ros2 service call /drone_$d/sdf_map/save_map std_srvs/srv/Trigger" \
    > "$LOG_DIR/save_map_$d.log" 2>&1
  p="$C2X_TMP_DIR/c2x_explored_map_drone$d.pcd"
  if [ -f "$p" ]; then
    PCD_PATHS+=("$p")
    echo "    drone $d -> $p"
  else
    echo "    ATTENZIONE: mappa del drone $d non trovata in $p"
  fi
done

if [ "${#PCD_PATHS[@]}" -eq 0 ]; then
  echo "ERRORE: nessuna mappa salvata."
  exit 1
fi

# --- Mappa realistica: superficie 3D colorata ---
if [ "$MAPPA_REALISTICA" = "1" ]; then
  echo "=== Mappa realistica (superficie colorata dalla telecamera$([ "$DRONE_NUM" -gt 1 ] && echo ", fusa da $DRONE_NUM droni")) ==="
  for dir in "$MAPPA_DIR"; do
    if [ -f "$dir/punti.npz" ]; then
      # Senza GPS si tengono anche le celle viste una sola volta (copertura delle
      # pareti visibili 99.9-100%, precisione 100%). Col GPS no: l'imbardata
      # dalla bussola sbaglia di ~2 gradi e quei punti sono proprio i doppioni
      # delle pareti (precisione 3D 88-92% contro 93-97%, campagna V16).
      if [ "${ODOM_SOURCE:-px4}" = "lio" ]; then MIN_CONTEGGIO=1; else MIN_CONTEGGIO=2; fi
      # Uscita completa in $LOG_DIR/ricostruisci.log; qui solo le righe [ricostruisci] e,
      # se fallisce, la coda dell'errore (prima un errore non si vedeva affatto).
      if ! PATH=/usr/bin:$PATH /usr/bin/python3 "$SCRIPT_DIR/ricostruisci_mappa.py" "$dir" \
        --min_conteggio "$MIN_CONTEGGIO" --max_fotogrammi $((3000 * DRONE_NUM)) \
        > "$LOG_DIR/ricostruisci.log" 2>&1; then
        grep "^\[ricostruisci\]" "$LOG_DIR/ricostruisci.log"
        echo "    ATTENZIONE: mappa 3D non riuscita; ultime righe di $LOG_DIR/ricostruisci.log:"
        tail -5 "$LOG_DIR/ricostruisci.log" | sed 's/^/      /'
      else
        grep "^\[ricostruisci\]" "$LOG_DIR/ricostruisci.log"
      fi
      # RAFFINA=1 (10 dicembre 2026): chiusura d'anello dopo il volo. Le scansioni (SCANSIONI=1)
      # si riallineano col grafo delle pose di raffina_mappa.py (solo imbardata e spostamento
      # orizzontale: la quota di FAST-LIO col pavimento piatto e' gia' a 0.5 cm) e la mappa
      # colorata si rifa' dai dati corretti. SPERIMENTALE: cubicle_office, run 2026-12-10_1106, vertici
      # oltre 5 cm dal vero dal 2.2 allo 0.1% (p95 da 3.7 a 2.5 cm); run 1122, con la stima di volo gia'
      # buona, dall'1.1 al 7.0% (il grafo ha spostato i nodi di 4 cm): la mappa del volo resta in
      # archivio per il confronto. In volo non si usa: con le sole informazioni del momento le chiusure
      # sbagliate fra cubicoli simili portavano la stima fino a 18 cm (chiusura_anello.py --causale).
      # Costa 5-7 minuti a missione.
      if [ "${RAFFINA:-0}" = "1" ] && [ -f "$dir/scansioni.npz" ]; then
        echo "    Raffinamento della mappa (chiusura d'anello dopo il volo)..."
        if PATH=/usr/bin:$PATH /usr/bin/python3 "$SCRIPT_DIR/raffina_mappa.py" "$dir" --metodo grafo --gdl 4 \
             --pavimento 0 --voxel_rif 0.05 --uscita "$dir/raffinata" > "$LOG_DIR/raffina.log" 2>&1 &&
           PATH=/usr/bin:$PATH /usr/bin/python3 "$SCRIPT_DIR/ricostruisci_mappa.py" "$dir/raffinata" \
             --min_conteggio "$MIN_CONTEGGIO" --max_fotogrammi $((3000 * DRONE_NUM)) \
             > "$LOG_DIR/ricostruisci_raffinata.log" 2>&1; then
          grep "^\[raffina\] grafo" "$LOG_DIR/raffina.log" | tail -1
          grep "^\[ricostruisci\] colore" "$LOG_DIR/ricostruisci_raffinata.log"
        else
          echo "    ATTENZIONE: raffinamento non riuscito (vedi $LOG_DIR/raffina.log): resta la mappa del volo"
          rm -rf "$dir/raffinata"
        fi
      elif [ "${RAFFINA:-0}" = "1" ]; then
        echo "    ATTENZIONE: RAFFINA=1 vuole le scansioni (SCANSIONI=1): resta la mappa del volo"
      fi
      # Finestra separata dalla simulazione (setsid): resta aperta anche dopo il
      # Ctrl+C che chiude tutto il resto, cosi' la mappa si guarda con calma.
      if [ "$MOSTRA_MAPPA" = "1" ] && [ -n "$DISPLAY" ] && [ -f "$dir/mappa_realistica.ply" ]; then
        echo "    Apro la mappa 3D in una finestra (ruota col mouse, C = soffitto, Q = chiudi)."
        setsid /usr/bin/python3 "$SCRIPT_DIR/mostra_mappa.py" "$dir" \
          > "$LOG_DIR/mostra_mappa.log" 2>&1 < /dev/null &
      fi
    else
      echo "    ATTENZIONE: dati della mappa realistica non trovati in $dir"
    fi
  done
fi
echo "=== Archivio della run ==="
archivia_run
# Gemelli digitali degli oggetti ispezionati (OGGETTI, POSTPRODUZIONE=1): dai dati grezzi archiviati
if [ -n "$OGGETTI" ] && [ "$POSTPRODUZIONE" = "1" ] && [ -n "$RUN_ARCHIVIO" ] && [ -f "$RUN_ARCHIVIO/rel_oggetti_1.json" ]; then
  echo "=== Gemelli digitali degli oggetti ispezionati ==="
  # a priorita' bassa: con altre missioni in parallelo (SLOT) il carico in piu' faceva divergere FAST-LIO
  OMP_NUM_THREADS=8 PATH=/usr/bin:$PATH nice -n 15 /usr/bin/python3 "$SCRIPT_DIR/gemello_digitale.py" "$RUN_ARCHIVIO" \
    > "$LOG_DIR/gemelli.log" 2>&1
  grep "^\[gemello\]" "$LOG_DIR/gemelli.log" | sed 's/^/    /'
  # video di un giro attorno a ogni gemello (un solo processo: un renderer fuori schermo)
  GEMELLI=()
  for g in "$RUN_ARCHIVIO"/gemelli/*/superficie.obj; do [ -f "$g" ] && GEMELLI+=("$(dirname "$g")"); done
  if [ ${#GEMELLI[@]} -gt 0 ]; then
    PATH=/usr/bin:$PATH nice -n 15 /usr/bin/python3 "$SCRIPT_DIR/video_gemello.py" "${GEMELLI[@]}" \
      >> "$LOG_DIR/gemelli.log" 2>&1
    grep "^\[video_gemello\]" "$LOG_DIR/gemelli.log" | sed 's/^/    /'
  fi
  cp "$LOG_DIR/gemelli.log" "$RUN_ARCHIVIO/rel_gemelli.log" 2>/dev/null
fi
echo "Premi Ctrl+C in questo terminale per chiudere tutta la simulazione."
wait
