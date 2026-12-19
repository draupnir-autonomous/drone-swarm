#!/bin/bash
# DAL VOLO AI RISULTATI, SUL PC (15 dicembre 2026, fase 1 di PIANO_DRONE_PC.md; l'utente: "il drone raccoglie i
# dati e il computer produce tutti i risultati").
#
# Parte SOLO dalla registrazione del volo, <run>/volo/: rosbag2 MCAP con la nuvola grezza del lidar, l'IMU, le
# foto JPEG della webcam, gli infrarossi e le ispezioni, piu' volo.yaml (come e' stato fatto il volo). In
# simulazione la scrive run_multi_exploration.sh BAG_COMPLETO=1; sul drone vero la scrivera' la Jetson.
# Due tempi:
#  1. RIGIOCO: in un dominio ROS a parte (DOMINIO, di serie 90) i dati passano dalla stessa catena di bordo:
#     adattatore, FAST-LIO, odometria e nuvole nel mondo (esplorazione.launch.py parte:=rigioco, con i parametri
#     del volo; FASTLIO_PARAMETRI per provarne altri) e registra_mappa.py, che salva le foto JPEG come arrivano
#     con la posa allo scatto e le scansioni nel mondo. Dura quanto il volo (--velocita 2 la meta').
#  2. POST-PRODUZIONE (--solo_rigioco per saltarla): le due mappe (mappe_finali.py: nuvola di tutti i punti e
#     superficie con texture), i gemelli degli oggetti ispezionati (gemello_digitale.py, gli oggetti sono quelli
#     riconosciuti dal drone: rel_oggetti_1.json) coi loro video e il foglio riassuntivo.
# Il risultato e' una run nuova accanto a quella del volo (<run>_pc, o --uscita) con la stessa forma delle run di
# sempre (grezzi/, postproduzione/, gemelli/, i file rel_* del volo): ci girano sopra tutti gli strumenti e si
# confronta col volo con confronta_voli.py.
#
# Uso (da ros2_ws, senza ROS caricato):
#   ./scripts/dal_volo.sh ../risultati_prova/<run> [--uscita DIR] [--velocita 1.0] [--solo_rigioco] [--dominio 90]
#   ./scripts/dal_volo.sh ../risultati_prova/<run> --solo_post   (rifa' solo la post-produzione di <run>_pc)
#   FASTLIO_PARAMETRI="point_filter_num=1" ./scripts/dal_volo.sh ../risultati_prova/<run> --uscita /tmp/prova
# FILI (di serie 16): thread dei calcoli della post-produzione; con simulazioni in corso meglio 8.

# niente "set -u": setup.bash di ROS usa variabili non definite
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
ROS2_SETUP=/opt/ros/jazzy/setup.bash
WS_SETUP="$WS_DIR/install/setup.bash"
PYTHON_GPU="${PYTHON_GPU:-$HOME/.venv/drone_rl/bin/python}"

RUN=""; USCITA=""; VELOCITA=1.0; SOLO_RIGIOCO=0; SOLO_POST=0; DOMINIO="${DOMINIO:-90}"
while [ $# -gt 0 ]; do
  case "$1" in
    --uscita) USCITA="$2"; shift 2 ;;
    --velocita) VELOCITA="$2"; shift 2 ;;
    --solo_rigioco) SOLO_RIGIOCO=1; shift ;;
    --solo_post) SOLO_POST=1; shift ;;
    --dominio) DOMINIO="$2"; shift 2 ;;
    -h|--help) sed -n 2,26p "$0"; exit 0 ;;
    *) RUN="${1%/}"; shift ;;
  esac
done
if [ -z "$RUN" ] || [ ! -f "$RUN/volo/metadata.yaml" ] || [ ! -f "$RUN/volo/volo.yaml" ]; then
  echo "uso: $0 <run con volo/ (BAG_COMPLETO=1)> [--uscita DIR] [--velocita 1.0] [--solo_rigioco]"
  exit 1
fi
RUN="$(cd "$RUN" && pwd)"
USCITA="${USCITA:-${RUN}_pc}"
if [ "$SOLO_POST" = 1 ]; then
  [ -f "$USCITA/grezzi/fotogrammi/pose.json" ] || { echo "ERRORE: --solo_post vuole il rigioco gia' fatto in $USCITA"; exit 1; }
elif [ -e "$USCITA" ]; then
  echo "ERRORE: $USCITA esiste gia' (--uscita per un'altra cartella, --solo_post per rifare la post-produzione)"
  exit 1
fi

# volo.yaml -> variabili V_<chiave>
eval "$(python3 -c '
import shlex, sys, yaml
for k, v in yaml.safe_load(open(sys.argv[1])).items():
    print("V_%s=%s" % (k, shlex.quote("" if v is None else str(v))))
' "$RUN/volo/volo.yaml")"

mkdir -p "$USCITA/dal_volo"
LOG="$USCITA/dal_volo"
T0=$(date +%s)
if [ "$SOLO_POST" != 1 ]; then
# i file piccoli della missione (oggetti riconosciuti dal drone, registri, mondo e zona, ulg): come li
# manderebbe il drone insieme alla registrazione
find "$RUN" -maxdepth 1 -type f -exec cp {} "$USCITA/" \;
{
  echo "dal_volo.sh $(date '+%Y-%m-%d %H:%M:%S'): $RUN -> $USCITA"
  echo "velocita' del rigioco $VELOCITA, dominio ROS $DOMINIO, FAST-LIO: ${FASTLIO_PARAMETRI-${V_fastlio_parametri:-come in volo}}"
} | tee "$LOG/dal_volo.txt"

# Ogni processo avviato qui ha C2X_DAL_VOLO_ID nell'ambiente: alla fine si chiudono tutti e solo loro
# (anche i nodi figli del lancio), senza pkill per nome.
export C2X_DAL_VOLO_ID="dal_volo_$$"
export ROS_DOMAIN_ID="$DOMINIO"
# lo stesso profilo di Fast DDS delle missioni (fastdds_profilo.xml): scansioni e foto passano intere in memoria
# condivisa. Senza, le scansioni (~1 MB) andavano su UDP a frammenti e FAST-LIO, in "best effort", ne perdeva un
# quarto (prova del 15 dicembre 2026: 406 nuvole posate per interpolazione e 118 scartate su 1684)
export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_profilo.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_profilo.xml"
export FASTLIO_PARAMETRI="${FASTLIO_PARAMETRI-$V_fastlio_parametri}"
export PAVIMENTO_PIATTO="$V_pavimento_piatto"
chiudi_tutto() {
  local p segnale
  for segnale in INT KILL; do
    for p in $(grep -lsa "C2X_DAL_VOLO_ID=$C2X_DAL_VOLO_ID" /proc/[0-9]*/environ 2>/dev/null | cut -d/ -f3); do
      [ "$p" != "$$" ] && kill -$segnale "$p" 2>/dev/null
    done
    [ "$segnale" = INT ] && sleep 5
  done
}
trap 'chiudi_tutto; exit 130' INT TERM

echo "=== 1. Rigioco del volo nella catena di bordo ==="
TEMPO_SIM_ARG=$([ "$V_tempo_sim" = 1 ] && echo true || echo false)
( source "$ROS2_SETUP"; source "$WS_SETUP"
  exec ros2 launch drone_bringup esplorazione.launch.py parte:=rigioco odom_source:="$V_odom_source" \
    tempo_sim:="$TEMPO_SIM_ARG" drone_num:=1 zona_config:="$USCITA/rel_config.yaml" world:="$V_mondo" \
    spawn_poses:="$V_spawn_poses"
) > "$LOG/lancio.log" 2>&1 &
( source "$ROS2_SETUP"; source "$WS_SETUP"
  exec python3 "$SCRIPT_DIR/registra_mappa.py" --world "$V_mondo" --drone 1 --out "$USCITA/grezzi" --foto \
    $([ "$V_tempo_sim" = 1 ] && echo --tempo_sim) $([ "$V_ir" = 1 ] && echo --ir) \
    $([ "$V_foto_tutte" = 1 ] && echo --kf_dist 0 --kf_ang 0 --kf_finestra 0) \
    $([ "$V_scansioni" = 1 ] && echo --scansioni) ${V_scansioni_voxel:+--scansioni_voxel "$V_scansioni_voxel"} \
    --compresso --camera_topic "$V_camera_jpeg" --senza_ponte
) > "$LOG/registra_mappa.log" 2>&1 &
REGISTRATORE=$!
sleep 8   # FAST-LIO e registratore pronti e iscritti prima del primo messaggio
ARGOMENTI=(/drone_1/lidar/points /drone_1/lidar/imu "$V_camera_jpeg" /drone_1/ispezioni)
[ "$V_ir" = 1 ] && ARGOMENTI+=(/drone_1/camera_ir/image)
T1=$(date +%s)
( source "$ROS2_SETUP"; source "$WS_SETUP"
  exec ros2 bag play "$RUN/volo" --clock 100 --rate "$VELOCITA" --disable-keyboard-controls \
    --topics "${ARGOMENTI[@]}"
) > "$LOG/play.log" 2>&1 < /dev/null
sleep 5   # le ultime scansioni e foto attraversano la catena
echo "    rigioco: $(( $(date +%s) - T1 )) s; salvo foto e scansioni..."
kill -INT "$REGISTRATORE" 2>/dev/null
for i in $(seq 1 600); do kill -0 "$REGISTRATORE" 2>/dev/null || break; sleep 1; done
chiudi_tutto
grep -E "^\[registra_mappa\]" "$LOG/registra_mappa.log" | tail -3 | sed 's/^/    /'
if [ ! -f "$USCITA/grezzi/fotogrammi/pose.json" ]; then
  echo "ERRORE: il registratore non ha salvato le foto (vedi $LOG/registra_mappa.log)"
  exit 1
fi
echo "    $(ls "$USCITA/grezzi/fotogrammi" | grep -c '\.jpg$') foto, scansioni: $(ls -s --block-size=M "$USCITA/grezzi/scansioni.npz" 2>/dev/null | cut -d' ' -f1)" \
  | tee -a "$LOG/dal_volo.txt"
[ "$SOLO_RIGIOCO" = 1 ] && { echo "rigioco fatto in $(( $(date +%s) - T0 )) s" | tee -a "$LOG/dal_volo.txt"; exit 0; }
fi   # fine del rigioco (saltato con --solo_post)

echo "=== 2. Post-produzione: superficie della mappa, come in missione ==="
# La superficie su cui superficie_texture.py stende le foto e' quella di ricostruisci_mappa.py in
# rel_mappa3d_1_1/mappa_realistica.ply (in missione la fa run_multi dopo il volo; con RAFFINA quella raffinata),
# con accanto le pose delle foto della stessa cartella, pose_fotogrammi.json (con RAFFINA quelle raffinate:
# ricostruisci_mappa.superficie_e_pose). Come in run_multi, con RAFFINA la superficie del rigioco resta in
# mappa_realistica_volo.ply: e' nella terna di grezzi/, per la vista libera di gemelli e nuvola.
T2=$(date +%s)
MIN_CONTEGGIO=$([ "$V_odom_source" = lio ] && echo 1 || echo 2)
G="$USCITA/grezzi"
MAPPA="$G"
nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/ricostruisci_mappa.py" "$G" --min_conteggio "$MIN_CONTEGGIO" \
  --max_fotogrammi 3000 > "$LOG/ricostruisci.log" 2>&1
if [ "$V_raffina" = 1 ] && [ -f "$G/scansioni.npz" ]; then
  if nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/raffina_mappa.py" "$G" --metodo grafo --gdl 4 --pavimento 0 \
       --voxel_rif 0.05 --uscita "$G/raffinata" > "$LOG/raffina.log" 2>&1 &&
     nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/ricostruisci_mappa.py" "$G/raffinata" --min_conteggio "$MIN_CONTEGGIO" \
       --max_fotogrammi 3000 > "$LOG/ricostruisci_raffinata.log" 2>&1; then
    MAPPA="$G/raffinata"
    grep "^\[raffina\] grafo" "$LOG/raffina.log" | tail -1 | sed 's/^/    /'
  else
    echo "    ATTENZIONE: raffinamento non riuscito (vedi $LOG/raffina.log): resta la mappa del rigioco"
  fi
fi
mkdir -p "$USCITA/rel_mappa3d_1_1"
rm -f "$USCITA/rel_mappa3d_1_1/mappa_realistica_volo.ply"   # di un --solo_post precedente
cp "$MAPPA"/anteprima_*.png "$MAPPA/mappa_realistica.ply" "$MAPPA/nuvola_colorata.ply" "$USCITA/rel_mappa3d_1_1/" 2>/dev/null
cp "$MAPPA/fotogrammi/pose.json" "$USCITA/rel_mappa3d_1_1/pose_fotogrammi.json" 2>/dev/null
[ "$MAPPA" != "$G" ] && cp "$G/mappa_realistica.ply" "$USCITA/rel_mappa3d_1_1/mappa_realistica_volo.ply" 2>/dev/null
grep "^\[ricostruisci\] \(superficie\|colore\)" "$LOG/ricostruisci.log" | sed 's/^/    /'
echo "    superficie: $(( $(date +%s) - T2 )) s" | tee -a "$LOG/dal_volo.txt"

echo "=== 3. Post-produzione: le due mappe ==="
T2=$(date +%s)
PYTHON_GPU="$PYTHON_GPU" OMP_NUM_THREADS="${FILI:-16}" nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/mappe_finali.py" "$USCITA" \
  > "$LOG/mappe_finali.log" 2>&1
grep -E "^\[mappe_finali\]" "$LOG/mappe_finali.log" | tail -6 | sed 's/^/    /'
echo "    mappe: $(( $(date +%s) - T2 )) s" | tee -a "$LOG/dal_volo.txt"
if [ -f "$USCITA/rel_oggetti_1.json" ]; then
  echo "=== 4. Gemelli digitali degli oggetti ispezionati ==="
  T3=$(date +%s)
  OMP_NUM_THREADS="${FILI:-16}" nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/gemello_digitale.py" "$USCITA" \
    > "$LOG/gemelli.log" 2>&1
  grep "^\[gemello\]" "$LOG/gemelli.log" | sed 's/^/    /'
  GEMELLI=()
  for g in "$USCITA"/gemelli/*/superficie.obj; do [ -f "$g" ] && GEMELLI+=("$(dirname "$g")"); done
  if [ ${#GEMELLI[@]} -gt 0 ]; then
    nice -n 10 /usr/bin/python3 "$SCRIPT_DIR/video_gemello.py" "${GEMELLI[@]}" >> "$LOG/gemelli.log" 2>&1
    /usr/bin/python3 "$SCRIPT_DIR/foglio_gemelli.py" "$USCITA" >> "$LOG/gemelli.log" 2>&1
  fi
  echo "    gemelli: $(( $(date +%s) - T3 )) s" | tee -a "$LOG/dal_volo.txt"
fi
echo "dal volo ai risultati in $(( $(date +%s) - T0 )) s: $USCITA" | tee -a "$LOG/dal_volo.txt"
