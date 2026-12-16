#!/bin/bash
# Serie di missioni in simulazione, una dopo l'altra, ciascuna da un ambiente pulito: senza ROS
# caricato (il gz ridotto di ROS non ha `gz sim`, vedi CLAUDE.md) e con solo le variabili date.
#
# Uso:  scripts/serie_missioni.sh <n> <mondo> [VAR=valore ...]
#   es. scripts/serie_missioni.sh 2 cubicle_office GPU_EGL=1 ODOM_SOURCE=lio PIANIFICATORE=epic
#
# Va staccata (le run lanciate dalla shell di Claude muoiono con la sessione):
#   setsid nohup scripts/serie_missioni.sh 2 cubicle_office ... > /tmp/serie.log 2>&1 < /dev/null &
#
# Per ogni missione: run_multi_exploration.sh con un drone (MOSTRA_MAPPA=0, "N" alla domanda
# finale), uscita completa in $SERIE_DIR/missione_<i>.log (di serie /tmp/serie_missioni), e sullo
# standard output solo l'inizio, la riga "Run archiviata in ..." e la fine della serie. Le zone da
# fotografare e gli ammassi di frontiere rimasti a fine esplorazione (/tmp/esploratore_*_drone1.csv,
# scritti da missione.cpp) si copiano nella cartella della run (rel_zone_foto_1.csv,
# rel_ammassi_1.csv). Mai modificare run_multi_exploration.sh mentre la serie gira.

set -u
QUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "$QUI")"

if [ $# -lt 2 ]; then
  sed -n '2,17p' "$0"
  exit 1
fi
N="$1"; MONDO="$2"; shift 2
# posto (SLOT=k fra le variabili, missioni in parallelo): cartelle sue
SLOT=""
for a in "$@"; do case "$a" in SLOT=*) SLOT="${a#SLOT=}" ;; esac; done
TMPD="/tmp${SLOT:+/c2x_run_multi_s$SLOT}"
SERIE_DIR="${SERIE_DIR:-/tmp/serie_missioni${SLOT:+_s$SLOT}}"
mkdir -p "$SERIE_DIR"

# PATH di sistema, senza /opt/ros davanti; le variabili grafiche servono a Gazebo.
AMBIENTE=(HOME="$HOME" USER="$USER" LANG="${LANG:-C.UTF-8}"
          PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
          DISPLAY="${DISPLAY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}"
          PF_MIN_RAM_GB="${PF_MIN_RAM_GB:-3}" MOSTRA_MAPPA=0)

for i in $(seq 1 "$N"); do
  rm -f "$TMPD/esploratore_zone_foto_drone1.csv" "$TMPD/esploratore_ammassi_drone1.csv"
  LOG="$SERIE_DIR/missione_$i.log"
  echo "[$(date +%H:%M:%S)] missione $i/$N su $MONDO: $*"
  # "N" alla domanda della GUI di Gazebo; exec: $! e' il processo di run_multi_exploration.sh
  (cd "$WS" && exec env -i "${AMBIENTE[@]}" "$@" ./scripts/run_multi_exploration.sh "$MONDO" 1) \
    <<< N > "$LOG" 2>&1 &
  PID=$!
  # A run archiviata lo script resta ad aspettare Ctrl+C con la simulazione accesa: si chiude con
  # SIGTERM (la sua trappola fa la pulizia; SIGINT no, i processi in sottofondo di uno script lo
  # ignorano).
  while kill -0 "$PID" 2>/dev/null; do
    if grep -q "Premi Ctrl+C in questo terminale" "$LOG"; then
      kill -TERM "$PID"
      for _ in $(seq 1 60); do kill -0 "$PID" 2>/dev/null || break; sleep 2; done
      kill -0 "$PID" 2>/dev/null && kill -KILL "$PID"
      break
    fi
    sleep 5
  done
  wait "$PID" 2>/dev/null
  RUN=$(grep -ao "Run archiviata in [^ ]*" "$LOG" | tail -1 | sed 's/Run archiviata in //')
  if [ -n "$RUN" ] && [ -d "$RUN" ]; then
    cp "$TMPD/esploratore_zone_foto_drone1.csv" "$RUN/rel_zone_foto_1.csv" 2>/dev/null
    cp "$TMPD/esploratore_ammassi_drone1.csv" "$RUN/rel_ammassi_1.csv" 2>/dev/null
    cp "$TMPD/esploratore_celle_foto_drone1.csv" "$RUN/rel_celle_foto_1.csv" 2>/dev/null
    # COPIA_DATI_MAPPA=1: punti, scansioni, foto e pose della mappa 3D (per raffina_mappa.py e
    # mappa_texture.py) fuori dall'archivio, che in git tiene solo i riassunti: 0.2-1 GB a run
    MAPPA_RUN="/tmp/c2x_run_multi${SLOT:+_s$SLOT}/mappa_realistica_drone1"
    if [ "${COPIA_DATI_MAPPA:-0}" = 1 ] && [ -d "$MAPPA_RUN" ]; then
      DATI="$(dirname "$WS")/addestramento/dati/mappe/$(basename "$RUN")"
      mkdir -p "$(dirname "$DATI")" && cp -r "$MAPPA_RUN" "$DATI"
    fi
    echo "[$(date +%H:%M:%S)] missione $i/$N: Run archiviata in $RUN"
  else
    echo "[$(date +%H:%M:%S)] missione $i/$N: NESSUNA RUN ARCHIVIATA (vedi $LOG)"
  fi
done
echo "[$(date +%H:%M:%S)] SERIE FINITA"
