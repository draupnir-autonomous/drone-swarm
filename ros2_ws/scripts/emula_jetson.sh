#!/bin/bash
# EMULA LA JETSON ORIN NANO SUL PC (10 dicembre 2026): mette pianificatore e FAST-LIO di una missione
# in corso in sotto-cgroup con un tetto di CPU, per vedere se con ~1/5 della velocita' di un core del
# PC (un core A78AE a 1.5 GHz contro un Zen 5 a 5.7 GHz) stanno al passo del tempo reale. Gazebo e
# PX4 SITL restano liberi (sul drone vero non ci sono).
#
# Uso: la missione va lanciata in un'unita' delegata, poi questo script con il nome dell'unita':
#   systemd-run --user --unit=voli-jetson --property=Delegate=yes ... bash -c "... JETSON=1 ..."
#   scripts/emula_jetson.sh voli-jetson [quota_pianificatore%] [quota_fastlio%] [quota_thread%]
# (di serie 30, 50 e nessuna). Il tetto del processo limita la CPU totale, non la velocita' di un
# thread: un thread solo corre a piena velocita' finche' la quota del periodo non e' finita, cioe'
# piu' di un core vero della Jetson. Con quota_thread (es. 18: un core A78AE e' ~1/5-1/6 di un core del
# PC) ogni thread dei due processi sta anche in un cgroup suo con quel tetto (cgroup "threaded"), come
# su core lenti: cosi' si vede davvero cosa costa un lavoro a un thread solo, e cosa rende dividerlo.
# Periodo dei tetti 10 ms (fino al 10 dicembre 2026 alle 13:40 era 100 ms: finita la quota il processo
# restava fermo fino a 70 ms, e i ritardi misurati ne erano gonfiati, run 1214, 1236, 1328).
set -u
PERIODO=10000   # us
UNITA="$1"; Q_EPIC="${2:-30}"; Q_LIO="${3:-50}"; Q_FILO="${4:-0}"
CG="/sys/fs/cgroup/user.slice/user-$(id -u).slice/user@$(id -u).service/app.slice/$UNITA.service"
[ -d "$CG" ] || { echo "cgroup $CG non trovato"; exit 1; }
# le foglie: i processi non possono stare nel cgroup che distribuisce i controllori
mkdir -p "$CG/resto" "$CG/epic" "$CG/lio"
for p in $(cat "$CG/cgroup.procs"); do echo "$p" > "$CG/resto/cgroup.procs" 2>/dev/null; done
echo "+cpu" > "$CG/cgroup.subtree_control" || { echo "controllore cpu non disponibile"; exit 1; }
echo "$((Q_EPIC * PERIODO / 100)) $PERIODO" > "$CG/epic/cpu.max"
echo "$((Q_LIO * PERIODO / 100)) $PERIODO" > "$CG/lio/cpu.max"
echo "tetti: pianificatore $Q_EPIC%, FAST-LIO $Q_LIO% di un core$([ "$Q_FILO" -gt 0 ] && echo ", $Q_FILO% per thread")"
spostati=0
for i in $(seq 1 600); do      # fino a 10 minuti: i nodi partono dopo PX4 e Gazebo
  pe=$(pgrep -f "lib/esploratore/esploratore_node" | head -1)
  pl=$(pgrep -f "lib/fast_lio/fastlio_mapping" | head -1)
  if [ -n "$pe" ] && [ -n "$pl" ]; then
    echo "$pe" > "$CG/epic/cgroup.procs" && echo "$pl" > "$CG/lio/cgroup.procs" && \
      { echo "spostati: pianificatore $pe, FAST-LIO $pl"; spostati=1; break; }
  fi
  sleep 1
done
[ "$spostati" = 1 ] || { echo "nodi non trovati"; exit 1; }
# Un cgroup "threaded" per thread, figlio di epic/ o lio/ (che diventano radici dei sottoalberi a
# thread). I thread nascono anche dopo (OpenMP alla prima regione parallela): si ripassa ogni 2 s.
declare -A CPU_FIGLI   # controllore cpu gia' acceso nei figli di epic/ e lio/
per_thread() {
  local g="$1" pid="$2" t d
  for t in $(ls /proc/$pid/task 2>/dev/null); do
    d="$CG/$g/t$t"
    [ -d "$d" ] && continue
    mkdir "$d" && echo threaded > "$d/cgroup.type" || continue
    # il genitore diventa radice di un sottoalbero a thread solo col primo figlio "threaded"
    if [ -z "${CPU_FIGLI[$g]:-}" ]; then
      echo "+cpu" > "$CG/$g/cgroup.subtree_control" || { echo "cpu per thread non disponibile in $g"; exit 1; }
      CPU_FIGLI[$g]=1
    fi
    echo "$((Q_FILO * PERIODO / 100)) $PERIODO" > "$d/cpu.max"
    echo "$t" > "$d/cgroup.threads" 2>/dev/null
  done
}
n=0
while [ -d "/proc/$pe" ]; do
  if [ "$Q_FILO" -gt 0 ]; then per_thread epic "$pe"; per_thread lio "$pl"; fi
  if [ $((n % 15)) = 0 ]; then
    echo "$(date +%T) pianificatore: $(grep -E '^(usage_usec|nr_throttled)' $CG/epic/cpu.stat | tr '\n' ' ') | FAST-LIO: $(grep -E '^(usage_usec|nr_throttled)' $CG/lio/cpu.stat | tr '\n' ' ')"
  fi
  n=$((n + 1))
  sleep 2
done
