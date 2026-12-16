# Drone SWARM — istruzioni per Claude

Esplorazione autonoma 3D con drone su **ROS2 Jazzy + PX4 v1.17 + Gazebo Harmonic**, Ubuntu 24.04,
con volo senza GPS (FAST-LIO2) e mappa 3D colorata dalla webcam. Si parla italiano.

**Dal 30 novembre 2026 si rifonda il pianificatore** (ramo `esplorazione-epic-rl`, confluito l'11
dicembre nel ramo di lavoro `lavoro-2026-12-11`, che ha tutto; `main` resta al 22 novembre). C²-Explorer è
tolto (tag `c2x-explorer-finale`); il nuovo è EPIC + mete scelte da una rete ad attenzione
(attore-critico sul grafo, come ARiADNE / Yang et al. 2026), lidar inclinato di 45°, colorabilità
altissima. Il piano, con fasi e criteri di chiusura, è in `PIANO_EPIC_RL.md`: leggerlo prima di
proporre lavoro.

Il progetto passa tra **tre macchine** e **due account Claude**:
- **Jetson Orin** — macchina principale (aarch64, 7 GB RAM + 8 GB swap, 6 core): simulazioni e drone vero;
- **PC A** e **PC B** — Ubuntu 24.04 x86_64.
Le note specifiche della macchina corrente sono in `CLAUDE.local.md` (non versionato, generato da
`tools/claude/configura_claude.sh`). La memoria automatica è in `.claude/memoria/` (versionata).

## Stato del lavoro (passaggio di consegne)

@.claude/CONSEGNE.md

## Ciclo di lavoro tra macchine e account
- **Inizio**: `/riprendi` — sincronizza (solo se nessuna run è in corso), legge consegne e memoria,
  controlla build e patch PX4, riassume e propone il passo successivo.
- **Fine** (o prima di cambiare account/computer): `/consegne` — riscrive `.claude/CONSEGNE.md`,
  aggiorna la memoria, salva la patch PX4, commit e push.
- Se l'utente dice "ho finito", "cambio account", "passo al PC": proponi `/consegne`.

## Dove sono le cose
| percorso | cosa |
|---|---|
| `PIANO_EPIC_RL.md` | il piano della nuova esplorazione: architettura, addestramento, lidar a 45°, fasi, misure |
| `LEGGIMI.md` | cosa c'è, installazione, come si lancia (la storia di C² è nel tag `c2x-explorer-finale`) |
| `ros2_ws/src/drone_bringup/launch/esplorazione.launch.py` | lancio per drone; il punto "PIANIFICATORE" dice il contratto che il nodo nuovo deve rispettare |
| `ros2_ws/src/esploratore/` | EPIC portato su ROS2 (fase 2): strato di compatibilita' ROS1 in `include/esploratore/ros_compat.hpp`, contratto con lo stack in `src/epic_planner/missione.cpp`, origine e modifiche in `PROVENIENZA.md`; si lancia con PIANIFICATORE=epic |
| `ros2_ws/src/c2x_px4_bridge/` | ponti verso PX4: odometria, FAST-LIO→EKF2, comandi offboard, nuvole |
| `ros2_ws/scripts/run_multi_exploration.sh` | la missione su qualsiasi mondo, con N droni |
| `ros2_ws/scripts/collaudo/` | drone vero (Mid-360S, Pixhawk): procedure e registri |
| `patches/px4/` | modifiche locali a PX4 v1.17.0 (airframe 22000, gz_bridge) e collegamenti dal sottomodulo gz di PX4 al modello x500_mid360 e ai mondi |
| `tools/` | portabilità: `setup_macchina.sh`, `px4_patch.sh`, `claude/` |

I commenti nel codice riportano anche le modifiche provate e scartate, con i numeri: leggerli prima
di riproporre un esperimento.

## Comandi base
```bash
# build (da ros2_ws, ambiente ROS caricato; il driver Livox vuole prima terze_parti/livox_sdk2)
colcon build --symlink-install --continue-on-error --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
# missione (da ros2_ws, PATH SENZA /opt/ros davanti: il gz ridotto di ROS non ha `gz sim`)
echo N | env PF_MIN_RAM_GB=3 MOSTRA_MAPPA=0 ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh <mondo> <n_droni>
# missioni IN PARALLELO (12 dic 2026): <posti> serie isolate (SLOT), ognuna in un'unita' systemd voli-posto<k>
./scripts/serie_parallele.sh 3 2 cubicle_office ODOM_SOURCE=lio PIANIFICATORE=epic ...   # VARIANTE_<k>="VAR=..." per posto
# solo stima (finche' manca il pianificatore e' la prova utile)
SOLO_STIMA=1 ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh <mondo> 1
```

## Regole di portabilità
- Mai percorsi assoluti in codice e script: il progetto deve girare da qualsiasi cartella, utente e
  macchina (`scripts/percorsi_relativi.py` sistema i link di `install/` dopo ogni build).
- `build/`, `install/`, `log/` non si versionano: tra Jetson (aarch64) e PC (x86_64) si ricompila.
- PX4 non è nel repo: dopo aver modificato file in `PX4-Autopilot/` esegui `tools/px4_patch.sh salva`
  (lo fa anche `/consegne`). Su una macchina nuova `tools/setup_macchina.sh` clona e applica.
- `risultati_prova/`: in git solo i riassunti testuali (txt, md, json, yaml, csv). Se un'analisi
  serve dati pesanti (ulg, ply, pcd), dì su quale macchina si trovano.
- Prima di `git pull`: nessuna simulazione in corso (`pgrep -af "run_multi_exploration|gz sim"`).

## Lezioni da non dimenticare
- Bash legge gli script mentre girano: modificare `run_multi_exploration.sh` durante una run la uccide.
- Le run lunghe vanno staccate con `setsid nohup`: quelle lanciate dalla shell di Claude muoiono con la sessione.
- Sulla Jetson lo sciame gira a RTF basso: i tempi missione si misurano in secondi simulati (`TEMPO_SIM=1`).
- Il lancio si verifica senza simulazione confrontando i nodi generati (pacchetto, parametri,
  remapping) con la versione precedente: cosi' il 30 nov si e' visto che, tolto C2, ponti e FAST-LIO
  erano identici.
- Lidar inclinato di 45 gradi (fase 1): il montaggio in simulazione sta SOLO nel modello
  `x500_mid360` (il lancio lo legge); sul drone vero in `LIDAR_POS`/`LIDAR_ROT`. FAST-LIO stima la
  posa del SENSORE: chi vuole quella del corpo passa da `c2x_px4_bridge/montaggio_lidar.hpp`.
  Dal 1 dic lidar e webcam del modello stanno davanti all'altezza del drone, come su quello vero
  (lidar 0.17 avanti, 0.01 su, 45°; webcam subito sotto): niente pose scritte a mano negli script,
  si leggono dal modello.
- FAST-LIO in simulazione: `point_filter_num` 2, non 3 (a 3 la stima nasceva inclinata a drone
  fermo, 0.7° in cubicle: la quota derivava di 20-25 cm in volo). Le prove a drone fermo
  (`SOLO_STIMA=1`, ~1 min) bastano per confrontare varianti di FAST-LIO.
- Senza pianificatore vero, in simulazione vola `volo_prova` (PIANIFICATORE=volo_prova, di serie):
  il quadrato deve stare nello spazio libero (vedi LEGGIMI).
- Non usare il `build.sh` di livox_ros_driver2: cancella build/ e install/ di tutto il workspace.
- Missioni in parallelo (SLOT=k, 12 dic 2026): ogni posto ha dominio ROS 40+k, partizione Gazebo, porta
  XRCE 8888+10k, istanze PX4 10k+i (MAV_SYS_ID e modello Gazebo restano quelli dell'istanza locale i:
  PX4_GZ_SUFFISSO in px4-rc.gzsim e rcS), cartelle /tmp/c2x_run_multi_s<k> e archivio con _s<k>; la
  pulizia tocca solo i processi con il proprio C2X_RUN_ID. Una run SENZA posto chiude tutto (pkill
  globale): mai lanciarla mentre girano posti. Sul PC (32 thread) 3 posti a RTF 1.0 con 15 GB di RAM.
- Memoria condivisa DDS (14 dic 2026): ogni missione lascia segmenti Fast-DDS in /dev/shm (RAM); col
  modo parallelo non si pulivano piu' e dopo un pomeriggio erano 16 GB, swap piena, simulazioni che si
  inceppavano e droni contro le pareti. Ora `fastdds shm clean` (solo segmenti zombie) a fine missione
  e nel preflight dei posti. Se le batterie peggiorano nel corso della giornata: `du -sh /dev/shm`, `free`.
