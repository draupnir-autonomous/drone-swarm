# Ambiente di addestramento (fase 4 di `PIANO_EPIC_RL.md`)

La politica ad attenzione che sceglie la meta successiva al posto dell'ATSP di EPIC si addestra
qui, senza Gazebo né PX4: il drone salta da meta a meta in un mondo a voxel, col lidar inclinato
e la webcam simulati in piccolo. Un episodio di cubicle_office dura 3-8 s di calcolo.

| file | cosa |
|---|---|
| `nucleo/nucleo.cpp` | modulo Python in C++ (pybind11): griglia di voxel del mondo vero e della conoscenza del drone, raggi del Mid-360 inclinato (300x64 in Gazebo, qui 150x32), webcam (90°, 8 m), vista libera, Dijkstra e A* 2D, trasformata di distanza |
| `compila.sh` | compila il nucleo per QUESTA macchina in `build/` (non versionato) |
| `mondi.py` | mondi: da Gazebo (`geometria_mondo.py`, zona e partenza di `prepara_mondo.py`) o uffici a caso (`genera_ufficio`) |
| `ambiente.py` | l'ambiente: candidati come nel nodo (un punto di vista per ammasso di frontiere; punti di vista della webcam come `strato_foto.cpp`), volo lungo il percorso con l'imbardata a `yaw_max_vel`, caratteristiche per la rete (`osserva`) |
| `maestri.py` | le scelte classiche: `atsp` (come `planGlobalPath` di EPIC: giro sui candidati, la meta è il primo) e `vicino` |
| `dati.py` | esempi per l'imitazione: episodi dell'ATSP su uffici a caso, in parallelo |
| `rete.py` | la politica: encoder transformer sui candidati, decoder a puntatore, critico |
| `addestra.py` | `imita` (dall'ATSP), `ppo` (rinforzo), `valuta` (contro l'ATSP su mondi mai visti) |

```bash
cd addestramento
./compila.sh                                   # una volta per macchina
python3 maestri.py cubicle_office --maestro atsp
python3 dati.py --episodi 2000 --processi 16   # ~12 min su 16 core
python3 addestra.py imita
python3 addestra.py ppo --processi 24
python3 addestra.py valuta --modello modelli/ppo.pt
```

`addestra.py` vuole PyTorch (non è nel sistema: va in un ambiente virtuale, vedi CONSEGNE).

## Taratura

Con l'ATSP, cubicle_office nell'ambiente: fine a 484 s, foto 99.4% (97% a 418 s), percorso 278 m,
34 giri d'imbardata. In Gazebo (EPIC con lo strato telecamera, 1 dicembre): 507 s, 99%, 359 m,
28 giri. Il percorso dell'ambiente è più corto (A* sulla griglia contro le traiettorie MINCO
ripianificate), il tempo è dello stesso ordine: va bene per confrontare politiche, non per
prevedere i secondi esatti.

## Cosa NON è come nel nodo (da tenere presente quando la rete va in volo, fase 5)

- Frontiere: qui le classiche (voxel libero visto accanto a uno sconosciuto), in EPIC le superfici
  osservate male; quindi il "guadagno" di un ammasso ha un'altra scala.
- Percorsi: A* 2D nella fascia di volo con 0.6 m dagli ostacoli, sul mondo vero (un po' ottimista
  dove il drone non ha ancora visto).
- Decisione solo all'arrivo o quando la meta sparisce; EPIC ripianifica ogni 0.2-0.6 s.
- I mondi Gazebo del progetto non si usano per addestrare: sono i mondi "mai visti" della prova.
