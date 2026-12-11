# Piano: esplorazione EPIC + mete scelte da una rete ad attenzione

> Scritto il 30 novembre 2026, ramo `esplorazione-epic-rl` (dall'11 dicembre `lavoro-2026-12-11`). Sostituisce C²-Explorer, il cui
> ultimo stato è nel tag git `c2x-explorer-finale` (e nella cartella `Drone_SWARM`).

## Obiettivo

Un drone (x500, **Livox Mid-360 inclinato di 45°**, webcam frontale, niente GPS: FAST-LIO)
che esplora ambienti 3D:

- **più veloce** e **più fluido** (meno avanti-indietro, traiettorie lisce);
- con **meno calcolo** (deve stare largo sul Jetson Orin Nano);
- con **colorabilità altissima**: ogni superficie deve finire in almeno una foto, perché lo
  scopo finale è la mappa 3D più fedele possibile (poi gemello digitale e riconoscimento
  degli oggetti, che sono un passo successivo).

"EPIC + B" qui vuol dire: **EPIC** (esplorazione leggera direttamente sulle nuvole di punti)
per mappa, grafo e traiettorie, più una **politica ad attenzione addestrata per rinforzo**
(attore-critico sul grafo di esplorazione, sulla scia di ARiADNE) per scegliere la meta
successiva, come in Yang et al. 2026, l'unico lavoro che combina le due cose su UAV in 3D.

## Da dove partiamo: i numeri di C²-Explorer

Dalle campagne in simulazione (senza GPS, 1.0 m/s; dettagli nel vecchio `LEGGIMI.md` del tag):

| misura | office_small | cubicle_office |
|---|---|---|
| missione, solo esplorazione | 111-167 s | 313-342 s, 2-4.5% della mappa mai fotografato |
| missione con fase di visita (di serie) | 111 s | **509-577 s** |
| spazio visitato / mappa 3D fotografata ("foto%") | 99.3% / 92.9-99.7% | 99.5-99.9% / 97.4-97.6% |
| dondolio (inversioni del moto al minuto) | 3.0 | 2.4-3.0 (era 10.7) |
| margine minimo dalle pareti | 0.50-0.75 m | 0.42-0.60 m |

Limiti strutturali, non di taratura:
- mappa a griglia SDF + grafo di connettività ricostruiti spesso: sul Jetson il solo grafo
  costava 0.2-0.4 s a ciclo e la CPU era contesa (RTF 0.87 con un drone);
- traiettorie B-spline ripianificate di continuo: accelerazione rumorosa, quindi a PX4 si
  manda solo posizione + velocità; oltre ~0.9 m/s il drone esce fino a 1 m dal riferimento
  in curva;
- la colorabilità alta arriva solo con la fase di visita, che allunga la missione del 60-70%.

## Cosa prendiamo, e da dove

| pezzo | da | perché |
|---|---|---|
| mappa di osservazione sulla nuvola (hash spaziale; superfici "ben osservate" per distanza e angolo di incidenza) | EPIC | 2-5 MB invece di centinaia; ogni scansione aggiorna solo i voxel che tocca |
| grafo topologico incrementale (sfere libere, union-find, A* in un box limitato) | EPIC | è il grafo su cui decide la rete; si aggiorna solo dove cambia la mappa |
| frontiere a cluster con normali, punti di vista campionati attorno, punteggio di copertura | EPIC | i candidati fra cui scegliere |
| **strato telecamera**: superfici fotografate (cono della webcam, distanza, incidenza, vista libera) | nostro (riprende `copertura_camera.cpp` di C²) | la colorabilità: la mappa 3D vuole foto, non solo punti lidar |
| scelta della meta: rete ad attenzione (encoder transformer sul grafo, decoder a puntatore sui nodi), SAC discreto con critico | ARiADNE, Yang et al. | decisioni non miopi: meno ritorni sui propri passi |
| strati di quota e raggiungibilità fra strati | Yang et al. | il 3D vero: stanze sopra/sotto, passaggi in quota |
| riserva classica: giro ATSP (LKH) sulle mete di EPIC | EPIC | se la rete sbaglia; maestro per l'imitazione iniziale; termine di paragone |
| traiettorie MINCO in corridoi sicuri (FIRI), imbardata pianificata | EPIC (GCOPTER) | lisce fino al jerk: a PX4 si può dare anche l'accelerazione, quindi più fluido e più veloce |
| ponti PX4, FAST-LIO, filtro di sicurezza, collaudo, mappa 3D colorata | nostro | già provati, anche in volo vero |

EPIC usa proprio un Mid-360 inclinato (40°) su un quadricottero con FAST-LIO2 e PX4: il
montaggio a 45° è quello per cui è nato. Numeri del suo articolo: 0.05-0.09 s a ciclo di
pianificazione contro 0.48-2.40 s di FUEL (da cui deriva C²), 2-5 MB di mappa contro 200-780 MB,
fino a 3.5 m/s in volo vero.

## Architettura

Un pacchetto nuovo, `ros2_ws/src/esploratore` (C++, ROS2 Jazzy), un processo per drone, che si
aggancia al punto "PIANIFICATORE" di `drone_bringup/launch/esplorazione.launch.py` con lo stesso
contratto di C² (lì è scritto per esteso):

```
map_ros/cloud (nuvola in terna mondo, 10 Hz) ──► mappa di osservazione ──► frontiere + superfici da fotografare
odom_world                                    └─► grafo topologico incrementale
                                                       │ ogni ~0.5 s o a meta raggiunta
                                                       ▼
                    stato del grafo (nodi vicini, caratteristiche) ──► politica (ONNX Runtime, ms)
                                                       │                  └─ riserva: ATSP di EPIC
                                                       ▼
                    percorso sul grafo ──► MINCO in corridoi FIRI ──► position_cmd 100 Hz
                    (posizione, velocità, accelerazione, imbardata) ──► position_command_bridge ──► PX4
```

Caratteristiche di ogni nodo per la rete: posizione relativa al drone; guadagno lidar (voxel
mal osservati visibili da lì, col campo **vero** del Mid-360 inclinato); guadagno telecamera
(superfici non ancora fotografate inquadrabili, con l'imbardata migliore); costo di percorso sul
grafo; strato di quota e raggiungibilità fra strati; già visitato; distanza dalla partenza (per
il rientro). L'attenzione è mascherata dagli archi del grafo.

Ricompensa: + superficie nuova vista dal lidar e fotografata (la seconda pesa di più), − tempo
di volo e rotazione d'imbardata, − vicinanza agli ostacoli (il termine di sicurezza di Yang),
+ premio a copertura completata.

**Un solo codice per mappa e grafo**: il nucleo C++ (mappa, grafo, frontiere, guadagni) si
compila anche come modulo Python (pybind11), così l'addestramento vede esattamente quello che
vedrà il drone in volo.

## Addestramento

- **Simulatore leggero**, senza Gazebo né PX4: mondi a voxel 3D (labirinti a più piani come in
  Yang, uffici, parchi, i nostri mondi Gazebo convertiti con `geometria_mondo.py`, le mappe di
  EPIC con `pcd_to_world.py`), raggi del Mid-360 inclinato e cono della webcam calcolati su GPU.
  Il drone salta da nodo a nodo lungo il percorso del grafo, col tempo dato da lunghezza,
  velocità e rotazione, come in ARiADNE.
- **Algoritmo**: prima imitazione dell'ATSP di EPIC (parte da una politica sensata), poi SAC
  discreto con critico "privilegiato" che in addestramento vede la mappa vera (Cao et al. 2024:
  converge molto prima).
- **Dove**: questo PC (RTX 5070, 32 core). Ordine di grandezza: ore con l'ambiente su GPU
  (GGraph, Stanford 2026: 1.5-2 h per eguagliare 24 h di ARiADNE), un giorno o due senza.
- **In volo**: rete piccola (dimensione 128, ~1 M parametri) esportata in ONNX, ONNX Runtime
  su CPU del Jetson: pochi millisecondi a decisione.

## Il lidar a 45°

Inclinato in avanti e in basso (come EPIC): davanti vede da 52° sotto l'orizzonte a 7° sopra,
quindi il pavimento e gli ostacoli bassi che ora sono nella zona cieca; dietro guarda in alto,
fino al soffitto. Il campo non è più simmetrico, quindi l'imbardata conta anche per il lidar,
non solo per la webcam.

Cosa è cambiato nello stack (fase 1, 30 novembre 2026):
1. **Modello Gazebo** (`c2x_description/models/x500_mid360/model.sdf`): `lidar_sensor_link`
   ruotato di 45° in beccheggio e campo verticale del Mid-360 vero (-7°..+52°) invece di ±50°.
   È l'**unica fonte** del montaggio in simulazione: il lancio lo legge e lo passa a FAST-LIO e ai
   ponti. Il 1 dicembre il lidar è passato da 25 cm sopra il centro a **davanti, all'altezza del
   drone** come su quello vero (misurato in piano: 16 cm davanti al Pixhawk, cima della cupola 3 cm
   sopra; inclinato attorno al proprio centro: centro ottico a 0.17 m avanti, 0.01 su), con la
   webcam subito sotto: più lontano dal soffitto e più vicino al centro, che EPIC prende come
   posizione del sensore. Eliche anteriori, bracci e pattini entrano nel campo, ma entro 0.5 m
   (scartati da ponte nuvole e FAST-LIO).
2. **FAST-LIO** prendeva come terna del mondo quella della IMU all'accensione, e la IMU del
   Mid-360 è dentro il lidar: la terna sarebbe uscita inclinata di 45°. Nuovo parametro
   `mapping.rot_iniziale` (montaggio noto): terna del mondo = corpo del drone all'avvio, cioè la
   regola di prima estesa a un montaggio qualsiasi, esatta se il drone parte in piano. C'è anche
   `mapping.allinea_gravita` (gravità misurata dall'accelerometro), non usato: eredita la deriva
   dell'accelerometro (~0.3° con la IMU simulata, già visto con FAST-LIVO2).
3. **Ponti**: `odometry_bridge` e `lio_to_px4_bridge` passano dalla posa del sensore a quella del
   corpo (`c2x_px4_bridge/montaggio_lidar.hpp`, una formula sola, ora con il braccio di leva che
   prima si trascurava); `cloud_transform_bridge` (ramo col GPS) e `lidar_lio_adapter` usano la
   rotazione del sensore; recinto virtuale e diagnostica aperto/chiuso usano il campo vero del
   sensore e l'elevazione dei raggi nel mondo. Il filtro di sicurezza del ponte dei comandi lavora
   già sulla nuvola in terna mondo e non cambia.
4. **Drone vero**: il Mid-360S oggi è montato dritto (19 ottobre: gravità +0.99 g su z).
   `LIDAR_ROT` (di serie `0,0,0`) in `run_reale_exploration.sh` e nel collaudo; col supporto a 45°
   diventa `0,45,0`. Da misurare sul drone insieme a `LIDAR_POS`.
5. **Volo di prova** (`drone_bringup/scripts/volo_prova.py`, `PIANIFICATORE=volo_prova`, di serie in
   simulazione): un pianificatore finto a percorso fisso (due quadrati, salita, un giro su se
   stessi) con lo stesso contratto di quello vero, per provare stima e mappa adesso e i ponti poi.

## Fasi

Ogni fase si chiude solo con i numeri: stessi mondi, più run, stessi script di misura.

| fase | cosa | si chiude quando |
|---|---|---|
| 0 | pulizia del progetto, questo piano | fatto (30 nov) |
| 1 | lidar a 45° in simulazione: modello, FAST-LIO con la terna del corpo, ponti con la rotazione | fatta (30 nov): errore xy mediano 0.9-3.1 cm, assetto 0.04-0.06° in empty_room e parco, mappa entro 10 cm al 93%. Aperto: ~0.35° di inclinazione in office_small (soffitto basso). 1 dic: quella a drone fermo veniva dalla decimazione dei punti di FAST-LIO (`point_filter_num` 3 sulla nuvola simulata 64x300), ora 2; da fermo lo stato resta fermo finché il drone non si muove (`mapping.fermo_fino_al_moto`); resta l'inclinazione che nasce nella salita del decollo (0.3-0.8° in volo) |
| 2 | EPIC portato su ROS2 Jazzy nel pacchetto `esploratore`, con l'ATSP; contratto identico a C² | in corso (1 dic): missioni complete in empty_room, office_small, cubicle_office; cubicle esplorato in 265 s (C² 313-342), pianificazione 20-24 ms di mediana su PC. Da fare: ciclo sul Jetson, rientro robusto, riscalamento del tempo nel server di traiettoria |
| 3 | strato telecamera: superfici fotografate, punti di vista e imbardata scelti anche per la colorabilità | cubicle_office: foto% ≥ 97% in meno di 400 s (C²: 509-577 s). In corso: strato nel giro di EPIC (`strato_foto.cpp`), riserva senza grafo, punti di vista per più zone, imbardata corretta (1-2 dic, PROVENIENZA 15-21): **99% in 507-509 s**, prima 98% in 505-545 s con soste a girare su se stessi (senza strato 89-93% in 240-323 s). Manca il tempo |
| 4 | ambiente di addestramento (nucleo C++ in Python), politica ad attenzione: imitazione, poi SAC | su mondi mai visti la rete batte l'ATSP di EPIC (tempo e percorso a parità di copertura). Iniziata (2 dic): `addestramento/` (nucleo C++/pybind11 proprio, non quello di EPIC: candidati e caratteristiche calcolabili anche nel nodo), maestri, dati, rete e PPO scritti; manca PyTorch |
| 5 | rete in volo in Gazebo + PX4; accelerazione mandata a PX4; velocità 1.5-2 m/s | confronto C² / EPIC-ATSP / EPIC-rete su 5 mondi x 3 run, tabella in `risultati_prova/` |
| 6 | Jetson e drone vero (collaudo, fase 10 col nuovo pianificatore) | volo vero pulito, mappa 3D colorata |

**Traguardi proposti** (cubicle_office, senza GPS): missione ≤ 300 s, foto% ≥ 98%, dondolio
≤ 1.5 inversioni/min, ciclo di pianificazione ≤ 50 ms al 95° percentile e ≤ 15% di un core del
Jetson, nessun contatto.

## Come misuriamo "meglio"

Script già nel progetto, da adattare dove leggono i registri di C²:

| cosa | come |
|---|---|
| tempo di missione, percorso, velocità media | registro PX4 (`.ulg`), tempo simulato |
| colorabilità (foto%), precisione della mappa 3D | `analisi_campagna.py`, `ricostruisci_mappa.py` |
| spazio visitato | `copertura_visita.py` |
| fluidità | `dondolio.py` (inversioni/min, episodi avanti-indietro), jerk medio |
| calcolo | ms a ciclo (media, p95), CPU% e RAM del nodo, ms di inferenza |
| sicurezza | `clearance_report.py` (margine vero), `crash_report.py` |
| stima | `confronta_stima.py`, `verifica_senza_gps.sh` |

## Rischi e decisioni aperte

1. **Licenza**: EPIC è GPL-3.0, quindi lo è anche `esploratore` che ne deriva (FAST-LIO è già
   GPL-2.0). Per uso interno non cambia nulla; se un giorno il software si distribuisce, vanno
   distribuiti anche i sorgenti. ARiADNE-ROS-Planner è MIT.
2. **La rete può non battere l'ATSP**: in letteratura il guadagno sul percorso è di qualche
   punto percentuale. Il grosso del miglioramento in calcolo, fluidità e velocità viene da EPIC
   e MINCO; la rete si tiene solo se vince nei numeri della fase 5, l'ATSP resta come riserva.
3. **Dalla simulazione al vero**: la rete decide sul grafo, non sulle immagini, e usa lo stesso
   codice di mappa e grafo in addestramento e in volo: è il caso che trasferisce meglio.
4. **Velocità oltre 1 m/s**: oggi PX4 insegue male in curva. Con MINCO si può mandare anche
   l'accelerazione; poi si ritarano i guadagni di posizione di PX4.
5. **Webcam a 50°** (Logitech; in simulazione 90°): con un campo così stretto servono molte
   rotazioni. Una camera grandangolare (≥ 100°) alzerebbe la colorabilità a parità di tempo più
   di qualsiasi algoritmo.
6. **Il codice di Yang et al. non è pubblico**: si ricostruisce dall'articolo; ARiADNE (MIT) dà
   rete e addestramento di partenza.

## Riferimenti

- EPIC: Geng, Ning, Zhang, Zhou, *EPIC: A Lightweight LiDAR-Based UAV Exploration Framework for
  Large-Scale Scenarios*, IEEE RA-L 2025 — https://arxiv.org/abs/2410.14203,
  codice https://github.com/SYSU-STAR/EPIC (ROS1 Noetic, GPL-3.0)
- Yang, Fan, Yang, Wang, *Learning-Based Goal Selection for UAV Exploration in Complex 3D
  Environments*, IoTML 2026 — https://doi.org/10.1145/3838457.3838484
- ARiADNE: Cao et al., ICRA 2023 — https://arxiv.org/abs/2301.11575; pianificatore ROS1/ROS2
  https://github.com/marmotlab/ARiADNE-ROS-Planner (MIT)
- Cao et al., *Deep Reinforcement Learning-based Large-scale Robot Exploration*, RA-L 2024
  (critico privilegiato) — https://arxiv.org/abs/2403.10833
- GGraph (Stanford, 2026), grafi su GPU per addestrare politiche tipo ARiADNE —
  https://arxiv.org/abs/2610.28953
