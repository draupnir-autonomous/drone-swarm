# Provenienza del pacchetto `esploratore`

Pianificatore di esplorazione **EPIC** (Exploring on Point Clouds) di Shuang Geng, Zelin Ning,
Fu Zhang e Boyu Zhou, *EPIC: A Lightweight LiDAR-Based AAV Exploration Framework for Large-Scale
Scenarios*, IEEE RA-L 2025 — https://github.com/SYSU-STAR/EPIC, commit
`d73c3150e57d669ac21bcad5c859f52c2827c9ba` (2 maggio 2025), licenza **GPL-3.0** (file `LICENSE`).
Questo pacchetto è un'opera derivata e resta GPL-3.0.

Portato da ROS1 Noetic a ROS2 Jazzy il 30 novembre - 1 dicembre 2026 (PIANO_EPIC_RL.md, fase 2).

## Cosa c'è e da dove viene

| qui | in EPIC |
|---|---|
| `include/lidar_map`, `src/lidar_map` | `global_planner/lidar_map` (mappa su nuvola, ikd-Tree) |
| `include/pointcloud_topo`, `src/pointcloud_topo` | `global_planner/pointcloud_topo` (grafo topologico) |
| `include/frontier_manager`, `src/frontier_manager` | `global_planner/frontier_manager` (frontiere, punti di vista, giro globale) |
| `include/path_searching`, `include/visulizer`, `src/path_searching` | `local_planner/path_searching` |
| `include/gcopter`, `include/misc`, `include/plan_manage`, `src/plan_manage` | `local_planner/minco_planner` (MINCO, FIRI, server di traiettoria) |
| `include/traj_utils`, `src/traj_utils`, `include/poly_traj`, `src/poly_traj` | `local_planner/Utils` |
| `include/epic_planner`, `src/epic_planner` | `global_planner/exploration_manager` (gestore e macchina a stati) |
| `include/lkh_tsp_solver`, `src/lkh` | `global_planner/utils/lkh_tsp_solver` (LKH, C) |
| `config/epic_garage_originale.yaml` | `exploration_manager/config/garage.yaml` (riferimento) |

Non portati: il simulatore MARSIM, `backward.hpp` (stampa delle pile), i test, `sim_lio`
come nodo a sé (resta la sua parte della mappa), `traj_generator` e `process_msg`.

## Modifiche

1. **Strato di compatibilità** `include/esploratore/ros_compat.hpp`: `ros::Time`, `ros::Duration`,
   `ros::NodeHandle` (parametri, pubblicatori, sottoscrizioni, timer), `ROS_*` e gli alias dei tipi
   di messaggio sopra rclcpp, con un nodo per processo. Tempo e timer sull'orologio del nodo
   (simulato con use_sim_time); nomi dei parametri `a/b` → `a.b`; topic assoluti resi relativi al
   namespace del drone. Gli algoritmi di EPIC non sono stati toccati.
2. **Conversioni meccaniche**: inclusioni di ROS1 → strato di compatibilità; `Tipo::ConstPtr`/`Ptr`
   dei messaggi → `ConstSharedPtr`/`SharedPtr`; `pcl_ros/point_cloud.h` → `pcl_conversions`.
3. **Messaggi**: `traj_utils/PolyTraj` → `c2x_msgs/PolyTraj`; `quadrotor_msgs/PositionCommand` →
   `c2x_msgs/PositionCommand` (stessi campi), pubblicato su `position_cmd` per il ponte dei comandi.
4. **Macchina a stati** (`fast_exploration_fsm.*`, `fsm_utils.cpp`, nuovo `missione.cpp`): contratto
   con lo stack del progetto — via su `/move_base_simple/goal`, `exploration_ready`, `volo_pronto`,
   `flight_terminated`, servizio `sdf_map/save_map`, righe di registro che gli script cercano; stati
   nuovi RIENTRO (ritorno al punto del via lungo il grafo) e ATTERRATO (`land_request`); fine
   dell'esplorazione confermata dopo `missione.conferma_fine` secondi in FINISH; tetto
   `esplorazione.tempo_max`. Tolti il ciclo infinito di atterraggio verso px4ctrl (bloccava il nodo) e
   la batteria di mavros. Sincronizzazione nuvola-odometria con message_filters di ROS2; le
   sottoscrizioni sono dichiarate prima del sincronizzatore (altrimenti il nodo si bloccava alla
   chiusura). Corretto un ciclo senza uscita di EPIC: senza frontiere il giro globale vecchio
   restava, la meta finiva nell'occupato e PLAN_TRAJ "plan failed" annullava il FINISH appena
   deciso (drone fermo in volo per 17 minuti in cubicle_office); ora il giro si svuota e lo stato
   deciso durante la pianificazione resta.
5. **Server di traiettoria**: `main` riscritto con rclcpp, topic relativi.
6. **LKH**: `lkh_interface.h` dichiara solo `solveTSPLKH` (prima includeva `LKH.h`, che definisce le
   globali: errori di collegamento con GCC ≥ 10) e i sorgenti C si compilano con `-fcommon`.
7. **GCC 13**: il comparatore `geo_utils::filterLess` reso `const`.
8. **Mappa**: `LIOInterface::puntiMappa` per salvare la nuvola dell'ikd-Tree.
9. **Rientro**: `FastSearcher::createTopoNode` cerca i vicini nelle 27 regioni attorno (EPIC
   guardava 27 volte la stessa); la usa solo il rientro, che rifà il nodo della partenza a ogni
   tentativo perché `TopoGraph::updateSkeleton` cancella i nodi aggiunti da fuori quando
   ricostruisce una regione.
10. **Fascia di volo** (`volo.quota_min/quota_max`, dal lancio: pavimento del ponte − 0.1 m e
    tetto): `IsInMap` (ricerche A*) e i corridoi di `planExploreTraj` e `flyToSafeRegion` restano
    dentro; la zona `box_0` (e la griglia delle frontiere, che usa `global_map_*`) resta intera.
    Prima EPIC pianificava sotto il pavimento del ponte, che alzava il riferimento: il drone non
    volava piu' la traiettoria controllata.
11. **Volo cieco** (`cieco.*`): col Mid-360 inclinato di 45° il drone vede alla propria quota solo
    entro ~97° dalla prua. In `planExploreTraj`, se nei primi 3 s la velocita' va a piu' di 75°
    dalla prua (imbardata limitata da `yaw_max_vel`), la traiettoria si rifa' a velocita' massima
    dimezzata, fino a 0.3 m/s; riga di registro "[cieco] traiettoria rallentata".
12. **Diagnostica delle frontiere**: `ClusterInfo::motivo_` dice perché un ammasso è fuori dal giro
    globale (piccolo, nessun punto di vista libero, punti di vista non raggiungibili sul grafo, mai
    inquadrato, visitato ma ancora frontiera); a ogni giro una riga "[frontiere]" coi conteggi, a fine
    esplorazione l'elenco in `/tmp/esploratore_ammassi_drone<N>.csv`.
13. **Limiti di tempo del calcolo sul tempo di parete** (`ros::WallTime` nello strato di
    compatibilità): ricerca A* a bolle, A* parallela, ricerca sul grafo topologico (0.3 ms per i
    punti di vista) e `goal_refine`. Con `ros::Time`, che con use_sim_time è l'orologio simulato e
    avanza a scatti di qualche ms da un altro thread, le ricerche fallivano per "tempo scaduto"
    quando durante il calcolo arrivava uno scatto: punti di vista "irraggiungibili" e collegamenti
    del grafo mancanti a caso. I tempi delle traiettorie restano sull'orologio del nodo.
14. **Riesame degli ammassi irraggiungibili** (`FrontierManager.riprova_irraggiungibili`, s; 0 = mai,
    come EPIC, di serie) e tempo della ricerca sul grafo per i punti di vista
    (`FrontierManager.tempo_ricerca_punti_vista`, 2 ms invece di 0.3). Provati in cubicle_office: nessun
    effetto misurabile, perché gli ammassi restano irraggiungibili finché il grafo topologico non
    arriva dove il drone non è passato.

15. **Strato telecamera** (fase 3 di PIANO_EPIC_RL.md; `src/frontier_manager/strato_foto.cpp`,
    parametri `foto.*`, campo e posa della webcam dal lancio): a ogni seconda scansione i punti della
    mappa lidar nel cono della webcam si proiettano su un'immagine (cella piu' vicina per direzione) e
    le sotto-celle da 0.2 m con punti visibili diventano fotografate; una cella da 0.4 m vista bene
    dal lidar e' fotografata con 3/4 delle sue sotto-celle note. Le celle non fotografate formano
    zone (contigue, in blocchi di 2 m); per le piu' vicine si cerca un punto di vista (2-3.5 m,
    almeno 1 m dagli ostacoli) e un'imbardata da cui la webcam le inquadra, e questi entrano nel giro
    globale con quelli delle frontiere. Zona ancora li' col drone sul suo punto di vista: abbandonata.
    Righe "foto: ..." nei registri `[frontiere]`, zone rimaste in `/tmp/esploratore_zone_foto_drone<N>.csv`.

16. **Riserva senza grafo** (`FastExplorationManager::percorsoDiretto`, parametri `riserva_diretta.*`):
    il grafo topologico di EPIC cresce solo dove il drone è passato, e frontiere o zone da
    fotografare viste da lontano risultavano irraggiungibili. Quando il grafo non arriva, si cerca il
    percorso sulla nuvola con l'A* a bolle di EPIC (linea retta a passi di bolla, poi A*): per i punti
    di vista degli ammassi (`removeUnreachableViewpoints`) e del giro globale (`planGlobalPath`, i più
    vicini, al massimo 4 ricerche da 15 ms a giro), per il percorso verso la meta
    (`callExplorationPlanner`) e per il rientro (50 ms). Se nessun punto di vista è raggiungibile,
    ricerche da `riserva_diretta.tempo_ultimo` (0.2 s) finché non ne trova uno: con 15 ms una
    missione è finita al 94% con 3 punti di vista per le foto a 2-10 m dal drone. Righe "[riserva]"
    nel registro, con l'esito delle ricerche fallite (nessun percorso, partenza, arrivo, tempo).

17. **Punti di vista della webcam per più zone** (`FrontierManager::scegliVisteFoto`, parametri
    `foto.max_viste`, `min_copertura`, `campioni_zona`): invece di un punto di vista per zona,
    candidati sui cilindri attorno alle 8 zone più vicine (2 quote × 2 raggi × 8 angoli × 9
    imbardate) e copertura golosa dei loro campioni, al massimo 6 punti per giro. I punti del giro
    precedente che coprono ancora almeno `min_copertura` campioni restano (si sceglievano da zero
    ogni `periodo` s e si spostavano di poco: il drone li inseguiva); a parità di campioni vince il
    candidato che costa meno in secondi (viaggio dal drone più rotazione d'imbardata all'arrivo);
    tra un ricalcolo e l'altro un punto i cui campioni sono ormai fotografati si toglie subito.
    Le zone si prendono a gruppi di `max_zone` dalle più vicine finché i punti non sono `max_viste`
    o non passano `foto.tempo_max` s (con le sole 8 più vicine un angolo intero, 600 celle, non è
    mai stato considerato). cubicle_office (prima della persistenza e del costo): 547 s / 93% e
    528 s / 99% di foto.

18. **Imbardata sugli spostamenti brevi** (`calculateTimelb`, `YawTrajOpt`, `planExploreTraj`,
    `GCOPTER_PolytopeSFC::trajectoryBreve`; parametri `breve.*`): (a) il tempo minimo per
    l'imbardata prendeva come direzione iniziale il primo tratto del percorso, che va dal punto di
    partenza previsto (0.2 s avanti sulla traiettoria) al nodo del drone, cioè all'indietro: mezzo
    giro in più (5.2 s a 0.6 rad/s); ora le direzioni si prendono a `breve.tratto` m; (b) sotto
    `breve.lunghezza` m in orizzontale l'imbardata va dritta alla finale invece di girarsi verso il
    moto, e nei tratti senza moto orizzontale va verso la finale (prima ruotava sempre nello stesso
    verso a 0.6 × yaw_max_vel); (c) se l'ottimizzatore fallisce su meno di `breve.distanza` m,
    traiettoria diretta con un punto a metà (righe "[breve]"). Col livello foto, mete vicine con
    grandi rotazioni: l'ottimizzatore falliva 1800-3400 volte a missione (0 senza foto) e il drone
    girava sul posto (una sosta di 62 s con 7 giri e 5° di rotazione netta; 27% del volo da fermo).
    (d) **Errore del porting**: l'imbardata attuale (`local_data_.curr_yaw_`) arrivava da
    `/quad_0/lidar_slam/odom` di MARSIM, che qui non esiste: restava 0, e il tempo minimo
    d'imbardata e le traiettorie da fermo (che partono da `curr_yaw_`) facevano come se il drone
    guardasse sempre lungo x. Ora dall'odometria dello stack (`odometry_topic`).
    Con (a)-(c), prima di (d): 357 s, 94% di foto, 0 fallimenti, 24 giri d'imbardata (prima 37-46).

19. **Fuga dalle pareti ferma** (`flyToSafeRegion`): la traiettoria verso il punto interno del
    corridoio finisce a velocità zero; EPIC la chiudeva a 1 m/s verso quel punto. In cubicle_office
    (corridoio di ~1.8 m fra le stanze chiuse) il drone rimbalzava da una parete all'altra a
    0.9-1.1 m/s, poi l'urto (2 dicembre 2026). Insieme, `breve.lunghezza` da 1.0 a 0.5 m: le fughe
    (< 1 m) andavano all'indietro alla cieca.

20. **Velocità massima vera della traiettoria** (`planExploreTraj`, `velocitaMassima`): la velocità
    nell'ottimizzazione è solo una penalità e `checkTrajVelocity` ammette fino a MaxVelMag + 1 m/s;
    un rientro è partito a 1.6-1.7 m/s con MaxVelMag 1.0, PX4 (MPC_XY_VEL_MAX 1.2) è rimasto 0.6 m
    indietro e in curva ha tagliato contro una parete. Oltre il 10% del tetto (o oltre la velocità
    di partenza, se è già più alta) la traiettoria si rifà con un tetto più basso, al massimo 3
    volte, poi si scarta (righe "[velocita']", con secondo del massimo, pezzi e corridoi). Abbassare
    il tetto di solito non serve: in quei casi l'ottimizzatore si ferma in meno di 1 ms con una
    traiettoria grezza (durata sotto il tempo minimo d'imbardata, 1.7-1.9 m/s). I percorsi della
    riserva (punti a passo di griglia) si diradano a 0.6 m: densi davano corridoi minuscoli.

21. **Tempo d'imbardata nel giro globale** (`global_planning.w_yawdir`, di serie 1.0;
    `FastExplorationManager::costoPercorso` e `costiCoppia`): al costo di EPIC (lunghezza a metà
    velocità) si aggiunge il tempo per girare l'imbardata alla partenza e all'arrivo
    (`calculateTimelb`, corretto al punto 18); i costi fra due punti di vista diventano asimmetrici
    (LKH li risolve già come ATSP; una ricerca sul grafo per coppia, i due versi dal percorso dritto
    e rovesciato). In EPIC c'era, commentato. Nell'ambiente di addestramento (16 mondi) il 97% di
    foto arriva in media il 14% prima.

22. **Mete escluse** (`esclusione.dopo`, `esclusione.durata`; `FastExplorationManager::escludiMeta`):
    il giro globale stima i percorsi con `topoSearch`, il pianificatore locale li cerca con
    `FastSearcher::search` e poi con la riserva, e non sempre sono d'accordo: in cubicle_office il
    giro ha indicato per 23 minuti la stessa meta mentre il percorso locale falliva ("No path to
    goal", 105441 volte), drone fermo fino al tetto di tempo. Dopo 2 s di fallimenti verso la stessa
    meta, quella e i punti di vista entro 0.5 m restano fuori dal giro per 60 s (anche dallo strato
    telecamera, che non li ripropone per persistenza). Righe "[meta esclusa]".
    Si escludono subito (per `esclusione.irraggiungibili` s, di serie 30) anche i punti di vista
    che la riserva non raggiunge (nessun percorso, arrivo nell'occupato), e per `esclusione.durata`
    la meta che il giro indica quando il drone ci e' gia' sopra (entro 0.1 m: cio' che doveva vedere
    da li' non si vede). EPIC in quel caso passava a FINISH e ripianificava; con le mete della rete
    (giro sempre di 2 punti) la rete risceglieva la stessa meta: FINISH <-> PLAN_TRAJ 6882 volte,
    drone fermo il 96% di 28 minuti (cubicle_office, 2 dic 2026). Righe "[meta raggiunta]".
23. **Mete scelte dalla rete** (`politica.attiva`, `politica.file`, `politica.k`, `politica.vel`;
    `src/epic_planner/politica.cpp`, `FastExplorationManager::sceltaPolitica`; fase 4 di
    PIANO_EPIC_RL.md): al posto del giro LKH, una rete ad attenzione (addestrata in
    `addestramento/`, esportata in `modelli/politica_mete.bin`, inferenza con Eigen) sceglie la
    prossima meta fra i `k` punti di vista raggiungibili piu' vicini, con le stesse caratteristiche
    dell'ambiente di addestramento (posizione relativa, lunghezza del percorso, guadagno, tipo
    frontiera/foto, contesto). La meta scelta si tiene finche' il drone non e' a 0.5 m da lei, se e'
    ancora fra i candidati: rivalutata a ogni giro (0.2 s) la rete esitava fra mete vicine (21% del
    volo da fermo, 32 giri su se stessi in cubicle_office). Il giro classico resta quando la rete e'
    spenta (di serie) o i candidati sono meno di 2.
24. **Celle fotografate a fine missione** (`missione.cpp` scrive
    `/tmp/esploratore_celle_foto_drone<N>.csv`, copiato nella run come `rel_celle_foto_1.csv`):
    per ogni cella con superficie nella fascia di quota, stato di EPIC e se lo strato telecamera la
    conta fotografata. Serve a confrontare lo strato con la mappa 3D colorata (copertura_foto.py).
25. **Punti opachi nello z-buffer dello strato telecamera** (`foto/raggio_punto`, di serie 0.07 m;
    `FrontierManager::aggiornaFoto`): ogni punto della mappa lidar copre nell'immagine il disco
    che rappresenta, invece di un pixel solo. Con un pixel per punto le pareti erano TRASPARENTI
    (punti ogni 10 cm, pixel da 2.5 cm a 3 m) e lo strato segnava fotografate le superfici dietro
    le pareti sottili: in cubicle_office (2 dic 2026) tutte le superfici fotografabili rimaste
    grigie nella mappa 3D erano celle che lo strato dava per fatte. Rifatto lo z-buffer in Python
    sulla stessa missione: grigi creduti fotografati dal 98% al 15%, colorati creduti da rifare
    0.7% (4 e 5 cm di raggio, o raggio arrotondato: peggio).
26. **Traiettorie stirate nel tempo** (`velocita.stiramento_max`, di serie 1.3;
    `Trajectory::scalaTempo` in `include/gcopter/trajectory.hpp`, `planExploreTraj`): oltre il tetto
    di velocita' (punto 20) la traiettoria si percorre k volte piu' lentamente (stesso percorso,
    velocita' divise per k) se k basta fino a 1.3; oltre, come prima (rifatta col tetto piu'
    basso, scartata dopo 3 tentativi). In cubicle_office a 1 m/s una missione aveva 249 traiettorie
    rifatte (fino a ~0.5 m/s) e 75 scartate; a 2 m/s con lo stiramento 32 stirate e 3 scartate
    (3 dic 2026). Righe "[velocita'] ... stirata". Con le prove veloci anche le righe "[meta]" a
    ogni cambio di meta del giro (posizione, distanza, mete nel giro, tipo foto/frontiera, guadagno).
27. **Impegno sulla meta del giro classico** (`impegno.*`; `planGlobalPath`): la meta scelta resta
    la prima del giro finche' esiste (un punto di vista entro 0.5 m: i punti si ricampionano a ogni
    ciclo), finche' il drone non e' a `impegno.raggio` m, e finche' il suo costo non supera
    `impegno.crescita` volte quello della scelta piu' `impegno.margine` s (o il doppio del costo
    iniziale + 10 s di tempo). Il giro si rifa' ogni 0.5-0.75 s e il suo primo punto cambiava di
    continuo: in cubicle_office a 2 m/s 212 cambi di meta in 407 s, tenuta mediana 0.7 s, il 37%
    verso una meta lasciata da poco, salti fino a 21 m. Con l'impegno i ritorni scendono all'8% e
    il salto medio da 6.6 a 3.4 m (3 dic 2026).
28. **Cicli sulla durata della traiettoria protetti** (`checkTrajCollision`, `checkTrajVelocity`,
    `velocitaMassima`, `angleLimite`, dopo l'ottimizzazione in `planExploreTraj`): in
    `checkTrajCollision` (EPIC) il tempo avanza solo se il punto e' dentro la sfera libera
    precedente; con una posizione NaN o un raggio nullo la sfera si rifaceva allo stesso istante per
    sempre: pianificatore fermo al 100% di CPU, drone senza comandi (cubicle_office 3 dic 2026, visto
    col core dump: `prlimit --core` sul processo e `kill -ABRT`, core in /var/lib/apport/coredump).
    Ora il tempo avanza sempre, posizioni non finite e durate non finite o oltre 1000 s rendono la
    traiettoria non valida (si ripianifica), `angleLimite` usa `std::remainder`. La traiettoria
    degenere nasceva probabilmente dalla quota stimata 68 cm sopra il vero (FAST-LIO, imbardata
    veloce a ~1 m di quota), cioe' fuori dalla fascia di volo.
29. **Volo a quota costante dal suolo** (`volo.suolo` m, 0 = spento; il lancio lo accende con
    `VOLO_SUOLO=1.3`; `volo.terreno_ris`, `volo.terreno_raggio`, `volo.terreno_base`): MAPPA DEL
    TERRENO in `LIOInterface` (lidar_map.h, sim_lio.cpp) aggiornata a ogni nuvola: per ogni cella da
    0.2 m un istogramma delle quote dei punti sotto il sensore (fasce da 5 cm); il suolo e' la
    superficie piu' ALTA con almeno 3 punti e spazio libero e osservato da 15 a 50 cm sopra (dal 9
    dicembre sera: prima si registrava fino a 0.5 m sopra il sensore e lo spazio oltre la cima
    dell'istogramma contava libero, cosi' gli incroci delle pareti dei cubicoli diventavano "suolo"
    a 1.8 m, vedi 30).
    `quotaTerreno` = mediana delle celle accanto (o la piu' vicina entro 1 m, o il suolo della
    partenza); `quotaVolo` = la piu' alta entro 0.5 m + `volo.suolo` (si sale prima dei gradini).
    La usano: i punti del percorso in `planExploreTraj` (ognuno alla quota di volo, o a quella del
    punto dopo se piu' alta: anticipa le salite) e la fascia dei corridoi (dal terreno del percorso
    invece che fissa); la fuga dalle pareti; i punti di vista delle frontiere e della webcam (un solo
    strato, alla quota di volo). La FSM pubblica `quota_terreno` (terreno sotto il drone) e il ponte
    dei comandi, con `terreno_relativo`, conta pavimento e tetto del riferimento dal suolo. Mondo di
    prova `rampe` (scripts/mondo_rampe.py: rampa in salita di 8.5 gradi, piattaforma a 0.6 m, rampa in
    discesa, gradini netti); misura con scripts/quota_dal_suolo.py. Prima missione (9 dic 2026, 1.5
    m/s): quota vera dal suolo mediana 1.30 m su 1.30 voluti, anche su rampe e piattaforma (1.29);
    gli scostamenti (0.81-1.50 m) sono ai gradini netti. Con un pavimento non piano NON usare il
    vincolo di pavimento piatto di FAST-LIO (PAVIMENTO_PIATTO).
30. **Quota lungo i tratti e pavimento virtuale dei corridoi** (`planExploreTraj`;
    `volo.terreno_raggio` 0.6, `volo.sotto_virtuale` 0.3): ogni punto del percorso prende la quota di
    volo piu' alta fra la sua e quelle dei tratti prima e dopo, campionati ogni 0.3 m; nel riquadro
    dei corridoi, un punto ostacolo virtuale ogni 0.2 m a `sotto_virtuale` m sotto la quota di volo
    meno `DilateRadiusSoft` (niente entro 1 m dalla partenza), cosi' la traiettoria resta almeno
    `suolo - sotto_virtuale` (1.0 m) sopra il terreno OVUNQUE. Prima la quota si guardava solo nei
    punti del percorso e i corridoi avevano una sola fascia di quota: MINCO sceglie i punti intermedi
    dentro i corridoi, e tagliava lo spigolo del ripiano di "rampe" (0.6 m) a 0.85 m dal suolo (run
    2026-12-09_1546). Provata e spenta (`volo.margine_z`, `sfc_gen::convexCover`): una fascia di quota
    sottile per tratto; sulle rampe rendeva i corridoi degeneri ("FIRI WARNING", traiettorie a 2.7 m/s
    con qualunque tetto, run 1643). Prima prova del campionamento (9 dic sera): con la vecchia regola
    del terreno (29) trovava il "suolo" a 1.8 m agli incroci delle pareti di cubicle_office, quote di
    volo a 3.1 m oltre il soffitto (2.27), 106 corridoi spezzati in 2 minuti e drone fermo: corretta
    la regola.
31. **Punti di vista della webcam alla quota unica** (`scegliVisteFoto`; `foto.raggi` cerchi di
    candidati da `raggio_min` a `raggio_max`, di serie 3; `foto.rialzo` 0.6 m; `volo.rialzo_max`
    0.65 m). Lo spazio libero attorno al candidato (`foto.distanza_ostacoli`, 1 m) si misura in
    ORIZZONTALE, entro 0.6 m di quota; in 3D basta il margine dei corridoi (0.7 m). Era 3D: volando a
    1.3 m dal suolo in cubicle_office il soffitto (2.27 m) sta a 0.97 m, e appena entrava nella mappa
    ogni candidato era "vicino agli ostacoli" (run 1637: 48 candidati scartati su 48 per ciascuna
    delle 91 zone rimaste senza punto di vista); era la causa principale delle foto mancate col volo
    a quota unica (96-99% del fotografabile contro il 99.9% del volo a 1.1 e 1.8 m). Col volo a quota
    dal suolo i candidati stanno su un solo livello; per le zone di cui quel
    livello non vede nemmeno meta' dei campioni, candidati anche `rialzo` m piu' su, ma solo sotto
    pareti che salgono almeno `distanza_ostacoli` oltre il candidato (il soffitto sopra puo' non
    essere ancora nella mappa: in cubicle_office, soffitto a 2.27 m, un candidato a 1.9 m sembrava
    libero). `planExploreTraj` tiene la quota della meta se e' piu' alta di quella di volo, fino a
    `rialzo_max` e quanto lascia il soffitto (`dilateRadiusSoft` + 0.1). Il costo del candidato alto
    conta salita e discesa. In `rel_zone_foto_<n>.csv` per ogni zona: se e' servito il livello alto e
    i candidati scartati (fuori, vicini agli ostacoli, esclusi, fuori dal grafo, pochi campioni a
    vista). Perche': nella run 2026-12-09_1550 (99.2% del fotografabile) il 75% delle superfici mancate
    erano celle ancora da fotografare, il 98% visibili dalla quota unica, in 69 zone rimaste senza
    punto di vista.
32. **Partenza dell'A* di riserva vicina agli ostacoli** (`percorsoDiretto`): l'A* vuole la
    partenza a piu' di `safe_distance` + 0.1 m dagli ostacoli; col drone piu' vicino (in fondo a una
    sacca, dopo una foto) ogni ricerca falliva e, coi punti di vista restanti fuori dal grafo, la
    missione finiva (run 2026-12-09_1550: "[riserva] ... partenza 3"). Ora si riparte dal punto libero
    piu' vicino entro 1 m raggiungibile in linea retta, e il percorso comincia dal drone.
33. **Velocita' controllata sulla traiettoria nuova** (`planExploreTraj`): EPIC chiamava
    `checkTrajVelocity`, che conta il tempo dalla partenza della traiettoria VECCHIA, cioe' controllava
    un pezzo a caso di quella nuova, e oltre MaxVelMag + 1 m/s la scartava prima che il controllo
    stretto (20, 26) potesse stirarla o rifarla: 23-27 piani falliti a missione. Resta il controllo
    stretto; `checkTrajVelocity` serve ancora in EXEC_TRAJ, sulla traiettoria in corso.
34. **Celle fantasma dello strato telecamera** (`calcolaZoneFoto`; `foto.min_punti`, di serie 8):
    una cella da fotografare con meno di 8 punti nella mappa lidar (a 0.1 m) non si insegue e non
    conta. A fine missione l'88% delle celle "da fotografare" non aveva superficie nella mappa 3D
    colorata (punti sparsi che la ricostruzione scarta): mediana 4 punti contro 21 delle superfici
    vere; la soglia ne toglie il 70% contro l'1% delle superfici davvero senza foto (run 1637, 1654).
    Con 31 e 34, cubicle_office: 99.9-100% del fotografabile (99.2% prima), in 286-334 s (run 1725,
    1732; 374 s senza 34, 214 s col 99.2% prima). Restano da inseguire, a fine missione, celle della
    "frangia" del soffitto (fra 2.3 e 2.7 m: la mappa 3D ha il soffitto a 2.2-2.3 e le conta colorate).
35. **Traiettorie che non rispondono al tetto di velocita'** (`planExploreTraj`): se rifatta con un
    tetto piu' basso la traiettoria non rallenta almeno del 10%, si scarta subito. Quasi nessuna
    rifatta veniva accettata (153 rifatte = 52 scartate x 3 in una missione, run 1745): l'ottimizzatore
    restava a 2.7-3.5 m/s con qualunque tetto e qualunque tempo minimo (provato anche un tempo minimo
    con la strada al tetto di velocita': nessun effetto), segno di un corridoio non percorribile dalla
    velocita' di partenza (MaxTiltAngle 0.2 della configurazione migliore limita le frenate: da
    provare). E: con la posizione attuale fuori da ogni corridoio e la traiettoria in corso sicura,
    EPIC proseguiva con `start_idx = -1` e `hPolys.erase(begin, begin - 1)` (comportamento
    indefinito): ora tiene la traiettoria in corso e ripianifica al giro dopo. Il segmentation fault
    del pianificatore nella run 2026-12-09_1800 su rampe (2 s dopo il decollo, subito dopo
    "lower_bd") NON passava di li': causa ancora da trovare (prove successive coi core dump).

36. **Traiettorie nulle di fila** (`planExploreTraj` conta, `callExplorationPlanner` esclude): se
    8 traiettorie "brevi" di fila hanno lunghezza nulla (il percorso finisce dove il drone e' gia'),
    la meta si esclude per `esclusione.durata` s. Brevi sequenze cosi' c'erano anche prima (fino a
    4-9 di fila, anche col codice del mattino); su rampe, run 2026-12-09_1813, 875 di fila con l'impegno
    che teneva la meta: drone fermo 10 minuti sulla meta, girato di 179 gradi (causa: 37).
37. **Imbardata: traiettoria vuota e verso costante** (`YawTrajOpt`, `angoloCieco`): (1) senza
    traiettoria d'imbardata in corso (`flyToSafeRegion` fa solo quella di posizione) `getPos` leggeva
    fuori memoria: era il segmentation fault di rampe 2 s dopo il decollo (run 2026-12-09_1800 e
    1831; core dump: `Trajectory<5>::locatePieceIdx` da `YawTrajOpt`, dopo un primo piano "current
    position not in corridor"); ora si parte dall'imbardata attuale. (2) Verso di rotazione
    costante: con la prua opposta a quella voluta la differenza sta a +-pi e il verso piu' corto
    cambiava segno a ogni ripianificazione (rumore dell'odometria e i 2e-3 rad casuali dei punti
    d'imbardata): run 1813, 10 minuti fermo SULLA meta girato di 179 gradi, mai "raggiunta" (36).
    Oltre pi - 0.3 rad si tiene il verso della rotazione precedente.

38. **Frangia delle superfici orizzontali nello strato telecamera** (`cellaFotografata`): una cella
    coi punti in un solo strato di quota (sotto o sopra), che continua nella cella accanto in
    verticale gia' fotografata, conta fotografata: e' la frangia della stessa superficie oltre il
    confine delle celle. Il soffitto di cubicle_office (2.27 m) ha punti fino a 2.40; quelli oltre
    2.3 stavano nelle celle 2.3-2.7, che visti da sotto e di sbieco restavano dietro il soffitto
    nello z-buffer e non risultavano mai fotografati (a fine missione tutte le 339 celle ancora da
    inseguire, run 1725; zone di soffitto visitate e abbandonate). Prima prova (9 dic sera): ogni
    punto fotografato segnava anche le sotto-celle 8 cm sopra e sotto; la missione scendeva a 250 s
    con 41 mete foto invece di 47-50 e i piani falliti da 43-66 a 10 (run 1924), ma passava per
    fotografata anche la fascia di parete sopra il bordo dell'inquadratura (superfici grige date per
    fotografate da 341-551 a 824 campioni, 99.5% del fotografabile). Con la regola delle celle a fetta
    sottile (10 dic, 4 missioni): 99.8-99.9% del fotografabile e lo strato coerente a fine missione
    (99% contro 95-98%), ma nessun guadagno di tempo (303-334 s, 47-54 mete foto): quello della prima
    prova veniva dalle superfici date per fotografate senza esserlo.

39. **CPU per la Jetson Orin Nano** (10 dicembre 2026). Misura (pidstat, cubicle_office, Ryzen 9950X):
    il nodo usava il 76% di un core in esplorazione, FAST-LIO il 25%, tutto quello che gira sul drone
    il 117%; un core A78AE a 1.5 GHz vale ~1/5 di un core del Ryzen. (a) `OMP_WAIT_POLICY=PASSIVE`
    (lancio, anche per FAST-LIO): di serie GNU OpenMP fa girare a vuoto i thread fra una regione
    parallela e l'altra, e i 3 thread del nodo bruciavano il 12% di un core ciascuno senza lavorare
    (/proc/<pid>/task); con PASSIVE il nodo scende al 37%, FAST-LIO al 16%, il totale al 69%. (b)
    Thread OpenMP del nodo da `FILI_PIANIFICATORE` (include/esploratore/cpu.hpp), non piu' 4 o 6 fissi
    in ogni regione. (c) `include/esploratore/cronometro.hpp`: ogni 10 s nel registro "[cpu]" il tempo
    per componente (nuvola, giro globale, traiettorie) in % di un core. (d) Profilo `JETSON=1` (di serie
    su aarch64): 3 thread, giro globale ogni 0.5 s (`giro.periodo`), una nuvola su 2 (`nuvola.ogni`).
    (e) `scripts/emula_jetson.sh`: sul PC, nodo e FAST-LIO in sotto-cgroup con un tetto di CPU (30% e
    50% di un core) per vedere se stanno al passo: missione completa (99.8-99.9% delle foto, nessun
    urto) in 388 s col giro ogni 0.3 s (run 2026-12-10_1214) e 360 s ogni 0.5 s (run 1236), contro
    246-336 a piena CPU: il nodo ha un solo thread, e il giro globale (in media 0.23 s, fino a 0.9 s
    con la CPU emulata) blocca traiettorie e nuvole. Il passo dopo e' il giro in un thread suo.
40. **Provata e tolta (10 dicembre 2026): cache dei punti di vista delle frontiere.** "remove
    unreachable" e' il 45% del giro globale (14 ms di 31 sul PC, 75 di 186 con la Jetson emulata):
    EPIC riesamina a ogni giro gli ammassi vicini. Tenere per 1 s il punto di vista di quelli esaminati
    da poco non ha cambiato nulla (15 ms, run 1226): gli ammassi vicini al drone rinascono "nuovi" a
    ogni aggiornamento delle frontiere e si esaminano comunque.
41. **Foto senza fermarsi** (`foto.vel_passaggio`, di serie 0.5 m/s; `callExplorationPlanner`,
    `planExploreTraj`): sui punti di vista della webcam la traiettoria arriva in moto verso la meta
    successiva del giro, se quella direzione sta entro 60 gradi dalla prua d'arrivo (lidar inclinato);
    la foto la scatta la webcam passando. Con una meta foto il drone era quasi fermo 26-27 s a missione
    su 180-200 (run 1106, 1122): il costo delle mete foto e' soprattutto il viaggio, non la sosta. Effetto
    non misurabile (25.4 s, run 1226): il drone arriva sul punto di vista di rado (2 volte su 49), la
    foto la prende prima, mentre gira la prua verso la zona.
42. **Cammini minimi da piu' sorgenti nel giro globale** (`TopoGraph::camminiMinimi`, 10 dicembre
    2026). EPIC cercava un A* (con le sue tabelle) per ogni coppia: punto di vista contro traiettoria
    (`removeUnreachableViewpoints`), drone e meta precedente contro ogni punto di vista, ogni coppia di
    punti di vista (matrice del giro). Ora un Dijkstra per sorgente verso tutte le mete; non scrive sul
    grafo (l'A* con `weight_[...]` e `paths_[...]` aggiungeva archi vuoti). La distanza di un punto di
    vista dalla traiettoria e' quella lungo il grafo dal nodo storico piu' vicino lungo il grafo, non da
    quello piu' vicino in linea d'aria: uguale o minore. Costi, matrice e raggiungibilita' sul grafo
    insieme 0.1% di un core del PC (run 2026-12-10_1318), piano globale da 10.4 a 9.9% e caso peggiore
    da 230 a 181 ms: quelle ricerche costavano gia' poco (avevano tempi massimi di 2-10 ms). Il peso
    vero era la riserva sulla nuvola (punto 43).
43. **Giro globale in un thread suo** (`FastExplorationFSM::cicloGiro`, `ros_compat::BloccoNodo`; 10
    dicembre 2026; `giro.filo`, `GIRO_FILO=0` nel lancio per tornare al timer del nodo). Il nodo ha un
    solo thread: mentre faceva il giro (fino a 0.24 s sul PC, 0.9 s con la Jetson emulata) non
    ripianificava ne' aggiornava mappa e frontiere. Ora ogni callback prende il blocco del nodo (in
    ROS1 giravano uno alla volta e il codice lo presuppone), e il giro lo prende a fasi: grafo, punti
    di vista, riserva sulla nuvola, inserimento e costi, matrice, applicazione; fra una fase e l'altra
    passano i callback che aspettano (`cediBloccoNodo`), e LKH gira fuori dal blocco. Dopo le pause lo
    stato si ricontrolla: il giro passa a FINISH o PLAN_TRAJ solo dagli stati da cui lo faceva EPIC, e
    non se era cominciato prima del via. Una meta nell'occupato chiede un giro subito invece di farlo
    dentro `callExplorationPlanner`. Nel cronometro "attesa" e' il tempo dei callback fermi ad
    aspettare. Sul PC (run 1318: 323 s, 100% di foto, nessun urto) il thread principale resta fermo al
    massimo 96 ms, prima fino a 244. Con la Jetson emulata per thread (`emula_jetson.sh` 45 36 18: un
    core A78AE per thread) A/B con lo stesso eseguibile: `GIRO_FILO=0` (run 1339) 318.8 s, blocco
    massimo del thread principale 659 ms, occupato o fermo il 69% del tempo; `GIRO_FILO=1` (run 1346)
    342.7 s ma con il 17% di strada in piu' (451 m contro 385), blocco massimo 230 ms, 58%. Entrambe
    100% di foto e nessun urto. Il guadagno e' la reattivita' (traiettorie e mappa ferme al massimo una
    fase del giro), non il tempo di missione: fra una run e l'altra la variabilita' e' di +-40 s.
    Riserva sulla nuvola per gli ammassi (`removeUnreachableViewpoints`):
    i punti di vista piu' vicini fuori dal grafo si riprovavano a ogni giro anche se fallivano sempre
    (4 x 15 ms, 4.1% di un core su 4.7 della parte "remove unreachable"); ora uno entro 0.3 m da una
    ricerca fallita da meno di `riserva_diretta.ritenta` s (3) si salta e si prova il successivo. Le
    due riserve sulla nuvola sono fasi a parte del giro. L'aggiunta dei punti di vista al grafo
    (`insertNodes`, fino a 140-220 ms con la Jetson emulata) va a gruppi (`TopoGraph::insertNodesAGruppi`,
    `parallel_astar.gruppo_inserimento` 4, pausa dopo `pausa_inserimento` 0.02 s di lavoro): stessi
    archi, gruppo piu' lungo 69 ms emulato (run 1411: 342.4 s, 100% di foto, nessun urto) e 13 ms sul PC
    (run 1419: 313.9 s, nessun urto). Il blocco massimo del thread principale pero' non scende (258 ms
    emulato, 175 sul PC): ora lo fanno l'aggiornamento del grafo (`giro.grafo`, fino a 250 ms emulato,
    non spezzabile fra `updateSkeleton` e `updateOdomNode` senza ricontrollare chi usa il nodo del drone)
    e l'ultima ricerca della riserva quando nessun punto di vista e' raggiungibile dal grafo
    (`riserva_diretta.tempo_ultimo`, 0.2 s in una ricerca sola).
44. **Aggiornamento del grafo e riserva a fasi** (10 dicembre 2026, seguito del punto 43). (1) Ricerca
    a fette: lo stato dell'A* sulla nuvola sta in `ParallelBubbleAstar::Ricerca` (`search()` la usa in
    una fetta sola, come prima); nel giro `percorsoDiretto` va a fette di `riserva_diretta.fetta` (0.03
    s) con una pausa fra una e l'altra, e una pausa anche fra una ricerca e l'altra delle due riserve.
    Il percorso trovato si controlla sulla mappa del momento, come prima. (2) Grafo: pausa dopo il
    calcolo delle bolle (fin li' il grafo non cambia); poi, con `TopoGraph::in_modifica_` alzato,
    pause fra rimozione dei nodi vecchi, riconnessioni, nodi nuovi (a gruppi), nodo del drone e nodi
    storici: in quella finestra il grafo ha buchi e il nodo del drone (archi solo in uscita) punta a
    nodi tolti, e PLAN_TRAJ e il rientro aspettano (come aspettavano il blocco); nuvole, collisioni e
    frontiere no. Sul PC il blocco massimo del thread principale scende a 46-54 ms (run 1444, 1501;
    mediana dei massimi per 10 s 30-32 ms, contro 65-67 delle run 1318 e 1419); run 1501: 273.3 s,
    100% di foto, nessun urto. Con la Jetson emulata per thread ogni parte del grafo sta sotto i 101
    ms (run 1453: 313.1 s, 100%, nessun urto), ma la mediana dei massimi per 10 s resta 130-150 ms:
    ora la fase piu' lunga e' il calcolo delle zone da fotografare (`giro.zone_foto`, fino a 300 ms
    emulato, 40 sul PC: scorre tutta la griglia e riconta i punti delle celle fantasma).
45. **Zone da fotografare a fasi** (`calcolaZoneFoto`, 10 dicembre 2026, seguito dei punti 43-44): pausa
    prima del ricalcolo; posizioni delle celle note nella fascia di quota prese dalla griglia in una
    volta (la griglia cambia nelle pause e una tabella non si scorre a pezzi); controllo delle celle a
    fette di `foto.pausa_ogni` (0.02 s); zone in un vettore a parte, messe in `zone_foto_` solo dopo la
    pausa insieme ai punti di vista, che le indicano per indice (`contaDaFotografare` vede sempre zone
    e viste dello stesso ricalcolo). Una cella fantasma si riconta ogni `foto.riconta_fantasma` s (10)
    invece che a ogni ricalcolo (2 s). Jetson emulata per thread (run 1513: 362.2 s, 464 m, 100% di
    foto, nessun urto): mediana dei massimi per 10 s dell'attesa del thread principale 60 ms (130-152
    nelle run 1436 e 1453), massimo 99 ms (208-341). PC (run 1521: 305.1 s, vertici colorati 99.86%,
    strato 99.75%, nessun urto): mediana 22 ms, massimo 31. Col giro nel thread del nodo il thread
    principale restava fermo fino a 659 ms (emulato) e 244 (PC).
46. **Orizzonte del giro** (10 dicembre 2026, `ViewpointManager.local_tsp_size` 20 -> 60,
    `foto.max_viste` 6 -> 16, `foto.max_zone` 8 -> 16). Il giro globale guardava solo i 20 ammassi
    piu' vicini e pochi punti di vista foto: il drone lasciava indietro pezzi e ci tornava. Misura nuova
    `scripts/strada_ripetuta.py` (rientri in celle da 1 m lasciate da piu' di 10 s, dalla posizione
    vera dell'ulg). cubicle_office, webcam TOALLIN in verticale, 2 run per variante: prima 436-494 m,
    32-36% della strada in celle gia' visitate, 310-374 s, vertici colorati 99.64-99.78% (run 1823,
    1847); con 60 e 16: 374-428 m (-14%), 16-23%, 304-335 s, 99.42-99.72% (run 1831, 1839). Con 100 e
    32 (e foto.tempo_max 0.06) non meglio: 403-466 m, 21-27%, 99.18-99.49% (run 1856, 1904). Costo: il
    giro da 13.8 a 17.4% di un core del PC (piu' punti di vista da inserire nel grafo); il Dijkstra del
    punto 42 tiene la matrice a 0.1%.
47. **Navigazione senza ritorni** (12 dicembre 2026, `fast_exploration_manager.cpp`, parametri in
    esploratore.yaml): penalita' d'inversione sul primo tratto verso una meta (`inversione.peso` x |v| x
    (1 - cos angolo) / `inversione.acc` s, il tempo di frenare e ripartire), meta impegnata riconosciuta
    fra i punti di vista ricampionati entro `impegno.tolleranza` (stesso tipo), prua libera sulle mete di
    frontiera (`prua.frontiera_libera`, `yawMeta`), fine del giro verso casa (`giro.verso_casa`), giro
    per zone (`giro.zona_*`), volo continuo (`volo_continuo.*`). cubicle_office, 2-5 run per variante:
    tenute inversione 2 e tolleranza 1.5 (341 s, 410 m, 28 inversioni contro 347 s, 417 m, 31.5); prua
    libera, verso casa, zone e volo continuo peggio o uguali (scripts/pagella.py, inversioni.py).
48. **Imbardata nel cono della velocita' all'arrivo** (12-14 dicembre 2026, `YawTrajOpt`,
    `cieco.cono`, `cieco.cono_viaggio`): la rotazione verso l'imbardata finale cominciava col drone in
    moto, la velocita' finiva a 80-140 gradi dalla prua e il controllo cieco dimezzava la traiettoria
    fino a 0.3 m/s a ogni ripianificazione (3-5 s quasi fermi a ogni meta foto). Ora nella rotazione
    finale la prua resta entro 60 gradi dalla velocita' e il resto si fa da fermi: la traiettoria
    d'imbardata puo' durare piu' di quella di posizione (traj_server lo sa fare). 322 s contro 343
    (3 run contro 4), metri uguali (423 contro 424). Il cono anche in viaggio peggiora (+68 m: la webcam
    fotografa meno in volo), quindi `cono_viaggio` 0. Isteresi della prua per le foto in volo
    (`foto_in_volo.margine`): nessun guadagno.
49. **Nodo della meta** (14 dicembre 2026, `copiaMeta`, `meta.copia`): `next_goal_node_` non prendeva
    mai imbardata, tipo e guadagno del punto di vista scelto (restavano 0: frontiera, prua a est). Il
    passaggio in volo sulle mete foto (`foto.vel_passaggio`) non scattava mai, il controllo "meta
    raggiunta" della FSM confrontava la prua del drone con l'est e i costi dalla meta corrente contavano
    la rotazione da 0. Corretto; tempo e metri nel rumore (332 s e 438 m contro 327 e 416 senza, 3 run).
50. **Continuita' del giro** (14 dicembre 2026, `giro.continuita`, di serie 0): la prima meta ancora
    esistente del giro precedente parte avvantaggiata di tanti secondi; 4 s: 408 m su 2 run, nel rumore.
51. **Ispezione degli oggetti** (14 dicembre 2026, `include/epic_planner/ispezione.h`,
    `pianoIspezione`, `ispezione.*`): gli oggetti confermati da `scripts/rileva_oggetti.py` (topic
    `oggetti`) diventano, in testa a planGlobalPath, un giro di tappe attorno all'oggetto con la prua
    verso il suo centro (`FastPlannerManager::guarda_attivo_`: imbardata verso il punto, niente
    rallentamento cieco, quota delle tappe tenuta fino a `ispezione.rialzo` sopra la fascia); sul giro il
    percorso passa per le prossime `ispezione.avanti` tappe; eventi su `ispezioni`. Una tappa e' passata
    quando il drone l'ha superata in angolo vicino al cerchio: GCOPTER usa i punti intermedi per i
    corridoi e non ci passa sopra (col solo controllo a distanza il drone andava avanti e indietro fino
    al tempo scaduto). La quota di riferimento si prende dove sta il drone: al centro dell'oggetto la
    mappa del terreno prende l'oggetto per suolo. Parco, 14 dicembre: SUV e utilitaria girati in ~50 s,
    gemelli digitali (scripts/gemello_digitale.py) a ~1.6-1.9 cm di errore mediano dalla forma vera.
52. **Due anelli d'ispezione** (14 dicembre 2026, `ispezione.anelli`, `basso_frazione`, `basso_min`,
    `basso_max`, `alto_angolo`): con la webcam dritta (2560x1440, 54 gradi di campo verticale, 8.6 gradi
    verso il basso) da un anello solo sopra la cima i fianchi di un'auto si vedevano dall'alto e il tetto
    di sbieco. Ora un anello basso (0.6 dell'altezza sopra la base, fra 0.7 e 1.1 m, mai sotto il
    pavimento della fascia) e uno alto (cima vista 25 gradi sotto l'orizzonte), dal piu' vicino alla
    quota del drone; il secondo riparte dall'angolo dove finisce il primo. Una tappa conta solo entro
    0.4 m dalla sua quota. Il tetto dell'anello alto e' quello della fascia (piu' `rialzo`), non la quota
    attuale del drone piu' `rialzo`. `ispezione.vel` 1.0 (era 0.8): a 30 fps le foto restano fitte. Il
    gemello si costruisce dopo l'atterraggio (l'utente: "salvare tutto il necessario e farlo al momento
    dell'atterraggio"), quindi finito il giro si riprende subito la mappa.
53. **Tappe fuori zona** (14 dicembre 2026, `pianoIspezione`): una tappa fuori dalla zona da esplorare (in
    pianta, 0.3 m di margine) conta come dentro un ostacolo: prima la FSM la provava e la escludeva solo
    dopo i fallimenti (auto al bordo del parco: tre tappe, giro di 102 s contro 56-64 delle altre). La
    quota no: l'anello alto sta sopra la zona (3.1 m contro 2.2) e si vola lo stesso.
54. **Cambio d'anello a spirale e tappe strette** (15 dicembre 2026, `Ispezione::scegli`): fra i due anelli la
    quota cambia lungo tre passi d'arco (poi l'anello alto prosegue intero). In verticale sul posto i tratti
    brevi vedevano 0.00 m in pianta e davano traiettorie nulle (parco 1859: due tappe saltate, giro 91 s
    contro 56); in diagonale su un passo solo (1.9 m di salita su 1.15 m, partendo da 1.05 m) "current
    position not in corridor" 145 volte, giro scaduto a 150 s (parco 2026-12-15). Una tappa bloccata (o
    fuori dalla zona) si prova anche 0.5 e 1 m piu' stretta prima di saltarla: saltandole, l'auto al bordo
    del parco perdeva un terzo del giro (tetto coperto all'83% contro il 97%). Provato senza simulazione
    (37 tappe: 17 basse, 3 di spirale, anello alto intero; al bordo le tappe a sud passano a 2.65 m).
55. **Oggetti falsi** (15 dicembre 2026, `Ispezione::aggiorna`): un oggetto che rileva_oggetti.py pubblica con
    stato `falso` (durante il giro d'ispezione riconosciuto in meno del 30% delle foto che lo inquadrano) lascia
    il giro subito ("id falso tempo" su `ispezioni`) e non si riprova. Volando col tetto a 5 m un cespuglio preso
    per un'auto aveva superato le regole di conferma (alto 1.2 m da sopra) ed era stato girato 54 s.

## Da sapere

- Il server di traiettoria di EPIC fa scorrere il riferimento col tempo e non aspetta il drone se
  resta indietro (il traj_server di C²-Explorer riscalava il tempo sull'errore di inseguimento): le
  fermate del ponte dei comandi possono farlo correre avanti.
- EPIC usa come posizione del lidar quella del corpo (in MARSIM coincidevano): da noi il lidar sta
  0.17 m avanti e 1 cm sopra; l'orientamento invece è giusto (`lidar_perception.lidar_pitch` dal modello).
