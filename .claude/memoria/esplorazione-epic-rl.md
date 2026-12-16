---
name: esplorazione-epic-rl
description: "30 nov 2026: rifondazione del pianificatore, da C2-Explorer a EPIC + mete scelte da rete ad attenzione (ARiADNE/Yang 2026), lidar a 45 gradi, colorabilita' = foto%; cosa e' stato tolto, contratto del pianificatore, decisioni aperte"
metadata:
  type: project
---

Dal 30 nov 2026 (cartella `~/Documents/Drone_AI_30-11-2026`, PC pc-frasco, ramo locale
`esplorazione-epic-rl`) l'utente rifonda l'esplorazione: via C2-Explorer, dentro EPIC
(Geng et al., RA-L 2025, github SYSU-STAR/EPIC, ROS1 Noetic, GPL-3.0; Mid-360 a 40 gradi, FAST-LIO2,
MINCO) + scelta delle mete con rete ad attenzione attore-critico sul grafo di esplorazione come
ARiADNE (marmotlab, MIT, ha anche ROS2) e Yang, Fan, Yang, Wang "Learning-Based Goal Selection
for UAV Exploration in Complex 3D Environments" (IoTML maggio 2026, doi 10.1145/3838457.3838484:
strati in quota + raggiungibilita' fra strati, ricompensa guadagno - costo + termine di sicurezza;
codice non pubblico). L'utente ha scritto "combo di EPIC e B": interpretato come EPIC + parte RL,
da confermare.

**Colorabilita'** = quota della superficie della mappa 3D colorata dalle foto della webcam (foto%
di `analisi_campagna.py`), non copertura lidar: l'utente la vuole altissima perche' lo scopo finale
e' la mappa 3D fedele (gemello digitale e riconoscimento oggetti dopo). C2 la otteneva (97-98%)
solo con la fase di visita: 509-577 s su cubicle_office invece di 313-342.

Tolto (tutto nel tag `c2x-explorer-finale`): pacchetti di C2, FAST-LIVO2 + Sophus + rpg_vikit,
swarm_relay e messaggi di sciame, script di campagne/video, risultati_prova, registri di collaudo
(tenuti esiti_*.json, misure_drone.json, parametri PX4), vecchio LEGGIMI. Il lancio dei ponti e'
ora `drone_bringup/launch/esplorazione.launch.py`, col contratto del pianificatore nel punto
"PIANIFICATORE" (position_cmd, exploration_ready, righe di registro "WAIT_TRIGGER to PLAN_TRAJ" /
"has finished exploration", sdf_map/save_map, land_request). Nome scelto per il pacchetto nuovo:
`esploratore` (gia' negli schemi di pkill). Zona da esplorare: parametri ROS `zona.*` da
prepara_mondo.py / prepara_reale.py, argomento `zona_config:=`.

Punti tecnici trovati: FAST-LIO prendeva come terna mondo la IMU all'avvio (rot = Eye) e la IMU
del Mid-360 e' dentro il lidar (risolto in fase 1 con `mapping.rot_iniziale`, non con
l'allineamento alla gravita' misurata, che eredita la deriva dell'accelerometro). Il ponte dei
comandi non manda l'accelerazione a PX4 (la B-spline di C2 era rumorosa): con MINCO si puo'.

FASE 1 (30 nov sera, lidar a 45 gradi in simulazione): montaggio SOLO nel modello x500_mid360
(il lancio lo legge e lo passa a FAST-LIO `mapping.rot_iniziale` e ai ponti `lidar_offset_body`/
`lidar_rot_body`, conversione in `c2x_px4_bridge/montaggio_lidar.hpp`); campo -7..+52; FAST-LIO con
`rot_iniziale` inizializza gravita' (0,0,-g) e deriva accelerometro dall'ipotesi "drone in piano"
(sul vero col Mid-360 dritto non si passa: FAST-LIO come prima). Volo di prova
`drone_bringup/scripts/volo_prova.py` (PIANIFICATORE=volo_prova, di serie in sim) con lo stesso
contratto del pianificatore; salva la mappa voxel per save_map. Misure: `confronta_stima.py` (ora
anche assetto, al ritardo della stima) e `precisione_mappa.py` (voxel contro geometria vera + piano
di terra). Risultati a 1 m/s: errore xy mediano 0.9-3.1 cm, p95 <= 7.2 cm (<= 5 cm tolto il
ritardo 40-60 ms), rollio/beccheggio 0.04-0.06 gradi in empty_room e parco; punti agganciati
2400-3200 (empty_room), 1600-2900 (parco, con cielo), 1000-2200 in ufficio ma 561 vicino al soffitto
(lidar a 0.2 m dal soffitto: meta' posteriore dentro blind 0.5 m). PUNTO APERTO: in office_small
(soffitto 2.27 m, mobili vicini) la stima nasce inclinata di 0.25-0.5 gradi e deriva ~0.1 gradi in
40 s A DRONE FERMO (anche senza motori), in empty_room no (0.05 stabile): 4 run su 4, z +2 cm,
pavimento della mappa -3 cm. Non e' la deriva dell'accelerometro (inizializzarla non cambia nulla).
Voxel di FAST-LIO a 0.1 m: a drone fermo la toglie, ma in volo FAST-LIO non sta dietro (ritardo 0.16
s, xy 9 cm, imbardata 1.9 gradi, inclinazione sempre 0.34): tenuti 0.2 m. Resta da capire.
Script di prova nello scratchpad (non nel repo): serie di run e prova a drone fermo (SOLO_STIMA +
registrazione di /drone_1/lio/odometry); con config modificata serve PF_ALLOW_STALE=1.
pgrep -f con lo schema nella propria riga di comando trova se stesso: le attese di fine simulazione
vanno fatte senza che il comando contenga "gz sim".

FASE 2 (1 dic 2026, in corso): EPIC (github SYSU-STAR/EPIC d73c315, GPL-3.0) portato in
`ros2_ws/src/esploratore` con uno strato di compatibilita' ROS1->ROS2 (`include/esploratore/
ros_compat.hpp`: Time/Duration sull'orologio del nodo, NodeHandle con parametri "a/b"->"a.b",
topic assoluti resi relativi, alias dei messaggi) invece di riscrivere gli algoritmi; contratto
con lo stack in `src/epic_planner/missione.cpp`; dettagli in `PROVENIENZA.md`. Si lancia con
PIANIFICATORE=epic. Trappole trovate: LKH.h definisce globali (lkh_interface.h ora dichiara solo
solveTSPLKH, C con -fcommon); sincronizzatore message_filters distrutto dopo le sottoscrizioni =
blocco alla chiusura (ordine dei membri); EPIC nasceva per drone gia' in volo: prima del via le
transizioni di sicurezza lo portavano via da WAIT_TRIGGER (ora solo inEsplorazione()); a fine
esplorazione EPIC resta in volo: aggiunti RIENTRO/ATTERRATO; la meta del rientro NON va presa dal
primo nodo storico del grafo (nasce a terra), ma da un nodo creato nel punto del via.
Numeri (1 m/s, lidar a 45, PC): empty_room esplorato in 59 s, office_small in 15 s (foto 88%,
spazio visitato 34%: EPIC esplora "a vista"), cubicle_office in 265-286 s (C2 313-342 solo
esplorazione), foto 91-94%, visitato 70%; pianificazione 8-24 ms di mediana, mappa 8-12 ms a
scansione; inversioni/min 2.2-3.6. Problemi aperti: FAST-LIO puo' slittare (60 cm in 4 s, una run
su due in cubicle) in una rotazione rapida quasi da fermi a 0.9 m: yaw_max_vel portato da 1.0 a
0.6; rientro fallito quando la mappa e' spostata; server di traiettoria senza riscalamento del
tempo; colorabilita' e "ogni angolo" chiedono lo strato telecamera (fase 3).
Pomeriggio 1 dic (dettagli in CONSEGNE e PROVENIENZA.md 9-11): rientro corretto (EPIC cancella i
nodi aggiunti da fuori quando ricostruisce una regione: il nodo della partenza si rifa' a ogni
tentativo); fascia di volo SOLO su percorso e corridoi (sull'A* del grafo lo spezzava: fine
prematura a 45 s); trappola: global_map_* di EPIC e' anche la griglia delle frontiere, non va
ristretto. VOLO CIECO: col Mid-360 a 45 gradi il drone vede alla propria quota solo entro ~97 gradi
dalla prua; con yaw_max_vel 0.6 l'imbardata resta indietro nelle curve e in 1 run su 10 il drone e'
andato di lato all'indietro contro un muro (urto vero dal registro: salto di velocita' 0.9->5.8
m/s). Lo slittamento di FAST-LIO a yaw 1.0 cresce DOPO la rotazione, a drone quasi fermo: geometria
degenere, non solo velocita' di rotazione. Lidar del modello spostato davanti all'altezza della
drone come su quello vero (utente: cupola 16 cm davanti al Pixhawk, cima 3 cm sopra, webcam
subito sotto; modello lidar 0.17/0/0.01 a 45 gradi, webcam 0.16/0/-0.05): stima xy migliore in
cubicle. registra_mappa e la maschera delle eliche ora leggono/seguono le pose del modello.
INCLINAZIONE A DRONE FERMO (punto aperto della fase 1) = DECIMAZIONE DEI PUNTI: FAST-LIO tiene un
punto ogni point_filter_num della nuvola organizzata 64x300 del lidar simulato; a 3 (100 punti per
anello) i 5 vicini dei piani vengono quasi tutti dallo stesso anello e la stima nasce inclinata
(+0.65..0.70 gradi a terra in cubicle col lidar basso; passo 7 uguale, quindi NON sono le "strisce"
di colonne; passo 2 -0.03, 1 +0.13). c2x_sim.yaml a 2: quota in volo 5 cm invece di 22-26, CPU 21%
di un core. Metodo: SOLO_STIMA=1 alla partenza, assetto del corpo da lio/odometry tolto il
montaggio, ~1 min a prova (in sola stima odom_world non c'e').
STATO FERMO (mapping.fermo_fino_al_moto, solo simulazione): a terra 0.000 anche in office_small;
ma l'inclinazione in volo nasce nella SALITA del decollo (non nel giro iniziale, provato senza):
0.6-0.8 gradi in office_small, 0.3-0.4 in cubicle. Il lidar simulato a terra non e' distorto a
incidenza radente (pavimento 0 +-1 cm fino a 6 m con la posa vera). Prossima ipotesi: sfasamento
lidar-IMU che pesa nelle accelerazioni -> ESCLUSO (-40..+20 ms, nessun effetto). Nuvole del lidar:
QoS best effort (sensor_data). PERCHE' EPIC NON VISITA TUTTO: chiude le zone viste dal lidar
(entro 12 m, good_observation_trust_length) anche solo dalle porte; scarta per sempre gli ammassi
< 2 m (cluster_min_size, ~75% degli ammassi) e quelli senza punti di vista raggiungibili; in
cubicle 38-39% dello spazio percorribile mai passato entro 2 m. Diagnostica: righe [frontiere] e
/tmp/esploratore_ammassi_drone1.csv (motivo per ammasso). Distanze 5/2 m e ammassi da 1 m: mai
visitato 23-30% invece di 38-39%, stesso tempo. ERRORE DEL PORTING corretto: i limiti di tempo
delle ricerche (0.3-2 ms) erano misurati con ros::Time = orologio SIMULATO (scatti di ms da un altro
thread) -> ros::WallTime nello strato di compatibilita'. Il riesame degli irraggiungibili non serve:
restano tali perche' il grafo topologico cresce solo dove il drone passa. ATTENZIONE: non lanciare
le serie dalla shell dove si e' fatto source di ROS (GZ_CONFIG_PATH -> gz senza "sim", Gazebo non
parte e PX4 aspetta 120 s).
FASE 3 (strato telecamera, strato_foto.cpp): la fedelta' del conteggio "fotografato" e' tutto. Con
raggi sulle celle da 0.4 m era pessimista (celle spesse: il pavimento visto di sbieco si copre da
solo); con le sole celle DENSE ottimista (la mappa 3D colora anche le superfici viste male dal
lidar). Versione buona: punti della mappa proiettati (z-buffer), sotto-celle 0.2 m, tutte le celle
con superficie. Risultati: 92-96% in 346-483 s (senza strato 89-93% in 240-323 s). La ricostruzione
aveva un tetto di 1000 fotogrammi (ora 3000). Con la RISERVA SENZA GRAFO (A* a bolle sulla nuvola
quando il grafo topologico non arriva): 98% in 505-545 s. Lidar inclinato -> soglia di salute di
FAST-LIO 250 (falsi atterraggi a 450-490 agganciati entrando in zone nuove, stima giusta).
TEMPO (1 dic sera): misurare PRIMA dove va il tempo (registro di volo vero: soste v<0.15 m/s con
rotazione totale e netta, giri d'imbardata per classe di velocita'; registro di EPIC: "optimize
failed", "lower_bd"). Col livello foto il 27-31% del volo era da fermo a girare su se stessi (una
sosta di 62 s con 7 giri e 5 gradi netti), l'ottimizzatore falliva 1800-3400 volte a missione.
Cause, tutte nel tempo minimo d'imbardata e nella traiettoria d'imbardata di EPIC: direzione
iniziale dal primo tratto del percorso (che va all'indietro: parte dal punto previsto 0.2 s avanti),
spostamenti di pochi decimetri fatti girandosi verso il moto, rotazione continua da fermo, e
ERRORE DEL PORTING: curr_yaw_ da /quad_0/lidar_slam/odom di MARSIM (inesistente) -> sempre 0.
Corretti (PROVENIENZA 18): fallimenti 0, soste 12%, giri 24-28. Con l'imbardata a posto il tempo
lo fa il PERCORSO (cubicle 99% di foto in 507 s, 359 m a 0.75 m/s): per scendere sotto 400 s servono
percorsi piu' corti (ordine delle mete) o velocita' maggiore (che vuole yaw_max_vel piu' alto).
Altri errori del porting di questo tipo: cercare i topic assoluti di MARSIM (`/quad_0/...`) con
nome_topic che toglie la barra -> relativi al nodo, mai ricevuti, nessun errore a terminale.
URTI (2 dic mattina, 2 su 3 missioni): (1) fuga dalle pareti di EPIC (flyToSafeRegion) che finiva
a 1 m/s -> rimbalzi nel corridoio di 1.8 m fra le stanze chiuse di cubicle; (2) traiettoria a
1.6-1.7 m/s con MaxVelMag 1.0 (la velocita' in GCOPTER e' solo penalita', checkTrajVelocity ammette
+1 m/s): PX4 (MPC_XY_VEL_MAX 1.2) 0.6 m indietro, taglia la curva contro il muro. Come si
riconosce: riassunto_missioni.py (urti = salti di velocita' vera > 3 m/s in 0.1 s), poi nel .ulg
trajectory_setpoint contro groundtruth (scarto riferimento-drone) e distanza dagli ostacoli con
addestramento/mondi.py (distanza_2d). Corretti: fuga ferma, tetto vero +10% con ripianificazione.
AMBIENTE DI ADDESTRAMENTO (addestramento/, 2 dic): serve anche per provare in secondi le varianti
classiche prima di Gazebo (esperimenti.py): tempo d'imbardata nel giro -7..-14% al 97% (dipende dal
risolutore), imbardata 0.9 rad/s -9%, crociera +18% -6%, insieme -17%; piu' punti di vista foto per
giro no. Gli script di serie e riassunto ora sono nel repo (scripts/serie_missioni.sh,
riassunto_missioni.py): lo scratchpad si perde al riavvio. run_multi_exploration.sh a fine run
aspetta Ctrl+C: chiuderlo con SIGTERM (SIGINT e' ignorato dai processi in sottofondo di uno script).

GPU e desktop remoto (pc-frasco, 1 dic; dal 10 dic piero e' nei gruppi video e render, /dev/dri/card1
= NVIDIA): l'utente piero non era nei gruppi video/render; la GPU
(/dev/dri) va solo alla sessione locale attiva su seat0 (ACL di logind). Collegato via xrdp
(loginctl: Service=xrdp-sesman, seat0 a gdm) Gazebo non apre la GPU ("libEGL ... Permission
denied") e disegna con la CPU (llvmpipe): con 32 core RTF ~1.0 e lidar a 10 Hz, ma l'avvio del
mondo supera i 60 s -> PX4_AVVIO_MAX=300 in run_multi_exploration.sh. SOLUZIONE senza sudo:
/dev/nvidia* e' rw per tutti, e l'EGL di NVIDIA in modalita' headless lo usa senza /dev/dri ->
`GPU_EGL=1` in run_multi_exploration.sh (__EGL_VENDOR_LIBRARY_FILENAMES=.../10_nvidia.json e
`--headless-rendering` passato a gz sim via PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering",
che px4-rc.gzsim espande senza virgolette). Verifica: in nvidia-smi compare il processo del mondo
(tipo G), nessun "libEGL warning" in px4_0.log, PX4 pronto in <45 s, Gazebo al 30% di un core.

LAVORI PESANTI (2 dic, pc-frasco): un esaurimento di memoria nello scope della sessione di Claude
(systemd oom-kill) uccide TUTTO, anche i lavori staccati con setsid. Mappe, texture, raffinamenti,
serie di missioni: `systemd-run --user --unit=<nome> --collect --same-dir --property=MemoryMax=8G`
(con --wait --pipe se serve l'uscita; senza --same-dir parte dalla home). Il venv di PyTorch e'
~/.venv/drone_rl: il preflight di run_multi uccide i processi che contengono "esploratore".

MAPPA 3D PRECISA (2 dic): l'errore della mappa si misura con precisione_mappa3d.py (vertici contro
la geometria vera); per separare forma e posizione allineare prima la mappa al vero (ICP rigido):
la mappa di FAST-LIO in office_small era 3.2 cm assoluti ma 0.7 cm di forma (inclinazione 0.5 gradi
+ 4 cm di spostamento). raffina_mappa.py (scansioni salvate con SCANSIONI=1): migliore finora
--gruppo 0.5 --passate 3 --soglie 0.10,0.05,0.02,0.01 -> 0.40 cm mediani ASSOLUTI, 76% < 1 cm,
nessuno spostamento residuo; con soglie fino a 2.5 cm e gruppi da 1 s la mappa scivolava di 4 cm
verso la deriva media (le scansioni a terra invece sono esatte, 0.5 cm). Il rosso residuo: zone
viste solo da lontano (pavimento rumoroso) e superfici inventate da Poisson oltre i dati.

VOLO VELOCE (3 dic, obiettivo dell'utente: cubicle_office in 1 minuto con la stessa precisione):
con VEL_MAX > 1 run_multi alza PX4 (PX4_VEL_MAX = 1.2 x VEL_MAX, PX4_TILT_MAX 30) e il lancio scala i
tetti del ponte (setpoint_slew_speed, max_setpoint_jump, frenata): prima il ponte fermava tutto a
~1.6 m/s. A 2 m/s con inclinazione pianificata fino a 30 gradi (accelerazioni p95 3.1 m/s2) FAST-LIO e'
SCIVOLATO di 56 cm in un minuto (drone inclinato in avanti + lidar a 45 gradi = guarda il pavimento,
l'orizzontale lo fa solo la IMU, le scansioni sbagliate entrano nella mappa) e il drone e' rimasto
fermo 23 minuti. Con EPIC_PARAMETRI=MaxTiltAngle=0.2 (accelerazioni <= ~2 m/s2) a 2 m/s errore 6.8 cm
come a 1 m/s, missione 404 s invece di 576. Il limite e' l'ACCELERAZIONE, non la velocita'.
Il giro globale cambiava meta ogni 0.7 s (37% ritorni, salti di 21 m): righe "[meta]" nel registro,
analisi con scripts/percorso_volo.py. Corretto con l'impegno sulla meta (PROVENIENZA 27).
Pero' a 2 m/s in cubicle_office FAST-LIO SCIVOLA IN QUOTA in 4 missioni su 5 (11-68 cm, anche con
accelerazioni limitate e imbardata 1.0; picchi veri d'imbardata 1.3-1.8 rad/s, quota ~1 m), e con la
quota sbagliata il pianificatore vede il drone dentro gli ostacoli e si blocca. Le prove a percorso
fisso in office_small (fino a 1.7 rad/s, 3 m/s2, quota 1.2-1.8 m) non lo riproducono. A 1-1.5 m/s
resta sotto i 9 cm. QUOTA_MINIMA=1.3 lo dimezza. Il raffinamento dopo il volo (livella) corregge la
quota della mappa, non quella usata in volo.
CAUSA E RIMEDIO DELLO SCIVOLAMENTO DI QUOTA (9 dic): banco di prova = run_multi BAG_LIO=1 (bag di
lidar, IMU e odometria di FAST-LIO in addestramento/dati/bag/<run>) + scripts/rigioca_fastlio.py
(rigioca FAST-LIO con varianti, in parallelo con --dominio, confronto con la verita' dal .ulg). Il
rigioco riproduce la missione (scarto 1-4 cm). Meccanismo: la quota segue le discese ma solo in parte
le salite (a cricchetto); oltre 15-20 cm di errore i punti del pavimento escono dalla soglia dei piani
di FAST-LIO (|d| < 0.11 x radice(distanza)) e non correggono piu' (le scansioni vedevano il pavimento
alla quota VERA, -1.55 m, con la stima a 1.02 m). Iterazioni, acc_cov, b_acc_cov, point_filter_num:
nessun effetto; soglia piu' larga per tutti (mapping.tolleranza_piani 0.5/0.3/0.2): PEGGIO.
Rimedio: mapping.pavimento_piatto=true (superfici orizzontali della mappa 0.4 m sotto il sensore ->
pavimento vero a mapping.pavimento_quota, tolleranza 0.8 m): quota da 47 a 2.3 cm (p95) sul rigioco.
Solo al chiuso (il parco non e' piano). In volo: vedi le missioni del 9 dic.

VOLO A QUOTA DAL SUOLO (9 dic, richiesta dell'utente: sempre 1.3 m da terra anche su salite e
discese): VOLO_SUOLO=1.3 (PROVENIENZA 29), mappa del terreno in LIOInterface (istogramma di quote per
cella: suolo = superficie piu' ALTA con 1 m libero sopra; con la piu' bassa il drone volava a 1 m da
una rampa dai lati aperti, perche' vedeva il pavimento SOTTO la rampa), ponte con terreno_relativo.
Mondo di prova "rampe" (scripts/mondo_rampe.py), misura scripts/quota_dal_suolo.py (raggio dal drone
verso il basso: cubicle e office_small hanno il soffitto). Rampe: mediana 1.30 m dal suolo, salite
anticipate di un punto del percorso; scostamenti solo ai gradini netti. Il "guadagno" su cubicle_office
(204 s invece di 293, mete foto 17 invece di 59) era FALSO: a 1.3 m il soffitto scartava i punti di
vista della webcam (vedi 9 DIC SERA), foto 96-99% invece di 99.9%.

9 DIC SERA (richiesta: foto 100% a quota unica, gradini anticipati, FAST-LIO a 1 cm, piano robusto):
- FOTO: la causa delle foto mancate a quota unica era lo spazio libero 3D di 1 m attorno ai candidati
  dello strato: volando a 1.3 m il soffitto di cubicle (2.27) sta a 0.97 m, e appena mappato TUTTI i
  candidati erano scartati (48 su 48 per zona). Ora orizzontale (PROVENIENZA 31): 99.9-100% del
  fotografabile. Celle "fantasma" (pochi punti lidar, nessuna superficie nella mappa 3D): 88% delle
  celle da fotografare a fine missione -> foto/min_punti 8. Diagnostica: rel_zone_foto_<n>.csv ha i
  motivi di scarto dei candidati per zona.
- TERRENO: la regola "superficie piu' alta con spazio libero sopra" contava libero lo spazio NON
  osservato sopra le pareti -> "suolo" a 1.8 m agli incroci dei cubicoli (corretta con visto_fino).
  Pavimento virtuale nei corridoi (punti a terreno + 0.4): min quota dal suolo sulle rampe 1.16 m.
  Una fascia di quota sottile per tratto rende FIRI degenere (spenta).
- FAST-LIO: coda IMU a 10 messaggi = campioni persi sotto carico (ora 2000; rigiochi deterministici).
  Mappa e scansione a 0.15 m col pavimento piatto: xy 9.7 -> 5 cm, quota 0.6 cm in volo (run 1725).
  Ancora lontano da 1 cm in xy: la deriva nasce nei primi 15-30 s (salita vicino al pavimento).
- RIGIOCHI E MISSIONI INSIEME: l'avvio di una missione (preflight.sh) cancella /dev/shm/fastrtps_* e fa
  pkill fastlio_mapping: i rigiochi ora usano un collegamento con altro nome e solo UDP.
- Traiettorie a 2.7-3.5 m/s con qualunque tetto e qualunque time_lb (provato): quasi mai salvabili,
  ora scartate al primo rifacimento inutile. Ipotesi da provare: MaxTiltAngle 0.2 limita le frenate.
- CRASH: segfault del pianificatore 2 s dopo il decollo su rampe = traiettoria d'imbardata vuota dopo
  flyToSafeRegion (trovato col core dump: systemd-run ... --property=LimitCORE=infinity, core in
  /var/lib/apport/coredump, gdb -batch -ex bt build/esploratore/esploratore_node <core>).
- BLOCCO: drone fermo sulla meta girato di 179 gradi = verso d'imbardata che cambia segno a +-pi
  (PROVENIENZA 36-37). Verifica finale (9 dic 19:00): rampe x3 e cubicle senza crash ne' blocchi.

10 DIC (richieste: MaxTiltAngle 0.3, frangia del soffitto, chiusura d'anello):
- MaxTiltAngle 0.3: nessun guadagno (tempo e piani falliti come a 0.2), assetto di FAST-LIO peggiore.
- Frangia: la versione per punti (+-8 cm in quota) dava 250 s ma perdeva foto (pareti sopra
  l'inquadratura date per fotografate); quella per celle "a fetta sottile" tiene 99.8-99.9% ma il
  tempo resta 303-334 s. Il tempo va nelle 47-54 mete foto (~3 minuti): e' li' da lavorare.
- Chiusura d'anello (scripts/chiusura_anello.py, raffina_mappa.py --gdl 4, RAFFINA=1): dopo il volo
  traiettoria xy da 5.5-6.1 a 2.7-3.4 cm, mappa colorata con vertici oltre 5 cm da 2.2% a 0.1%; MA su
  una run con la stima gia' buona (1122) la mappa e' peggiorata (1.1 -> 7.0%): sperimentale. IN VOLO
  NO: la versione causale ha portato una stima a 18 cm (chiusure sbagliate fra cubicoli simili). Solo
  4 gdl (imbardata + xy): con 6 il grafo rovina la quota di FAST-LIO. L'errore locale di FAST-LIO
  (~2 cm su 10 s) e' il pavimento: 1 cm in xy non si raggiunge cosi'.
- FAST-LIO xy varia molto fra missioni (4-15 cm, 9 run): non e' il driver (rumore del lidar uguale).

10 DIC pomeriggio (richiesta: tutto deve girare sulla Jetson Orin Nano, mappa da Elios 3):
- OMP_WAIT_POLICY=PASSIVE nel lancio (pianificatore e FAST-LIO): CPU lato drone da 117% a 69% di un
  core del Ryzen (l'OpenMP di GNU girava a vuoto fra le regioni parallele).
- Profilo JETSON=1 (di serie su aarch64): 3 thread OpenMP, giro globale ogni 0.5 s, una nuvola su 2
  al pianificatore. Emulazione: scripts/emula_jetson.sh (tetti cgroup 30% pianificatore, 50%
  FAST-LIO): 360 s e 99.8% di foto (giro ogni 0.3 s: 388 s); filo principale occupato 57% (p90 72%),
  giro fino a 0.9 s, traiettoria fino a 0.5 s. L'EMULAZIONE E' OTTIMISTA sulle parti seriali (il
  tetto limita la CPU totale, non la velocita' di un thread): sul core A78AE vero 1.5-2 volte piu'
  lente. Righe "[cpu]" ogni 10 s nel registro dell'esploratore (esploratore/cronometro.hpp).
- Il nodo e' a un solo thread (rclcpp::spin): mentre fa il giro non ripianifica ne' aggiorna la
  mappa. Proposto all'utente: prima tagliare il costo del giro (scarto dei punti di vista
  irraggiungibili = un A* per punto di vista, ~45% del piano globale), poi giro in un thread suo su
  una copia di frontiere e punti di vista; non multithread generale (strutture di EPIC non protette).
- Mete foto: le soste costano ~25 s a missione, il drone non arriva quasi mai ai punti di vista
  (quelli delle frontiere mai: il lidar le pulisce prima) -> unire viste foto e frontiere rende poco;
  passaggio senza fermarsi (foto/vel_passaggio) senza effetto misurabile.
- 200k punti: in simulazione la mappa usa tutta la nuvola di Gazebo (300x64 a 10 Hz = 192k punti/s),
  FAST-LIO uno su 2. Sul drone VERO la mappa usa /cloud_registered_body = ingresso di FAST-LIO dopo
  point_filter_num 3 = un terzo dei punti: per la mappa piena FAST-LIO dovrebbe pubblicare la
  scansione intera raddrizzata (da fare prima del collaudo).
- Elios 3 (schede tecniche): Ouster OS0-128 1.3 M punti/s, 1 sigma +-6 mm; SLAM FlyAware +-1.8 cm,
  deriva max 0.5%. Noi in simulazione: mesh mediana 0.4 cm, p95 2.5-3.7 cm; FAST-LIO xy 4-15 cm su
  ~440 m di volo (0.01-0.04%). Simulazione ideale: va rifatto col Mid-360 vero.
- GIRO A FASI IN UN THREAD SUO (10 dic pomeriggio, l'utente ha detto si' ai passi 1-2): (1)
  TopoGraph::camminiMinimi (Dijkstra da piu' sorgenti) al posto degli A* per coppia nel giro:
  costavano gia' poco (0.1% di un core ora), il peso era la RISERVA sulla nuvola (4 ricerche da 15 ms
  ripetute a ogni giro) e l'inserimento dei punti di vista (insertNodes). Ora la riserva salta per 3 s
  i punti gia' falliti (riserva_diretta.ritenta). (2) Giro in FastExplorationFSM::cicloGiro col blocco
  del nodo (ros_compat::BloccoNodo, preso da OGNI callback: quelli di ros_compat da soli, quelli
  rclcpp/message_filters a mano) lasciato fra le fasi (cediBloccoNodo) e LKH fuori. GIRO_FILO=0 =
  vecchio comportamento. Cronometro: "attesa" = callback fermi ad aspettare il giro. PC: run 1318
  (323 s, 100%, 0 urti), blocco massimo del thread principale 96 ms invece di 244. Jetson emulata
  col tetto di processo (run 1328): 367 s come 360, blocco max 390 ms invece di 906.
- emula_jetson.sh ha ora il 4o argomento quota per thread (cgroup "threaded", 18 = un core A78AE)
  e periodo 10 ms (con 100 ms il processo restava fermo fino a 70 ms e i ritardi erano gonfiati).
  Il tetto di processo da solo non dice niente su un lavoro a un thread solo ne' sul guadagno dei
  thread (si dividono la stessa quota).
- A/B con emulazione per thread (45 36 18): GIRO_FILO=0 run 1339 318.8 s, blocco max 659 ms;
  GIRO_FILO=1 run 1346 342.7 s (17% di strada in piu'), blocco max 230 ms. Tempo di missione NON
  migliorato (variabilita' +-40 s), si' la reattivita'. Con CPU limitata (1328, 1339, 1346) l'errore
  massimo in quota della stima (ulog, stima contro verita') e' 7-9 cm invece di 3-4: FAST-LIO in
  ritardo su core lenti? Da misurare sulla Jetson vera (tempi per scansione).
- Aggiunta dei punti di vista a gruppi (TopoGraph::insertNodesAGruppi, richiesta dell'utente): gruppi
  da 69 ms max emulato (run 1411) e 13 ms sul PC (1419), missioni come prima; ma il blocco max del
  thread principale resta 175-258 ms: ora e' giro.grafo (fino a 250 ms emulato) e la ricerca di
  riserva_diretta.tempo_ultimo (0.2 s in una volta, quando nessun punto di vista e' nel grafo).
- Poi (richiesta dell'utente "grafo e ricerca di riserva"): A* a fette (ParallelBubbleAstar::Ricerca,
  riserva_diretta.fetta 0.03) e grafo a fasi con TopoGraph::in_modifica_ (PLAN_TRAJ e rientro aspettano
  mentre il grafo e' a meta'). PC: blocco max 46-54 ms (1444, 1501; 1501 = 273 s, 100%). Jetson emulata:
  parti del grafo < 101 ms, ma mediana dei massimi per 10 s 130-150 ms: la fase lunga ora e'
  giro.zone_foto (calcolaZoneFoto, fino a 300 ms emulato: scorre tutta la griglia e riconta le celle
  fantasma a ogni ricalcolo). Proposto all'utente come passo successivo.
- Misura giusta per il blocco: la MEDIANA dei massimi per intervallo di "attesa" (un massimo su tutta la
  missione e' un evento solo e varia molto).
- Zone foto a fasi (richiesta dell'utente): calcolaZoneFoto a fette con pause, zone scambiate insieme ai
  punti di vista dopo la pausa, celle fantasma ricontate ogni 10 s (foto.riconta_fantasma). Jetson
  emulata (1513): attesa mediana 60 ms, max 99; PC (1521): 22 / 31 ms, foto 99.86%. Da 659 ms (emulato)
  e 244 (PC) di stamattina. Il giro a fasi e' completo: niente fase oltre ~100 ms emulati.
- WEBCAM DELL'UTENTE (10 dic sera): TOALLIN 2K QHD "Hello-Pro F" (amazon B0F21G63LH), 2560x1440 30 fps,
  92 gradi DIAGONALI -> 84.1 x 53.8 in 16:9; ha anche una camera IR (Windows Hello). Ora nel modello
  x500_mid360. In cubicle_office (run 1545, 1552 contro 1521, 1501): 339-370 s invece di 273-305,
  vertici colorati 98.7-99.1% invece di 99.6-99.9%, 10-13 zone senza punto di vista a fine missione:
  col campo verticale di 54 gradi e 8.6 di inclinazione vede solo 18 gradi sopra l'orizzonte (cime dei
  muri da >= 5 m) e il pavimento da 1.8 m. Da provare: montata in verticale (54 x 84) o meno inclinata.
  La mappa e' colorata per vertice (ricostruisci_mappa.py): il 2K non aggiunge dettaglio senza una
  texture vera. Drone vero: CAMERA_LARGHEZZA/CAMERA_ALTEZZA (16:9) e CAMERA_HFOV=84.
- Rampe e parco con la TOALLIN (10 dic): rampe 85.2 s (run 1729, 99% colorati), parco 201.3 s (run
  1746, contro 798 s del 3 dic) ma vertici colorati 75% (chiome e edifici fuori zona). Stranezza: la
  ricostruzione delle rampe ha preso 15 minuti, quella del parco 20 s: da capire.
- 10 dic sera, richiesta dell'utente (webcam girata, meno strada, presentazione e dati per la
  post-produzione): (1) TOALLIN IN VERTICALE nel modello (1440x2560, hfov 0.9395): run 1823 310 s,
  99.64% colorati, 3 zone rimaste (dritta 10-13); drone vero CAMERA_RUOTA=+-90 (registra_mappa.py
  --ruota) e CAMERA_HFOV=53.8. (2) ORIZZONTE DEL GIRO local_tsp_size 60, foto.max_viste 16, max_zone 16
  (yaml): strada -14%, ripetuta 32-36% -> 16-23% (scripts/strada_ripetuta.py), foto uguali; 100/32 non
  meglio. Restano corridoio diagonale e ritorno a casa (il giro EPIC finisce lontano: trucco "2e3 -
  0.2*dist" in planGlobalPath). (3) POSTPRODUZIONE=1 di serie: grezzi/ (fotogrammi, punti.npz,
  scansioni.npz, ~1 GB); scripts/postproduzione.py: nuvola completa colorata (14.5 M punti, 99.4%) e
  visore three.js (scripts/visore_mappa.html; blocchi base64 .txt: le pagine pubblicate non servono
  .bin) pubblicato in https://claude.ai/artifact/L164YXKCVkDxymRNvYKXbW (run 1823). Per controllare il
  visore: Chrome senza finestra con SwiftShader e #prova nell'indirizzo; il browser integrato non ha
  WebGL; i bersagli a virgola mobile non vanno con la grafica software (EDL dalla texture di profondita').

- 10 dic notte: run 2006 nel parco (impostazioni della 1746 + webcam verticale + orizzonte 60/16)
  CADUTA a 154.5 s: da 142 s piani falliti ("front != hPolys.size() - 2", safetyCallback not safe),
  quota vera 1.74-2.56 m con riferimento fermo a 1.75 e velocita' verticale del riferimento fino a
  +1.2 m/s (posizione e velocita' incoerenti), poi rollio 50 gradi vicino a pino_1/area_giochi; la
  "divergenza FAST-LIO" e' la caduta vera. Indagine proposta come lavoro a parte (non fatta).
- 11 dic: odom_world arriva ~20 ms dopo l'istante che descrive e a 10 Hz (odometry_bridge rimarca con
  l'ora d'arrivo): chi usa l'ultima posa la vede vecchia di 20-120 ms. Per le foto era 100 ms fissi
  (corretto, vedi [[postproduzione-mappe]]); pianificatore e ponti usano l'ultima posa (20 cm a 2 m/s
  nel caso peggiore): da tenere presente per piani falliti e oscillazioni.
- 12 dic, NAVIGAZIONE PROFESSIONALE (richiesta dell'utente: meno tempo e strada, niente ritorni sui
  propri passi; "non fermarti finche' non e' professionale"). Misure (scripts/pagella.py, inversioni.py):
  cubicle_office col codice di prima 294-389 s, 365-466 m, 26-36 inversioni di rotta a missione (una ogni
  12 s, 55-138 m di strada ripercorsa), 34-50 giri d'imbardata; il 59% del tempo va alle mete foto; ~140
  cambi di meta a missione, il 22-32% e' la stessa meta spostata di 0.5-1.5 m (punti di vista ricampionati,
  impegno che li riconosceva solo entro 0.5 m). estimiateVdirCost di EPIC non era mai usata: il giro non
  teneva conto del moto. Varianti (fast_exploration_manager.cpp, tutte da parametro): penalita' d'inversione
  (inversione.peso 2, acc 2: tempo di frenare e ripartire), impegno.tolleranza 1.5 (stesso tipo), prua
  libera per le mete di frontiera (prua.frontiera_libera), fine del giro verso casa (giro.verso_casa),
  giro per zone (giro.zona_lato/zona_peso). Prima batteria (2 run l'una): la migliore C = inversione 2 +
  tolleranza 1.5 (337 s, 409 m, 26.5 inversioni, 67 m ripercorsi contro 365 s, 454 m, 34, 116 m di A);
  verso_casa e prua libera PEGGIO (prua libera: piu' giri d'imbardata, 41-44, perche' segue le curve del
  percorso). Rumore: +-35 s e +-40 m a run, con 2 run solo differenze oltre ~50 s contano.
  MISSIONI IN PARALLELO (stesso giorno, richiesta dell'utente): SLOT=k (vedi CLAUDE.md), lanciatore
  scripts/serie_parallele.sh; trappole trovate: socket di PX4 per numero d'istanza (/tmp/px4-sock-<i>:
  "PX4 server already running"), MAV_SYS_ID dall'istanza (il ponte dei comandi indirizza il drone d al
  sistema d: con l'istanza 10 armo e decollo ignorati, prontezza scaduta), pkill globali in cleanup e
  stop_exploration_stack. 3 posti a RTF 1.0, carico 2.8, 15 GB di RAM.
- CADUTA NEL PARCO (run 2006), causa trovata l'11 dic dalla sessione "Indaga la caduta": la mappa del
  terreno di EPIC (suoloCella) prendeva per suolo il fondo del tubo sopraelevato dei giochi (1.62 m) ->
  quota di volo 2.92 m; il tetto del ponte (terreno + 2.0) tronca la posizione ma lascia passare
  l'anticipo verso l'alto (+1.2 m/s): il drone sale 0.8 m oltre il riferimento e urta il tubo. Correzione
  APPROVATA dall'utente ma NON FATTA (sessione ferma per limite d'uso): (1) nel ponte togliere al tetto
  l'anticipo verso l'alto, come al pavimento verso il basso; (2) in suoloCella una superficie con sotto
  un vuoto >= 0.8 m e una superficie piu' bassa nella stessa colonna e' uno sbalzo, non suolo (provata
  sulle scansioni della 2006: libera tubo e rami bassi dei pini, 1114 celle). Fino ad allora il parco si
  vola con VOLO_SUOLO=0 e VEL_MAX <= 1.5 (run 2026-12-11_1144: 373 s, 0 urti). "crash rilevati" di
  run.txt non vede le cadute: usare riassunto_missioni.py.

- 14 dic (richieste dell'utente: "diminuisci i metri percorsi"; nuova funzione: riconoscere gli
  oggetti della missione, girarci intorno e farne un gemello digitale ad alta fedelta'):
  * DIFETTO TROVATO: next_goal_node_ (nodo della meta) non prendeva mai imbardata/tipo del punto di vista
    (restavano 0): il passaggio in volo sulle mete foto (vel_passaggio) non e' MAI scattato e il controllo
    "meta raggiunta" confrontava la prua con l'est. Corretto (copiaMeta, meta.copia, di serie true).
  * cieco.cono 60 solo all'ARRIVO (rotazione finale da fermi, traiettoria d'imbardata piu' lunga di
    quella di posizione): -6% di tempo (322 contro 343 s), metri uguali (423 contro 424). Il cono anche
    in VIAGGIO peggiora: la webcam fotografa meno in volo, +68 m (cieco.cono_viaggio, di serie 0).
  * Metri fermi a ~420-450 m in cubicle_office con isteresi della prua foto, inversione 4, min_copertura 8:
    la copertura colorata della mappa finale cresce fino alla fine (scripts/copertura_nel_tempo.py:
    l'80% solo dopo 220-240 m su ~400), quindi niente coda da tagliare; ~100 m a missione buttati in
    inversioni, 3/4 subito dopo un cambio di meta (meta sparita). Prova in corso: giro.continuita.
  * GCOPTER non passa per i punti intermedi del percorso (li usa per i corridoi): un controllo "tappa
    raggiunta entro 0.6 m" fallisce (giro d'ispezione avanti e indietro 150 s). Usare l'avanzamento in
    angolo/progresso, non la distanza da punti intermedi.
  * Con PIANIFICATORE=epic run_multi mette VOLO_SUOLO=1.3 di serie: nel parco va passato VOLO_SUOLO=0.
  * OGGETTI (run_multi): scripts/rileva_oggetti.py (rilevatore "verita" in simulazione: oggetti veri del
    mondo proiettati nella webcam; "yolo" per il drone vero, serve il permesso di scaricare ultralytics e
    i pesi) + localizzazione coi punti lidar nel riquadro (oggetti.py; a terra, parco 1144: 12/12 oggetti,
    centro a 1-8 cm) + giro d'ispezione nel pianificatore (include/epic_planner/ispezione.h) +
    scripts/gemello_digitale.py (nuvola levigata, Poisson, texture a mediana di 4 foto con atlante a celle:
    UVAtlas di Open3D va in segmentation fault sulle superfici grandi e rifiuta i vertici a farfalla;
    errore contro la forma vera ~1 cm mediano, p95 2.2-2.9 cm). Prima prova in volo (parco): 2 giri su 4
    completati, gli altri bloccati dal controllo a distanza (corretto, patch_ispezione2). Seconda prova
    (parco 1309, VOLO_SUOLO=0): 4 giri su 4 (18-70 s), gemelli a 0.7-1.2 cm di errore mediano.
  * MEMORIA CONDIVISA DDS: col modo parallelo /dev/shm non si puliva (pf_clean_shm saltato nei posti):
    16 GB dopo un pomeriggio, swap piena, droni contro le pareti (5 cadute su 29 missioni contro 0 su 12
    al mattino). Ora `fastdds shm clean` (solo zombie) nel cleanup dei posti e nel preflight. Le
    batterie del 14 dic dopo le 12 sono CONTAMINATE da questo (cadute, missioni da 700 s): non usarle.
  * Strato foto spento (foto.attiva=false): 286-314 m e 156-182 s contro ~430 m e ~330 s, mappa colorata
    al 94% contro 99.5% (cubicle_office, run 1410/1414, gia' con la memoria piena): le mete foto costano
    ~1/3 della strada e meta' del tempo. Leva vera per i metri: soglia delle zone (foto.min_celle).
  * Rete ad attenzione (PPO 300 iterazioni da imitazione.pt, esportata in esploratore/modelli/
    politica_mete.bin; la vecchia in addestramento/modelli/dic02/): nell'ambiente 0.966 del tempo
    dell'ATSP, strada uguale; in Gazebo 343 s/454 m contro 336/464 (3 run, rumore +-50 m): nessun guadagno.
  * WEBCAM DRITTA A 30 FPS (sera del 14 dic, l'utente: la TOALLIN 2K e' montata IN ORIZZONTALE, usare
    risoluzione massima e tutti i 30 fps, anche gli infrarossi): modello x500_mid360 a 2560x1440, 84.1
    gradi, 30 Hz (RTF resta 1.00 con un drone). Cubicle run 1800: 254 s, 405 m, 98% (girata: 255 s, 378 m,
    99.2%). A 30 fps la coda "foto in attesa della posa" con un posto solo riportava lo sfasamento di 100 ms:
    ora e' una coda (registra_mappa.py). YOLO riesportato 384x640 (il vecchio verticale in
    modelli_oggetti/yolo11n_verticale_640x384.onnx); 16 ms a fotogramma sulla CPU del PC.
  * L'utente (14 dic sera): il gemello NON va fatto in volo: "salvare tutto il necessario e farlo al
    momento dell'atterraggio". Quindi in volo solo giro + foto fitte, poi subito di nuovo la mappa.
  * Ispezione a DUE ANELLI (basso per i fianchi, alto per il tetto; ispezione.anelli 2): nel parco
    (VOLO_SUOLO=0) il pavimento della fascia e' 1.0 m (QUOTA_MINIMA): anello basso a 1.05 m.
  * Drone vero: scripts/cattura_webcam.py (ffmpeg, MJPEG passato senza decodifica) perche' cam2image/OpenCV
    sceglie YUYV prima di MJPEG; infrarossi (CAMERA_IR_DEV) e cattura NON provati su webcam vera. Nei
    commenti XML (model.sdf) mai scrivere "--": il modello non si legge piu'.
  * Parco 1814 (due anelli) contro 1720 (uno): gemelli con errore di FORMA uguale (~0.3 cm mediano, ~1 cm
    p95 dopo l'allineamento rigido), copertura della superficie visibile +5-7 punti sulle auto (parte bassa
    +9-11), 3-6 volte le foto. Per giudicare i gemelli NON usare l'errore assoluto di scheda.json: contiene
    la deriva di FAST-LIO (1.6-2.9 cm); script di misura nel resoconto
    risultati_prova/2026-12-14_webcam_30fps/LEGGIMI.txt. Webcam dritta: mappa del parco 76% contro 84%,
    tutto sopra i 3.5 m (vede fino a 18 gradi sopra l'orizzonte).
  * YOLO ha preso un cespuglio per un'auto (19 viste in 130 s) e il drone l'ha girato 47 s; con 10 viste in
    2 s passava ancora (5 viste/s su ~21): ora 40% delle foto elaborate in 2 s e auto alte almeno 1 m (15 dic:
    il cespuglio resta "visto"). Il rilevatore elaborava ~9 foto/s (una per posa arrivata): ora ~21.
  * 15 dic: il DISEGNO fuori schermo di Open3D (Filament) altera i colori (texture 120 -> 83, colori per
    vertice 120 -> 197; la mappatura tonale non conta): anteprime e video dei gemelli erano piu' scuri del
    vero, le immagini di nuvole e mappe slavate. Per i gemelli scripts/disegno_esatto.py (raggi + texture);
    per nuvole/mappe c'e' un'attivita' separata proposta all'utente.
  * 15 dic: togli_suolo del gemello a volte cancellava i 40 cm piu' bassi di un'auto (RANSAC casuale trovava
    un "piano" fra gomme e fondo al secondo giro): seme fisso e piani successivi orizzontali entro 25 cm dal
    primo. Se un gemello esce piu' basso del vero o senza ruote, guardare li'.
  * Pose delle foto raffinate sul gemello (Zhou-Koltun, Open3D color_map, scripts/raffina_pose_foto.py):
    sull'idrante nessun guadagno di fotoconsistenza (le pose simulate sono gia' a 0.3 gradi) e correzioni
    assurde su alcune foto (p95 1 m): non usarle senza filtri.
  * Cambio d'anello dell'ispezione: verticale -> traiettorie nulle; diagonale su un passo -> "current
    position not in corridor" e giro scaduto; ora spirale su tre passi (provata senza simulazione).
  * 15 dic pomeriggio (l'utente: YOLO a risoluzione piu' alta, non scartare foto ne' punti, drone che raccoglie
    e PC che produce, texture della mappa al 99% e dei gemelli "al 100 dove possibile"):
    - YOLO 736x1280 di serie (portata_yolo.py: idrante riconosciuto al 100% fra 5 e 15 m contro 38-62% a
      384x640; a 1440x2560 le auto vicine si perdono). Proposta drone-PC in PIANO_DRONE_PC.md (da decidere
      con l'utente: SSD Jetson, rete al campo, Tailscale sulla Jetson).
    - Texture della mappa (stesso volo 1144, solo post-produzione): 76 -> 94.4% dell'area, 83.5 -> 96.2%
      dentro la zona, con tutte le foto, foto di ripiego (16 m, 85 gradi) e atlante a celle quando UVAtlas
      fallisce (falliva su 3 riquadri su 4). Resta: sotto delle chiome e parti alte (la webcam vede al
      massimo 18 gradi sopra l'orizzonte; nel parco il tetto di volo era 2.0 m: MAX_FLIGHT_Z in run_multi);
      macchie di cielo sulle viste di ripiego.
    - Gemelli: 12 viste per pixel e 1 mm di serie (puntini chiari spariti, errore su foto mai usate
      -4/-5%); il millimetro da solo aggiunge poco: limita l'allineamento foto-superficie. Cottura per foto
      (ogni foto decodificata una volta): 3.5x piu' veloce, a blocchi per la memoria.
    - colora_gpu.py (venv drone_rl, PyTorch CUDA): 54 M punti x 8097 foto in 7 min.

PX4 CHE NON PARTE DOPO UN AGGIORNAMENTO (10 dic, pc-frasco): "l'istanza PX4 0 non e' partita entro
120s" e in px4_0.log Gazebo che non apre il contesto grafico ("Invalid parentWindowHandle") = driver
NVIDIA aggiornato dagli aggiornamenti automatici dopo l'avvio (nvidia-smi: "Driver/library version
mismatch", /var/run/reboot-required): serve un riavvio, non e' un guasto del progetto.

DOVE VA IL TEMPO IN GAZEBO (3 dic): 3/4 del tempo di missione dietro a mete per la WEBCAM (314 s
contro 97 di frontiere, guadagno mediano 10 campioni) -- nell'ambiente di addestramento invece le
mete foto sono il 13%: le prove li' sottostimano telecamere in piu' e foto in volo.

STRATO TELECAMERA E FOTO% (2 dic): se la mappa 3D resta grigia dove lo strato dice "fotografato",
controllare con i fotogrammi salvati (pose_fotogrammi.json) se i vertici grigi erano inquadrati
ma scartati dalla prova di profondita' (= visti solo attraverso una parete). Causa trovata: z-buffer
con un pixel per punto = pareti trasparenti (PROVENIENZA 25). copertura_foto.py --dettagli dice
dove sono le superfici fotografabili mancate e da che distanza dagli ostacoli si vedrebbero.

**Why:** l'utente vuole esplorazione piu' fluida, leggera, veloce e accurata, visitando ogni angolo.
**How to apply:** prima di proporre lavoro leggere `PIANO_EPIC_RL.md` (fasi 0-6 con criteri di
chiusura, numeri di C2 da battere); misurare ogni passo con gli script di misura rimasti; non far
volare il drone vero in esplorazione finche' il pianificatore nuovo non e' provato in
simulazione. Vedi [[portabilita-macchine-account]], [[missione-aperto-recinto-virtuale]],
[[collaudo-fase8-missione-webcam]].
