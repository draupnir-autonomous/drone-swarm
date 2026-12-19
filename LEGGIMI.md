# Drone: esplorazione 3D autonoma su ROS2 + PX4 + Gazebo

Un drone (x500 con Livox Mid-360 e webcam) esplora da solo un ambiente sconosciuto, senza GPS
(posizione da FAST-LIO2), e ne ricostruisce la **mappa 3D colorata dalle foto**. Gira su
**Ubuntu 24.04 + ROS2 Jazzy + PX4 v1.17 + Gazebo Harmonic**, in simulazione e sul drone vero
(Jetson Orin Nano + Pixhawk 6C).

## Stato: in rifondazione (dal 30 novembre 2026)

Il pianificatore di esplorazione **C²-Explorer è stato tolto** e si passa a **EPIC** (esplorazione
leggera direttamente sulle nuvole di punti) con le mete scelte da una **rete ad attenzione
addestrata per rinforzo** (attore-critico sul grafo di esplorazione, come ARiADNE e Yang et al.
2026), col lidar inclinato di 45°. Obiettivi, architettura, fasi e misure: **`PIANO_EPIC_RL.md`**.

Finché il pianificatore nuovo non c'è, in simulazione vola il **volo di prova**
(`PIANIFICATORE=volo_prova`, di serie): due quadrati, una salita e un giro su se stessi, con lo
stesso contratto del pianificatore vero, quindi run, mappa 3D e archivio funzionano come in una
missione. **Fase 1 fatta** (30 novembre): in simulazione il Mid-360 è inclinato di 45° in avanti.

Il vecchio sistema completo (C²-Explorer, sciame a 3 droni, FAST-LIVO2, campagne, video, storia
di tutti gli esperimenti nel vecchio LEGGIMI di 100 KB) è nel tag git **`c2x-explorer-finale`**:

```bash
git show c2x-explorer-finale:LEGGIMI.md | less        # la storia degli esperimenti
git checkout c2x-explorer-finale -- ros2_ws/src/plan_env   # recuperare un pezzo
```

## Cosa c'è

| percorso | cosa |
|---|---|
| `PIANO_EPIC_RL.md` | il piano della nuova esplorazione |
| `ros2_ws/src/esploratore/` | il pianificatore EPIC portato su ROS2 (fase 2): origine, licenza GPL-3.0 e modifiche in `PROVENIENZA.md` |
| `ros2_ws/src/drone_bringup/launch/esplorazione.launch.py` | lancio per drone: ponti, FAST-LIO, e il punto dove si aggancia il pianificatore (con il contratto da rispettare) |
| `ros2_ws/src/c2x_px4_bridge/` | ponti verso PX4: odometria (`odometry_bridge`), stima di FAST-LIO dentro EKF2 (`lio_to_px4_bridge`), nuvola in terna mondo e recinto virtuale (`cloud_transform_bridge`), nuvola per FAST-LIO in simulazione (`lidar_lio_adapter`), comandi offboard con decollo, giro iniziale, filtro di sicurezza e atterraggio (`position_command_bridge`) |
| `ros2_ws/src/c2x_msgs/` | `PositionCommand` (pianificatore -> ponte), `DroneState`, `ExplorationReady` |
| `ros2_ws/src/c2x_description/` | modello Gazebo `x500_mid360` (lidar, IMU del lidar, webcam) |
| `ros2_ws/src/c2x_worlds/` | mondi: `office_small`, `cubicle_office`, `empty_room`, `open_field`, `parco` |
| `ros2_ws/src/fast_lio/` | FAST-LIO2 (stima senza GPS) |
| `ros2_ws/src/px4_msgs`, `px4_ros_com` | messaggi e trasformazioni di terna di PX4 |
| `ros2_ws/src/terze_parti/livox_ros_driver2`, `terze_parti/Livox-SDK2` | driver del Mid-360S (drone vero) |
| `ros2_ws/scripts/run_multi_exploration.sh` | missione in simulazione, su qualsiasi mondo, con N droni |
| `ros2_ws/scripts/run_reale_exploration.sh` | missione sul drone vero (e prova generale in simulazione) |
| `ros2_ws/scripts/collaudo/` | collaudo del drone vero, fasi 0-10: leggere `LEGGIMI_COLLAUDO.md` |
| `ros2_ws/scripts/prepara_mondo.py`, `geometria_mondo.py` | prepara un mondo `.sdf` qualsiasi: zona da esplorare, partenze, recinto |
| `ros2_ws/scripts/registra_mappa.py`, `ricostruisci_mappa.py`, `mostra_mappa.py` | mappa 3D colorata dalle foto |
| `ros2_ws/scripts/analisi_campagna.py`, `copertura_visita.py`, `dondolio.py`, `clearance_report.py`, `crash_report.py`, `confronta_stima.py`, `verifica_senza_gps.sh` | misure di una run (vedi `PIANO_EPIC_RL.md`, "Come misuriamo") |
| `ros2_ws/scripts/make_open_field.py`, `make_parco.py`, `pcd_to_world.py` | generatori di mondi (anche dalle mappe `.pcd` di EPIC/MARSIM) |
| `patches/px4/` | modifiche a PX4 v1.17.0 (airframe 22000, gz_bridge) e collegamenti a modello e mondi |
| `tools/` | portabilità fra macchine (`setup_macchina.sh`, `px4_patch.sh`, `PORTABILITA.md`) e cicli di lavoro di Claude |

PX4 e l'agente DDS non sono nel repo: li scarica e prepara `tools/setup_macchina.sh`.

## Come ripartire da zero (Ubuntu 24.04)

```bash
tools/setup_macchina.sh --dipendenze   # ROS2 Jazzy, Gazebo, dipendenze (sudo)
tools/setup_macchina.sh --compila      # PX4 con la patch, agente DDS, Livox SDK2, ros2_ws
```

Oppure a mano lo spazio di lavoro ROS2:

```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --continue-on-error --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
python3 scripts/percorsi_relativi.py
```

Il driver Livox vuole prima l'SDK in `terze_parti/livox_sdk2` (lo compila `setup_macchina.sh
--compila`); FAST-LIO dipende dal driver. Mai usare il `build.sh` di livox_ros_driver2: cancella
`build/` e `install/` di tutto lo spazio di lavoro. Su Jetson: `setup_jetson_jazzy.sh`, potenza
MAXN_SUPER (`sudo nvpmodel -m 2`, poi `sudo jetson_clocks` a ogni avvio).

## Come si lancia

Gli script caricano ROS da soli. Lanciare dalla cartella `ros2_ws`, con il `PATH` senza `/opt/ros`
davanti (il `gz` ridotto di ROS non ha `gz sim`).

```bash
# con GPS simulato (EKF di PX4)
./scripts/run_multi_exploration.sh office_small 1
# senza GPS: FAST-LIO su lidar + IMU, e GPS spento anche dentro PX4
ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh office_small 1
# solo stima e ponte verso PX4 (nessun comando di volo): verifica di FAST-LIO
SOLO_STIMA=1 ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh office_small 1
# esplorazione con EPIC (fase 2, in prova)
PIANIFICATORE=epic ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh empty_room 1
# da desktop remoto (xrdp) o ssh: sensori di Gazebo sulla GPU NVIDIA senza /dev/dri
GPU_EGL=1 PIANIFICATORE=epic ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh cubicle_office 1
# volo di prova in un mondo con poco spazio: quadrato di 4 m a destra della prua
VOLO_PROVA_LATO=4 VOLO_PROVA_VERSO=-1 ODOM_SOURCE=lio ./scripts/run_multi_exploration.sh parco 1
# la run e' davvero volata senza GPS?
./scripts/verifica_senza_gps.sh
# stima contro verita' (posizione e assetto) e precisione della mappa, da una run archiviata
python3 scripts/confronta_stima.py ../risultati_prova/<run>
python3 scripts/precisione_mappa.py ../risultati_prova/<run>
```

Il volo di prova non evita gli ostacoli (resta il filtro di sicurezza del ponte): il quadrato deve
stare nello spazio libero. Dalle partenze tarate: `empty_room` 3 m (di serie), `parco` 4 m a destra
(`VOLO_PROVA_VERSO=-1`), `office_small` 3 m a destra con 0.47 m di margine; in `cubicle_office`
non c'è spazio.

Il **montaggio del lidar** in simulazione si cambia solo nel modello
(`c2x_description/models/x500_mid360/model.sdf`, posa di `lidar_sensor_link`): il lancio lo legge e
lo passa a FAST-LIO (`mapping.rot_iniziale`) e ai ponti (`lidar_offset_body`, `lidar_rot_body`).
Dal 1 dicembre 2026 il lidar del modello sta **davanti, all'altezza del drone**, come sul drone vero
(prima era 25 cm sopra il centro): misurato in piano, centro della cupola 16 cm davanti al Pixhawk e
cima 3 cm sopra; inclinato di 45° attorno al proprio centro, centro ottico a (0.17, 0, 0.01). La
webcam sta subito sotto (0.16, 0, −0.05, altezza stimata). Modello e `scripts/registra_mappa.py`
(che legge entrambe le pose dal modello) vanno aggiornati quando il supporto a 45° è montato.
Sul drone vero lo dicono `LIDAR_POS` (di serie `0.16,0,0.02`, in piano) e `LIDAR_ROT` (oggi
`0,0,0`: il Mid-360S è ancora in piano; col supporto `0,45,0`), e `CAMERA_POS` (`0.16,0,-0.05`).
**Webcam** (14 dicembre 2026): la TOALLIN 2K "Hello-Pro F" del drone vero, **montata dritta** (in
orizzontale) come sul drone: 2560×1440 a 30 fps, 92° in diagonale = 84.1° × 53.8°. Dal 10 al 14
dicembre il modello la teneva girata di 90° (dritta copriva meno: `risultati_prova/2026-12-10_webcam_toallin/`;
lo strato foto del pianificatore ora chiede da solo i punti di vista che servono; cubicle_office, run
1800: 254 s, 405 m, 98% fotografato, RTF 1.00 con 30 fps a piena risoluzione). Tutti i 30 fps servono:
il riconoscimento degli oggetti guarda il fotogramma più recente, la mappa sceglie il fotogramma più
nitido di ogni gruppo e durante le ispezioni salva una foto ogni ~10 cm (`registra_mappa.py`). Sul drone
vero `scripts/cattura_webcam.py` (di serie in `run_reale_exploration.sh`, `CAMERA_CATTURA=ffmpeg`) chiede
alla webcam l'MJPEG 2560×1440 a 30 fps e lo passa senza decodificarlo: cam2image (OpenCV) sceglierebbe il
formato non compresso, che in USB 2.0 a piena risoluzione fa pochi fotogrammi al secondo. La telecamera a
infrarossi di Windows Hello (un altro `/dev/videoN`, monocromatica, illuminatore spento su Linux) si
registra con `CAMERA_IR_DEV` e serve al gemello dove le foto a colori sono buie: **non provata sulla webcam
vera**, formati da leggere prima con `v4l2-ctl --list-devices` e `v4l2-ctl -d /dev/videoN
--list-formats-ext`, prova a terra `scripts/cattura_webcam.py --prova 60`.

Il primo argomento è il mondo (nome di uno dei mondi del progetto o di PX4, oppure il percorso di
un `.sdf`), il secondo il numero di droni. `ODOM_SOURCE=lio` accende da solo `PX4_GPS_DENIED=1`:
parte un FAST-LIO per drone e l'airframe applica i parametri del volo cieco. Altre opzioni (da
mettere davanti): `VEL_MAX`, `GIRO_INIZIALE`, `MAPPA_REALISTICA`, `FOTO`, `MOSTRA_MAPPA`,
`ARCHIVIA`, `SPAWN="x,y[,yaw];..."`, `BOX="xmin,ymin,xmax,ymax"`, `RECINTO=0/1`: sono descritte in
testa a `run_multi_exploration.sh`.

Opzioni del dicembre 2026 (esplorazione EPIC, solo simulazione):

| opzione | cosa fa |
|---|---|
| `VOLO_SUOLO=1.3` | **di serie** con EPIC: volo a quota costante dal suolo, anche su rampe e gradini (mappa del terreno del pianificatore; il ponte conta pavimento e tetto dal suolo). `VOLO_SUOLO=0`: quote assolute come prima |
| `PAVIMENTO_PIATTO=1` | **di serie** nei mondi col pavimento piano (cubicle_office, office_small, empty_room): vincolo del pavimento in FAST-LIO, toglie lo scivolamento di quota. Mai su terreni non piani |
| `VEL_MAX` oltre 1 | profilo veloce: alza con lui i tetti di PX4 (`PX4_VEL_MAX`, `PX4_TILT_MAX`) e del ponte |
| `IMBARDATA_MAX`, `QUOTA_MINIMA` | velocita' d'imbardata del pianificatore (rad/s), pavimento di volo (m) |
| `EPIC_PARAMETRI="a=1.0,b=2"` | parametri di EPIC senza toccare `esploratore.yaml` |
| `FASTLIO_PARAMETRI="..."` | lo stesso per FAST-LIO |
| `BAG_LIO=1` | registra lidar, IMU e odometria di FAST-LIO (per `scripts/rigioca_fastlio.py`) |
| `GIRO_FILO=0` | giro globale del pianificatore nel thread del nodo, come in EPIC, invece che in un thread suo (di serie dal 10 dicembre 2026): per i confronti, o se il thread desse problemi |
| `JETSON=1` | di serie sulle macchine aarch64: ritmi del pianificatore per la Jetson Orin Nano (3 thread, giro globale ogni 0.5 s, una nuvola su 2). Sul PC si prova con `scripts/emula_jetson.sh <unita'> [pianificatore%] [fastlio%] [thread%]` (missione in un'unita' systemd con `Delegate=yes`): pianificatore e FAST-LIO con un tetto di CPU, e col quarto numero (18 = un core A78AE) anche un tetto per ogni thread, il caso piu' vicino alla Jetson vera |
| `POSTPRODUZIONE=0` | di serie la run archivia anche i dati grezzi in `risultati_prova/<run>/grezzi` (fuori da git, ~1 GB in cubicle_office): fotogrammi chiave della webcam con pose e intrinseci, nuvola completa del lidar a 2 cm (`punti.npz`) e scansioni una per una (`scansioni.npz`, `SCANSIONI=1` di serie sul PC). Con 0 solo le mappe finite, come prima |
| `RAFFINA=1` | SPERIMENTALE, con `SCANSIONI=1`: chiusura d'anello dopo il volo (`raffina_mappa.py --gdl 4`) e mappa colorata rifatta dai dati corretti; in archivio `mappa_realistica.ply` e' quella raffinata, `mappa_realistica_volo.ply` quella del volo. Aiuta quando il volo ha derivato (vertici oltre 5 cm dal 2.2 allo 0.1%, run 2026-12-10_1106), ma puo' peggiorare una mappa gia' buona (1.1 -> 7.0%, run 1122): confrontare le due. +5-7 minuti a missione |
| `SCANSIONI=1` | salva le scansioni per il raffinamento della mappa 3D (`scripts/raffina_mappa.py`) |
| `OGGETTI="auto,idrante"` | oggetti da ispezionare (nomi inglesi dei rilevatori o sinonimi italiani, `scripts/oggetti.py`): il drone li riconosce in volo, ci gira intorno e a fine run ne fa i gemelli digitali (vedi sotto). `RILEVATORE=verita` (di serie, solo simulazione) o `yolo` (`MODELLO_OGGETTI` = pesi) |

Configurazione migliore su cubicle_office al 9 dicembre sera (4 missioni: 286-334 s, 99.8-100%
delle superfici fotografabili colorate, stima di FAST-LIO in volo a 0.4-0.6 cm in quota e 4-8 cm in
orizzontale): `GPU_EGL=1 ODOM_SOURCE=lio PIANIFICATORE=epic VEL_MAX=2.0 IMBARDATA_MAX=1.5
EPIC_PARAMETRI=MaxTiltAngle=0.2,foto_in_volo.deviazione=60.0,foto.raggio_max=6.0,foto.max_zone=16,foto.min_copertura=5`.
(Al mattino 204-214 s ma col 96-99% di foto: il soffitto a 0.97 m dalla quota di volo faceva
scartare i punti di vista della webcam, vedi PROVENIENZA 31 di `esploratore`.)
Il mondo `rampe` (pavimento a piu' livelli) serve a provare il volo dal suolo:
`scripts/quota_dal_suolo.py` misura la quota vera dal suolo di una run (sopra rampe e piattaforma,
9 dicembre: minimo 1.12-1.16 m, 5° percentile 1.26-1.29 m con 1.3 voluti).
Precisione della mappa contro il mondo vero: `scripts/precisione_mappa.py mesh <mondo.sdf> <mappa.ply>`
(o `scansioni <run> [stima.csv]`). Chiusura d'anello sulla stima: `scripts/chiusura_anello.py <run>`
(risultati del 10 dicembre in `risultati_prova/2026-12-10_chiusura_anello/LEGGIMI.txt`: utile dopo il
volo, non in volo). `MaxTiltAngle=0.3` invece di 0.2 provato il 10 dicembre: nessun guadagno (tempo e
piani falliti uguali, assetto di FAST-LIO un po' peggiore).
**Post-produzione** (10 dicembre 2026), su un computer potente, dai dati grezzi della run:
`python3 scripts/postproduzione.py ../risultati_prova/<run>` colora TUTTI i punti del lidar (14,5
milioni in cubicle_office, ~3 minuti) con le foto che li vedono senza ostacoli, e scrive in
`<run>/postproduzione/` la nuvola completa (`nuvola_completa.ply`, per CloudCompare, MeshLab,
Blender) e un visore 3D per il browser (`visore/`: nuvola ridotta a 4 milioni di punti con
ombreggiatura eye-dome, colori dalle foto, per quota o per copertura, taglio del soffitto,
traiettoria e volo lungo il percorso). Il visore si apre da un server (`python3 -m http.server`
nella cartella `visore/`, poi `http://localhost:8000`) o si pubblica; modello in
`scripts/visore_mappa.html`. Il visore vuole WebGL: in un desktop remoto (xrdp) i programmi non hanno
la scheda video e il browser non lo da'; lo si apre dal computer da cui ci si collega, o si guarda il
video: `python3 scripts/video_nuvola.py ../risultati_prova/<run>` gira con la scheda video senza schermo
`<run>/postproduzione/volo.mp4` (giro attorno alla mappa e volo lungo il percorso, 1920x1080, ~14 MB;
`--modo punti` per la nuvola invece della superficie). Strada ripetuta (rientri in celle da 1 m gia' visitate):
`scripts/strada_ripetuta.py <run> [...] [--png pianta.png]`.
Nel desktop remoto con la scheda video: CloudCompare (`sudo apt install cloudcompare`) con VirtualGL
3.1.5 (pacchetto .deb dal sito di VirtualGL), `vglrun -d /dev/dri/card1 CloudCompare <ply>` (card1 =
NVIDIA). Superficie campionata a 0,5 cm contro voxel da 2 cm su una zona:
`scripts/confronto_voxel_fine.py <run> <fotogramma> <uscita>` (vedi
`risultati_prova/2026-12-10_voxel_fine/LEGGIMI.txt`: il colore fine c'e', la geometria no; solo il
parco ha texture). Ogni foto ha la posa del drone al suo scatto (`registra_mappa.py --odom_ritardo
0.02`, 11 dicembre 2026; prima aveva quella di 100 ms prima e i colori si sbavavano in rotazione: le run
vecchie le riallineano da sole ricostruzione e post-produzione). Controllo contro la verita' di
Gazebo: `scripts/ritardo_foto.py <run>` (vedi `risultati_prova/2026-12-11_sfasamento_foto/LEGGIMI.txt`).
**Missioni in parallelo** (12 dicembre 2026): `scripts/serie_parallele.sh <posti> <missioni per posto>
<mondo> VAR=...` avvia piu' serie contemporanee, ciascuna in un "posto" isolato (`SLOT=k`: dominio ROS 2,
partizione Gazebo, porte di PX4 e dell'agente XRCE, cartelle e archivio `_s<k>` suoi) e in un'unita'
systemd `voli-posto<k>`; con `VARIANTE_<k>="VAR=valore"` ogni posto prova una variante diversa. Sul PC
3 posti girano a RTF 1.0 (~5 GB di RAM l'uno). Stato: `systemctl --user list-units 'voli-posto*'`.
Pagella della navigazione: `scripts/pagella.py <run>...` (tempo, strada, rientro, inversioni di rotta,
giri d'imbardata, soste, velocita' in moto, foto, urti; `scripts/inversioni.py` per le inversioni).
**Superficie con texture dalle foto** (11 dicembre 2026): `python3 scripts/superficie_texture.py
../risultati_prova/<run>` scrive in `<run>/postproduzione/superficie_texture/` la superficie del lidar
con texture fotografiche a ~4 mm per pixel (`superficie.obj` + `.mtl` + `texture_<i>.jpg`, per
CloudCompare, MeshLab, Blender; ~2 minuti nel parco); `scripts/anteprime_texture.py ../risultati_prova/<run>
<foto,foto>` mette a confronto foto vera, colore per vertice e texture (vedi
`risultati_prova/2026-12-11_superficie_texture/LEGGIMI.txt`). Ha senso dove il mondo ha texture (parco).
**Nuvola di punti precisa** (11 dicembre 2026): `raffina_mappa.py <run>/grezzi --metodo grafo --gdl 4
--pavimento 0 --voxel_rif 0.05` (toglie la deriva fra i passaggi), poi `nuvola_precisa.py
<run>/grezzi/raffinata --piano 0.45` (toglie il rumore del lidar senza toccare gli spigoli); in
cubicle_office 0.48 cm in mediana e 1.7 cm al 95% dalla geometria vera, invece di 1.2 e 4.2 cm
(`precisione_mappa3d.py <ply> --mondo <run>/rel_mondo.sdf`). Immagini in stile rilievo lidar, con tutti
i punti: `vista_nuvola.py <ply> <png> [--soffitto 0.35]` (vedi
`risultati_prova/2026-12-11_nuvola_precisa/LEGGIMI.txt`). Nuvola densa: la missione con
`SCANSIONI_VOXEL=0.005` salva le scansioni quasi grezze (~700 MB), poi `raffina_mappa.py ... --voxel 0.005`
e `nuvola_precisa.py ... --min_conteggio 1`: in cubicle_office 54 milioni di punti, 0.34 cm in mediana.
Misure di FAST-LIO: `scripts/valuta_lio.py <run>` (errore 3D della stima registrata con `BAG_LIO=1`
contro la verita'), `scripts/rigiochi_paralleli.sh <run> 'nome|parametri' ...` (varianti di FAST-LIO
sulla stessa bag, in parallelo, deterministiche; si possono lanciare anche con una missione in corso).

**Oggetti, giro d'ispezione e gemello digitale** (14 dicembre 2026). Con `OGGETTI` la missione
(1) riconosce gli oggetti delle classi richieste: `scripts/rileva_oggetti.py` prende il fotogramma più
recente della webcam fino a 30 volte al secondo, il rilevatore da' i riquadri (in simulazione `verita`: gli
oggetti veri del mondo proiettati nella webcam, quando se ne vede abbastanza senza ostacoli; `onnx`: la rete
del drone vero, YOLO11n in ONNX, ~16 ms a fotogramma sulla CPU del PC, TensorRT sulla Jetson), i punti del
lidar dentro il riquadro li portano nello spazio (suolo e sfondo tolti); un oggetto si conferma se è
riconosciuto in almeno il 40% delle foto degli ultimi 2 s e, per le auto, è alto almeno 1 m (un cespuglio
preso per un'auto veniva girato per 50 s); durante il giro d'ispezione si verifica da vicino (sotto il 30% di
foto che lo riconoscono è "falso" e il drone lascia il giro) e dopo
5 viste da posizioni diverse l'oggetto e' confermato (`scripts/oggetti.py`; prova a terra sui dati di
una run: `scripts/prova_oggetti.py <run> --classi "auto,idrante"`, nel parco 12 oggetti su 12, centro a
1-8 cm); (2) appena un oggetto e' confermato il pianificatore lascia l'esplorazione e ci gira intorno
(`esploratore/include/epic_planner/ispezione.h`: cerchi a 1.5 m dal suo ingombro, una tappa ogni 1.2 m,
due anelli, uno basso per i fianchi fino a terra e uno alto per il tetto, prua sempre verso l'oggetto,
1 m/s, salvando TUTTI i fotogrammi a 30 fps, parametri `ispezione.*` di esploratore.yaml), poi torna
subito a esplorare: il gemello
si costruisce dopo l'atterraggio con tutto ciò che è stato salvato; (3) a fine run
`scripts/gemello_digitale.py <run>` ricostruisce
ogni oggetto ispezionato dai dati grezzi in `<run>/gemelli/<id>_<classe>/`: `nuvola.ply` (punti del lidar
di tutte le scansioni, levigati, colorati dalle foto), `superficie_dettaglio.ply` (superficie fine),
`superficie.obj` con texture dalle foto (mediana delle 4 foto migliori per triangolo, ~2 mm per pixel),
`anteprima.jpg` e `scheda.json` (lunghezza, larghezza, altezza, foto usate e, in simulazione, l'errore
contro la forma vera del modello; per giudicare un gemello conta la FORMA, `forma_mediana_cm` e
`visibile_coperta_entro_2cm`: errore dopo l'allineamento rigido al modello vero, ~0.3 cm mediano e ~1 cm al
95%, e copertura della superficie che il drone può vedere; l'errore assoluto contiene anche la deriva di
FAST-LIO, 2-3 cm), e `scripts/video_gemello.py` il video di un giro
attorno (`giro.mp4`). La rete del drone vero: `tools/esporta_yolo.sh` (YOLO11n, ingresso 384×640) e
onnxruntime (`tools/setup_macchina.sh`).

**Le due mappe finali** (15 dicembre 2026): `scripts/mappe_finali.py <run>` fa, dopo il volo, la nuvola di
punti colorata dalle foto (con PyTorch e CUDA, `PYTHON_GPU`, tutti i punti di tutte le scansioni e tutte le foto
sulla GPU: `postproduzione/nuvola_tutti_i_punti.ply`, 54 milioni di punti e 8097 foto in 7 minuti; senza GPU
`nuvola_completa.ply`, i punti a 2 cm, più il visore nel browser), la superficie con texture (`postproduzione/superficie_texture/superficie.obj`), le immagini
delle due mappe dall'alto e da due angoli col disegno esatto (`postproduzione/mappe/`), la copertura contro
il mondo vero (superficie della zona visibile da posizioni di volo raggiungibili: quanta ricostruita entro
10 cm e quanta fotografata, suolo e resto a parte) e i tempi (`postproduzione/riepilogo.json`). Delle foto
d'ispezione le usa tutte (`--dirada_ispezione N` per provare con meno). Per non scartare niente in volo:
`FOTO_TUTTE=1` (tutti i 30 fotogrammi al secondo per tutta la missione, ~15 mila foto) e `SCANSIONI_VOXEL=0`
(tutti i punti grezzi di ogni scansione). `MAX_FLIGHT_Z` alza il tetto di volo (di serie 2.0 m), per
fotografare chiome e pareti alte.

**Il drone raccoglie, il PC produce** (15 dicembre 2026, fase 1 di `PIANO_DRONE_PC.md`): con `BAG_COMPLETO=1`
la missione registra in `<run>/volo/` (rosbag2 MCAP a pezzi da 1 GB, non in git, ~10-15 MB/s) i dati grezzi che
registrerebbe il drone vero: la nuvola del lidar, l'IMU, le foto JPEG della webcam (in simulazione le comprime
`scripts/comprimi_camera.py` come la TOALLIN, e registratore e riconoscimento usano quelle), le ispezioni e
`volo.yaml` (come è stato fatto il volo). `scripts/dal_volo.sh <run>` rifà tutto sul PC partendo solo da lì:
rigioca la registrazione nella stessa catena di bordo (`esplorazione.launch.py parte:=rigioco` e
`registra_mappa.py --senza_ponte`, in un dominio ROS a parte), poi fa le due mappe e i gemelli, in `<run>_pc`
(`--solo_rigioco`, `--solo_post`, `--velocita`; `FASTLIO_PARAMETRI` per provare altre impostazioni della stima).
`scripts/confronta_voli.py <run> <run>_pc` confronta foto (anche byte per byte), pose, scansioni, mappe e gemelli.

**Rilievi: dalla nuvola al modello** (16-19 dicembre 2026, `PIANO_RILIEVI.md`): l'output dei servizi "scan to BIM"
per cantieri, gallerie, industrie e dighe, fatto sul PC dopo il volo.
- `scripts/rilievo.py <run>` (strutture ed edifici): pareti, pilastri, pavimento e soffitto come OGGETTI con misure,
  quantita' e scostamento dalla nuvola in `rilievo/modello.ifc` (IFC4: lo aprono Revit e i visori BIM; lo stesso
  colorato per scostamento in `modello_scostamenti.ifc`), pianta in `pianta.dxf`, mappa degli scostamenti,
  `computo.csv` e `rapporto.md`; in simulazione anche il confronto con la geometria vera (`confronto_verita.png`).
  Lo spessore delle pareti viste da un lato solo e' dedotto, e il modello lo dice.
- Gallerie: `scripts/mondo_galleria.py` genera il mondo `galleria` (60 m in costruzione con difetti noti; NON e'
  in git, va generato prima di volarci: 2 s); `scripts/galleria.py <run>` fa la sviluppata degli scostamenti dalla
  sagoma di progetto, sovrascavi e sottoscavi con progressiva e volumi, sezioni (DXF, PNG, CSV) e convergenze, in
  `<run>/galleria/`.

Ogni run si archivia da sola in `risultati_prova/<data>_<ora>_<mondo>_...` (in git solo i
riassunti testuali). Le run lunghe vanno staccate con `setsid nohup`; prima di un `git pull`
nessuna simulazione deve essere in corso.

## Drone vero

Prima il collaudo (`ros2_ws/scripts/collaudo/LEGGIMI_COLLAUDO.md` e `PROCEDURA_PROVE_REALI.md`),
poi `run_reale_exploration.sh`. **Oggi non volare in esplorazione**: lo script lancia lo stack
senza pianificatore, finché quello nuovo non è stato provato in simulazione (`PIANO_EPIC_RL.md`,
fase 6). Lidar Mid-360S su 192.168.1.122, Jetson su 192.168.1.5 (profilo di rete `livox-mid360`).
