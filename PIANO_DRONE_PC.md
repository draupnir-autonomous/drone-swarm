# Drone e PC: il drone raccoglie, il PC produce

> Proposta del 15 dicembre 2026, su richiesta dell'utente: "fai comunicare il drone e questo computer in modo
> che il drone raccolga i dati e il computer produca tutti i risultati". Non scartare nessuna foto e nessun
> punto del lidar: la post-produzione la fa questo PC (pc-frasco: Ryzen 9 9950X, RTX 5070, 30 GB) a piena
> potenza. Da discutere con l'utente prima di comprare o installare qualcosa.

## Cosa resta a bordo (Jetson Orin Nano) e perche'

Il volo non deve mai dipendere dal collegamento: se il Wi-Fi cade, il drone finisce o interrompe la missione da
solo. Quindi a bordo restano FAST-LIO (stima della posa), EPIC (esplorazione), il ponte verso PX4, il
sorvegliante della missione e il riconoscimento degli oggetti, che serve in volo per decidere i giri
d'ispezione (YOLO11n 736 x 1280 con TensorRT). Tutto il resto si sposta sul PC.

## Cosa registra il drone: tutto, grezzo

Una sola registrazione MCAP (rosbag2), divisa in pezzi da 1 GB:

| dato | topic | quanto |
|---|---|---|
| lidar Mid-360S, tutti i punti | `/livox/lidar` (CustomMsg) | ~200 mila punti/s, ~5 MB/s |
| IMU del lidar | `/livox/imu` | 200 Hz, poco |
| webcam TOALLIN, tutti i fotogrammi | `/camera/image_raw/compressed` (MJPEG com'e', cattura_webcam.py) | 30 fps 2560x1440, 9-15 MB/s |
| infrarossi (se ci sono) | `/camera_ir/image_raw` | 30 fps 640x360 grigi, ~7 MB/s |
| stima di FAST-LIO, posa del corpo | `odom_world`, `/lio/odometry` | 10-50 Hz, poco |
| PX4 | assetto, posizione locale, batteria, stato | poco |
| missione | oggetti, ispezioni, mete del pianificatore | poco |

Totale ~20-30 MB/s: 10-18 GB per 10 minuti di volo. Serve un SSD NVMe sulla Jetson (almeno 256 GB, meglio
512 GB); la microSD non regge la scrittura. Le foto non si decodificano ne' si ricomprimono a bordo: i JPEG
della webcam vanno nel file come arrivano.

## In volo: un collegamento leggero

Sul Wi-Fi solo cio' che serve a seguire la missione, ~1 Mbit/s: posa e batteria (1-2 Hz), percentuale
esplorata e fotografata, oggetti trovati, un'anteprima della webcam a bassa risoluzione ogni 1-2 s e la mappa
a voxel grandi ogni 5 s. Con Zenoh (rmw_zenoh di ROS 2 Jazzy, o il ponte zenoh-ros2dds) invece di DDS: DDS in
multicast su un Wi-Fi che va e viene perde la scoperta dei nodi e intasa il canale con i messaggi grandi.
Il comando del volo resta a QGroundControl / MAVLink come oggi (sicurezza).

## Dopo il volo: i dati al PC, i risultati sul PC

1. Trasferimento automatico: appena il drone e' raggiungibile, la Jetson manda i pezzi MCAP al PC con rsync
   su SSH (riprende da dove si era fermato, controlla l'integrita'). Al campo il PC non c'e': con Tailscale
   (gia' attivo su questo PC) la Jetson lo raggiunge da qualunque rete, ma con l'hotspot del telefono 15 GB
   richiedono ~1 ora. Meglio: al rientro a casa, cavo Ethernet o Wi-Fi di casa (pochi minuti). Facoltativo:
   durante il volo i pezzi gia' chiusi partono subito quando il segnale c'e'.
2. Sul PC, da solo all'arrivo del volo (un servizio che guarda la cartella dei voli):
   - FAST-LIO di nuovo sui dati grezzi con TUTTI i punti (a bordo si diradano per stare nei tempi), poi la
     chiusura d'anello (raffina_mappa.py);
   - le pose di tutte le foto allo scatto, dalla traiettoria ricalcolata;
   - riconoscimento degli oggetti su tutte le foto a piena risoluzione e a due scale (736 x 1280 e
     1440 x 2560 sulla GPU), per trovare anche cio' che il drone non ha visto in volo;
   - le due mappe (nuvola con tutti i punti e superficie con texture da tutte le foto: mappe_finali.py) e i
     gemelli di tutti gli oggetti (gemello_digitale.py), coi video;
   - un riepilogo (copertura, tempi, oggetti) e una pagina da aprire nel browser.
3. I calcoli pesanti vanno spostati sulla GPU (oggi colorare 19 milioni di punti con 1500 foto richiede
   ~5 minuti sulla CPU; con tutte le 15 mila foto e tutti i punti grezzi sarebbero ore).

## Come provarlo senza drone

In simulazione lo stesso schema: la run registra i topic che registrerebbe il drone vero (lidar grezzo,
IMU, foto compresse come la webcam, odometria) e la pipeline del PC parte da quella registrazione, non dai
file di registra_mappa.py. Cosi' il percorso del drone vero si prova tutto prima di volare.

## Fasi

1. Registrazione completa in simulazione e pipeline del PC che parte dalla registrazione (criterio: stesse
   mappe e gemelli di oggi, senza usare registra_mappa.py).
2. Colorazione e texture sulla GPU (criterio: tutte le foto e tutti i punti in meno di 15 minuti a missione).
3. Servizio a terra che riceve e lavora da solo (criterio: copiare una cartella di volo fa partire tutto).
4. Jetson: SSD, registrazione MCAP a bordo, rsync verso il PC via Tailscale (criterio: un volo di prova a
   terra trasferito e lavorato senza intervento).
5. Collegamento leggero in volo con Zenoh (criterio: posizione, batteria e oggetti sul PC durante una
   missione di collaudo).

## Stato

**Fase 1, primo pezzo (15 dicembre 2026)**, provato su un volo corto nel parco (volo_prova, 170 s, run
`2026-12-15_1546_parco_lio_v1.0_s1` e la sua rifatta `_pc`):
- `BAG_COMPLETO=1` (run_multi_exploration.sh): registrazione in `<run>/volo/` della nuvola del lidar com'esce da
  Gazebo (l'equivalente di `/livox/lidar`), dell'IMU, delle foto JPEG, degli eventi e delle stime di bordo, piu'
  `volo.yaml`. Le foto le comprime `comprimi_camera.py` come la TOALLIN (qualita' 92, 15 ms a foto, nessuna persa
  su 6951) e in volo registratore e riconoscimento usano quelle, come sul drone. ~15 MB/s.
- `dal_volo.sh <run>`: rigioca la registrazione nella catena di bordo (adattatore, FAST-LIO, ponti di odometria e
  nuvole: `esplorazione.launch.py parte:=rigioco`; `registra_mappa.py --senza_ponte`) e fa mappe e gemelli in
  `<run>_pc`; `confronta_voli.py` confronta.
- Esito: JPEG identici byte per byte; 1682 scansioni su 1684 con la posizione del sensore entro 0.08 cm
  (mediana, 0.5 cm al massimo); pose delle foto entro 0.11 cm da quelle di bordo (mediana), e contro la verita'
  del simulatore 4.42 cm contro 4.45, senza l'errore di 60 cm che in volo aveva una ventina di foto (un buco
  dell'odometria di bordo a 141.7 s). Foto: 25 in meno all'inizio (FAST-LIO si inizializza sui primi dati della
  registrazione, a drone fermo) e 50 in piu' dove in volo il registratore ne aveva perse.
- Lezione: il rigioco vuole lo stesso profilo di Fast DDS delle missioni (`fastdds_profilo.xml`); senza, le
  scansioni (~1 MB) passavano su UDP a frammenti e FAST-LIO ne perdeva un quarto.
- Da fare: una missione intera con oggetti, per confrontare anche mappe e gemelli; poi le fasi 2-5.

## Da decidere con l'utente

- SSD per la Jetson (modello e capacita').
- Al campo: hotspot del telefono, un router Wi-Fi da campo, o solo trasferimento a casa?
- Tailscale anche sulla Jetson (account dell'utente).
- Licenze: YOLO11 e' AGPL-3.0 (per un prodotto chiuso serve la licenza Enterprise di Ultralytics).
