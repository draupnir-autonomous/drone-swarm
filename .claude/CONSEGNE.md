# Passaggio di consegne

> **Aggiornato:** 2026-12-10 20:30 · **macchina:** pc-frasco (`ms-7e59`, x86_64, Ryzen 9 9950X, RTX 5070
> 12 GB, 30 GB RAM) · **cartella:** `~/Documents/Drone_AI_30-11-2026` · **ramo:** `esplorazione-epic-rl`
> (primo commit e push la sera del 10 dic, sopra `ecef36d` = tag `c2x-explorer-finale`)
> Lo riscrive Claude con `/consegne` a fine lavoro e lo legge con `/riprendi`. Resta sotto ~120 righe.

## Obiettivo in corso
Rifondare l'esplorazione (`PIANO_EPIC_RL.md`): EPIC su ROS2 col Mid-360 a 45°, più veloce e leggera,
ogni angolo visitato e fotografato (foto% altissima), tutto sulla Jetson Orin Nano, mappe "da Elios 3".
Richieste del 10 dic sera: webcam vera TOALLIN, meno strada ripetuta, presentazione 3D accattivante e
post-produzione su un PC potente con tutti i dati della run; poi LingBot-Map per i risultati, voxel da
0.5 cm invece di 2, un programma che usi la GPU per guardare la mappa. Fine giornata: "salvati tutto e
bloccati per riprendere domani".

## Dove eravamo rimasti
- Fasi 0-3 fatte (memoria `esplorazione-epic-rl.md`, `ros2_ws/src/esploratore/PROVENIENZA.md` 1-46).
  Riferimento cubicle_office: run `2026-12-10_1823` (webcam verticale) 310 s, 99.6% colorato, 0 urti;
  serie 1831-1904 (orizzonte 60/16) 293-374 s, 99-100%, 0 urti, strada 374-493 m.
- 3-9 dic: volo veloce (VEL_MAX 2, MaxTiltAngle 0.2), impegno sulla meta, quota dal suolo
  (VOLO_SUOLO=1.3 di serie), pavimento piatto di FAST-LIO (solo al chiuso), foto 100% a quota unica,
  crash e blocchi corretti, chiusura d'anello dopo il volo (RAFFINA=1, sperimentale).
- 10 dic, Jetson: OMP passivo, profilo JETSON=1, emulazione per thread (`scripts/emula_jetson.sh`);
  giro globale in un thread suo e a fasi (GIRO_FILO=1 di serie): attesa del thread principale da 244 a
  22-31 ms sul PC, da 659 a 60-99 ms sulla Jetson emulata.
- 10 dic, webcam TOALLIN 2K (84×54°) nel modello, montata in verticale (1440×2560): meglio che dritta.
  Orizzonte del giro 60/16: strada −14%, strada ripetuta da 32-36% a 16-23%.
- 10 dic, post-produzione: POSTPRODUZIONE=1 di serie (`<run>/grezzi/`, ~1 GB a run),
  `scripts/postproduzione.py` (14.5 M punti colorati), visore three.js pubblicato
  (https://claude.ai/artifact/L164YXKCVkDxymRNvYKXbW, run 1823), `scripts/video_nuvola.py` (volo.mp4).
  L'utente non vede il 3D: lavora in xrdp, senza GPU né WebGL nella sessione.
- 10 dic sera: valutati LingBot-Map (solo immagini, niente pose, ~512×288, CC BY-NC, pesi 4.63 GB:
  utile solo come complemento) e i voxel da 0.5 cm (geometria no: rumore lidar 1-3 cm; colore sì):
  memoria `postproduzione-mappe.md`. Proposti CloudCompare + VirtualGL (comandi in LEGGIMI).
- 10 dic sera: run nel parco `2026-12-10_2006` (per avere foto con texture: è l'unico mondo che ne ha)
  CADUTA a 154.5 s: quota che oscilla fra 1.74 e 2.56 m con riferimento fermo a 1.75 e velocità del
  riferimento fino a +1.2 m/s verso l'alto, poi ribaltamento vicino a pino_1/area_giochi. Dettagli in
  memoria ("10 dic notte"); proposta all'utente come sessione a parte (chip "Indaga la caduta...").
- Prova 0.5 cm (`scripts/confronto_voxel_fine.py`, parco, fotogramma 282,
  `risultati_prova/2026-12-10_voxel_fine/LEGGIMI.txt`): superficie piena, ma colori sbavati e mappa
  ruotata di ~10° rispetto alla foto, scattata a 83-97°/s d'imbardata: probabile sfasamento di ~0.1 s
  fra foto e posa (`cam_ritardo` 0). Vale per tutte le mappe colorate.

## Prossimi passi
1. Chiedere all'utente le risposte in sospeso: (a) permesso di scaricare LingBot-Map in
   `~/.venv/lingbot` (pesi `model.safetensors` 4.63 GB da Hugging Face
   robbyant/lingbot-map-v2-base-streaming, codice da GitHub Robbyant/lingbot-map-v2, FlashInfer 0.7.7
   da PyPI ~0.6 GB con le dipendenze; PyTorch 2.11 cu128 riusato da `~/.venv/drone_rl`); (b) se ha
   installato CloudCompare e VirtualGL e se `vglrun -d /dev/dri/card1 /opt/VirtualGL/bin/glxspheres64`
   dice NVIDIA.
2. Caduta nel parco (run 2006): trovare la causa (ponte dei comandi: `anticipoAlPavimento` toglie
   solo le componenti verso il basso; VOLO_SUOLO sopra la piattaforma dei giochi?), proporre la
   correzione, 2-3 run nel parco. Fino ad allora il parco non è affidabile per raccogliere dati.
3. Sfasamento foto-posa: misurarlo (foto vicine fra loro, o foto contro mappa in imbardata veloce) e
   tarare `cam_ritardo`, oppure non usare per il colore le foto in rotazione veloce; poi rifare
   `postproduzione.py` e la prova 0.5 cm.
4. Prodotto fine: superficie con texture dalle foto (~0.5 cm per pixel) invece di ~100 M punti.
5. Ancora aperti: fine del giro vicino a casa (trucco "2e3 − 0.2·dist" in planGlobalPath), mete foto
   (~3 min a missione), FAST-LIO sulla Jetson vera (tempi per scansione), ricostruzione delle rampe da
   15 minuti da capire.
6. Fase 4 (rete ad attenzione, `addestramento/`): ferma dal 2-3 dic (pesi di prova in
   `ros2_ws/src/esploratore/modelli/politica_mete.bin`).

## Attenzione
- **Non volare col drone vero in esplorazione**: EPIC è provato solo in simulazione, la caduta nel
  parco è aperta e sul drone vero il Mid-360 è ancora dritto.
- L'utente lancia simulazioni da un terminale esterno: prima di ogni missione, in un comando A PARTE,
  `ps -eo cmd | grep -E "^/bin/bash ./scripts/(run_multi|serie)|gz sim" | grep -v grep` e
  `systemctl --user list-units 'voli-*'`; il preflight chiude anche una sessione finita ma aperta.
- Missioni e lavori pesanti con `systemd-run --user --unit=voli-<nome> --collect --same-dir
  --property=MemoryMax=...` (memoria, LAVORI PESANTI); `pgrep -f`/`pkill -f` trovano la shell di Claude.
- Il preflight rifiuta le run se un .cpp/.h/.hpp/.yaml è più recente di `install/setup.bash`:
  ricompilare, mai aggirarlo. Mai modificare script con una run in corso.
- In git solo i riassunti di `risultati_prova/`; i blocchi del visore (`visore/punti_*.txt`, ~10 MB
  l'uno) sono esclusi da `.gitignore`.
- Su questa cartella la memoria automatica non punta a `.claude/memoria/` e manca `CLAUDE.local.md`:
  proporre `bash tools/claude/configura_claude.sh`.
- Dal vecchio stack: limiti fissi del sorvegliante (`sorveglia_missione.py`) da correggere prima di un
  volo all'aperto; nessun radiocomando; batteria stimata male da PX4.
- numpy 2 in `~/.local` rompe lo scipy di sistema (in `addestramento/` niente scipy). Open3D 0.20 è nel
  Python di sistema; PyTorch 2.11 cu128 in `~/.venv/drone_rl`.

## Stato della macchina che ha scritto queste consegne
- Nessuna simulazione né lavoro in corso.
- Solo qui (non in git): grezzi e post-produzione delle run del 10 dic
  (`risultati_prova/2026-12-10_1823_*`: grezzi 1.1 GB, `postproduzione/` con nuvola_completa.ply
  233 MB, visore, volo.mp4; `2026-12-10_2006_parco_*/grezzi` 1.1 GB), immagini della prova 0.5 cm
  (`risultati_prova/2026-12-10_voxel_fine/`), ulg e mappe delle run dal 1 al 10 dic.
- Build x86_64 delle 19:12 aggiornata (dopo sono cambiati solo script Python e il lancio, collegati
  con --symlink-install: non serve ricompilare).
