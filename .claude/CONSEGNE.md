# Passaggio di consegne

> **Aggiornato:** 2026-12-11 12:15 · **macchina:** pc-frasco (`ms-7e59`, x86_64, Ryzen 9 9950X, RTX 5070
> 12 GB, 30 GB RAM) · **cartella:** `~/Documents/Drone_AI_30-11-2026` · **ramo:** `lavoro-2026-12-11`
> (chiesto dall'utente l'11 dic: TUTTO il lavoro dal 7 nov; il vecchio ramo `esplorazione-epic-rl`, gia'
> tutto qui dentro, e' stato cancellato da GitHub; `main` resta al 22 nov e non si tocca)
> Lo riscrive Claude con `/consegne` a fine lavoro e lo legge con `/riprendi`. Resta sotto ~120 righe.

## Obiettivo in corso
Rifondare l'esplorazione (`PIANO_EPIC_RL.md`, EPIC su ROS2, Mid-360 a 45°) e, dall'11 dic, le MAPPE
3D del risultato. Parole dell'utente: "una scansione intera nella mappa del parco e alla fine, in post
produzione, la nuvola di punti densa e la mappa con texture, che deve assolutamente migliorare; trova e
usa una libreria stato dell'arte per la creazione di mappe 3D. Il risultato dell'esplorazione devono
essere quelle due mappe". Prima: "una mappa nuvola di punti estremamente precisa" (stile Elios 3).

## Dove eravamo rimasti (11 dic)
- **Sfasamento foto-posa corretto**: ogni foto aveva la posa del drone di 100 ms prima (odom_world
  arriva ~20 ms dopo e a 10 Hz; registra_mappa.py prendeva l'ultima). Ora `--odom_ritardo 0.02`
  (aspetta e interpola); le run vecchie le riallinea `ricostruisci_mappa.pose_allo_scatto`. Imbardata
  delle foto contro la verita': 3.8-5.1 -> 0.23 gradi (run 1009). Misura: `scripts/ritardo_foto.py`.
  Resoconto: `risultati_prova/2026-12-11_sfasamento_foto/LEGGIMI.txt`.
- **Superficie con texture** (`superficie_texture.py`, `anteprime_texture.py`; `video_nuvola.py --modo
  texture`): parco 2006 a 3.9 mm per pixel, molto meglio del colore per vertice; limiti: chiome
  (cielo proiettato), grigio dove la webcam non ha visto. `risultati_prova/2026-12-11_superficie_texture/`.
- **Nuvola precisa** (`raffina_mappa.py` grafo gdl 4 + `nuvola_precisa.py`, immagini `vista_nuvola.py`):
  cubicle 1823 mediana 0.48 cm, p95 1.72 (prima 1.20 / 4.18). **Densa a 5 mm** (nuova opzione
  `SCANSIONI_VOXEL=0.005` in run_multi): run 1116, 54.5 M punti, 0.34 / 2.16 cm.
  `risultati_prova/2026-12-11_nuvola_precisa/LEGGIMI.txt`. raffina_mappa ora corregge anche p_corpo/q_corpo.
- **CloudCompare 2.11.3 + VirtualGL 3.1.5** installati senza sudo in `~/.local` (vedi CLAUDE.local.md):
  `CloudCompare <file>` disegna con la RTX 5070 anche nel desktop remoto.
- **Parco completo, run `2026-12-11_1144_parco_lio_v1.5`** (VOLO_SUOLO=0, VEL_MAX 1.5, IMBARDATA_MAX 1.0,
  SCANSIONI_VOXEL 0.005): 373 s, 0 urti (riassunto_missioni.py), 84% colorato, 1123 foto. Raffinata
  (deriva 3.8 cm mediana, fino a 12) e `postproduzione/nuvola_precisa_5mm.ply` FATTA: 46.4 M punti
  (54% proiettati: alberi e cespugli non sono piani).
- **Caduta nel parco (run 2006)**: causa trovata (suolo preso dal fondo del tubo dei giochi + tetto del
  ponte che lascia passare l'anticipo verso l'alto), correzione APPROVATA dall'utente ma NON scritta
  (la sessione che se ne occupava si e' fermata): dettagli in memoria `esplorazione-epic-rl.md`.

## Prossimi passi
1. **Superficie del parco dalla nuvola precisa**: `superficie_densa.py` e' andato in OOM (32.5 M punti
   a 1 cm, Poisson depth 12, 24 GB). Rifare con `--voxel 0.025` (o 0.03) e/o `--depth 11`:
   `python3 scripts/superficie_densa.py ../risultati_prova/2026-12-11_1144_parco_lio_v1.5/postproduzione/nuvola_precisa_5mm.ply
   ../risultati_prova/2026-12-11_1144_parco_lio_v1.5/grezzi/raffinata/fotogrammi/pose.json <uscita.ply> --voxel 0.025`
   (con systemd-run MemoryMax=24G).
2. Colori delle foto sulla nuvola densa: `colora_nuvola.py <run> <nuvola> <run>/grezzi/raffinata/fotogrammi
   <superficie> <uscita>`.
3. **Texture con una libreria stato dell'arte: DECISIONE DELL'UTENTE IN SOSPESO.** Scelta OpenMVS 2.4.0
   (TextureMesh: scelta delle viste con MRF e livellamento delle cuciture; AGPL-3.0). Lo zip ufficiale
   (OpenMVS_Ubuntu_x64.zip, 165 MB, github.com/cdcseacave/openMVS release v2.4.0) era nello scratchpad
   (si perde al riavvio): l'estrazione/avvio dei binari e' stata BLOCCATA dal classificatore dei permessi
   ("Undermining Oversight"): serve la conferma dell'utente o una sua regola di permesso; non aggirarlo.
   Ripiego: Open3D (superficie nuova + superficie_texture.py).
4. Le due mappe finali del parco: immagini (vista_nuvola, anteprime_texture), video, .bin per CloudCompare;
   poi un comando unico di post-produzione che le fa da sole a fine run.
5. Scrivere la correzione della caduta (ponte + suoloCella), compilare, 3 run nel parco + 1 rampe.
6. **Jetson** (l'utente vuole farci girare tutto): `git fetch origin && git switch lavoro-2026-12-11`,
   `bash tools/setup_macchina.sh --dipendenze` (ora anche pyulog, Pillow, matplotlib) e `--compila`. EPIC
   (`esploratore`) non e' mai stato compilato su aarch64: niente codice SSE/AVX ne' -march nel
   workspace; il profilo JETSON=1 e' di serie su aarch64. Poi una missione corta e i tempi per scansione.
7. In sospeso da prima: LingBot-Map (permesso di scaricare), fine del giro vicino a casa, FAST-LIO sulla
   Jetson vera, ricostruzione delle rampe da 15 minuti.

## Attenzione
- **Non volare col drone vero in esplorazione.** Il parco in simulazione solo con VOLO_SUOLO=0 e
  VEL_MAX <= 1.5 finche' la correzione della caduta non c'e'; "crash rilevati" di run.txt non vede le
  cadute: riassunto_missioni.py.
- Prima di ogni missione, in un comando A PARTE: `ps -eo cmd | grep -E "^/bin/bash ./scripts/(run_multi|serie)|gz sim" | grep -v grep`
  e `systemctl --user list-units 'voli-*'` (l'utente e altre sessioni Claude lanciano simulazioni).
- Lavori pesanti con `systemd-run --user --unit=... --collect --same-dir --property=MemoryMax=...`; con
  `--wait --pipe` l'uscita di programmi lunghi a volte si perde: per le misure lanciare diretto.
- Il preflight rifiuta le run se un .cpp/.h/.hpp/.yaml e' piu' recente di `install/setup.bash`.
- Open3D fuori schermo: un solo renderer per processo o tutti vivi fino a os._exit; oltre 2-3 M punti da'
  nero (per le nuvole: vista_nuvola.py). OpenCV non si importa in Python (numpy 2 in ~/.local).
- In git solo i riassunti di `risultati_prova/` (i blocchi del visore sono esclusi da .gitignore).

## Stato della macchina che ha scritto queste consegne
- Nessuna simulazione ne' lavoro in corso.
- Solo qui (non in git): grezzi e post-produzione delle run del 10-11 dic (nuvole .ply/.bin fino a 1.3 GB,
  superfici con texture, video, immagini), CloudCompare e VirtualGL in ~/.local/opt.
