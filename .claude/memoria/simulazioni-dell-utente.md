---
name: simulazioni-dell-utente
description: "L'utente lancia simulazioni da solo da un terminale esterno: prima di ogni missione controllare che non ce ne sia una aperta (anche finita, in attesa di Ctrl+C); il preflight di run_multi la chiude"
metadata:
  type: feedback
---

Il 10 dicembre 2026 alle 18:22 una missione lanciata da Claude ha chiuso la sessione dell'utente: la
sua run (2026-12-10_1809, lanciata col comando che Claude gli aveva dato) era finita e archiviata,
ma lo script restava aperto in attesa di Ctrl+C con Gazebo (GUI) e il visualizzatore della mappa; il
preflight di `run_multi_exploration.sh` ha trovato "21 processi residui" e li ha uccisi. Il controllo
`ps ... | grep run_multi` c'era, ma nello STESSO comando che lanciava la missione: l'uscita non e'
stata letta prima di partire.

L'utente lavora in DESKTOP REMOTO (xrdp, sessione su :10): i programmi grafici non hanno la scheda
video (Mesa software), il browser non ha WebGL (il visore 3D mostra la vista fissa), Gazebo con GUI va
in software. La GPU si usa solo senza schermo (Vulkan/EGL: Open3D OffscreenRenderer, Gazebo headless,
scripts/video_nuvola.py). Per guardare la 3D: dal computer da cui si collega, il video, o CloudCompare con VirtualGL (vedi [[postproduzione-mappe]]).

**Why:** l'utente usa il simulatore in parallelo a Claude, da un terminale fuori dall'app (il pannello
Terminal dell'app e' chiuso, read_terminal non lo vede); una sessione finita ma aperta e' ancora sua.

**How to apply:** prima di ogni missione, in un comando A PARTE, `ps -eo cmd | grep -E
"^/bin/bash ./scripts/(run_multi|serie)|gz sim" | grep -v grep`; se c'e' qualcosa che non ho lanciato
io (unita' systemd mie: `systemctl --user list-units 'voli-*'`), non lanciare: aspettare che finisca o
chiedere all'utente. Lo stesso vale per build e modifiche a script e modello del drone (una run in
corso li legge). Vedi [[esplorazione-epic-rl]].
