# Run sperimentale: voxel di FAST-LIO a 0.1 m

`filter_size_surf` e `filter_size_map` a 0.1 m invece di 0.2 (modifica temporanea di
`fast_lio/config/c2x_sim.yaml`, non riportata in `run.txt`). Volo di prova in office_small dalla
partenza 4.5,3.0. Risultato: FAST-LIO non sta dietro alle scansioni (ritardo della stima 0.16 s,
errore xy mediano 9.3 cm, imbardata 1.9 gradi) e l'inclinazione di ~0.35 gradi dell'ufficio resta.
Configurazione riportata a 0.2 m. Confronto: le run 1914, 1922, 1925, 1928 (stessa partenza, 0.2 m).
