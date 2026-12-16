# Rilievo di 2026-12-11_1116_cubicle_office_lio_v2.0

- Nuvola: 54541609 punti del lidar (grezzi/raffinata/punti.npz), elementi cercati a 2 cm.
- Elementi: 300 pareti (355.55 m), 5 pilastri, 2 solai. Spessore misurato fra le due facce per 17 elementi, dalla testata per 171; per gli altri (visti da un lato solo) DEDOTTO: 20.0 cm.
- Scostamenti dal modello (8000000 punti): 99.8% dei punti a meno di 10 cm da un elemento; di questi 58.9% entro 1 cm, 91.3% entro 2.5 cm, 99.0% entro 5 cm (mediana 8.1 mm). Il resto (arredi, oggetti, punti fuori dalla struttura) non e' modellato.
- Contro la geometria vera del mondo simulato: impronta delle pareti vere ritrovata 59.7% (89.4% dove il lidar e' arrivato), impronta del modello giusta 79.7%; errore di spessore -1.24 cm (mediana), di altezza -0.79 cm.

File: modello.ifc, modello_scostamenti.ifc, modello.ply, pianta.dxf, pianta.png, scostamenti.ply, scostamenti_a.png, modello_a.png, modello_scostamenti_a.png, scostamenti_b.png, modello_b.png, modello_scostamenti_b.png, confronto_verita.png, computo.csv, elementi.json
