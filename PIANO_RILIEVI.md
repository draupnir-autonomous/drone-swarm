# Rilievi col drone: dalla nuvola al modello (cantieri, gallerie, industrie, dighe)

> Richiesta dell'utente del 16 dicembre 2026: "il mio scopo è mandare il drone in un cantiere o in industrie e
> fare dei rilievi per avere l'output che ottengono loro [Moving Atoms]; non è obbligatorio Revit, ma la cosa
> che fanno la vorrei implementare anche io. Prendi in considerazione cantieri, gallerie, industrie, dighe".

## Cosa fa Moving Atoms e cosa replichiamo

Moving Atoms (Y Combinator, estate 2026, movingatoms.ai) riceve la nuvola di punti di un rilievo laser (E57,
LAS, PLY...) e in ~48 ore, con un suo agente e una revisione umana, restituisce:
- un modello a oggetti (Revit, IFC4, DWG): pareti, solai, pilastri, travi, tubazioni, apparecchiature come
  oggetti con misure, non mesh; livello di dettaglio LOD 200-500 a scelta;
- la mappa di calore degli scostamenti fra modello e nuvola (es. "98.8% dei punti entro 25 mm dal modello");
- piante e sezioni, computi delle quantità, confronto col progetto elemento per elemento in mm;
- note di revisione: copertura del rilievo e parti dedotte.

Da noi tutto in automatico, sul PC, subito dopo il volo (`dal_volo.sh`, PIANO_DRONE_PC.md), in formati aperti:
IFC4 (lo apre Revit e ogni programma BIM), DXF (lo apre AutoCAD), GLB/OBJ, PLY, CSV. In piu' di loro: le foto
del drone (texture, fessure e degrado), la ripetizione dei rilievi (confronto fra date), il rilievo autonomo.

## Il nucleo comune (tutti gli ambienti)

1. Nuvola precisa e registrata: FAST-LIO + chiusura d'anello (raffina_mappa.py) + nuvola_precisa.py (mediana
   0.3-0.5 cm dalla geometria vera in cubicle_office).
2. Primitive: piani (pareti, solai, coperture), cilindri (tubi, pilastri tondi, serbatoi), profili lungo un
   asse (gallerie, travi), scatole (pilastri, apparecchiature); quel che resta: mesh.
3. Elementi: le primitive diventano oggetti con un tipo e misure (parete: asse, spessore, altezza; tubo: asse
   e diametro...); dove si vede un lato solo lo spessore e' DEDOTTO e lo si dice.
4. Uscite: modello IFC4 (oggetti con proprieta': misure, scostamento, dedotto), DXF di piante e sezioni, mappa
   di calore degli scostamenti (PLY e immagini, % di punti entro 1 / 2.5 / 5 cm, per elemento), computo
   (CSV: quantita', lunghezze, aree, volumi), rapporto (copertura, parti dedotte, precisione).
5. In simulazione la verita' del mondo (rel_mondo.sdf) misura tutto: elementi ritrovati, errori di misura.

## Per ambiente

| ambiente | cosa si consegna | cosa serve in volo |
|---|---|---|
| **cantieri** | as-built a oggetti; avanzamento contro il progetto (IFC di progetto: elementi fatti, mancanti, fuori tolleranza); volumi di scavi e cumuli (sterri e riporti); planarita' e quote dei solai, verticalita' di pilastri e pareti; ortofoto | aperto e strutture; GPS possibile all'aperto |
| **gallerie** | asse; sezioni ogni 1-5 m contro la sagoma di progetto; sovrascavo e sottoscavo con i volumi; convergenze fra due rilievi; sviluppata del rivestimento (foto "srotolate": fessure, infiltrazioni) | lunghe, strette e buie: FAST-LIO rischia di scivolare lungo l'asse dove la galleria e' tutta uguale; illuminatore e infrarossi |
| **industrie** | tubazioni (asse, diametro, DN), rack, carpenteria (profili IPE/HEA), serbatoi (diametro, altezza, verticalita'), apparecchiature come oggetti generici; interferenze | ostacoli sottili (tubi piccoli, cavi): margini e velocita' |
| **dighe** | ortomosaico del paramento a pochi mm/pixel (fessure, distacchi, efflorescenze); scostamenti dal modello di riferimento e spostamenti fra rilievi in mm; coronamento, sfioratori, gallerie d'ispezione (come le gallerie) | volo parallelo a una parete alta decine di metri a distanza costante (nuova modalita' "facciata") |

## Fasi (ognuna chiusa da una misura)

- **R1 - nucleo, edifici** (cubicle_office: 240 pareti vere di misure note): pareti (coppie di facce
  parallele), pavimento, pilastri; IFC4, DXF della pianta, mappa degli scostamenti, computo, rapporto.
  Criteri: impronta delle pareti vere ritrovata >= 95%, spessore entro 2 cm, >= 95% dei punti delle superfici
  modellate entro 25 mm; l'IFC si apre in un visore.
- **R2 - gallerie**: mondo `galleria` (100 m, sezione policentrica, conci e giunti, nicchie, cavi; sovrascavi e
  sottoscavi voluti), asse, sezioni DXF, sovra/sottoscavo, sviluppata con le foto. Criterio: difetti voluti
  ritrovati (posizione entro 0.5 m, entita' entro 1 cm).
- **R3 - industrie**: mondo `impianto` (rack di tubi di diametri diversi, serbatoi, telaio in acciaio,
  apparecchiature); cilindri e profili. Criterio: >= 90% della lunghezza dei tubi, diametro entro 5 mm.
- **R4 - cantieri**: mondo `cantiere` (telaio in c.a. a meta', scavo, cumuli); confronto con l'IFC di progetto
  e volumi. Criterio: volumi entro 2%, elementi fatti/mancanti giusti.
- **R5 - dighe**: mondo `diga` (paramento 60 x 30 m con giunti e fessure nella texture) e volo di facciata;
  ortomosaico, fessure, scostamenti. Criterio: fessure volute ritrovate.
- **R6 - confronto fra rilievi** (tutti): spostamenti voluti di 1-3 cm ritrovati.

## Librerie

Subito, senza scaricare nulla: Open3D 0.20 (piani, distanze, raggi), numpy, scipy; IFC4 e DXF scritti dal
programma. Da chiedere all'utente: IfcOpenShell (LGPL: verifica degli IFC e conversione in GLB), ezdxf (MIT),
shapely (BSD) per le geometrie 2D.

## Stato

- 16 dicembre 2026: piano scritto, R1 avviata: `ros2_ws/scripts/rilievo.py <run>` (con `rilievo_ifc.py` e
  `rilievo_dxf.py`), 37 s sul PC. Prova su cubicle_office (run 2026-12-11_1116, 54.5 milioni di punti raffinati):
  300 pareti (356 m), 5 pilastri, pavimento e soffitto; IFC4 coerente (8312 entita', nessun riferimento rotto;
  da verificare in un visore). Spessore fra due facce per 17 pareti, dalla testata per 171, dedotto (20 cm) per le
  altre. Contro la verita': impronta delle pareti vere ritrovata 89.4% dove il lidar e' arrivato, impronta del
  modello giusta 79.7% (il resto: intercapedini fra pareti doppie che il lidar non vede, spessori dedotti),
  errore di spessore -1.2 cm mediano, di altezza -0.8 cm; punti entro 2.5 cm dal modello 91.3%, entro 5 cm 99.0%
  (mediana 8 mm: rumore del lidar simulato ~1 cm e deriva residua: il pavimento lungo 30 m non e' piano nella
  nuvola). Criteri di R1 non ancora raggiunti: 95% di impronta e di punti entro 25 mm.
  Lezioni: normali a 8 cm di raggio (a 6 cm il rumore dava direzioni finte a +-9 gradi); facce solo dove almeno
  un quarto dell'altezza ha punti (punti radi allineati facevano pareti di 9 m); scipy di sistema non si importa
  (numpy 2 in ~/.local). Le pareti "diagonali" di cubicle_office sono scalette di blocchi 0.8 x 0.2: il modello
  le rende a gradini, come sono.
- 16-19 dicembre 2026, R2 avviata: `mondo_galleria.py` (galleria 60 x 6 x 5 m con 5 difetti, 2 nicchie, giunti,
  fessure, luci; verita' in worlds/galleria/verita.json; collisione in STL: con l'OBJ Gazebo andava in crash) e
  `galleria.py` (sviluppata, difetti, sezioni, convergenze, volumi, confronto col vero). Sulla nuvola sintetica con
  1 cm di rumore ritrova tutti i difetti (posizione entro 0.3 m, ampiezza entro 1.5 cm) e le nicchie. Manca il volo
  vero nella galleria simulata. IfcOpenShell (0.9) valida gli IFC di rilievo.py senza errori.
