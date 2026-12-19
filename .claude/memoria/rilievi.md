---
name: rilievi
description: "obiettivo dell'utente dal 16 dic 2026 - rilievi col drone in cantieri, gallerie, industrie, dighe con l'output di Moving Atoms (scan to BIM); PIANO_RILIEVI.md, rilievo.py (R1), mondo e analisi della galleria (R2), lezioni"
metadata:
  node_type: memory
  type: project
  originSessionId: a2d3a687-8e4f-4885-8e43-28b1fcad6e94
  modified: 2026-12-19T10:31:45.409Z
---

L'utente (16 dic 2026): "il mio scopo e' mandare il drone in un cantiere o in industrie e fare dei rilievi per
avere l'output che ottengono loro [Moving Atoms: nuvola -> modello Revit/IFC/DWG a oggetti, mappa di calore
degli scostamenti, piante/sezioni, computi]; non obbligatorio in Revit; considera cantieri, gallerie, industrie,
dighe". Piano con fasi R1-R6 e criteri: PIANO_RILIEVI.md.

- R1 (nucleo, edifici, 16 dic): ros2_ws/scripts/rilievo.py <run> -> <run>/rilievo/ (modello.ifc,
  modello_scostamenti.ifc, modello.ply, pianta.dxf/png, scostamenti, computo.csv, elementi.json, rapporto.md,
  riepilogo.json, confronto_verita.png). IFC4 e DXF scritti a mano (rilievo_ifc.py, rilievo_dxf.py): IfcOpenShell
  0.9 li valida senza errori (anche le regole EXPRESS), ezdxf audit 0 errori. Pareti = facce verticali affacciate
  (normali orientate con 'direzioni' di punti.npz = sensore - punto); spessore da due facce, dalla testata o
  dedotto (min misurato ricorrente, <= 25 cm). cubicle_office 1116: impronta vera ritrovata 89.4% dove visto,
  modello giusto 79.7%, spessore -1.2 cm, 99.0% dei punti entro 5 cm, 91.3% entro 2.5 cm, 37 s.
- R2 (galleria, 16-19 dic): mondo_galleria.py (mondo generato, NON in git: rigenerarlo) + galleria.py +
  sviluppata_foto.py (GPU). Volo nella galleria liscia: FAST-LIO perde l'asse, il drone esce e vola via (controllo
  di salute muto). Con rugosita' e impianti (run 2026-12-19_1055): stima entro 3-7 cm, 5/5 difetti ritrovati, nicchie
  2/2. Quote riferite al pavimento (deriva in quota della nuvola fino a -8.6 cm). Texture del rivestimento nelle
  foto: corretta (materiali PBR) ma non ancora verificata in volo; la chiave quasi mai fotografata.
- Lezioni: normali a 8 cm di raggio (a 6 cm il rumore dava direzioni finte a +-9 gradi); una faccia vale solo
  dove almeno un quarto dell'altezza ha punti (punti radi allineati facevano pareti di 9 m); le pareti
  "diagonali" di cubicle_office sono scalette di blocchi 0.8 x 0.2; le pareti doppie del mondo sono 40 cm (e 60
  con l'intercapedine, che il lidar non vede). Gazebo: collisioni da mesh solo in STL (OBJ senza materiale ->
  segfault in DART/ODE); texture delle mesh solo come materiale PBR nell'SDF (dal .mtl usciva bianco). Librerie in ~/.local: ifcopenshell, ezdxf, shapely (pip --user --break-system-packages).

**Why:** e' lo scopo commerciale del drone (vedi anche [[drone-pc]]: il PC fa la post-produzione).
**How to apply:** proporre lavoro seguendo le fasi di PIANO_RILIEVI.md; misurare sempre contro la verita'
del mondo simulato; vedi [[postproduzione-mappe]] per la nuvola precisa che e' l'ingresso.
