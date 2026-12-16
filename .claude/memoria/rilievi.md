---
name: rilievi
description: "16 dic 2026 - obiettivo dell'utente: rilievi col drone in cantieri, gallerie, industrie, dighe con l'output di Moving Atoms (scan to BIM); PIANO_RILIEVI.md, rilievo.py (fase R1) e risultati sull'ufficio"
metadata:
  node_type: memory
  type: project
  originSessionId: a2d3a687-8e4f-4885-8e43-28b1fcad6e94
  modified: 2026-12-16T10:39:54.490Z
---

L'utente (16 dic 2026): "il mio scopo e' mandare il drone in un cantiere o in industrie e fare dei rilievi per
avere l'output che ottengono loro [Moving Atoms: nuvola -> modello Revit/IFC/DWG a oggetti, mappa di calore
degli scostamenti, piante/sezioni, computi]; non obbligatorio in Revit; considera cantieri, gallerie, industrie,
dighe". Piano con fasi R1-R6 e criteri: PIANO_RILIEVI.md.

- R1 (nucleo, edifici) fatta il 16 dic: ros2_ws/scripts/rilievo.py <run> -> <run>/rilievo/ (modello.ifc,
  modello_scostamenti.ifc, modello.ply, pianta.dxf/png, scostamenti, computo.csv, elementi.json, rapporto.md,
  riepilogo.json, confronto_verita.png). IFC4 e DXF scritti a mano (rilievo_ifc.py, rilievo_dxf.py). Pareti =
  facce verticali affacciate (normali orientate con 'direzioni' di punti.npz = sensore - punto); spessore da
  due facce, dalla testata o dedotto (min misurato ricorrente, <= 25 cm).
- Risultato cubicle_office (run 2026-12-11_1116): impronta vera ritrovata 89.4% dove visto, modello giusto
  79.7%, spessore -1.2 cm, 99.0% dei punti entro 5 cm, 91.3% entro 2.5 cm, 37 s.
- In sospeso: permesso di scaricare IfcOpenShell 0.9.0.post1 (~55 MB, LGPL) e ezdxf 1.4.5 (6.2 MB, MIT) per
  verificare IFC/DXF; mondi di prova galleria, impianto, cantiere, diga da fare (R2-R5).

**Why:** e' lo scopo commerciale del drone (vedi anche [[drone-pc]]: il PC fa la post-produzione).
**How to apply:** proporre lavoro seguendo le fasi di PIANO_RILIEVI.md; misurare sempre contro la verita'
del mondo simulato; vedi [[postproduzione-mappe]] per la nuvola precisa che e' l'ingresso.
