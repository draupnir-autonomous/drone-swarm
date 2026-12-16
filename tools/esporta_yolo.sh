#!/bin/bash
# RETE PER IL RICONOSCIMENTO DEGLI OGGETTI (14 dicembre 2026): scarica i pesi ufficiali di YOLO11n
# (github.com/ultralytics/assets, 5.4 MB, 80 classi COCO) e li esporta in ONNX con ingresso 736 x 1280
# (alto x largo), il formato orizzontale della webcam TOALLIN (2560 x 1440, montata dritta dal 14
# dicembre 2026). Il 15 dicembre (scripts/portata_yolo.py, parco 1144): a 384 x 640 l'idrante si riconosceva
# nel 38% delle foto fra 5 e 10 m, a 736 x 1280 nel 100% (auto uguali), 48 ms sulla CPU del PC invece di 17;
# a piena risoluzione (1440 x 2560) le auto vicine si perdevano (troppo grandi per la rete) e 237 ms. Il risultato, modelli_oggetti/yolo11n.onnx (10 MB), lo usa
# scripts/rileva_oggetti.py --rilevatore onnx con onnxruntime (tools/setup_macchina.sh): sulla Jetson
# Orin Nano con TensorRT in FP16, accanto all'esplorazione.
#
# Serve un Python col pacchetto ultralytics (e PyTorch): sul PC l'ambiente dell'addestramento.
#   PYTHON_YOLO=~/.venv/drone_rl/bin/python tools/esporta_yolo.sh [modello] [alto] [largo]
# Licenza: i pesi YOLO11 di Ultralytics sono AGPL-3.0 (per un prodotto chiuso serve la licenza Enterprise).
set -euo pipefail
QUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CARTELLA="$(dirname "$QUI")/modelli_oggetti"
MODELLO="${1:-yolo11n}"
ALTO="${2:-736}"
LARGO="${3:-1280}"
PY="${PYTHON_YOLO:-python3}"
mkdir -p "$CARTELLA"
cd "$CARTELLA"
"$PY" - "$MODELLO" "$ALTO" "$LARGO" <<'EOF'
import sys
from ultralytics import YOLO
nome, alto, largo = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
m = YOLO(nome + '.pt')
f = m.export(format='onnx', imgsz=(alto, largo), opset=17, simplify=False, dynamic=False)
print(f'[esporta_yolo] {f}: {len(m.names)} classi, ingresso {alto} x {largo}')
EOF
