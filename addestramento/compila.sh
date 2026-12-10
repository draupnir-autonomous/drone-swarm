#!/bin/bash
# Compila il nucleo dell'ambiente di addestramento (nucleo/nucleo.cpp) come modulo Python per QUESTA
# macchina (x86_64 o aarch64): addestramento/build/nucleo_esplorazione<estensione>. Serve pybind11
# (python3-pybind11 di Ubuntu o pip). La cartella build/ non si versiona.
set -e
QUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${PYTHON:-python3}"
mkdir -p "$QUI/build"
USCITA="$QUI/build/nucleo_esplorazione$("$PY" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
c++ -O3 -march=native -std=c++17 -shared -fPIC -fvisibility=hidden -fopenmp -Wall \
    $("$PY" -m pybind11 --includes) "$QUI/nucleo/nucleo.cpp" -o "$USCITA"
echo "compilato: $USCITA"
