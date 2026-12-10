#!/bin/bash
# PIU' RIGIOCHI DI FAST-LIO IN PARALLELO SULLA STESSA BAG (9 dicembre 2026): una variante per
# dominio ROS (88, 89, ...), ognuna con rigioca_fastlio.py; le righe di riassunto (errori 3D contro
# la verita', valuta_lio.py) finiscono anche in <bag>/rigiochi/riassunto.txt.
#
# Uso (da ros2_ws, ROS caricato): scripts/rigiochi_paralleli.sh <cartella run> 'nome|parametri' ...
#   es.: scripts/rigiochi_paralleli.sh ../risultati_prova/<run> 'base|mapping.pavimento_piatto=true' \
#        'surf01|mapping.pavimento_piatto=true,filter_size_surf=0.1'
# Variabili: PARALLELI (di serie 8), VELOCITA (della bag, di serie 1.0).
# Le run lunghe vanno staccate (systemd-run --user ... o setsid nohup): muoiono con la shell.
set -u
QUI="$(cd "$(dirname "$0")" && pwd)"
CARTELLA="$1"; shift
PARALLELI="${PARALLELI:-8}"
VELOCITA="${VELOCITA:-1.0}"
BAG="$CARTELLA"
[ -f "$CARTELLA/rel_bag_lio.txt" ] && BAG="$(cat "$CARTELLA/rel_bag_lio.txt")"
mkdir -p "$BAG/rigiochi"
RIASSUNTO="$BAG/rigiochi/riassunto.txt"
dominio=88
for variante in "$@"; do
    nome="${variante%%|*}"
    parametri="${variante#*|}"
    while [ "$(jobs -rp | wc -l)" -ge "$PARALLELI" ]; do wait -n; done
    (
        riga="$(python3 "$QUI/rigioca_fastlio.py" "$CARTELLA" --nome "$nome" --parametri "$parametri" \
                --velocita "$VELOCITA" --dominio "$dominio" 2>/dev/null | tail -1)"
        echo "$riga"
        echo "$(date +%F_%H%M) [$parametri] $riga" >> "$RIASSUNTO"
    ) &
    dominio=$((dominio + 1))
    sleep 2
done
wait
echo "RIGIOCHI FINITI"
