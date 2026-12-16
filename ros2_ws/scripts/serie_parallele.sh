#!/bin/bash
# MISSIONI IN PARALLELO (12 dicembre 2026, richiesta dell'utente: la macchina ha 32 thread e una RTX
# 5070). Avvia <posti> serie di missioni contemporanee, ciascuna in un "posto" isolato (SLOT=k di
# run_multi_exploration.sh: dominio ROS 2, partizione Gazebo, porte PX4/XRCE e cartelle sue) e in
# un'unita' systemd sua (voli-posto<k>): le run non muoiono con la shell che le lancia e la pulizia
# di un posto non tocca gli altri. Ogni posto fa <missioni> run una dopo l'altra (serie_missioni.sh).
#
# Uso:  scripts/serie_parallele.sh <posti> <missioni per posto> <mondo> [VAR=valore ...]
#   es. scripts/serie_parallele.sh 3 2 cubicle_office ODOM_SOURCE=lio PIANIFICATORE=epic VEL_MAX=2.0
# Varianti per posto: VARIANTE_<k>="VAR=valore ..." si aggiunge alle variabili del posto k, es.
#   VARIANTE_1='EPIC_PARAMETRI=inversione.peso=0.0' VARIANTE_2='EPIC_PARAMETRI=inversione.peso=2.0' ...
# Stato: systemctl --user list-units 'voli-posto*'; uscita: journalctl --user -u voli-posto<k>;
# fermarle: systemctl --user stop 'voli-posto*'. Risorse: ~6-8 GB di RAM e 4-6 core per posto.
# Prima di lanciare: nessuna simulazione senza posto in corso (la sua pulizia chiuderebbe tutto).
set -u
POSTI="${1:?posti}"; N="${2:?missioni per posto}"; MONDO="${3:?mondo}"; shift 3
QUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for k in $(seq 1 "$POSTI"); do
  extra_var="VARIANTE_$k"
  # shellcheck disable=SC2086
  systemd-run --user --unit="voli-posto$k" --collect --same-dir --property=MemoryMax=12G \
    "$QUI/serie_missioni.sh" "$N" "$MONDO" "$@" ${!extra_var:-} "SLOT=$k"
  sleep 20   # avvii sfalsati: Gazebo e PX4 partono uno alla volta
done
echo "Avviati $POSTI posti: systemctl --user list-units 'voli-posto*'"
