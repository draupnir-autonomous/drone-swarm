// THREAD OPENMP DEL PIANIFICATORE (10 dicembre 2026). EPIC fissava 4 o 6 thread in ognuna delle sue
// dieci regioni parallele (4 nel callback della nuvola, a 10 Hz): sulla Jetson Orin Nano (6 core),
// insieme ai 3 di FAST-LIO, piu' thread che core. Qui un solo numero, dall'ambiente
// (ESPLORATORE_FILI, che il lancio passa da FILI_PIANIFICATORE; di serie 4). I thread inattivi devono
// DORMIRE (OMP_WAIT_POLICY=PASSIVE, messo dal lancio): di serie GNU OpenMP li fa girare a vuoto fra
// una regione e l'altra, e sul PC i tre thread del pianificatore bruciavano il 12% di un core
// ciascuno senza fare niente (run 2026-12-10, /proc/<pid>/task).
#pragma once

#include <algorithm>
#include <cstdlib>

inline int filiOmp() {
  static const int n = [] {
    const char *e = std::getenv("ESPLORATORE_FILI");
    return e ? std::max(1, std::atoi(e)) : 4;
  }();
  return n;
}
