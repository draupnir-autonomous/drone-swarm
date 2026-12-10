// CRONOMETRO PER COMPONENTE (10 dicembre 2026). Quanto tempo passa il pianificatore in ogni sua
// parte, in % di un core (ms per secondo), per sapere cosa ottimizzare perche' tutto giri sulla Jetson
// Orin Nano (6 core A78AE a 1.5 GHz, ~5-7 volte piu' lenti di un core del Ryzen 9950X del PC, dove il
// nodo usava il 76% di un core in esplorazione: run 2026-12-10_1146).
//
//   { cronometro::Misura m("nome"); ... }      // il tempo dello spazio di visibilita' va a "nome"
//   ROS_INFO("[cpu] %s", cronometro::riassunto().c_str());   // e azzera
//
// Le misure possono essere annidate: ogni voce conta il suo tempo, le voci interne stanno anche in
// quelle che le contengono.
#pragma once

#include <algorithm>
#include <chrono>
#include <map>
#include <mutex>
#include <sstream>
#include <string>

namespace cronometro {

struct Voce {
  double totale = 0.0;   // ms
  long chiamate = 0;
  double massimo = 0.0;  // ms
};

inline std::map<std::string, Voce> &voci() {
  static std::map<std::string, Voce> v;
  return v;
}

// inizio del primo intervallo: la prima misura (non la prima stampa, che darebbe 0 s)
inline std::chrono::steady_clock::time_point &ultimo() {
  static auto t = std::chrono::steady_clock::now();
  return t;
}

inline std::mutex &blocco() {
  static std::mutex m;
  return m;
}

class Misura {
 public:
  explicit Misura(const char *nome) : nome_(nome), t0_(std::chrono::steady_clock::now()) { ultimo(); }
  ~Misura() {
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_).count();
    std::lock_guard<std::mutex> g(blocco());
    Voce &v = voci()[nome_];
    v.totale += ms;
    ++v.chiamate;
    v.massimo = std::max(v.massimo, ms);
  }
  Misura(const Misura &) = delete;
  Misura &operator=(const Misura &) = delete;

 private:
  const char *nome_;
  std::chrono::steady_clock::time_point t0_;
};

// Riassunto dall'ultima chiamata: per voce % di un core, chiamate e durata massima. Azzera.
inline std::string riassunto() {
  const auto ora = std::chrono::steady_clock::now();
  const double s = std::max(1e-3, std::chrono::duration<double>(ora - ultimo()).count());
  ultimo() = ora;
  std::lock_guard<std::mutex> g(blocco());
  std::ostringstream o;
  o.precision(1);
  o << std::fixed;
  for (auto &kv : voci()) {
    o << kv.first << " " << kv.second.totale / s / 10.0 << "% (" << kv.second.chiamate << "x, max "
      << kv.second.massimo << " ms)  ";
    kv.second = Voce();
  }
  return o.str();
}

}  // namespace cronometro
