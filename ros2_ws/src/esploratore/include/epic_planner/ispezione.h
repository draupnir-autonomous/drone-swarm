#pragma once
// ISPEZIONE DEGLI OGGETTI (14 dicembre 2026, richiesta dell'utente: "riconoscere gli oggetti e,
// appena ne riconosce uno fra quelli desiderati dalla missione, girarci intorno fino a quando non ha
// finito di scansionarlo e ricreato un gemello digitale ad alta fedelta'").
//
// scripts/rileva_oggetti.py pubblica su <ns>/oggetti gli oggetti CONFERMATI delle classi della
// missione (una riga ciascuno: "id classe x y z dx dy dz viste stato"). Qui, durante l'esplorazione
// (FastExplorationManager::pianoIspezione, in testa a planGlobalPath), il piu' vicino non ancora
// ispezionato diventa un giro di tappe attorno a lui:
//  - cerchio a ispezione/distanza m dal suo ingombro (raggio fra raggio_min e raggio_max), una tappa
//    ogni ispezione/passo m d'arco (almeno 8), l'ultima di nuovo sulla prima (giro chiuso);
//  - quota ispezione/sopra m sopra la sua cima, ma non oltre ispezione/rialzo sopra la quota di volo
//    (dall'alto la webcam vede il tetto di un'auto; il ponte dei comandi tiene comunque il suo tetto);
//  - DUE ANELLI (ispezione/anelli 2, 14 dicembre 2026, richiesta dell'utente: "muovendosi in modo
//    adeguato per analizzare ogni parte dell'oggetto"): la webcam e' dritta, inclinata di 8.6 gradi e
//    vede da 35 gradi sotto l'orizzonte a 18 sopra (53.8 di campo verticale). Da un anello solo sopra la
//    cima i fianchi di un'auto restavano visti dall'alto fino a ~0.8 m da terra e il tetto di sbieco.
//    Anello BASSO a ispezione/basso_frazione dell'altezza sopra la base (fra basso_min e basso_max m,
//    non sotto il pavimento della fascia di volo): i fianchi fino a terra; anello ALTO con la cima vista
//    ispezione/alto_angolo gradi sotto l'orizzonte: il tetto. Si comincia da quello piu' vicino alla
//    quota del drone; il secondo continua da dove finisce il primo, cambiando quota in diagonale lungo un
//    passo d'arco (in verticale sul posto i tratti brevi del pianificatore davano traiettorie nulle);
//  - una tappa a meno di ispezione/sicurezza m da un ostacolo (o fuori dalla zona) si prova 0.5 e 1 m piu'
//    larga, poi 0.5 e 1 m piu' stretta, poi si salta (oggetto contro un muro: si gira solo dal lato libero);
//  - sul giro il percorso passa per le prossime ispezione/avanti tappe (giro continuo) con la prua
//    sempre verso il centro dell'oggetto (FastPlannerManager::guarda_attivo_) e al massimo
//    ispezione/vel m/s.
// Finito il giro (o passati ispezione/tempo_max s) si annuncia su <ns>/ispezioni ("id fine tempo") e
// si torna a esplorare; rileva_oggetti.py lo scrive in oggetti.json e scripts/gemello_digitale.py
// ricostruisce l'oggetto dai dati grezzi della run.
#include <Eigen/Eigen>

#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fast_planner {

struct OggettoVisto {
  int id = 0;
  std::string classe, stato;
  Eigen::Vector3d centro = Eigen::Vector3d::Zero(), dimensioni = Eigen::Vector3d::Zero();
  int viste = 0;
  bool fatto = false;   // ispezionato, scaduto o saltato: non si riprova
};

class Ispezione {
public:
  bool abilitata = false;
  double distanza = 1.5, raggio_min = 1.5, raggio_max = 6.0, passo = 1.2, sopra = 0.4;
  double vel = 0.8, sicurezza = 0.8, tempo_max = 150.0, tolleranza = 0.6, portata = 40.0;
  double rialzo = 1.2;   // quota massima del giro sopra la quota di volo (m)
  int avanti = 3;
  int anelli = 2;                 // 1: un anello sopra la cima (fino al 14 dicembre); 2: basso e alto
  double basso_frazione = 0.6, basso_min = 0.7, basso_max = 1.1, alto_angolo = 25.0;
  // pubblica un evento su <ns>/ispezioni (la imposta la FSM)
  std::function<void(const std::string &)> annuncia;

  // messaggio di rileva_oggetti.py su <ns>/oggetti
  void aggiorna(const std::string &testo) {
    std::istringstream righe(testo);
    std::string riga;
    std::set<int> presenti;
    while (std::getline(righe, riga)) {
      std::istringstream r(riga);
      OggettoVisto o;
      if (!(r >> o.id >> o.classe >> o.centro.x() >> o.centro.y() >> o.centro.z() >> o.dimensioni.x() >>
            o.dimensioni.y() >> o.dimensioni.z() >> o.viste))
        continue;
      r >> o.stato;
      presenti.insert(o.id);
      // FALSO POSITIVO scoperto da vicino (15 dicembre 2026, rileva_oggetti.py: durante il giro l'oggetto e'
      // riconosciuto in meno del 30% delle foto che lo inquadrano; un cespuglio preso per un'auto): giro
      // lasciato subito, e non si riprova
      if (o.stato == "falso") {
        auto it = oggetti_.find(o.id);
        if (it == oggetti_.end()) {
          o.fatto = true;
          oggetti_[o.id] = o;
        } else {
          it->second.fatto = true;
          it->second.stato = o.stato;
        }
        if (o.id == corrente_) termina("falso", ultima_ora_);
        continue;
      }
      auto it = oggetti_.find(o.id);
      if (it == oggetti_.end()) {
        oggetti_[o.id] = o;
      } else if (o.id != corrente_) {
        // l'ingombro migliora con le viste; quello in ispezione resta quello del giro gia' fatto
        o.fatto = it->second.fatto;
        it->second = o;
      }
    }
    // oggetti spariti dal messaggio (14 dicembre 2026: rileva_oggetti.py fonde le tracce doppie dello
    // stesso oggetto, come il muso di un SUV confermato a parte): si dimenticano, tranne quello in
    // giro e quelli gia' fatti
    for (auto it = oggetti_.begin(); it != oggetti_.end();) {
      if (!presenti.count(it->first) && it->first != corrente_ && !it->second.fatto)
        it = oggetti_.erase(it);
      else
        ++it;
    }
  }

  bool attiva() const { return corrente_ >= 0; }
  int corrente() const { return corrente_; }
  const OggettoVisto &oggetto() const { return oggetti_.at(corrente_); }
  const Eigen::Vector3d &tappa() const { return tappe_[indice_]; }
  size_t indice() const { return indice_; }
  size_t tappe() const { return tappe_.size(); }
  double yawTappa() const {
    const Eigen::Vector3d d = oggetto().centro - tappa();
    return std::atan2(d.y(), d.x());
  }

  // Il prossimo oggetto da ispezionare (il piu' vicino in pianta, entro portata) e il suo giro.
  // quota_volo(x, y): quota di volo li'; dist_occ(p): distanza dall'ostacolo piu' vicino;
  // quota_min, quota_max: fascia in cui il pianificatore tiene le tappe (pavimento e tetto del ponte).
  bool scegli(const Eigen::Vector3d &pos, const std::function<double(double, double)> &quota_volo,
              const std::function<double(const Eigen::Vector3d &)> &dist_occ, double ora,
              double quota_min = -1e9, double quota_max = 1e9) {
    if (!abilitata) return false;
    while (true) {
      int scelto = -1;
      double dmin = 1e18;
      for (auto &kv : oggetti_) {
        if (kv.second.fatto) continue;
        const double d = (kv.second.centro - pos).head<2>().norm();
        if (d < dmin && d < portata) {
          dmin = d;
          scelto = kv.first;
        }
      }
      if (scelto < 0) return false;
      OggettoVisto &o = oggetti_[scelto];
      const double mezzo = 0.5 * std::max(o.dimensioni.x(), o.dimensioni.y());
      const double r = std::min(std::max(mezzo + distanza, raggio_min), raggio_max);
      const double zv = quota_volo(o.centro.x(), o.centro.y());
      const double cima = o.centro.z() + 0.5 * o.dimensioni.z();
      const double base = o.centro.z() - 0.5 * o.dimensioni.z();
      const double tetto = std::min(zv + rialzo, quota_max);
      std::vector<double> quote;
      if (anelli >= 2) {
        const double zb = base + std::min(std::max(basso_frazione * o.dimensioni.z(), basso_min), basso_max);
        const double za = cima + r * std::tan(alto_angolo * M_PI / 180.0);
        // tetto: quello della fascia (il pianificatore lo alza di ispezione/rialzo durante il giro), non
        // rialzo sopra la quota attuale del drone: arrivando basso l'anello alto restava schiacciato
        quote = {std::min(std::max(zb, quota_min), quota_max), std::min(std::max(za, quota_min), quota_max)};
        // anelli quasi alla stessa quota (oggetto basso, fascia stretta): uno solo, in mezzo
        if (std::fabs(quote[1] - quote[0]) < 0.4) quote = {0.5 * (quote[0] + quote[1])};
        // si comincia da quello piu' vicino alla quota del drone
        else if (std::fabs(quote[1] - pos.z()) < std::fabs(quote[0] - pos.z())) std::swap(quote[0], quote[1]);
      } else {
        quote = {std::min(std::max(std::max(cima + sopra, zv), quota_min), tetto)};
      }
      const int n = std::max(8, int(std::ceil(2.0 * M_PI * r / passo)));
      // si comincia dal lato del drone e si gira in senso antiorario; il secondo anello prosegue da li'
      const double a0 = std::atan2(pos.y() - o.centro.y(), pos.x() - o.centro.x());
      tappe_.clear();
      // Ogni anello n tappe, l'ultimo anche quella che chiude il giro. Fra un anello e l'altro la quota cambia
      // a spirale lungo `salita` passi d'arco, poi l'anello prosegue intero (salita - 1 tappe in piu' in
      // fondo). In verticale sul posto i tratti brevi del pianificatore vedevano 0.00 m in pianta e davano
      // traiettorie nulle (parco 1859); in diagonale su un passo solo (1.9 m di salita su 1.15 m, partendo a
      // 1.05 m) "current position not in corridor" fino al tempo scaduto (parco, 15 dicembre 2026).
      const int salita = 3;
      std::vector<std::pair<int, double>> giro;      // (passo d'arco, quota)
      for (size_t q = 0; q < quote.size(); ++q) {
        const bool ultimo = q + 1 == quote.size();
        if (q == 0) {
          for (int k = 0; k <= n - (ultimo ? 0 : 1); ++k) giro.emplace_back(k, quote[0]);
        } else {
          const int k0 = int(q) * n;
          for (int k = k0; k <= k0 + n + salita - 1 - (ultimo ? 0 : 1); ++k) {
            const double f = std::min(1.0, double(k - k0 + 1) / salita);
            giro.emplace_back(k, quote[q - 1] + f * (quote[q] - quote[q - 1]));
          }
        }
      }
      for (const auto &kz : giro) {
        const double a = a0 + 2.0 * M_PI * kz.first / n;
        const double z = kz.second;
        // raggi provati: quello del giro, poi piu' largo (un ostacolo accanto), poi piu' stretto (il bordo
        // della zona: le tappe fuori non si raggiungono; parco 1859, auto al bordo: un terzo del giro
        // saltato e il suo tetto coperto all'83% contro il 97%). La distanza dall'oggetto la controlla
        // dist_occ: l'oggetto e' gia' nella mappa.
        for (double rr : {r, r + 0.5, r + 1.0, r - 0.5, r - 1.0}) {
          if (rr > raggio_max + 1.0 + 1e-6 || rr < 0.5) continue;
          const Eigen::Vector3d p(o.centro.x() + rr * std::cos(a), o.centro.y() + rr * std::sin(a), z);
          if (dist_occ(p) >= sicurezza) {
            tappe_.push_back(p);
            break;
          }
        }
      }
      if (tappe_.size() < 3) {   // nessun lato libero: si lascia
        o.fatto = true;
        if (annuncia) annuncia(std::to_string(scelto) + " saltata " + std::to_string(ora));
        continue;
      }
      corrente_ = scelto;
      indice_ = 0;
      t_inizio_ = ora;
      if (annuncia) annuncia(std::to_string(scelto) + " inizio " + std::to_string(ora));
      ultimo_raggio_ = r;
      ultima_quota_ = quote.front();
      quote_ = quote;
      return true;
    }
  }

  // Tappe passate, fine del giro, tempo scaduto. Una tappa e' passata quando il drone e' entro
  // tolleranza da lei, oppure quando, vicino al cerchio (entro 1 m dal suo raggio), l'ha superata in
  // angolo attorno all'oggetto (giro antiorario); in entrambi i casi entro 0.4 m dalla sua quota (col
  // secondo anello la prima tappa sta sopra o sotto l'ultima del primo, allo stesso angolo). Prima solo la distanza: la traiettoria di GCOPTER
  // usa i punti del percorso per i corridoi e non ci passa sopra; nel parco il drone sfiorava la tappa
  // a 0.8 m, il piano dopo lo rimandava indietro, e avanti e indietro fino al tempo scaduto (idrante,
  // 150 s, 14 dicembre 2026).
  void avanza(const Eigen::Vector3d &pos, double ora) {
    ultima_ora_ = ora;
    if (!attiva()) return;
    const Eigen::Vector3d c = oggetto().centro;
    const Eigen::Vector2d d = (pos - c).head<2>();
    while (indice_ < tappe_.size()) {
      const Eigen::Vector2d dt = (tappe_[indice_] - c).head<2>();
      const bool in_quota = std::fabs(pos.z() - tappe_[indice_].z()) < 0.4;
      const bool vicino = (tappe_[indice_] - pos).head<2>().norm() < tolleranza && in_quota;
      const double oltre = std::remainder(std::atan2(d.y(), d.x()) - std::atan2(dt.y(), dt.x()), 2.0 * M_PI);
      const bool superata = std::fabs(d.norm() - dt.norm()) < 1.0 && oltre > -0.05 && oltre < 1.5 && in_quota;
      if (!vicino && !superata) break;
      ++indice_;
    }
    if (indice_ >= tappe_.size())
      termina("fine", ora);
    else if (ora - t_inizio_ > tempo_max)
      termina("scaduta", ora);
  }

  // tappa irraggiungibile (meta esclusa dalla FSM dopo i fallimenti): la successiva
  void salta(double ora) {
    if (!attiva()) return;
    if (++indice_ >= tappe_.size()) termina("fine", ora);
  }

  // Il drone e' sul giro (a meno di 0.8 m dal cerchio e a meno di passo + 0.8 m dalla tappa
  // corrente): le prossime avanti tappe, per un percorso continuo lungo il cerchio.
  bool sullOrbita(const Eigen::Vector3d &pos, std::vector<Eigen::Vector3f> &prossime) const {
    if (!attiva()) return false;
    const Eigen::Vector3d c = oggetto().centro;
    const double r = (tappe_[indice_] - c).head<2>().norm();
    if (std::fabs((pos - c).head<2>().norm() - r) > 0.8) return false;
    if ((tappe_[indice_] - pos).head<2>().norm() > passo + 0.8) return false;
    prossime.clear();
    for (size_t k = indice_; k < tappe_.size() && prossime.size() < size_t(std::max(1, avanti)); ++k)
      prossime.push_back(tappe_[k].cast<float>());
    return true;
  }

  double raggio() const { return ultimo_raggio_; }
  double quota() const { return ultima_quota_; }
  const std::vector<double> &quote() const { return quote_; }

private:
  std::map<int, OggettoVisto> oggetti_;
  int corrente_ = -1;
  std::vector<Eigen::Vector3d> tappe_;
  size_t indice_ = 0;
  double t_inizio_ = 0.0, ultimo_raggio_ = 0.0, ultima_quota_ = 0.0, ultima_ora_ = 0.0;
  std::vector<double> quote_;

  void termina(const char *come, double ora) {
    if (!attiva()) return;
    oggetti_[corrente_].fatto = true;
    if (annuncia) annuncia(std::to_string(corrente_) + " " + come + " " + std::to_string(ora));
    corrente_ = -1;
    tappe_.clear();
    indice_ = 0;
  }
};

}  // namespace fast_planner
