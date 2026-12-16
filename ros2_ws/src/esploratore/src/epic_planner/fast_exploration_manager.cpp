/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-02-25 15:00:51
 * @LastEditTime: 2024-03-12 22:15:11
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */

#include <limits>
#include <boost/lexical_cast.hpp>
#include <esploratore/cpu.hpp>
#include <esploratore/cronometro.hpp>
#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_manager.h>
#include <fstream>
#include <iostream>
#include <lkh_tsp_solver/lkh_interface.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <plan_manage/planner_manager.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <esploratore/ros_compat.hpp>
using namespace std;
using namespace Eigen;

namespace fast_planner {
// SECTION interfaces for setup and query

FastExplorationManager::FastExplorationManager() {}

FastExplorationManager::~FastExplorationManager() {}

void FastExplorationManager::initialize(
    ros::NodeHandle &nh, FrontierManager::Ptr frt_manager,
    FastPlannerManager::Ptr planner_manager) {

  frontier_manager_ptr_ = frt_manager;
  planner_manager_ = planner_manager;
  // Porting ROS2: foto in volo (vedi YawTrajOpt), se accesa
  if (planner_manager_->gcopter_config_->foto_in_volo > 0.0)
    planner_manager_->punteggio_foto_ = [this](const Eigen::Vector3f &p, float y) {
      return frontier_manager_ptr_->contaDaFotografare(p, y);
    };

  ed_.reset(new ExplorationData);
  ep_.reset(new ExplorationParam);
  ed_->next_goal_node_ = make_shared<TopoNode>();

  ep_->a_avg_ = tan(planner_manager_->gcopter_config_->maxTiltAngle) *
                planner_manager_->gcopter_config_->gravAcc;
  ep_->v_max_ = planner_manager_->gcopter_config_->maxVelMag;
  ep_->yaw_v_max_ = planner_manager_->gcopter_config_->yaw_max_vel;
  nh.param("exploration/tsp_dir", ep_->tsp_dir_, string("null"));
  nh.getParam("viewpoint_param/global_viewpoint_num",
              ep_->global_viewpoint_num_);
  nh.getParam("view_graph", ep_->view_graph_);
  nh.getParam("viewpoint_param/local_viewpoint_num", ep_->local_viewpoint_num_);
  nh.getParam("global_planning/w_vdir", ep_->w_vdir_);
  nh.getParam("global_planning/w_yawdir", ep_->w_yawdir_);
  nh.param("riserva_diretta/attiva", ep_->riserva_diretta_, true);
  nh.param("riserva_diretta/tempo", ep_->tempo_diretto_, 0.015);
  nh.param("riserva_diretta/max_per_giro", ep_->max_diretti_, 4);
  nh.param("riserva_diretta/tempo_ultimo", ep_->tempo_ultimo_, 0.2);
  nh.param("riserva_diretta/fetta", ep_->fetta_diretta_, 0.03);
  nh.param("esclusione/durata", ep_->esclusione_durata_, 60.0);
  nh.param("esclusione/dopo", ep_->esclusione_dopo_, 2.0);
  nh.param("esclusione/irraggiungibili", ep_->esclusione_irraggiungibili_, 30.0);
  nh.param("foto/vel_passaggio", ep_->vel_passaggio_foto_, ep_->vel_passaggio_foto_);
  nh.param("volo_continuo/frontiera", ep_->vel_passaggio_frontiera_, ep_->vel_passaggio_frontiera_);
  // Impegno sulla meta del giro classico (3 dicembre 2026, vedi planGlobalPath)
  nh.param("impegno/attivo", impegno_attivo_, true);
  nh.param("impegno/raggio", impegno_raggio_, 0.5);
  nh.param("impegno/crescita", impegno_crescita_, 1.5);
  nh.param("impegno/margine", impegno_margine_, 3.0);
  nh.param("impegno/tolleranza", impegno_tolleranza_, 0.5);
  nh.param("meta/copia", copia_meta_, true);
  nh.param("prua/frontiera_libera", prua_libera_, true);
  nh.param("inversione/peso", w_inversione_, 2.0);
  nh.param("inversione/acc", acc_inversione_, 2.0);
  nh.param("giro/verso_casa", w_casa_, 0.0);
  nh.param("giro/zona_lato", zona_lato_, 6.0);
  nh.param("giro/zona_peso", zona_peso_, 0.0);
  nh.param("giro/continuita", w_continuita_, 0.0);
  // Ispezione degli oggetti riconosciuti (14 dicembre 2026, ispezione.h): spenta di serie, la
  // accende il lancio con OGGETTI (classi della missione)
  nh.param("ispezione/attiva", ispezione_.abilitata, false);
  nh.param("ispezione/distanza", ispezione_.distanza, ispezione_.distanza);
  nh.param("ispezione/raggio_min", ispezione_.raggio_min, ispezione_.raggio_min);
  nh.param("ispezione/raggio_max", ispezione_.raggio_max, ispezione_.raggio_max);
  nh.param("ispezione/passo", ispezione_.passo, ispezione_.passo);
  nh.param("ispezione/sopra", ispezione_.sopra, ispezione_.sopra);
  nh.param("ispezione/vel", ispezione_.vel, ispezione_.vel);
  nh.param("ispezione/sicurezza", ispezione_.sicurezza, ispezione_.sicurezza);
  nh.param("ispezione/tempo_max", ispezione_.tempo_max, ispezione_.tempo_max);
  nh.param("ispezione/tolleranza", ispezione_.tolleranza, ispezione_.tolleranza);
  nh.param("ispezione/portata", ispezione_.portata, ispezione_.portata);
  nh.param("ispezione/avanti", ispezione_.avanti, ispezione_.avanti);
  nh.param("ispezione/rialzo", ispezione_.rialzo, ispezione_.rialzo);
  nh.param("ispezione/anelli", ispezione_.anelli, ispezione_.anelli);
  nh.param("ispezione/basso_frazione", ispezione_.basso_frazione, ispezione_.basso_frazione);
  nh.param("ispezione/basso_min", ispezione_.basso_min, ispezione_.basso_min);
  nh.param("ispezione/basso_max", ispezione_.basso_max, ispezione_.basso_max);
  nh.param("ispezione/alto_angolo", ispezione_.alto_angolo, ispezione_.alto_angolo);
  // Politica ad attenzione per la meta (fase 5 di PIANO_EPIC_RL.md): spenta di serie
  nh.param("politica/attiva", politica_attiva_, false);
  nh.param("politica/k", politica_k_, 30);
  nh.param("politica/vel", politica_vel_, 0.85);
  std::string file_politica;
  nh.param("politica/file", file_politica, std::string(""));
  if (politica_attiva_) {
    std::string errore;
    if (!politica_.carica(file_politica, &errore)) {
      ROS_ERROR("[politica] %s: resta il giro classico (ATSP)", errore.c_str());
      politica_attiva_ = false;
    } else {
      ROS_WARN("[politica] mete scelte dalla rete %s", file_politica.c_str());
    }
  }
  Eigen::Vector3d origin, size;
  ofstream par_file(ep_->tsp_dir_ + "/single.par");
  par_file << "PROBLEM_FILE = " << ep_->tsp_dir_ << "/single.tsp\n";
  par_file << "GAIN23 = NO\n";
  par_file << "MOVE_TYPE = 2\n";
  par_file << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_ << "/single.txt\n";
  par_file << "RUNS = 10\n";
  ros::Duration(1.0).sleep();
}

void FastExplorationManager::goalCallback(
    const geometry_msgs::PoseStampedConstPtr &msg) {
  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.orientation, quat);

  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, goal_yaw);
}

double FastExplorationManager::getPathCost(TopoNode::Ptr &n1,
                                           Eigen::Vector3d v1, float &yaw1,
                                           TopoNode::Ptr &n2, float &yaw2,
                                           double *lunghezza) {
  (void)v1;
  vector<Eigen::Vector3f> path;
  int res = planner_manager_->fast_searcher_->topoSearch(n1, n2, 1e-2, path);
  if (res == BubbleAstar::NO_PATH || res == BubbleAstar::START_FAIL ||
      res == BubbleAstar::END_FAIL || path.size() < 2) {
    if (lunghezza) *lunghezza = 1e9;
    return 2e3 + (n1->center_ - n2->center_).norm(); // 使用一个大的时间值表示无法到达
  }
  return costoPercorso(path, yaw1, yaw2, lunghezza);
}

// Costo di un percorso per il giro globale, in secondi: lunghezza (+ meta' del dislivello) a meta'
// velocita' massima, come EPIC; con global_planning/w_yawdir > 0 anche il tempo d'imbardata
// (calculateTimelb: dall'imbardata di partenza alla direzione del moto, e da quella d'arrivo
// all'imbardata della meta). In EPIC questo termine c'era ma commentato, e il tempo d'imbardata
// era sbagliato (vedi calculateTimelb). Porting ROS2, 2 dicembre 2026: nell'ambiente di
// addestramento (addestramento/esperimenti.py, 16 mondi) col peso 1 il 97% di foto arriva in
// media il 14% prima (0.5: -10%, 2: -15%).
double FastExplorationManager::costoPercorso(const vector<Eigen::Vector3f> &path, double yaw1,
                                             double yaw2, double *lunghezza) const {
  double len_cost = 0.0, len = 0.0;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    len += (path[i + 1] - path[i]).norm();
    len_cost += ((path[i + 1] - path[i]).norm() + 0.5 * fabs(path[i + 1].z() - path[i].z()));
  }
  if (lunghezza) *lunghezza = len;
  len_cost /= (ep_->v_max_ / 2.0);
  if (ep_->w_yawdir_ <= 0.0 || path.size() < 2) return len_cost;
  vector<Eigen::Vector3d> p;
  p.reserve(path.size());
  for (const auto &q : path) p.push_back(q.cast<double>());
  // imbardata libera (NaN, mete di frontiera con prua/frontiera_libera): quella del moto, cioe'
  // nessuna rotazione oltre a quelle che il percorso chiede
  auto direzione = [&](bool dalla_fine) {
    for (size_t k = 0; k + 1 < p.size(); ++k) {
      const Eigen::Vector3d d = dalla_fine ? p[p.size() - 1 - k] - p[p.size() - 2 - k] : p[k + 1] - p[k];
      if (d.head<2>().norm() > 0.2) return std::atan2(d.y(), d.x());
    }
    return 0.0;
  };
  if (std::isnan(yaw1)) yaw1 = direzione(false);
  if (std::isnan(yaw2)) yaw2 = direzione(true);
  double t_yaw = 0.0;
  planner_manager_->calculateTimelb(p, yaw1, yaw2, t_yaw);
  return len_cost + ep_->w_yawdir_ * t_yaw;
}

// Costo come getPathCost, sul percorso trovato da TopoGraph::camminiMinimi (10 dicembre 2026):
// senza percorso 2e3 + la distanza in linea d'aria, e lunghezza 1e9.
double FastExplorationManager::costoCammino(const CamminiMinimi &cammini, const TopoNode::Ptr &da,
                                            double yaw_da, const TopoNode::Ptr &a,
                                            double *lunghezza) const {
  vector<Eigen::Vector3f> punti;
  cammini.percorso(a, punti);
  if (punti.size() < 2) {
    if (lunghezza) *lunghezza = 1e9;
    return 2e3 + (da->center_ - a->center_).norm();
  }
  return costoPercorso(punti, yaw_da, yawMeta(a), lunghezza);
}

// IMBARDATA DELLA META (12 dicembre 2026). Il lidar vede a 360 gradi: per le mete di frontiera
// l'imbardata del punto di vista (verso l'ammasso, come in FUEL per una telecamera in avanti) non
// serve, e imporla a ogni meta faceva girare il drone su se stesso: run 2026-12-11_1009 (cubicle
// office) 34.8 giri d'imbardata in 318 s, ~88 gradi per meta, 31 s di rotazione da fermo, 101 s in
// moto sotto 1 m/s. Con prua/frontiera_libera la meta di frontiera ha imbardata libera (NaN): nel
// costo quella del moto (costoPercorso), nella traiettoria quella dell'ultimo tratto
// (FastPlannerManager::planExploreTraj). Le mete per la webcam (tipo 1) tengono la loro.
double FastExplorationManager::yawMeta(const TopoNode::Ptr &n) const {
  return (prua_libera_ && n && n->tipo_ == 0) ? std::numeric_limits<double>::quiet_NaN() : n->yaw_;
}

// PENALITA' D'INVERSIONE (12 dicembre 2026, osservazione dell'utente: "prende una strada ma poi
// torna sui suoi passi e va da un'altra parte"). Il giro si rifa' ogni 0.2-0.6 s dalla posizione
// attuale senza tener conto del moto (la stima di EPIC, estimiateVdirCost, non era mai usata): una
// meta alle spalle con costo simile vinceva. Misura (scripts/inversioni.py): 26-29 inversioni a
// missione in cubicle_office, una ogni 12 s, 55-117 m di strada ripercorsa (14-25%). Qui il primo
// tratto verso una meta costa in piu' il tempo di frenare e ripartire nella sua direzione:
// peso x |v| (1 - cos angolo) / acc, con la direzione presa a ~1.5 m lungo il percorso.
double FastExplorationManager::penalitaInversione(const vector<Eigen::Vector3f> &percorso,
                                                  const Eigen::Vector3d &vel) const {
  if (w_inversione_ <= 0.0 || percorso.size() < 2) return 0.0;
  const Eigen::Vector2d v = vel.head<2>();
  const double modulo = v.norm();
  if (modulo < 0.3) return 0.0;
  Eigen::Vector2d d = Eigen::Vector2d::Zero();
  double fatta = 0.0;
  for (size_t k = 0; k + 1 < percorso.size(); ++k) {
    const Eigen::Vector2d tratto = (percorso[k + 1] - percorso[k]).head<2>().cast<double>();
    d += tratto;
    fatta += tratto.norm();
    if (fatta > 1.5) break;
  }
  if (d.norm() < 0.2) return 0.0;
  const double coseno = v.dot(d) / (modulo * d.norm());
  return w_inversione_ * modulo * (1.0 - coseno) / std::max(acc_inversione_, 0.1);
}

// METE ESCLUSE (porting ROS2, 2 dicembre 2026). Il giro globale (che stima i percorsi con
// topoSearch) e il pianificatore locale (FastSearcher::search, poi la riserva sulla nuvola) non
// sempre sono d'accordo: in cubicle_office il giro ha indicato per 23 minuti la stessa meta e il
// percorso locale e' fallito 105441 volte di fila ("No path to goal"), drone fermo fino al tetto
// di tempo. Dopo esclusione/dopo secondi di fallimenti verso la stessa meta (la FSM chiama
// escludiMeta) quella meta, e i punti di vista entro 0.5 m, restano fuori dal giro per
// esclusione/durata secondi (anche per lo strato telecamera, che non li ripropone).
void FastExplorationManager::escludiMeta(const Eigen::Vector3f &p, double durata,
                                         const char *motivo) {
  const double scadenza = ros::Time::now().toSec() + durata;
  // gia' esclusa (entro 0.3 m): si allunga solo la scadenza, senza doppioni ne' righe in piu'
  for (auto &e : ep_->mete_escluse_)
    if ((e.first - p).norm() < 0.3f) {
      e.second = std::max(e.second, scadenza);
      return;
    }
  ep_->mete_escluse_.emplace_back(p, scadenza);
  ROS_INFO("[meta esclusa] (%.1f, %.1f, %.1f) per %.0f s: %s", p.x(), p.y(), p.z(), durata, motivo);
}

std::vector<Eigen::Vector3f> FastExplorationManager::meteEscluse() {
  const double adesso = ros::Time::now().toSec();
  auto &v = ep_->mete_escluse_;
  v.erase(std::remove_if(v.begin(), v.end(), [&](const auto &e) { return e.second < adesso; }), v.end());
  std::vector<Eigen::Vector3f> out;
  for (const auto &e : v) out.push_back(e.first);
  return out;
}

// RISERVA SENZA GRAFO (porting ROS2, 1 dicembre 2026). Il grafo topologico di EPIC cresce solo dove
// il drone e' passato: frontiere e zone da fotografare viste da lontano risultavano
// "irraggiungibili" e non venivano mai scelte (cubicle_office: 23-30% dello spazio mai visitato,
// esplorazioni finite con zone da fotografare irraggiungibili). Qui si cerca il percorso sulla
// nuvola con l'A* a bolle di EPIC (prima la linea retta a passi di bolla, poi l'A*), con un tempo
// massimo: lo usano il giro globale (costo dei punti di vista), callExplorationPlanner (percorso
// verso la meta) e il rientro.
bool FastExplorationManager::percorsoDiretto(const Eigen::Vector3f &da, const Eigen::Vector3f &a,
                                             vector<Eigen::Vector3f> &path, double tempo,
                                             int *esito, const std::function<void()> &pausa) {
  path.clear();
  if (!ep_->riserva_diretta_) return false;
  auto &cercatore = planner_manager_->parallel_path_finder_;
  // RICERCA A FETTE (10 dicembre 2026): nel giro a fasi (pausa data) una ricerca piu' lunga di
  // riserva_diretta/fetta va a fette, lasciando il blocco del nodo ai callback fra una e l'altra, e
  // l'A* riprende da dove era (ParallelBubbleAstar::Ricerca). L'ultima ricerca del giro (tempo_ultimo,
  // 0.2 s) teneva fermi traiettorie e mappa fino a 174 ms sul PC (run 2026-12-10_1419). Il percorso
  // trovato si controlla sulla mappa di quel momento (collisionCheck_shortenPath), come prima.
  auto cerca = [&](const Eigen::Vector3f &p0) -> int {
    if (!pausa || tempo <= ep_->fetta_diretta_) return cercatore->search(p0, a, path, tempo, false);
    ParallelBubbleAstar::Ricerca r(*cercatore, p0, a);
    int e = r.esito();
    for (double usato = 0.0; e == ParallelBubbleAstar::IN_CORSO; usato += ep_->fetta_diretta_) {
      if (usato >= tempo) {
        e = ParallelBubbleAstar::TIME_OUT;
        break;
      }
      e = r.continua(std::min(ep_->fetta_diretta_, tempo - usato));
      if (e == ParallelBubbleAstar::IN_CORSO) pausa();
    }
    path.swap(r.path);
    return e;
  };
  int res = cerca(da);
  // PARTENZA VICINA AGLI OSTACOLI (9 dicembre 2026): l'A* vuole la partenza a piu' di safe_distance
  // + 0.1 m dagli ostacoli. Col drone piu' vicino (in fondo a una sacca, appena fatta una foto) ogni
  // ricerca falliva, e con i punti di vista restanti fuori dal grafo la missione finiva: cubicle_office,
  // run 2026-12-09_1550, "[riserva] ... partenza 3". Si riparte dal punto libero piu' vicino entro 1 m
  // (raggiungibile in linea retta), e il percorso comincia dal drone.
  if (res == ParallelBubbleAstar::START_FAIL) {
    auto lio = planner_manager_->lidar_map_interface_;
    const float serve = cercatore->safe_distance_ + 0.15f;
    Eigen::Vector3f libero;
    bool trovato = false;
    for (float r = 0.2f; r <= 1.01f && !trovato; r += 0.2f)
      for (int k = 0; k < 16 && !trovato; ++k) {
        const float ang = 2.0f * float(M_PI) * k / 16.0f;
        for (float dz : {0.0f, 0.2f, -0.2f}) {
          const Eigen::Vector3f p = da + Eigen::Vector3f(r * std::cos(ang), r * std::sin(ang), dz);
          if (!lio->IsInMap(p) || lio->getDisToOcc(p) < serve) continue;
          bool linea = true;
          for (float t = 0.1f; t < 1.0f && linea; t += 0.1f)
            linea = lio->getDisToOcc(Eigen::Vector3f(da + (p - da) * t)) > 0.25f;
          if (!linea) continue;
          libero = p;
          trovato = true;
          break;
        }
      }
    if (trovato) {
      res = cerca(libero);
      if (res == ParallelBubbleAstar::REACH_END) path.insert(path.begin(), da);
    }
  }
  if (esito) *esito = res;
  if (res != ParallelBubbleAstar::REACH_END || path.size() < 2) return false;
  // Punti a passo di griglia (0.2 m): diradati a 0.6 m. Densi, davano corridoi minuscoli e
  // traiettorie MINCO a 1.6-1.9 m/s qualunque fosse il tetto di velocita' (cubicle_office,
  // 2 dicembre 2026: dopo "[riserva] percorso verso la meta sulla nuvola (86 punti)").
  vector<Eigen::Vector3f> radi{path.front()};
  for (size_t i = 1; i + 1 < path.size(); ++i)
    if ((path[i] - radi.back()).norm() >= 0.6f) radi.push_back(path[i]);
  radi.push_back(path.back());
  path.swap(radi);
  return true;
}

double FastExplorationManager::getPathCostWithoutTopo(TopoNode::Ptr &n1,
                                                      Eigen::Vector3d v1,
                                                      float &yaw1,
                                                      TopoNode::Ptr &n2,
                                                      float &yaw2) {
  vector<Eigen::Vector3f> path;
  int res = planner_manager_->parallel_path_finder_->search(
      n1->center_, n2->center_, path, 1.0, false);
  if (res != ParallelBubbleAstar::REACH_END)
    return 2e3;
  double cost;
  planner_manager_->parallel_path_finder_->calculatePathCost(path, cost);
  return cost;
}

// POLITICA DELLE METE (fase 5 di PIANO_EPIC_RL.md, 2 dicembre 2026). Le caratteristiche sono quelle
// di addestramento/ambiente.py (Ambiente.osserva), nello stesso ordine e con le stesse scale: per
// candidato dx, dy nella terna del drone (/10 m), dz (/2 m), lunghezza del percorso / vel (/30 s),
// rotazione alla partenza e all'arrivo (/pi), tipo (frontiera, webcam), guadagno relativo al
// massimo dello stesso tipo, distanza dalla partenza (/20 m); contesto: frazione fotografata,
// candidati (/50), secondi dal via (/600). La rete vede i politica/k candidati piu' vicini per
// percorso. Ritorna l'indice in vp, o -1.
int FastExplorationManager::sceltaPolitica(const vector<TopoNode::Ptr> &vp,
                                           const vector<double> &lunghezze,
                                           const Eigen::Vector3d &pos) {
  // FEDELTA' ALLA META: in addestramento la rete decide solo all'arrivo o quando la meta sparisce;
  // qui il giro si rifa' ogni 0.2-0.6 s, e rifare la scelta ogni volta la faceva cambiare idea
  // (cubicle_office, 2 dicembre 2026: 21% del volo da fermo e 32 giri d'imbardata, contro 14-15% e
  // 20-26 col giro classico). La meta resta finche' c'e' (entro 0.3 m) e il drone e' a piu' di
  // 0.5 m.
  if (meta_rete_ && (meta_rete_p_ - pos.cast<float>()).norm() > 0.5f) {
    for (size_t i = 0; i < vp.size(); ++i)
      if ((vp[i]->center_ - meta_rete_p_).norm() < 0.3f) return int(i);
  }
  meta_rete_ = false;
  vector<int> ordine(vp.size());
  for (size_t i = 0; i < vp.size(); ++i) ordine[i] = int(i);
  std::stable_sort(ordine.begin(), ordine.end(),
                   [&](int a, int b) { return lunghezze[a] < lunghezze[b]; });
  if ((int)ordine.size() > politica_k_) ordine.resize(politica_k_);
  const double yaw = planner_manager_->local_data_.curr_yaw_;
  const double c = std::cos(-yaw), s = std::sin(-yaw);
  float massimo[2] = {1e-9f, 1e-9f};
  for (int i : ordine) massimo[vp[i]->tipo_ ? 1 : 0] = std::max(massimo[vp[i]->tipo_ ? 1 : 0], vp[i]->guadagno_);
  auto diff = [](double a, double b) { return std::fabs(std::remainder(a - b, 2.0 * M_PI)); };
  Eigen::MatrixXf X(ordine.size(), politica_.caratteristiche());
  for (size_t r = 0; r < ordine.size(); ++r) {
    const auto &n = vp[ordine[r]];
    const Eigen::Vector3d d = n->center_.cast<double>() - pos;
    const double prua = std::hypot(d.x(), d.y()) > 0.5 ? std::atan2(d.y(), d.x()) : yaw;
    const double costo = std::min(lunghezze[ordine[r]] / politica_vel_, 99.0);
    const int t = n->tipo_ ? 1 : 0;
    X.row(r) << float((c * d.x() - s * d.y()) / 10.0), float((s * d.x() + c * d.y()) / 10.0),
        float(d.z() / 2.0), float(costo / 30.0), float(diff(prua, yaw) / M_PI),
        float(diff(n->yaw_, prua) / M_PI), float(1 - t), float(t), n->guadagno_ / massimo[t],
        float((n->center_.head<2>() - casa_.head<2>()).norm() / 20.0);
  }
  Eigen::VectorXf contesto(politica_.contesto());
  contesto << frontier_manager_ptr_->frazioneFoto(), float(vp.size()) / 50.0f,
      float((ros::Time::now().toSec() - t_via_) / 600.0);
  const Eigen::VectorXf l = politica_.logit(X, contesto);
  int migliore;
  l.maxCoeff(&migliore);
  meta_rete_ = true;
  meta_rete_p_ = vp[ordine[migliore]]->center_;
  return ordine[migliore];
}

int FastExplorationManager::planGlobalPath(const Eigen::Vector3d &pos,
                                           const Eigen::Vector3d &vel) {
  bool bm_without_topo = false;
  auto estimiateVdirCost = [&](const TopoNode::Ptr &n1,
                               const Eigen::Vector3d &v1,
                               const TopoNode::Ptr &n2) -> double {
    Eigen::Vector3f dir = n2->center_ - n1->center_;
    dir.normalize();
    Eigen::Vector3f v_dir = v1.normalized().cast<float>();
    float yaw1 = atan2(dir.y(), dir.x());
    float yaw2 = atan2(v_dir.y(), v_dir.x());
    float diff = yaw1 - yaw2;
    while (diff > M_PI)
      diff -= 2.0 * M_PI;
    while (diff < -M_PI)
      diff += 2.0 * M_PI;
    return ep_->w_vdir_ *
           (fabs(diff) / planner_manager_->gcopter_config_->yaw_max_vel);
  };
  ros::Time start = ros::Time::now();
  // giro d'ispezione in corso o da cominciare: prima dell'esplorazione (ispezione.h)
  if (ispezione_.abilitata) {
    const int r = pianoIspezione(pos);
    if (r >= 0) return r;
  }
  vector<TopoNode::Ptr> viewpoints;
  const std::vector<Eigen::Vector3f> escluse = meteEscluse();
  frontier_manager_ptr_->mete_escluse_ = escluse;
  {
    cronometro::Misura m("giro.piano_globale.punti_vista");
    frontier_manager_ptr_->generateTSPViewpoints(
        planner_manager_->topo_graph_->odom_node_->center_, viewpoints);
  }
  if (!escluse.empty())
    viewpoints.erase(std::remove_if(viewpoints.begin(), viewpoints.end(),
                                    [&](const TopoNode::Ptr &vp) {
                                      for (const auto &e : escluse)
                                        if ((vp->center_ - e).norm() < 0.5f) return true;
                                      return false;
                                    }),
                     viewpoints.end());

  if (viewpoints.empty()) {
    planner_manager_->graph_visualizer_->vizTour({}, VizColor::RED, "global");
    return NO_FRONTIER;
  }
  // fine della fase dei punti di vista: i callback che aspettano passano (giro a fasi)
  pausa_giro_();

  ros::Time t1 = ros::Time::now();
  {
    cronometro::Misura m("giro.piano_globale.inserisci");
    // a gruppi, lasciando il blocco ai callback fra un gruppo e l'altro (TopoGraph::insertNodesAGruppi)
    planner_manager_->topo_graph_->insertNodesAGruppi(viewpoints, false, pausa_giro_,
                                                      "giro.piano_globale.inserisci.gruppo");
    updateGoalNode();
  }
  ros::Time t2 = ros::Time::now();
  cout << "insert viewpoint to graph time: " << (t2 - t1).toSec() * 1000
       << " ms" << endl;
  float curr_yaw = (float)planner_manager_->local_data_.curr_yaw_;
  vector<double> distance_odom2vp(viewpoints.size(), 0);
  vector<double> distance_lastgoal2vp(viewpoints.size(), 0);
  vector<double> lunghezza_odom2vp(viewpoints.size(), 1e9);   // per la politica delle mete
  double dis2last_goal = 5e3;
  if (planner_manager_->lidar_map_interface_->getDisToOcc(
          ed_->next_goal_node_->center_) >
      planner_manager_->parallel_path_finder_->safe_distance_ + 0.1) {
    dis2last_goal = getPathCost(planner_manager_->topo_graph_->odom_node_,
                                Eigen::Vector3d::Zero(), curr_yaw,
                                ed_->next_goal_node_, ed_->next_goal_node_->yaw_);
  }
  static double last_frame_value = dis2last_goal;
  bool last_goal_reachable = dis2last_goal < 2e3;
  // last_goal_reachable = false;

  if (last_goal_reachable && (dis2last_goal < 1.5 * last_frame_value)) {
    last_frame_value = dis2last_goal;
  } else {
    last_goal_reachable = false;
  }

  ros::Time t_start_cvp_1 = ros::Time::now();
  // Costi dal drone e dalla meta precedente verso ogni punto di vista: un Dijkstra per sorgente
  // (TopoGraph::camminiMinimi, 10 dicembre 2026) invece di un A* per punto di vista e sorgente;
  // tempo massimo quello che EPIC dava a ogni A* (1e-2 s) per i punti di vista.
  {
    cronometro::Misura m("giro.piano_globale.costi");
    auto &grafo = planner_manager_->topo_graph_;
    const double tempo = std::max(0.05, 1e-2 * viewpoints.size());
    CamminiMinimi dal_drone, dalla_meta;
    omp_set_num_threads(std::min(2, filiOmp()));
    // clang-format off
    #pragma omp parallel sections
    // clang-format on
    {
      // clang-format off
      #pragma omp section
      // clang-format on
      grafo->camminiMinimi({grafo->odom_node_}, viewpoints, tempo, dal_drone);
      // clang-format off
      #pragma omp section
      // clang-format on
      if (last_goal_reachable)
        grafo->camminiMinimi({ed_->next_goal_node_}, viewpoints, tempo, dalla_meta);
    }
    for (int i = 0; i < (int)viewpoints.size(); ++i) {
      distance_odom2vp[i] = costoCammino(dal_drone, grafo->odom_node_, curr_yaw, viewpoints[i],
                                         &lunghezza_odom2vp[i]);
      // Porting ROS2: imbardata di partenza = quella della meta precedente (EPIC passava quella del
      // punto di vista, senza effetto finche' il costo d'imbardata era commentato)
      distance_lastgoal2vp[i] =
          last_goal_reachable ? costoCammino(dalla_meta, ed_->next_goal_node_,
                                             yawMeta(ed_->next_goal_node_), viewpoints[i])
                              : distance_odom2vp[i];
      // primo tratto contro il moto attuale (vedi penalitaInversione)
      if (distance_odom2vp[i] < 2e3) {
        vector<Eigen::Vector3f> punti;
        dal_drone.percorso(viewpoints[i], punti);
        const double pen = penalitaInversione(punti, vel);
        distance_odom2vp[i] += pen;
        if (distance_lastgoal2vp[i] < 2e3) distance_lastgoal2vp[i] += pen;
      }
    }
  }
  ros::Time t_end_cvp_1 = ros::Time::now();
  if (bm_without_topo) {
    omp_set_num_threads(filiOmp());
    // clang-format off
    #pragma omp parallel for
    // clang-format on
    for (int i = 0; i < viewpoints.size(); ++i) {
      if (last_goal_reachable) {
        distance_lastgoal2vp[i] = getPathCostWithoutTopo(
            ed_->next_goal_node_, Eigen::Vector3d::Zero(), viewpoints[i]->yaw_,
            viewpoints[i], viewpoints[i]->yaw_);
        distance_odom2vp[i] = getPathCostWithoutTopo(
            planner_manager_->topo_graph_->odom_node_, vel, curr_yaw,
            viewpoints[i], viewpoints[i]->yaw_);

      } else {
        distance_lastgoal2vp[i] = getPathCostWithoutTopo(
            planner_manager_->topo_graph_->odom_node_, vel, curr_yaw,
            viewpoints[i], viewpoints[i]->yaw_);
        distance_odom2vp[i] = distance_lastgoal2vp[i];
      }
    }
    ros::Time t_end_cvp_2 = ros::Time::now();
    double cost_mat_with_topo = (t_end_cvp_1 - t_start_cvp_1).toSec() * 1000;
    double cost_mat_without_topo = (t_end_cvp_2 - t_end_cvp_1).toSec() * 1000;
    cout << "cost mat topo: " << cost_mat_with_topo << "ms" << endl;
    cout << "cost mat point cloud: " << cost_mat_without_topo << "ms" << endl;
  }

  // Porting ROS2: riserva senza grafo per i punti di vista che il grafo non raggiunge (i piu' vicini,
  // al massimo max_per_giro ricerche a giro). Costo come getPathCost: lunghezza (+ meta' del
  // dislivello) diviso v_max/2. Se non ne resta nessuno raggiungibile, ricerche da tempo_ultimo
  // invece di tempo: con 15 ms una missione e' finita con 3 punti di vista per le foto a 2-10 m dal
  // drone dati per irraggiungibili (cubicle_office, 1 dicembre 2026, 94% di foto).
  if (ep_->riserva_diretta_) {
    // le ricerche sulla nuvola sono lunghe (fino a max_per_giro x tempo): fase a parte (giro a fasi)
    pausa_giro_();
    cronometro::Misura m("giro.piano_globale.riserva");
    const Eigen::Vector3f da = planner_manager_->topo_graph_->odom_node_->center_;
    vector<int> irraggiungibili;
    for (int i = 0; i < (int)viewpoints.size(); ++i)
      if (distance_odom2vp[i] > 2e3) irraggiungibili.push_back(i);
    sort(irraggiungibili.begin(), irraggiungibili.end(), [&](int a, int b) {
      return (viewpoints[a]->center_ - da).squaredNorm() < (viewpoints[b]->center_ - da).squaredNorm();
    });
    const bool nessuno = irraggiungibili.size() == viewpoints.size();
    const double tempo = nessuno ? ep_->tempo_ultimo_ : ep_->tempo_diretto_;
    int tentati = 0, trovati = 0, esiti[6] = {0, 0, 0, 0, 0, 0};
    for (int i : irraggiungibili) {
      if (nessuno && trovati > 0) break;   // ne basta uno per continuare il giro
      if (tentati >= ep_->max_diretti_) break;
      if (tentati++ > 0) pausa_giro_();   // ogni ricerca e' una fase a se' (giro a fasi)
      vector<Eigen::Vector3f> percorso;
      int esito = 0;
      const bool ok = percorsoDiretto(da, viewpoints[i]->center_, percorso, tempo, &esito, pausa_giro_);
      ++esiti[std::min(std::max(esito, 0), 5)];
      // nessun percorso o arrivo nell'occupato: fuori dal giro per un po', cosi' lo strato
      // telecamera sceglie altri punti di vista per le stesse zone (vedi escludiMeta)
      if (!ok && (esito == ParallelBubbleAstar::NO_PATH || esito == ParallelBubbleAstar::END_FAIL))
        escludiMeta(viewpoints[i]->center_, ep_->esclusione_irraggiungibili_, "irraggiungibile");
      if (!ok) continue;
      const double costo = costoPercorso(percorso, curr_yaw, yawMeta(viewpoints[i]),
                                         &lunghezza_odom2vp[i]) + penalitaInversione(percorso, vel);
      distance_odom2vp[i] = costo;
      distance_lastgoal2vp[i] = costo;
      ++trovati;
    }
    if (tentati > 0)
      ROS_INFO("[riserva] punti di vista fuori dal grafo: %zu, provati %d in %.0f ms, raggiunti %d "
               "(nessun percorso %d, partenza %d, arrivo %d, tempo %d)",
               irraggiungibili.size(), std::min(tentati, ep_->max_diretti_), tempo * 1000.0, trovati,
               esiti[ParallelBubbleAstar::NO_PATH], esiti[ParallelBubbleAstar::START_FAIL],
               esiti[ParallelBubbleAstar::END_FAIL], esiti[ParallelBubbleAstar::TIME_OUT]);
  }

  vector<TopoNode::Ptr> viewpoint_reachable;
  vector<double> viewpoint_reachable_distance, viewpoint_reachable_distance2, lunghezze_raggiungibili;
  for (int i = 0; i < distance_lastgoal2vp.size(); ++i) {
    if (distance_odom2vp[i] > 2e3)
      continue;
    lunghezze_raggiungibili.push_back(lunghezza_odom2vp[i]);
    if (last_goal_reachable) {
      viewpoint_reachable_distance.emplace_back(distance_lastgoal2vp[i]);

    } else {
      viewpoint_reachable_distance.emplace_back(distance_odom2vp[i]);
    }
    viewpoint_reachable_distance2.emplace_back(distance_odom2vp[i]);
    viewpoint_reachable.emplace_back(viewpoints[i]);
  }

  if (viewpoint_reachable.empty()) {
    planner_manager_->topo_graph_->removeNodes(viewpoints);
    planner_manager_->graph_visualizer_->vizTour({}, VizColor::RED, "global");
    return NO_FRONTIER;
  }

  // Porting ROS2 (fase 5): con la politica attiva la meta la sceglie la rete (giro di due punti:
  // il drone e la meta); il giro LKH qui sotto resta la scelta classica e la riserva.
  if (politica_attiva_ && viewpoint_reachable.size() >= 2) {
    const int k = sceltaPolitica(viewpoint_reachable, lunghezze_raggiungibili, pos);
    if (k >= 0) {
      ed_->global_tour_.clear();
      ed_->global_tour_.emplace_back(pos.cast<float>());
      ed_->global_tour_.emplace_back(viewpoint_reachable[k]->center_);
      planner_manager_->local_data_.end_yaw_ = yawMeta(viewpoint_reachable[k]);
      ed_->tipo_meta_ = viewpoint_reachable[k]->tipo_;
      ed_->guadagno_meta_ = viewpoint_reachable[k]->guadagno_;
      copiaMeta(viewpoint_reachable[k]);
      planner_manager_->topo_graph_->removeNodes(viewpoints);
      planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_, VizColor::RED, "global");
      updateGoalNode();
      return SUCCEED;
    }
  }

  if (viewpoint_reachable.size() == 1) {
    ed_->global_tour_.clear();
    ed_->global_tour_.emplace_back(pos.cast<float>());
    ed_->global_tour_.emplace_back(viewpoint_reachable.front()->center_);
    planner_manager_->local_data_.end_yaw_ = yawMeta(viewpoint_reachable.front());
    ed_->tipo_meta_ = viewpoint_reachable.front()->tipo_;
    ed_->guadagno_meta_ = viewpoint_reachable.front()->guadagno_;
    copiaMeta(viewpoint_reachable.front());
    planner_manager_->topo_graph_->removeNodes(viewpoints);
    return SUCCEED;
  }

  // fine della fase dei costi dal drone: i callback che aspettano passano (giro a fasi)
  pausa_giro_();
  cronometro::Misura *m_matrice = new cronometro::Misura("giro.piano_globale.matrice");
  int dim = viewpoint_reachable.size() + 1;
  Eigen::MatrixXd mat;
  mat.resize(dim, dim);
  mat.setZero();
  for (int i = 1; i < dim; ++i) {
    mat(0, i) = viewpoint_reachable_distance[i - 1];
  }

  // Costi fra i punti di vista, nei due versi (col tempo d'imbardata il giro non e' simmetrico:
  // LKH lo risolve come ATSP): per riga un Dijkstra dal punto di vista i verso quelli dopo
  // (TopoGraph::camminiMinimi, 10 dicembre 2026), invece di un A* per coppia.
  {
    auto &grafo = planner_manager_->topo_graph_;
    const double tempo = std::max(0.05, 1e-2 * dim);
    omp_set_num_threads(filiOmp());
    // clang-format off
    #pragma omp parallel for schedule(dynamic)
    // clang-format on
    for (int i = 1; i < dim; i++) {
      const TopoNode::Ptr &a = viewpoint_reachable[i - 1];
      CamminiMinimi cammini;
      grafo->camminiMinimi({a}, vector<TopoNode::Ptr>(viewpoint_reachable.begin() + i,
                                                      viewpoint_reachable.end()),
                           tempo, cammini);
      vector<Eigen::Vector3f> punti;
      for (int j = i + 1; j < dim; j++) {
        const TopoNode::Ptr &b = viewpoint_reachable[j - 1];
        cammini.percorso(b, punti);
        if (punti.size() < 2) {
          mat(i, j) = mat(j, i) = 2e3 + (a->center_ - b->center_).norm();
          continue;
        }
        mat(i, j) = costoPercorso(punti, yawMeta(a), yawMeta(b));
        std::reverse(punti.begin(), punti.end());
        mat(j, i) = costoPercorso(punti, yawMeta(b), yawMeta(a));
      }
    }
  }
  // GIRO PER ZONE (12 dicembre 2026): con giro/zona_peso > 0 ogni passaggio fra due zone (quadrati
  // di giro/zona_lato m in pianta) costa zona_peso s in piu', anche il primo tratto dal drone: il
  // giro finisce una zona prima di passare alla successiva invece di zigzagare fra mete sparse.
  if (zona_peso_ > 0.0 && zona_lato_ > 0.1) {
    auto zona = [&](const Eigen::Vector3f &p) {
      return std::make_pair((int)std::floor(p.x() / zona_lato_), (int)std::floor(p.y() / zona_lato_));
    };
    const auto zona_drone = zona(planner_manager_->topo_graph_->odom_node_->center_);
    std::vector<std::pair<int, int>> zone(dim);
    for (int i = 1; i < dim; ++i) zone[i] = zona(viewpoint_reachable[i - 1]->center_);
    for (int i = 1; i < dim; ++i) {
      if (zone[i] != zona_drone) mat(0, i) += zona_peso_;
      for (int j = 1; j < dim; ++j)
        if (i != j && zone[i] != zone[j]) mat(i, j) += zona_peso_;
    }
  }
  // FINE DEL GIRO. EPIC ("trick 往远走", vai lontano) faceva finire il giro sulla meta piu' lontana
  // dal drone: a esplorazione finita il drone era lontano da casa (rientro 22-64 m in cubicle_office,
  // 7-14% della strada). Con giro/verso_casa > 0 (12 dicembre 2026) l'arco di ritorno costa peso x il
  // tempo in linea d'aria fino alla partenza: l'ultima meta del giro e' vicina a casa.
  for (int i = 1; i < dim; ++i) {
    if (w_casa_ > 0.0)
      mat(i, 0) = 2e3 + w_casa_ * (viewpoint_reachable[i - 1]->center_ - casa_).head<2>().norm() /
                            (ep_->v_max_ / 2.0);
    else
      mat(i, 0) = 2e3 - viewpoint_reachable_distance2[i - 1] * 0.2;
  }
  for (int i = 0; i < dim; ++i) {
    for (int j = 1; j < dim; ++j) {
      for (int k = 1; k < dim; ++k) {
        if (mat(i, j) > mat(i, k) + mat(k, j)) {
          mat(i, j) = mat(i, k) + mat(k, j) + 1e-2;
        }
      }
    }
  }
  // CONTINUITA' DEL GIRO (14 dicembre 2026, giro/continuita s). Il giro si rifa' da capo a ogni
  // ciclo: l'impegno tiene la meta finche' c'e', ma quando sparisce (frontiera vista da lontano: 60-71
  // mete di frontiera su 72-83 lasciate a ~2.5 m, cubicle_office) la nuova prima meta puo' stare da
  // tutt'altra parte, e 3/4 delle inversioni di rotta (~100 m buttati a missione) venivano subito
  // dopo un cambio di meta. Ora la prima meta del giro precedente che c'e' ancora (stesso tipo, entro
  // 1.5 m) parte avvantaggiata di w_continuita_ s su tutte le altre.
  if (w_continuita_ > 0.0 && !giro_prec_.empty()) {
    int succ = -1;
    for (const auto &g : giro_prec_) {
      for (int i = 1; i < dim && succ < 0; ++i)
        if (viewpoint_reachable[i - 1]->tipo_ == g.second &&
            (viewpoint_reachable[i - 1]->center_ - g.first).norm() < 1.5f)
          succ = i;
      if (succ >= 0) break;
    }
    if (succ >= 0)
      for (int j = 1; j < dim; ++j)
        if (j != succ) mat(0, j) += w_continuita_;
  }
  delete m_matrice;
  vector<int> indices;
  indices.reserve(dim);
  ros::Time start_tsp = ros::Time::now();
  cout << "calculate tsp cost matrix cost " << (start_tsp - t2).toSec() * 1000
       << "ms" << endl;
  // LKH lavora solo sulla matrice e sui suoi file: fuori dal blocco del nodo (giro a fasi)
  lascia_blocco_();
  {
    cronometro::Misura m("giro.piano_globale.lkh");
    solveLHK(mat, indices);
  }
  riprendi_blocco_();
  ros::Time end_tsp = ros::Time::now();
  cout << "lkh solver cost: " << (end_tsp - start_tsp).toSec() * 1000 << "ms"
       << endl;
  // if ((end_tsp - start_tsp).toSec() * 1000 > 100)
  //   exit(0);
  // Porting ROS2 (3 dicembre 2026): IMPEGNO SULLA META. Il giro si rifa' a ogni ciclo (0.5-0.75 s) e
  // il suo primo punto cambiava di continuo: in cubicle_office a 2 m/s 212 cambi di meta in 407 s,
  // tenuta mediana 0.7 s (un ciclo), il 37% verso una meta lasciata da poco, salti fino a 21 m da
  // una parte all'altra dell'edificio; strada 445 m dove l'ambiente di addestramento, che decide
  // solo a meta raggiunta, ne fa ~160. Ora la meta scelta resta la prima del giro finche' c'e' (un
  // punto di vista entro 0.5 m: i punti si ricampionano a ogni ciclo), finche' il drone non e' a
  // impegno/raggio m, e finche' il suo costo dal drone non supera impegno/crescita volte quello
  // della scelta piu' impegno/margine s (oppure il doppio del costo iniziale + 10 s di tempo).
  int forzata = -1;
  {
    const Eigen::Vector3f qui = planner_manager_->topo_graph_->odom_node_->center_;
    motivo_cambio_ = meta_impegno_ ? "raggiunta" : "via";
    if (impegno_attivo_ && meta_impegno_ && (meta_impegno_p_ - qui).norm() > impegno_raggio_) {
      motivo_cambio_ = "sparita";
      // TOLLERANZA (12 dicembre 2026): i punti di vista si ricampionano a ogni giro e la meta
      // impegnata ricompare spostata; entro 0.5 m (come prima) il 22-32% dei cambi di meta era la
      // stessa meta spostata di 0.5-1.5 m, e ogni nuova scelta poteva saltare lontano. Con
      // impegno/tolleranza > 0.5 si tiene il punto di vista dello stesso tipo piu' vicino entro quella.
      if (impegno_tolleranza_ <= 0.5) {
        for (int i = 0; i < (int)viewpoint_reachable.size(); ++i)
          if ((viewpoint_reachable[i]->center_ - meta_impegno_p_).norm() < 0.5f) {
            forzata = i;
            break;
          }
      } else {
        float vicina = (float)impegno_tolleranza_;
        for (int i = 0; i < (int)viewpoint_reachable.size(); ++i) {
          if (viewpoint_reachable[i]->tipo_ != meta_impegno_tipo_) continue;
          const float d = (viewpoint_reachable[i]->center_ - meta_impegno_p_).norm();
          if (d < vicina) {
            vicina = d;
            forzata = i;
          }
        }
      }
      if (forzata >= 0) {
        const double costo = viewpoint_reachable_distance2[forzata];
        const double durata = (ros::Time::now() - meta_impegno_t0_).toSec();
        if (costo > impegno_crescita_ * meta_impegno_costo0_ + impegno_margine_) {
          forzata = -1;
          motivo_cambio_ = "costo";
        } else if (durata > 2.0 * meta_impegno_costo0_ + 10.0) {
          forzata = -1;
          motivo_cambio_ = "tempo";
        }
      }
    }
    if (forzata >= 0) {
      indices.erase(std::remove(indices.begin(), indices.end(), forzata + 1), indices.end());
      indices.insert(indices.begin() + 1, forzata + 1);
      meta_impegno_p_ = viewpoint_reachable[forzata]->center_;
    } else if (indices.size() >= 2) {
      meta_impegno_ = true;
      meta_impegno_p_ = viewpoint_reachable[indices[1] - 1]->center_;
      meta_impegno_tipo_ = viewpoint_reachable[indices[1] - 1]->tipo_;
      meta_impegno_costo0_ = viewpoint_reachable_distance2[indices[1] - 1];
      meta_impegno_t0_ = ros::Time::now();
    }
  }
  ed_->global_tour_.clear();
  for (auto &i : indices) {
    if (i == 0) {
      ed_->global_tour_.push_back(
          planner_manager_->topo_graph_->odom_node_->center_);
    } else {
      ed_->global_tour_.emplace_back(viewpoint_reachable[i - 1]->center_);
    }
  }
  giro_prec_.clear();
  for (auto &i : indices)
    if (i > 0) giro_prec_.emplace_back(viewpoint_reachable[i - 1]->center_, viewpoint_reachable[i - 1]->tipo_);
  if (!last_goal_reachable)
    last_frame_value = viewpoint_reachable_distance[indices[1]];

  ros::Time end = ros::Time::now();
  planner_manager_->topo_graph_->removeNodes(viewpoints);
  planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_, VizColor::RED,
                                               "global");

  planner_manager_->local_data_.end_yaw_ = yawMeta(viewpoint_reachable[indices[1] - 1]);
  ed_->tipo_meta_ = viewpoint_reachable[indices[1] - 1]->tipo_;
  ed_->guadagno_meta_ = viewpoint_reachable[indices[1] - 1]->guadagno_;
  copiaMeta(viewpoint_reachable[indices[1] - 1]);
  updateGoalNode();
  return SUCCEED;
}

// 14 dicembre 2026: il nodo della meta (next_goal_node_, un nodo suo che updateGoalNode sposta sul
// punto del giro) prende imbardata, tipo e guadagno del punto di vista scelto. Prima restavano quelli
// di nascita (0: frontiera, prua a est): il passaggio in volo sulle mete foto (foto/vel_passaggio,
// callExplorationPlanner, "meta->tipo_ == 1") non scattava mai, il controllo d'arrivo della FSM
// confrontava la prua del drone con l'est e i costi dalla meta corrente (getPathCost, costoCammino)
// contavano la rotazione da 0.
void FastExplorationManager::copiaMeta(const TopoNode::Ptr &vp) {
  if (!vp || !copia_meta_) return;
  ed_->next_goal_node_->yaw_ = vp->yaw_;
  ed_->next_goal_node_->tipo_ = vp->tipo_;
  ed_->next_goal_node_->guadagno_ = vp->guadagno_;
}

// ISPEZIONE DEGLI OGGETTI (14 dicembre 2026, vedi ispezione.h): in testa a planGlobalPath. -1 =
// nessun giro d'ispezione, si esplora; altrimenti la meta e' la tappa corrente del giro, con la prua
// verso il centro dell'oggetto, e il giro globale ha due punti (drone, tappa) come con la politica.
int FastExplorationManager::pianoIspezione(const Eigen::Vector3d &pos) {
  const double ora = ros::Time::now().toSec();
  auto &mappa = planner_manager_->lidar_map_interface_;
  // quota di volo DOVE STA IL DRONE: al centro dell'oggetto la mappa del terreno prende l'oggetto per
  // suolo (tetto di un SUV a 2.15 m -> giro a 3.4 m, 14 dicembre 2026)
  auto quota_volo = [&](double, double) -> double {
    if (mappa->suoloAttivo()) return mappa->quotaVolo(float(pos.x()), float(pos.y()));
    return std::min(std::max(pos.z(), double(mappa->lp_->quota_volo_min_)), double(mappa->lp_->quota_volo_max_));
  };
  // tappe fuori dalla zona da esplorare (in pianta, 0.3 m di margine) come dentro un ostacolo: il percorso
  // non ci arriva e la FSM le escludeva solo dopo i fallimenti (auto al bordo del parco, 14 dicembre 2026:
  // tre tappe, giro da 101 s contro 56-64). La quota no: l'anello alto sta sopra la zona (3.1 m contro 2.2).
  const Eigen::Vector3f zmin = mappa->lp_->global_box_min_boundary_, zmax = mappa->lp_->global_box_max_boundary_;
  auto dist_occ = [&](const Eigen::Vector3d &p) {
    if (p.x() < zmin.x() + 0.3 || p.y() < zmin.y() + 0.3 || p.x() > zmax.x() - 0.3 || p.y() > zmax.y() - 0.3)
      return 0.0;
    return double(mappa->getDisToOcc(p));
  };
  if (ispezione_.attiva()) {
    ispezione_.avanza(pos, ora);
    // tappa esclusa dalla FSM (percorso fallito di continuo): la successiva
    if (ispezione_.attiva())
      for (const auto &e : meteEscluse())
        if ((ispezione_.tappa().cast<float>() - e).norm() < 0.5f) {
          ROS_WARN("[ispezione] tappa %zu irraggiungibile: la salto", ispezione_.indice());
          ispezione_.salta(ora);
          break;
        }
  }
  if (!ispezione_.attiva()) {
    // fascia in cui il pianificatore tiene i punti del percorso (FastPlannerManager: pavimento e tetto
    // del ponte, tetto alzato di ispezione/rialzo durante il giro); col volo dal suolo il pavimento e'
    // la quota di volo li'
    // (5 e 10 cm di margine: il ponte rialza i riferimenti sotto il suo pavimento, 0.1 m sopra volo/quota_min)
    const double fondo = mappa->suoloAttivo() ? quota_volo(pos.x(), pos.y())
                                              : double(mappa->lp_->quota_volo_min_) + 0.15;
    const double cielo = mappa->suoloAttivo() ? quota_volo(pos.x(), pos.y()) + ispezione_.rialzo
                                              : double(mappa->lp_->quota_volo_max_) + ispezione_.rialzo - 0.1;
    if (!ispezione_.scegli(pos, quota_volo, dist_occ, ora, fondo, cielo)) return -1;
    const auto &o = ispezione_.oggetto();
    std::string quote;
    for (double z : ispezione_.quote()) quote += (quote.empty() ? "" : " poi ") + std::to_string(z).substr(0, 4);
    ROS_WARN("[ispezione] giro attorno all'oggetto %d (%s) in (%.1f, %.1f, %.1f), %.1f x %.1f x %.1f m: "
             "%zu tappe a %.1f m, %zu anelli a quota %s m", o.id, o.classe.c_str(), o.centro.x(), o.centro.y(),
             o.centro.z(), o.dimensioni.x(), o.dimensioni.y(), o.dimensioni.z(), ispezione_.tappe(),
             ispezione_.raggio(), ispezione_.quote().size(), quote.c_str());
  }
  const Eigen::Vector3f tappa = ispezione_.tappa().cast<float>();
  ed_->global_tour_.clear();
  ed_->global_tour_.emplace_back(pos.cast<float>());
  ed_->global_tour_.emplace_back(tappa);
  const double yaw = ispezione_.yawTappa();
  planner_manager_->local_data_.end_yaw_ = yaw;
  ed_->tipo_meta_ = 2;
  ed_->guadagno_meta_ = 0.0;
  ed_->next_goal_node_->yaw_ = float(yaw);
  ed_->next_goal_node_->tipo_ = 2;
  updateGoalNode();
  planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_, VizColor::RED, "global");
  return SUCCEED;
}

void FastExplorationManager::solveLHK(Eigen::MatrixXd &cost_mat,
                                      vector<int> &indices) {
  // Solve linear homogeneous kernel
  // Write params and cost matrix to problem file
  int dimension = cost_mat.rows();
  if (dimension < 3)
    return;
  ofstream prob_file(ep_->tsp_dir_ + "/single.tsp");
  // Problem specification part, follow the format of TSPLIB

  string prob_spec =
      "NAME : single\nTYPE : ATSP\nDIMENSION : " + to_string(dimension) +
      "\nEDGE_WEIGHT_TYPE : "
      "EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";

  // string prob_spec = "NAME : single\nTYPE : TSP\nDIMENSION : " +
  // to_string(dimension) +
  //     "\nEDGE_WEIGHT_TYPE : "
  //     "EXPLICIT\nEDGE_WEIGHT_FORMAT : LOWER_ROW\nEDGE_WEIGHT_SECTION\n";

  prob_file << prob_spec;
  // prob_file << "TYPE : TSP\n";
  // prob_file << "EDGE_WEIGHT_FORMAT : LOWER_ROW\n";
  // Problem data part
  const int scale = 100;

  // Use Asymmetric TSP
  for (int i = 0; i < dimension; ++i) {
    for (int j = 0; j < dimension; ++j) {
      int int_cost = cost_mat(i, j) * scale;
      prob_file << int_cost << " ";
    }
    prob_file << "\n";
  }

  prob_file << "EOF";
  prob_file.close();

  // Call LKH TSP solver
  solveTSPLKH((ep_->tsp_dir_ + "/single.par").c_str());

  // Read optimal tour from the tour section of result file
  ifstream res_file(ep_->tsp_dir_ + "/single.txt");
  string res;
  while (getline(res_file, res)) {
    // Go to tour section
    if (res.compare("TOUR_SECTION") == 0)
      break;
  }

  // Read path for ATSP formulation
  while (getline(res_file, res)) {

    // Read indices of frontiers in optimal tour
    int id = stoi(res);
    if (id == -1)
      break;
    indices.push_back(id - 1); // Idx of solver-2 == Idx of frontier
  }

  res_file.close();
}

void FastExplorationManager::updateGoalNode() {
  if (ed_->global_tour_.empty())
    return;
  Eigen::Vector3f goal = ed_->global_tour_[1];
  // Porting ROS2 (3 dicembre 2026): una riga a ogni cambio di meta, per studiare il giro globale
  // (strada ripercorsa: in cubicle_office il 46% delle celle da 1 m attraversate piu' volte).
  if ((goal - ed_->next_goal_node_->center_).norm() > 0.3f) {
    const Eigen::Vector3f da = ed_->global_tour_[0];
    ROS_INFO("[meta] (%.1f, %.1f, %.1f) a %.1f m in linea d'aria, giro di %zu mete, %s, guadagno %.0f, "
             "precedente %s",
             goal.x(), goal.y(), goal.z(), (goal - da).norm(), ed_->global_tour_.size() - 1,
             ed_->tipo_meta_ == 1 ? "foto" : (ed_->tipo_meta_ == 2 ? "ispezione" : "frontiera"),
             ed_->guadagno_meta_, motivo_cambio_.c_str());
  }

  struct PairPtrHash {
    std::size_t
    operator()(const std::pair<TopoNode::Ptr, TopoNode::Ptr> &p) const {
      return std::hash<TopoNode::Ptr>()(p.first) ^
             std::hash<TopoNode::Ptr>()(p.second);
    }
  };

  Eigen::Vector3i idx;
  planner_manager_->topo_graph_->getIndex(goal, idx);
  vector<TopoNode::Ptr> pre_nbrs;
  for (int i = -1; i <= 1; i++)
    for (int j = -1; j <= 1; j++)
      for (int k = -1; k <= 1; k++) {
        Eigen::Vector3i tmp_idx = idx;
        tmp_idx(0) = idx(0) + i;
        tmp_idx(1) = idx(1) + j;
        tmp_idx(2) = idx(2) + k;
        auto region = planner_manager_->topo_graph_->getRegionNode(tmp_idx);
        if (region) {
          for (auto &topo : region->topo_nodes_) {
            if (topo == ed_->next_goal_node_)
              continue;
            pre_nbrs.emplace_back(topo);
          }
        }
      }
  std::unordered_map<std::pair<TopoNode::Ptr, TopoNode::Ptr>,
                     vector<Eigen::Vector3f>, PairPtrHash>
      edge2insert;
  mutex edge2insert_mtx;
  omp_set_num_threads(filiOmp());
  // clang-format off
  #pragma omp parallel for
  // clang-format on
  for (auto &nbr : pre_nbrs) {
    vector<Eigen::Vector3f> path;
    int res = planner_manager_->topo_graph_->parallel_bubble_astar_->search(
        goal, nbr->center_, path, 1e-3);
    if (res == ParallelBubbleAstar::REACH_END &&
        planner_manager_->topo_graph_->parallel_bubble_astar_
            ->collisionCheck_shortenPath(path)) {
      edge2insert_mtx.lock();
      edge2insert.insert({std::make_pair(ed_->next_goal_node_, nbr), path});
      edge2insert_mtx.unlock();
    }
  }
  // 更新goal节点
  ed_->next_goal_node_->center_ = goal;
  ed_->next_goal_node_->is_viewpoint_ = true;
  if (edge2insert.size() > 0) {
    planner_manager_->topo_graph_->removeNode(ed_->next_goal_node_);
    for (auto &edge : edge2insert) {
      ed_->next_goal_node_->neighbors_.insert(edge.first.second);
      ed_->next_goal_node_->paths_.insert({edge.first.second, edge.second});
      double cost;
      planner_manager_->topo_graph_->parallel_bubble_astar_->calculatePathCost(
          edge.second, cost);
      ed_->next_goal_node_->weight_[edge.first.second] = cost;
      auto nbr = edge.first.second;
      nbr->neighbors_.insert(ed_->next_goal_node_);
      nbr->weight_[ed_->next_goal_node_] = cost;
      vector<Eigen::Vector3f> path = edge.second;
      std::reverse(path.begin(), path.end());
      nbr->paths_[ed_->next_goal_node_] = path;
    }
  }
}
} // namespace fast_planner