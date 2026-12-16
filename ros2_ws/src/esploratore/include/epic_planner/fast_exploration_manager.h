/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-21 21:31:51
 * @LastEditTime: 2024-03-10 11:39:33
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */

#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <Eigen/Eigen>
#include <epic_planner/ispezione.h>
#include <epic_planner/politica.h>
#include <functional>
#include <frontier_manager/frontier_manager.h>
#include <memory>
#include <omp.h>
#include <opencv2/opencv.hpp>
#include <pointcloud_topo/graph.h>
#include <plan_manage/planner_manager.h>
#include <esploratore/ros_compat.hpp>
#include <vector>
using Eigen::Vector3d;
using std::shared_ptr;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class EDTEnvironment;
class SDFMap;
class FastPlannerManager;
struct ExplorationParam;
struct ExplorationData;

enum EXPL_RESULT { NO_FRONTIER, FAIL, START_FAIL, SUCCEED };

class FastExplorationManager {
public:
  typedef shared_ptr<FastExplorationManager> Ptr;
  FastExplorationManager();
  ~FastExplorationManager();
  shared_ptr<ExplorationData> ed_;
  shared_ptr<ExplorationParam> ep_;
  ros::Timer frontier_timer_;
  FrontierManager::Ptr frontier_manager_ptr_;
  double goal_yaw;

  shared_ptr<FastPlannerManager> planner_manager_;
  // ViewpointForest::Ptr vps_forest_;
  double getPathCost(TopoNode::Ptr &n1, Eigen::Vector3d v1, float &yaw1, TopoNode::Ptr &n2, float &yaw2,
                     double *lunghezza = nullptr);
  double costoPercorso(const vector<Eigen::Vector3f> &path, double yaw1, double yaw2,
                       double *lunghezza = nullptr) const;
  // Porting ROS2 (fase 5): meta scelta dalla politica ad attenzione (addestramento/), se attiva
  int sceltaPolitica(const vector<TopoNode::Ptr> &vp, const vector<double> &lunghezze,
                     const Eigen::Vector3d &pos);
  void impostaVia(const Eigen::Vector3f &casa, double t) { casa_ = casa; t_via_ = t; }
  esploratore::PoliticaMete politica_;
  // giro d'ispezione attorno agli oggetti riconosciuti (ispezione.h, pianoIspezione)
  Ispezione ispezione_;
  int pianoIspezione(const Eigen::Vector3d &pos);
  bool politica_attiva_ = false;
  int politica_k_ = 30;
  double politica_vel_ = 0.85;
  Eigen::Vector3f casa_ = Eigen::Vector3f::Zero();
  double t_via_ = 0.0;
  // meta scelta dalla rete: si tiene finche' c'e' ed e' lontana (vedi sceltaPolitica)
  bool meta_rete_ = false;
  Eigen::Vector3f meta_rete_p_ = Eigen::Vector3f::Zero();
  // meta del giro classico a cui ci si e' impegnati (vedi planGlobalPath, impegno.*)
  bool impegno_attivo_ = true;
  double impegno_raggio_ = 0.5, impegno_crescita_ = 1.5, impegno_margine_ = 3.0;
  double impegno_tolleranza_ = 0.5;   // la meta impegnata si riconosce entro tanti m (stesso tipo)
  int meta_impegno_tipo_ = 0;
  bool meta_impegno_ = false;
  Eigen::Vector3f meta_impegno_p_ = Eigen::Vector3f::Zero();
  double meta_impegno_costo0_ = 0.0;
  ros::Time meta_impegno_t0_;
  // perche' la meta precedente e' stata lasciata (registro [meta]): raggiunta, sparita, costo, tempo
  std::string motivo_cambio_ = "via";
  // NAVIGAZIONE SENZA GIRI E SENZA RITORNI (12 dicembre 2026, vedi planGlobalPath):
  // prua/frontiera_libera: le mete di frontiera non impongono l'imbardata (NaN: si guarda dove si va);
  // inversione/peso, inversione/acc: penalita' del primo tratto contro la velocita' attuale
  bool prua_libera_ = true;
  double w_inversione_ = 2.0, acc_inversione_ = 2.0;
  double w_casa_ = 0.0;   // giro/verso_casa: il giro finisce verso la partenza
  double zona_lato_ = 6.0, zona_peso_ = 0.0;
  // giro/continuita: il giro precedente (punti di vista e tipo, in ordine) e il peso in s
  std::vector<std::pair<Eigen::Vector3f, int>> giro_prec_;
  double w_continuita_ = 0.0;   // giro/zona_lato, giro/zona_peso: giro per zone
  // imbardata, tipo e guadagno del punto di vista scelto nel nodo della meta (meta/copia; vedi .cpp)
  void copiaMeta(const TopoNode::Ptr &vp);
  bool copia_meta_ = true;
  double yawMeta(const TopoNode::Ptr &n) const;
  double penalitaInversione(const vector<Eigen::Vector3f> &percorso, const Eigen::Vector3d &vel) const;
  void escludiMeta(const Eigen::Vector3f &p, double durata, const char *motivo);
  std::vector<Eigen::Vector3f> meteEscluse();
  // costo come getPathCost, sul percorso trovato da TopoGraph::camminiMinimi
  double costoCammino(const CamminiMinimi &cammini, const TopoNode::Ptr &da, double yaw_da,
                      const TopoNode::Ptr &a, double *lunghezza = nullptr) const;
  // GIRO A FASI (10 dicembre 2026): planGlobalPath gira nel thread del giro (FastExplorationFSM),
  // col blocco del nodo; fra una fase e l'altra pausa_giro_ lo lascia ai callback che aspettano, e
  // LKH gira fuori dal blocco (lascia_blocco_ / riprendi_blocco_). Li imposta la FSM; di serie
  // non fanno niente.
  std::function<void()> pausa_giro_ = [] {};
  std::function<void()> lascia_blocco_ = [] {};
  std::function<void()> riprendi_blocco_ = [] {};
  double getPathCostWithoutTopo(TopoNode::Ptr &n1, Eigen::Vector3d v1, float &yaw1, TopoNode::Ptr &n2, float &yaw2);
  void initialize(ros::NodeHandle &nh, FrontierManager::Ptr frt_manager,
                  FastPlannerManager::Ptr planner_manager);
  int planGlobalPath(const Vector3d &pos, const Vector3d &vel);
  // Porting ROS2: percorso sulla nuvola (A* a bolle), senza il grafo topologico: la riserva quando
  // il grafo, che cresce solo dove il drone e' passato, non arriva a una meta.
  // Con `pausa` (giro a fasi) la ricerca va a fette di riserva_diretta/fetta s, con la pausa fra una
  // fetta e l'altra.
  bool percorsoDiretto(const Eigen::Vector3f &da, const Eigen::Vector3f &a,
                       vector<Eigen::Vector3f> &path, double tempo, int *esito = nullptr,
                       const std::function<void()> &pausa = nullptr);
  void solveLHK(Eigen::MatrixXd &cost_mat, vector<int> &indices);

  void surfaceFrtCalllback(const ros::TimerEvent &e);
  void goalCallback(const geometry_msgs::PoseStampedConstPtr &msg);
  void updateGoalNode();
};

} // namespace fast_planner

#endif