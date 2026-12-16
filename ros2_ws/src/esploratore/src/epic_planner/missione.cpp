// CONTRATTO CON LO STACK DEL PROGETTO (porting ROS2 di EPIC, 30 novembre 2026).
//
// EPIC e' nato per MARSIM e px4ctrl: partiva da un waypoint_generator, a esplorazione finita
// restava in volo fermo e atterrava solo a batteria scarica. Qui la macchina a stati parla con
// ponti e script del progetto come faceva C2-Explorer (vedi il punto PIANIFICATORE di
// drone_bringup/launch/esplorazione.launch.py e drone_bringup/scripts/volo_prova.py):
//
//   - exploration_ready (transient_local): pronto al via a decollo e giro conclusi (volo_pronto),
//     con odometria e mappa; lo legge scripts/wait_ready.py;
//   - il via su /move_base_simple/goal (assoluto, uno per tutti i droni);
//   - a esplorazione finita (nessuna frontiera per conferma_fine secondi, o tetto di tempo) la
//     riga "Drone N has finished exploration", poi RIENTRO al punto del via lungo il grafo di EPIC
//     e land_request ("[Rientro] Drone N arrivato" / "tempo scaduto");
//   - flight_terminated dal ponte (stima persa, disarmo): si smette di pianificare;
//   - il servizio sdf_map/save_map salva la mappa (la nuvola dell'ikd-Tree di EPIC) dove gli
//     script la cercano.
#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <plan_manage/planner_manager.h>

#include <fstream>
#include <limits>

using std::placeholders::_1;
using std::placeholders::_2;

namespace fast_planner {

bool FastExplorationFSM::inEsplorazione() const {
  return fd_->trigger_ && (state_ == PLAN_TRAJ || state_ == EXEC_TRAJ || state_ == CAUTION ||
                           state_ == FINISH);
}

void FastExplorationFSM::initMissione() {
  auto &n = ros_compat::nodo();
  ros::NodeHandle nh;
  nh.param("missione/drone_id", drone_id_, 1);
  nh.param("esplorazione/tempo_max", tempo_max_esplorazione_, 0.0);
  nh.param("missione/tempo_max_rientro", tempo_max_rientro_, 120.0);
  nh.param("missione/conferma_fine", conferma_fine_, 3.0);
  nh.param("missione/cartella_diagnosi", cartella_diagnosi_, std::string("/tmp"));
  nh.param("missione/percorso_mappa", percorso_mappa_,
           std::string("/tmp/c2x_explored_map_drone") + std::to_string(drone_id_) + ".pcd");

  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  via_sub_ = n->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", latched,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
        ros_compat::BloccoNodo blocco;
        triggerCallback(m);
      });
  volo_pronto_sub_ = n->create_subscription<std_msgs::msg::Bool>(
      "volo_pronto", latched, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        ros_compat::BloccoNodo blocco;
        volo_pronto_ = volo_pronto_ || m->data;
      });
  fine_volo_sub_ = n->create_subscription<std_msgs::msg::Empty>(
      "flight_terminated", latched, [this](std_msgs::msg::Empty::ConstSharedPtr) {
        ros_compat::BloccoNodo blocco;
        if (state_ == ATTERRATO) return;
        ROS_ERROR("[esploratore] Drone %d: VOLO INTERROTTO dal ponte dei comandi, smetto di "
                  "pianificare", drone_id_);
        stopTraj();
        transitState(ATTERRATO, "flight_terminated", true);
      });
  pronto_pub_ = n->create_publisher<c2x_msgs::msg::ExplorationReady>("exploration_ready", latched);
  // ISPEZIONE DEGLI OGGETTI (14 dicembre 2026, ispezione.h): gli oggetti confermati arrivano da
  // rileva_oggetti.py su <ns>/oggetti; inizio, fine e salti dei giri vanno su <ns>/ispezioni
  ispezioni_pub_ = n->create_publisher<std_msgs::msg::String>("ispezioni", rclcpp::QoS(20).reliable());
  expl_manager_->ispezione_.annuncia = [this](const std::string &s) {
    std_msgs::msg::String msg;
    msg.data = s;
    ispezioni_pub_->publish(msg);
    ROS_WARN("[ispezione] oggetto %s", s.c_str());
  };
  oggetti_sub_ = n->create_subscription<std_msgs::msg::String>(
      "oggetti", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
        ros_compat::BloccoNodo blocco;
        expl_manager_->ispezione_.aggiorna(msg->data);
      });
  salva_mappa_srv_ = n->create_service<std_srvs::srv::Trigger>(
      "sdf_map/save_map", std::bind(&FastExplorationFSM::salvaMappa, this, _1, _2));
}

void FastExplorationFSM::pubblicaPronto() {
  static ros::Time ultimo;
  if ((ros::Time::now() - ultimo).toSec() < 1.0) return;
  ultimo = ros::Time::now();
  c2x_msgs::msg::ExplorationReady m;
  m.drone_id = drone_id_;
  m.odom_ok = fd_->have_odom_;
  m.map_ok = !planner_manager_->lidar_map_interface_->ld_->lidar_cloud_.points.empty();
  m.num_frontiers = static_cast<int32_t>(expl_manager_->frontier_manager_ptr_->cluster_list_.size());
  m.ready = m.odom_ok && m.map_ok && volo_pronto_;
  pronto_pub_->publish(m);
}

// In FINISH: la fine si dichiara solo se resta FINISH per conferma_fine secondi (EPIC torna da
// solo in PLAN_TRAJ se il giro globale trova frontiere nuove).
void FastExplorationFSM::controllaFine() {
  if (fine_dichiarata_) return;
  if (t_fine_.isZero()) t_fine_ = ros::Time::now();   // lo azzera transitState entrando in FINISH
  if ((ros::Time::now() - t_fine_).toSec() < conferma_fine_) return;
  fine_dichiarata_ = true;
  ROS_WARN("[esploratore] Drone %d has finished exploration (%.1f s dal via)", drone_id_,
           (ros::Time::now() - t_via_).toSec());
  // Diagnostica: le frontiere rimaste e perche' sono fuori dal giro (scripts di analisi).
  expl_manager_->frontier_manager_ptr_->scriviAmmassi(
      cartella_diagnosi_ + "/esploratore_ammassi_drone" + std::to_string(drone_id_) + ".csv");
  expl_manager_->frontier_manager_ptr_->scriviZoneFoto(
      cartella_diagnosi_ + "/esploratore_zone_foto_drone" + std::to_string(drone_id_) + ".csv");
  expl_manager_->frontier_manager_ptr_->scriviCelleFoto(
      cartella_diagnosi_ + "/esploratore_celle_foto_drone" + std::to_string(drone_id_) + ".csv");
  ROS_WARN("[esploratore] Drone %d %s", drone_id_,
           expl_manager_->frontier_manager_ptr_->statoFoto().c_str());
  t_rientro_ = ros::Time::now();
  t_piano_rientro_ = ros::Time();
  transitState(RIENTRO, "fine dell'esplorazione: rientro");
}

void FastExplorationFSM::atterra(const std::string &motivo) {
  land_pub_.publish(std_msgs::Empty());
  ROS_WARN("[Rientro] Drone %d %s: atterraggio", drone_id_, motivo.c_str());
  transitState(ATTERRATO, motivo);
}

// Traiettoria lungo un percorso, come la parte finale di callExplorationPlanner.
int FastExplorationFSM::pianificaLungo(vector<Eigen::Vector3f> &percorso) {
  auto info = &planner_manager_->local_data_;
  if (!fd_->static_state_) {
    double t = (ros::Time::now() - info->start_time_).toSec() + fp_->replan_time_;
    t = std::min(t, info->duration_);
    percorso.insert(percorso.begin(), info->minco_traj_.getPos(t).cast<float>());
  }
  vector<Eigen::Vector3f> fitto{percorso.front()};
  for (size_t i = 1; i < percorso.size();) {
    const Eigen::Vector3f fine = fitto.back();
    const float d = (percorso[i] - fine).norm();
    if (d > 1.0f) {
      fitto.push_back(fine + (percorso[i] - fine).normalized());
    } else if (d < 0.01f) {
      ++i;
    } else {
      fitto.push_back(percorso[i++]);
    }
  }
  if (fitto.size() < 2) return FAIL;
  if (!planner_manager_->planExploreTraj(fitto, fd_->static_state_)) return FAIL;
  planner_manager_->polyTraj2ROSMsg(fd_->newest_traj_, info->start_time_);
  planner_manager_->polyYawTraj2ROSMsg(fd_->newest_yaw_traj_, info->start_time_);
  poly_yaw_traj_pub_.publish(fd_->newest_yaw_traj_);
  poly_traj_pub_.publish(fd_->newest_traj_);
  fd_->static_state_ = false;
  return SUCCEED;
}

// Meta del rientro. NON il primo nodo storico del grafo: EPIC comincia a costruire il grafo con
// il drone ancora a terra, e quel nodo sta sul pavimento (cubicle_office, 1 dicembre 2026: la
// traiettoria finale scendeva a terra, ogni piano bocciato dal controllo di collisione, rientro
// scaduto dopo 120 s e atterraggio a 14 m dalla partenza). Si crea un nodo nel punto del via, a
// quota di volo, e lo si RIFA' a ogni tentativo: EPIC ricostruisce i nodi di una regione quando ci
// arrivano punti nuovi (TopoGraph::updateSkeleton) e cancella anche quelli aggiunti da fuori, e
// tornando il drone rivede proprio la partenza (cubicle_office, 1 dicembre 11:19: nodo creato una
// volta sola, isolato dopo 35 s di rientro, "nessun percorso" per 80 s, atterraggio a 12.8 m).
// Se non si collega al grafo, il nodo storico piu' vicino che stia in quota.
void FastExplorationFSM::aggiornaCasa() {
  auto &grafo = planner_manager_->topo_graph_;
  if (casa_nostra_) planner_manager_->fast_searcher_->removeTopoNode(casa_nodo_);
  casa_nodo_ = planner_manager_->fast_searcher_->createTopoNode(casa_, Eigen::Vector3f::Zero());
  casa_nostra_ = casa_nodo_ != nullptr;
  if (casa_nostra_) return;
  float migliore = std::numeric_limits<float>::max();
  for (auto &nodo : grafo->history_odom_nodes_) {
    if (nodo->center_.z() < 0.8f) continue;
    const float d = (nodo->center_ - casa_).norm();
    if (d < migliore) { migliore = d; casa_nodo_ = nodo; }
  }
  if (casa_nodo_ != nullptr)
    ROS_WARN_THROTTLE(10.0, "[Rientro] meta: nodo storico a %.1f m dal punto del via", migliore);
}

void FastExplorationFSM::statoRientro() {
  const Eigen::Vector3f meta = casa_nodo_ ? casa_nodo_->center_ : casa_;
  const float lontano = std::min((fd_->odom_pos_ - casa_).head<2>().norm(),
                                 (fd_->odom_pos_ - meta).head<2>().norm());
  if (lontano < 0.5f && fd_->odom_vel_.norm() < 0.3f) {
    stopTraj();
    atterra("arrivato alla partenza");
    return;
  }
  if ((ros::Time::now() - t_rientro_).toSec() > tempo_max_rientro_) {
    stopTraj();
    atterra("tempo scaduto");
    return;
  }
  double t_collisione;
  const bool sicura = planner_manager_->checkTrajCollision(t_collisione);
  if (!sicura && t_collisione < fp_->replan_time_ + 0.2) stopTraj();
  // Si ripianifica ogni 2 s, o subito se la traiettoria non e' piu' sicura.
  if (sicura && !t_piano_rientro_.isZero() && (ros::Time::now() - t_piano_rientro_).toSec() < 2.0)
    return;
  // grafo a meta' fra due fasi del giro (TopoGraph::in_modifica_): si riprova al prossimo ciclo
  if (planner_manager_->topo_graph_->in_modifica_) return;
  t_piano_rientro_ = ros::Time::now();
  auto &grafo = planner_manager_->topo_graph_;
  if (grafo->odom_node_->neighbors_.empty()) return;
  aggiornaCasa();
  if (casa_nodo_ == nullptr) return;
  vector<Eigen::Vector3f> percorso;
  int res = planner_manager_->fast_searcher_->search(grafo->odom_node_, fd_->odom_vel_, casa_nodo_,
                                                     0.2, percorso);
  // Il grafo non arriva alla partenza: percorso sulla nuvola (vedi percorsoDiretto).
  if ((res != ParallelBubbleAstar::REACH_END || percorso.empty()) &&
      expl_manager_->percorsoDiretto(fd_->odom_pos_, casa_nodo_->center_, percorso, 0.05))
    res = ParallelBubbleAstar::REACH_END;
  if (res != ParallelBubbleAstar::REACH_END || percorso.empty()) {
    ROS_WARN_THROTTLE(2.0, "[Rientro] nessun percorso verso la partenza (%d), riprovo", res);
    return;
  }
  if (pianificaLungo(percorso) != SUCCEED)
    ROS_WARN_THROTTLE(2.0, "[Rientro] traiettoria verso la partenza non riuscita, riprovo");
}

void FastExplorationFSM::salvaMappa(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                    std::shared_ptr<std_srvs::srv::Trigger::Response> risposta) {
  ros_compat::BloccoNodo blocco;
  PointVector punti;
  planner_manager_->lidar_map_interface_->puntiMappa(punti);
  if (punti.empty()) {
    risposta->success = false;
    risposta->message = "mappa vuota";
    return;
  }
  std::ofstream f(percorso_mappa_, std::ios::binary);
  f << "# .PCD v0.7 - mappa di EPIC (ikd-Tree)\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
    << "COUNT 1 1 1\nWIDTH " << punti.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
    << punti.size() << "\nDATA binary\n";
  for (const auto &p : punti) {
    const float xyz[3] = {p.x, p.y, p.z};
    f.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
  }
  risposta->success = static_cast<bool>(f);
  risposta->message = std::to_string(punti.size()) + " punti in " + percorso_mappa_;
  ROS_INFO("[esploratore] mappa salvata: %s", risposta->message.c_str());
}

}  // namespace fast_planner
