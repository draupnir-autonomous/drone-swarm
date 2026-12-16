/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-02-29 16:54:46
 * @LastEditTime: 2024-03-11 13:22:44
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */

#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <esploratore/cronometro.hpp>
#include <esploratore/cpu.hpp>
#include <epic_planner/fast_exploration_manager.h>
#include <plan_manage/planner_manager.h>
#include <esploratore/ros_compat.hpp>
#include <traj_utils/planning_visualization.h>
using Eigen::Vector3d;
using Eigen::Vector4d;
bool debug_planner;
typedef visualization_msgs::Marker Marker;
typedef visualization_msgs::MarkerArray MarkerArray;

void FastExplorationFSM::FSMCallback(const ros::TimerEvent &e) {
  cronometro::Misura m_fsm("fsm");
  // Ogni 10 s: tempo del nodo per componente (vedi cronometro.hpp)
  {
    static ros::WallTime ultimo_cpu = ros::WallTime::now();
    if ((ros::WallTime::now() - ultimo_cpu).toSec() >= 10.0) {
      ultimo_cpu = ros::WallTime::now();
      ROS_INFO("[cpu] %s", cronometro::riassunto().c_str());
    }
  }
  pubState();
  switch (state_) {
  case INIT: {
    if (!fd_->have_odom_) {
      ROS_WARN_THROTTLE(1.0, "no odom.");
      return;
    }
    transitState(WAIT_TRIGGER, "FSM");
    break;
  }

  case WAIT_TRIGGER: {
    ROS_WARN_THROTTLE(1.0, "wait for trigger.");
    pubblicaPronto();
    break;
  }

  case FINISH: {
    // stopTraj();
    double collision_time = 0.0;
    bool safe = planner_manager_->checkTrajCollision(collision_time);
    if (!safe) {
      stopTraj();
    }
    ROS_WARN_THROTTLE(1.0, "Finished.");
    controllaFine();
    break;
  }

  case PLAN_TRAJ: {
    if (!fd_->trigger_)
      return;
    // Tetto al tempo di esplorazione (esplorazione.tempo_max, 0 = nessuno): poi rientro.
    if (tempo_max_esplorazione_ > 0.0 &&
        (ros::Time::now() - t_via_).toSec() > tempo_max_esplorazione_) {
      transitState(FINISH, "tempo massimo di esplorazione");
      return;
    }
    if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty())
      return;
    // grafo a meta' fra due fasi del giro (TopoGraph::in_modifica_): si pianifica dopo
    if (planner_manager_->topo_graph_->in_modifica_)
      return;
    ros::Time start = ros::Time::now();
    // 要报min-step的case
    LocalTrajData *info = &planner_manager_->local_data_;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double time_to_end = info->duration_ - t_cur;
    if (expl_manager_->ed_->global_tour_.size() >= 2) {
      Eigen::Vector3f goal = expl_manager_->ed_->global_tour_[1];
      // 0.3 m e giro di qualunque lunghezza (3 dicembre 2026): con l'impegno sulla meta anche il giro
      // classico teneva per primo un punto di vista gia' raggiunto (la sua zona da li' non risulta
      // fotografata) e ci pianificava traiettorie di 0.00 m all'infinito; il drone a meta oscilla di
      // qualche centimetro attorno a lei.
      // (le tappe del giro d'ispezione, meta di tipo 2, avanzano in pianoIspezione)
      if (expl_manager_->ed_->tipo_meta_ != 2 && (goal - fd_->odom_pos_).norm() < 0.3) {
        // Porting ROS2: la meta e' gia' sotto il drone ma e' ancora nel giro (cio' che doveva
        // vedere non si vede da li'): esclusa per un po', e la ripianificazione passa alle altre.
        // Con le mete della rete il giro ha sempre 2 punti: la rete risceglieva la stessa meta e
        // FINISH <-> PLAN_TRAJ andava avanti (cubicle_office, 2 dic 2026: 6882 volte, drone fermo
        // il 96% di 28 minuti).
        float dyaw = 0.0f;
        // meta di frontiera con prua libera (12 dicembre 2026): nessuna imbardata da raggiungere
        if (expl_manager_->ed_->next_goal_node_ &&
            !std::isnan(expl_manager_->yawMeta(expl_manager_->ed_->next_goal_node_)))
          dyaw = std::fabs(std::remainder(
              expl_manager_->ed_->next_goal_node_->yaw_ - fd_->odom_yaw_, 2.0 * M_PI));
        // prua ancora lontana da quella della meta (oltre 20 gradi): deve girarsi per vedere,
        // la pianificazione continua (le traiettorie brevi ruotano la prua verso la finale)
        if (dyaw < 0.35f) {
          ROS_INFO("[meta raggiunta] ancora nel giro (imbardata a %.0f gradi da quella della meta)",
                   dyaw * 180.0 / M_PI);
          expl_manager_->escludiMeta(goal, expl_manager_->ep_->esclusione_durata_,
                                     "raggiunta ma ancora nel giro");
          // un solo punto: come EPIC; altrimenti si aspetta il giro nuovo (senza la meta esclusa)
          if (expl_manager_->ed_->global_tour_.size() == 2) transitState(FINISH, "fsm");
          return;
        }
      }
    }
    ros::Time tplan = ros::Time::now();
    exec_timer_.stop();
    int res;
    {
      cronometro::Misura m("fsm.traiettoria");
      res = callExplorationPlanner();
    }
    exec_timer_.start();
    ROS_INFO("\033[31m call planner \033[0m: %.3f",
             (ros::Time::now() - tplan).toSec() * 1000.0);
    // Porting ROS2: fallimenti di fila verso la stessa meta -> meta esclusa per un po'
    // (FastExplorationManager::escludiMeta).
    if (res == FAIL && expl_manager_->ed_->next_goal_node_) {
      const Eigen::Vector3f meta = expl_manager_->ed_->next_goal_node_->center_;
      if (t_fallimenti_.isZero() || (meta - meta_fallita_).norm() > 0.3f) {
        meta_fallita_ = meta;
        t_fallimenti_ = ros::Time::now();
      } else if ((ros::Time::now() - t_fallimenti_).toSec() > expl_manager_->ep_->esclusione_dopo_) {
        expl_manager_->escludiMeta(meta, expl_manager_->ep_->esclusione_durata_,
                                   "percorso locale fallito di continuo");
        t_fallimenti_ = ros::Time();
      }
    } else if (res == SUCCEED) {
      t_fallimenti_ = ros::Time();
    }

    if (res == SUCCEED) {
      poly_yaw_traj_pub_.publish(fd_->newest_yaw_traj_);
      poly_traj_pub_.publish(fd_->newest_traj_);
      fd_->static_state_ = false;
      if (fd_->use_bubble_a_star_) {
        transitState(EXEC_TRAJ,
                     "ParallelBubbleAstar plan success: new traj pub");
      } else {
        transitState(EXEC_TRAJ, "plan success: new traj pub");
      }
      fd_->use_bubble_a_star_ = false;
      fd_->half_resolution = false;

    } else if (res == NO_FRONTIER) {
      // if (planner_manager_->topo_graph_->global_view_points_.empty())
      transitState(FINISH, "PLAN_TRAJ: no frontier");
      fd_->static_state_ = true;
    } else if (res == FAIL) {
      // Still in PLAN_TRAJ state, keep replanning
      stopTraj();
      // Porting ROS2: callExplorationPlanner puo' aver gia' cambiato stato (meta nell'occupato ->
      // updateTopoAndGlobalPath -> FINISH "no frontier"): non lo si riporta a PLAN_TRAJ.
      // cubicle_office, 1 dicembre 2026: FINISH <-> PLAN_TRAJ 150 volte, drone fermo 17 minuti.
      if (state_ == PLAN_TRAJ)
        transitState(PLAN_TRAJ, "PLAN_TRAJ: plan failed", true);

    } else if (res == START_FAIL) {
      transitState(CAUTION, "PLAN_TRAJ: start failed", true);
    } else {
      cout << "330?" << endl;
    }
    break;
  }

  case EXEC_TRAJ: {
    // collision check
    double collision_time;
    bool safe = planner_manager_->checkTrajCollision(collision_time);
    if (!safe) {
      transitState(
          PLAN_TRAJ,
          "safetyCallback: not safe, time:" + to_string(collision_time), true);
      if (collision_time < fp_->replan_time_ + 0.2)
        stopTraj();
    } else if (!planner_manager_->checkTrajVelocity()) {
      transitState(PLAN_TRAJ, "velocity too fast", true);
    }

    break;
  }

  case CAUTION: {
    stopTraj();
    exec_timer_.stop();
    bool success = planner_manager_->flyToSafeRegion(fd_->static_state_);
    if (success) {
      traj_utils::PolyTraj poly_traj_msg;
      auto info = &planner_manager_->local_data_;
      planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
      fd_->newest_traj_ = poly_traj_msg;
      poly_traj_pub_.publish(fd_->newest_traj_);
      ros::Duration(0.2).sleep();
    }
    exec_timer_.start();
    double dis2occ =
        planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_);
    if (dis2occ > planner_manager_->gcopter_config_->dilateRadiusSoft)
      transitState(PLAN_TRAJ, "safe now");
    break;
  }
  case LAND: {
    // Porting ROS2: in EPIC qui c'era un ciclo infinito che mandava l'atterraggio a px4ctrl e
    // bloccava il nodo. L'atterraggio lo fa il ponte dei comandi su land_request.
    stopTraj();
    atterra("batteria scarica");
    break;
  }
  case RIENTRO: {
    statoRientro();
    break;
  }
  case ATTERRATO: {
    break;
  }
  }
}

void FastExplorationFSM::init(ros::NodeHandle &nh,
                              FastExplorationManager::Ptr &explorer) {
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);

  /*  Fsm param  */
  nh.param("fsm/thresh_replan", fp_->replan_thresh_, -1.0);
  nh.param("fsm/replan_time", fp_->replan_time_, -1.0);
  nh.param("bubble_astar/resolution_astar", fp_->bubble_a_star_resolution, 0.1);
  nh.param("fsm/debug_planner", debug_planner, false);
  nh.param("fsm/emergency_replan_control_error",
           fp_->emergency_replan_control_error, 0.3);
  nh.param("fsm/replan_time_after_traj_start",
           fp_->replan_time_after_traj_start_, 0.5);
  nh.param("fsm/replan_time_before_traj_end", fp_->replan_time_before_traj_end_,
           0.5);
  /* Initialize main modules */
  // expl_manager_.reset(new FastExplorationManager);
  // expl_manager_->initialize(nh);
  expl_manager_ = explorer;
  planner_manager_ = expl_manager_->planner_manager_;

  state_ = EXPL_STATE::INIT;
  fd_->have_odom_ = false;
  fd_->state_str_ = {"INIT",      "WAIT_TRIGGER", "PLAN_TRAJ", "CAUTION",
                     "EXEC_TRAJ", "FINISH",       "LAND",      "RIENTRO", "ATTERRATO"};
  fd_->static_state_ = true;
  fd_->trigger_ = false;
  fd_->use_bubble_a_star_ = false;
  // Porting ROS2: niente /mavros/battery (la batteria la sorveglia il resto dello stack).

  /* Ros sub, pub and timer */
  // if (debug_planner) {
  //   exec_timer_ = nh.createTimer(ros::Duration(0.01),
  //   &FastExplorationFSM::PlannerDebugFSMCallback, this);
  // } else {
  exec_timer_ = nh.createTimer(ros::Duration(0.01),
                               &FastExplorationFSM::FSMCallback, this);
  // }
  // Periodo del giro globale (10 dicembre 2026, giro/periodo, di serie 0.2 s come EPIC): ogni giro
  // costa ~80 ms sul PC (grafo, matrice dei costi, LKH), 5-7 volte di piu' su un core della Jetson
  // Orin Nano, dove 0.2 s non bastano.
  nh.param("giro/periodo", periodo_giro_, 0.2);
  nh.param("giro/filo", giro_filo_, true);
  nh.param("nuvola/ogni", nuvola_ogni_, 1);
  ROS_INFO("[esploratore] giro globale ogni %.2f s %s, una nuvola ogni %d, %d thread OpenMP",
           periodo_giro_, giro_filo_ ? "in un thread suo" : "nel thread del nodo", nuvola_ogni_,
           filiOmp());
  if (!giro_filo_)
    global_path_update_timer_ = nh.createTimer(
        ros::Duration(periodo_giro_), &FastExplorationFSM::globalPathUpdateCallback, this);
  // Via, prontezza, fine del volo e mappa: contratto con lo stack (missione.cpp).
  initMissione();
  replan_pub_ = nh.advertise<std_msgs::Empty>("/planning/replan", 10);

  heartbeat_pub_ = nh.advertise<std_msgs::Empty>("/planning/heartbeat", 10);
  land_pub_ = nh.advertise<std_msgs::Empty>("land_request", 1);
  // Porting ROS2 (9 dicembre 2026): quota del terreno sotto il drone, per il pavimento e il tetto
  // del riferimento nel ponte dei comandi col volo a quota dal suolo (terreno_relativo)
  terreno_pub_ = nh.advertise<std_msgs::Float64>("quota_terreno", 10);

  poly_traj_pub_ =
      nh.advertise<traj_utils::PolyTraj>("/planning/trajectory", 10);
  poly_yaw_traj_pub_ =
      nh.advertise<traj_utils::PolyTraj>("/planning/yaw_trajectory", 10);
  time_cost_pub_ = nh.advertise<std_msgs::Float32>("/time_cost", 10);
  static_pub_ = nh.advertise<std_msgs::Bool>("/planning/static", 10);
  state_pub_ = nh.advertise<visualization_msgs::Marker>("/planning/state", 10);

  string odom_topic, cloud_topic;
  nh.getParam("odometry_topic", odom_topic);
  nh.getParam("cloud_topic", cloud_topic);
  // Porting ROS2: message_filters di ROS2 sul nodo del processo. Nuvola gia' in terna mondo
  // (map_ros/cloud del ponte nuvole) e odometria del corpo (odom_world), marcate entrambe con
  // l'orologio dello stack: la politica approssimata le accoppia.
  rmw_qos_profile_t qos_nuvola = rmw_qos_profile_default;
  qos_nuvola.depth = 5;
  rmw_qos_profile_t qos_odom = rmw_qos_profile_default;
  qos_odom.depth = 20;
  cloud_sub_.reset(new message_filters::Subscriber<sensor_msgs::msg::PointCloud2>(
      ros_compat::nodo().get(), ros_compat::nome_topic(cloud_topic), qos_nuvola));
  odom_sub_.reset(new message_filters::Subscriber<nav_msgs::msg::Odometry>(
      ros_compat::nodo().get(), ros_compat::nome_topic(odom_topic), qos_odom));
  sync_cloud_odom_.reset(new message_filters::Synchronizer<SyncPolicyCloudOdom>(
      SyncPolicyCloudOdom(10), *cloud_sub_, *odom_sub_));
  sync_cloud_odom_->registerCallback(std::bind(&FastExplorationFSM::CloudOdomCallback, this,
                                               std::placeholders::_1, std::placeholders::_2));

  // Giro globale in un thread suo, col blocco del nodo preso a fasi (vedi cicloGiro)
  if (!giro_filo_) return;
  blocco_giro_ = std::unique_lock<std::mutex>(ros_compat::statoBloccoNodo().m, std::defer_lock);
  // solo dal thread del giro, che ha il blocco: chiamate da un altro thread non fanno niente
  expl_manager_->pausa_giro_ = [this] {
    if (std::this_thread::get_id() == id_giro_.load()) ros_compat::cediBloccoNodo(blocco_giro_);
  };
  expl_manager_->frontier_manager_ptr_->pausa_giro_ = expl_manager_->pausa_giro_;
  expl_manager_->lascia_blocco_ = [this] {
    if (std::this_thread::get_id() == id_giro_.load()) blocco_giro_.unlock();
  };
  expl_manager_->riprendi_blocco_ = [this] {
    if (std::this_thread::get_id() != id_giro_.load()) return;
    cronometro::Misura m("giro.attesa");
    blocco_giro_.lock();
  };
  filo_giro_ = std::thread(&FastExplorationFSM::cicloGiro, this);
}

FastExplorationFSM::~FastExplorationFSM() {
  fermo_giro_ = true;
  if (filo_giro_.joinable()) filo_giro_.join();
}

// GIRO GLOBALE IN UN THREAD SUO (10 dicembre 2026). Il giro (grafo, punti di vista, costi, LKH)
// girava in un timer del nodo, che ha un solo thread: sulla Jetson Orin Nano emulata durava fino a
// 0.9 s e intanto il nodo non ripianificava la traiettoria ne' aggiornava mappa e frontiere (run
// 2026-12-10_1236: thread principale occupato al 57%, missione di 360 s contro ~300 a piena CPU).
// Qui gira in un thread suo col blocco del nodo (ros_compat::BloccoNodo), preso a fasi: grafo,
// punti di vista, costi dal drone, matrice del giro, applicazione. Fra una fase e l'altra passano
// i callback che aspettano e lo stato puo' cambiare (updateTopoAndGlobalPath lo ricontrolla); LKH
// gira fuori dal blocco. Il periodo (giro/periodo) conta dalla fine del giro, come col timer di
// EPIC, che si fermava durante il giro; callExplorationPlanner puo' chiedere un giro subito.
// giro/filo falso (GIRO_FILO=0 nel lancio): giro nel timer del nodo come prima, per i confronti.
void FastExplorationFSM::globalPathUpdateCallback(const ros::TimerEvent &e) {
  (void)e;
  // fermo durante il giro: il periodo conta dalla fine, come in EPIC
  global_path_update_timer_.stop();
  updateTopoAndGlobalPath();
  global_path_update_timer_.start();
}

void FastExplorationFSM::cicloGiro() {
  id_giro_ = std::this_thread::get_id();
  ros::Time fine = ros::Time::now();
  while (!fermo_giro_ && rclcpp::ok()) {
    if (!giro_richiesto_ && (ros::Time::now() - fine).toSec() < periodo_giro_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      continue;
    }
    giro_richiesto_ = false;
    blocco_giro_.lock();
    updateTopoAndGlobalPath();
    if (blocco_giro_.owns_lock()) blocco_giro_.unlock();
    fine = ros::Time::now();
  }
}

void FastExplorationFSM::battaryCallback(
    const sensor_msgs::BatteryStateConstPtr &msg) {
  // if(msg->voltage < 21.0){
  //   transitState(LAND, "battary low");
  // }
}

// Nel thread del giro col blocco del nodo (cicloGiro), o nel timer del nodo con giro/filo falso.
void FastExplorationFSM::updateTopoAndGlobalPath() {
  cronometro::Misura m_giro("giro");
  if (!(state_ == WAIT_TRIGGER || state_ == PLAN_TRAJ || state_ == EXEC_TRAJ ||
        state_ == FINISH || state_ == RIENTRO)) {
    // expl_manager_->frontier_manager_ptr_->viz_pocc();
    expl_manager_->frontier_manager_ptr_->visfrtcluster();
    return;
  }
  const EXPL_STATE stato_inizio = state_;
  static int cnt = 0;
  cnt++;

  ros::Time t2 = ros::Time::now();
  cronometro::Misura *m_grafo = new cronometro::Misura("giro.grafo");
  {
    cronometro::Misura m("giro.grafo.regioni");
    planner_manager_->topo_graph_->getRegionsToUpdate();
  }
  // cout << "getRegionsToUpdate time cost:" << (ros::Time::now() - t2).toSec()
  // * 1000 << "ms" << endl;
  // giro a fasi: pausa dopo il calcolo delle bolle, prima delle modifiche al grafo (updateSkeleton)
  planner_manager_->topo_graph_->updateSkeleton(expl_manager_->pausa_giro_);

  ros::Time t3 = ros::Time::now();
  expl_manager_->pausa_giro_();   // grafo a meta' (in_modifica_): PLAN_TRAJ e rientro aspettano
  {
    cronometro::Misura m("giro.grafo.drone");
    planner_manager_->topo_graph_->updateOdomNode(fd_->odom_pos_, fd_->odom_yaw_);
  }
  expl_manager_->pausa_giro_();
  {
    cronometro::Misura m("giro.grafo.storici");
    planner_manager_->topo_graph_->updateHistoricalOdoms();
  }
  planner_manager_->topo_graph_->in_modifica_ = false;
  delete m_grafo;

  // Porting ROS2: CAUTION (fuga in zona sicura) solo in esplorazione, vedi CloudOdomCallback.
  if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty() && inEsplorazione()) {
    double time;
    if (planner_manager_->local_data_.traj_id_ > 1) {
      bool safe = planner_manager_->checkTrajCollision(time);
      if (!safe) {
        transitState(CAUTION, "odom_node no nbrs");
      } else {
        return;
      }
    } else {
      transitState(CAUTION, "odom_node no nbrs");
    }
    return;
  }
  if (planner_manager_->local_data_.traj_id_ > 1) {

    double curr_time =
        (ros::Time::now() - planner_manager_->local_data_.start_time_).toSec();
    double time;
    bool safe = planner_manager_->checkTrajCollision(time);
    double total_time = planner_manager_->local_data_.duration_;
    double time2end = total_time - curr_time;

    if (safe && curr_time < fp_->replan_time_after_traj_start_ &&
        time2end > fp_->replan_time_before_traj_end_) {
      return;
    }
  }
  cout << endl << endl;
  cout << "\033[1;33m------------- <" << cnt
       << "> Plan Global Path start---------------" << "\033[0m" << endl;
  planner_manager_->topo_graph_->log << "<" << cnt << ">" << endl;
  ros::Time t4 = ros::Time::now();
  // cout << "updateSkeleton time cost:" << (t3 - t2).toSec() * 1000 << "ms" <<
  // endl; if( (t3 - t1).toSec() * 1000 > 100){
  //   ROS_ERROR("time too long");
  //   exit(0);
  // }
  ROS_INFO("update topo skeleton cost: %fms, update odom vertex cost:%fms ",
           (t3 - t2).toSec() * 1000, (t4 - t3).toSec() * 1000);
  // Al rientro serve solo il grafo aggiornato (percorso verso casa), non un nuovo giro.
  if (state_ == RIENTRO) {
    return;
  }
  // fine della fase del grafo: passano i callback che aspettano (giro a fasi), e lo stato puo'
  // cambiare
  expl_manager_->pausa_giro_();
  if (!(state_ == WAIT_TRIGGER || state_ == PLAN_TRAJ || state_ == EXEC_TRAJ || state_ == FINISH))
    return;
  Eigen::Vector3d vel = fd_->odom_vel_.cast<double>();
  Eigen::Vector3d odom = fd_->odom_pos_.cast<double>();
  int res;
  {
    cronometro::Misura m("giro.piano_globale");
    res = expl_manager_->planGlobalPath(odom, vel);
  }
  ros::Time t5 = ros::Time::now();

  cout << "\033[1;33m-------------Plan Global Path end-----------------"
       << "\033[0m" << endl
       << endl;

  cronometro::Misura *m_viz = new cronometro::Misura("giro.visualizza");
  planner_manager_->graph_visualizer_->vizBox(planner_manager_->topo_graph_);
  if(expl_manager_->ep_->view_graph_)
    planner_manager_->graph_visualizer_->vizGraph(planner_manager_->topo_graph_);
  std_msgs::Float32 time_cost;
  double time_cost_now = (t5 - t2).toSec() * 1000;
  time_cost.data = time_cost_now;
  time_cost_pub_.publish(time_cost);

  cout << "total time cost: " << time_cost_now << "ms" << endl;
  // Durante le pause del giro lo stato puo' essere cambiato: si passa a FINISH o a PLAN_TRAJ solo
  // dagli stati da cui lo faceva EPIC (non da CAUTION, RIENTRO, ...), e non se il giro era
  // cominciato prima del via (come in EPIC, dove lo stato restava quello d'inizio).
  const bool in_esplorazione = stato_inizio != WAIT_TRIGGER &&
                               (state_ == PLAN_TRAJ || state_ == EXEC_TRAJ || state_ == FINISH);
  if (res == NO_FRONTIER && in_esplorazione) {
    // Porting ROS2: senza frontiere il giro vecchio non vale piu' (EPIC lo lasciava, e
    // callExplorationPlanner continuava a inseguirne la meta).
    expl_manager_->ed_->global_tour_.clear();
    transitState(FINISH, "planGlobalPath: no frontier");
  } else if (res == SUCCEED && in_esplorazione) {
    transitState(PLAN_TRAJ, "planGlobalPath: succeed");
  }

  expl_manager_->frontier_manager_ptr_->viz_pocc();
  expl_manager_->frontier_manager_ptr_->visfrtcluster();
  static ros::Time t_p = ros::Time::now();
  if ((ros::Time::now() - t_p).toSec() > 5.0) {
    expl_manager_->frontier_manager_ptr_->printMemoryCost();
    t_p = ros::Time::now();
  }
  delete m_viz;
  cout << "viz&&print cost:" << (ros::Time::now() - t5).toSec() * 1000 << "ms"
       << endl;
}
