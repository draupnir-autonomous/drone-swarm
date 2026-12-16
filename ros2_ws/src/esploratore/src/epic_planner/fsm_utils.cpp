#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <esploratore/cronometro.hpp>

void FastExplorationFSM::pubState() {

  std_msgs::Empty heartbeat_msg;
  heartbeat_pub_.publish(heartbeat_msg);
  std_msgs::Bool msg;
  msg.data = fd_->static_state_;
  static_pub_.publish(msg);
  Marker state_marker;
  state_marker.type = Marker::TEXT_VIEW_FACING;
  state_marker.pose.position.x = fd_->odom_pos_.x();
  state_marker.pose.position.y = fd_->odom_pos_.y();
  state_marker.pose.position.z = fd_->odom_pos_.z();
  state_marker.pose.orientation.w = 1.0;
  state_marker.scale.x = state_marker.scale.y = state_marker.scale.z = 0.5;
  state_marker.action = Marker::ADD;
  state_marker.color.r = 1.0;
  state_marker.color.a = 1.0;
  state_marker.text = fd_->state_str_[int(state_)];
  state_marker.header.frame_id = "world";
  state_marker.header.stamp = ros::Time::now();

  state_pub_.publish(state_marker);
}

int FastExplorationFSM::callExplorationPlanner() {
  // if (planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_) < planner_manager_->gcopter_config_->dilateRadiusHard)
  //   return START_FAIL;
  if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty())
    return START_FAIL;
  if (expl_manager_->ed_->global_tour_.size() < 2)
    return NO_FRONTIER;

  // debug
  if (planner_manager_->lidar_map_interface_->getDisToOcc(expl_manager_->ed_->next_goal_node_->center_) <
      planner_manager_->topo_graph_->bubble_min_radius_) { // TODO:
    // Porting ROS2 (10 dicembre 2026): col giro nel suo thread (cicloGiro) se ne chiede uno subito
    // invece di farlo qui dentro, e si riprova al giro nuovo.
    if (!giro_filo_) {
      cout << "410:  next goal in occ, update it" << endl;
      updateTopoAndGlobalPath();
    } else if (!giro_richiesto_.exchange(true)) {
      cout << "410:  next goal in occ, update it" << endl;
    }
    return FAIL;
  }
  vector<Eigen::Vector3f> path_next_goal;

  int res = planner_manager_->fast_searcher_->search(planner_manager_->topo_graph_->odom_node_, fd_->odom_vel_, expl_manager_->ed_->next_goal_node_,
                                                     0.2, path_next_goal);
  // Porting ROS2: il grafo non arriva alla meta (vedi percorsoDiretto): percorso sulla nuvola.
  if (res == ParallelBubbleAstar::NO_PATH &&
      expl_manager_->percorsoDiretto(fd_->odom_pos_, expl_manager_->ed_->next_goal_node_->center_,
                                     path_next_goal, 0.05)) {
    ROS_INFO("[riserva] percorso verso la meta sulla nuvola (%zu punti)", path_next_goal.size());
    res = ParallelBubbleAstar::REACH_END;
  }
  // GIRO D'ISPEZIONE (14 dicembre 2026, ispezione.h): sul cerchio il percorso passa per le prossime
  // tappe (giro continuo) e la prua guarda il centro dell'oggetto; per arrivarci, A* come ogni meta.
  planner_manager_->guarda_attivo_ = false;
  {
    auto &isp = expl_manager_->ispezione_;
    std::vector<Eigen::Vector3f> tappe;
    if (isp.attiva() && expl_manager_->ed_->tipo_meta_ == 2 &&
        isp.sullOrbita(fd_->odom_pos_.cast<double>(), tappe)) {
      path_next_goal.assign(1, fd_->odom_pos_);
      path_next_goal.insert(path_next_goal.end(), tappe.begin(), tappe.end());
      res = ParallelBubbleAstar::REACH_END;
      planner_manager_->guarda_attivo_ = true;
      planner_manager_->guarda_punto_ = isp.oggetto().centro;
      planner_manager_->vel_ispezione_ = isp.vel;
      planner_manager_->rialzo_ispezione_ = isp.rialzo;
    }
  }
  if (res == ParallelBubbleAstar::NO_PATH) {
    ROS_ERROR("ExplorationPlanner: No path to goal");
    return FAIL;

  } else if (res == ParallelBubbleAstar::START_FAIL) {
    ROS_ERROR("ExplorationPlanner: Start point in occ");
    return START_FAIL;
  } else if (res == ParallelBubbleAstar::END_FAIL) {
    ROS_ERROR("ExplorationPlanner: End point in occ");
    return FAIL;
  } else if (res == ParallelBubbleAstar::TIME_OUT) {
    ROS_ERROR("ExplorationPlanner: Time out");
    return FAIL;
  }

  auto info = &planner_manager_->local_data_;

  if (!fd_->static_state_) {
    double plan_finish_time_exp = (ros::Time::now() - info->start_time_).toSec() + fp_->replan_time_;
    if (plan_finish_time_exp > info->duration_) {
      plan_finish_time_exp = info->duration_;
    }
    Eigen::Vector3d start_exp = info->minco_traj_.getPos(plan_finish_time_exp);
    path_next_goal.insert(path_next_goal.begin(), start_exp.cast<float>());
  }
  vector<Eigen::Vector3f> path_next_goal_tmp;
  path_next_goal_tmp.push_back(path_next_goal[0]);

  for (int i = 1; i < path_next_goal.size();) {
    Eigen::Vector3f end_pt = path_next_goal_tmp.back();
    if ((path_next_goal[i] - end_pt).norm() > 1.0) {
      Eigen::Vector3f dir = (path_next_goal[i] - end_pt).normalized();
      path_next_goal_tmp.push_back(end_pt + 1.0 * dir);
    } else if ((path_next_goal[i] - end_pt).norm() < 0.01) {
      i++;
    } else {
      path_next_goal_tmp.push_back(path_next_goal[i]);
      i++;
    }
  }
  expl_manager_->ed_->path_next_goal_.swap(path_next_goal_tmp);
  // FOTO SENZA FERMARSI (10 dicembre 2026): sui punti di vista della webcam la traiettoria arriva a
  // foto/vel_passaggio m/s verso la meta dopo nel giro, se quella direzione sta entro 60 gradi dalla
  // prua d'arrivo (il lidar inclinato non vede di lato all'altezza del drone, vedi cieco): la foto
  // la scatta la webcam passando (lo strato telecamera conta ogni due scansioni), e il piano dopo
  // parte gia' in moto. Con una meta foto il drone era quasi fermo 26-27 s a missione su 180-200
  // (cubicle_office, run 2026-12-10_1106 e 1122).
  {
    const auto &giro = expl_manager_->ed_->global_tour_;
    const auto &meta = expl_manager_->ed_->next_goal_node_;
    planner_manager_->vel_finale_.setZero();
    // con cieco/cono (12 dicembre 2026) anche l'arrivo deve stare entro il cono dalla prua della
    // foto: di traverso il drone gira all'arrivo da fermo (YawTrajOpt) e passando la perderebbe
    const auto &pf = expl_manager_->ed_->path_next_goal_;
    const double cono = planner_manager_->gcopter_config_->cieco_cono;
    bool arrivo_in_cono = true;
    if (cono > 0.0 && meta && pf.size() >= 2) {
      Eigen::Vector3f arr = pf.back() - pf[pf.size() - 2];
      arr.z() = 0.0f;
      const Eigen::Vector3f prua(std::cos(meta->yaw_), std::sin(meta->yaw_), 0.0f);
      arrivo_in_cono = arr.norm() < 0.05f || arr.normalized().dot(prua) > std::cos(cono * M_PI / 180.0);
    }
    if (expl_manager_->ep_->vel_passaggio_foto_ > 0.0 && meta && meta->tipo_ == 1 && giro.size() >= 3 &&
        arrivo_in_cono) {
      Eigen::Vector3f dopo = giro[2] - meta->center_;
      dopo.z() = 0.0f;
      if (dopo.norm() > 1.0f) {
        dopo.normalize();
        const Eigen::Vector3f prua(std::cos(meta->yaw_), std::sin(meta->yaw_), 0.0f);
        if (dopo.dot(prua) > std::cos(60.0f * float(M_PI) / 180.0f))
          planner_manager_->vel_finale_ = (expl_manager_->ep_->vel_passaggio_foto_ * dopo).cast<double>();
      }
    }
    // VOLO CONTINUO sulle mete di frontiera (12 dicembre 2026): nessuna imbardata da raggiungere, si
    // arriva a volo_continuo/frontiera m/s verso la meta dopo, se la svolta e' entro 60 gradi
    const auto &perc = expl_manager_->ed_->path_next_goal_;
    if (expl_manager_->ep_->vel_passaggio_frontiera_ > 0.0 && meta && meta->tipo_ == 0 && giro.size() >= 3 &&
        perc.size() >= 2) {
      Eigen::Vector3f dopo = giro[2] - meta->center_, arrivo = perc.back() - perc[perc.size() - 2];
      dopo.z() = 0.0f;
      arrivo.z() = 0.0f;
      if (dopo.norm() > 1.0f && arrivo.norm() > 0.05f &&
          dopo.normalized().dot(arrivo.normalized()) > std::cos(60.0f * float(M_PI) / 180.0f))
        planner_manager_->vel_finale_ =
            (expl_manager_->ep_->vel_passaggio_frontiera_ * dopo.normalized()).cast<double>();
    }
  }
  if (planner_manager_->planExploreTraj(expl_manager_->ed_->path_next_goal_, fd_->static_state_)) {
    // Porting ROS2 (9 dicembre 2026): traiettorie di lunghezza nulla di fila verso la stessa meta
    // (il percorso finiva dove il drone era gia'): su rampe, run 2026-12-09_1813, 875 di fila e drone
    // fermo per 10 minuti mentre l'impegno teneva la meta. Oltre 8 la meta si esclude per un po'.
    if (planner_manager_->traiettorie_nulle_ >= 8) {
      expl_manager_->escludiMeta(expl_manager_->ed_->next_goal_node_->center_,
                                 expl_manager_->ep_->esclusione_durata_, "traiettorie nulle");
      planner_manager_->traiettorie_nulle_ = 0;
    }
    traj_utils::PolyTraj poly_traj_msg;
    planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
    fd_->newest_traj_ = poly_traj_msg;
    traj_utils::PolyTraj poly_yaw_traj_msg;
    planner_manager_->polyYawTraj2ROSMsg(poly_yaw_traj_msg, info->start_time_);
    fd_->newest_yaw_traj_ = poly_yaw_traj_msg;
    return SUCCEED;
  } else {
    return FAIL;
  }
}

// Porting ROS2: il via e' /move_base_simple/goal (PoseStamped, uno per tutti i droni), non il
// Path di waypoint_generator; la posa si ignora. Al via la posizione del drone e' la "casa" a cui
// rientrare a fine esplorazione (missione.cpp).
void FastExplorationFSM::triggerCallback(const geometry_msgs::PoseStampedConstPtr &msg) {
  (void)msg;
  if (state_ != WAIT_TRIGGER)
    return;
  fd_->trigger_ = true;
  cout << "Triggered!" << endl;
  total_time_ = ros::Time::now().toSec();
  t_via_ = ros::Time::now();
  casa_ = fd_->odom_pos_;
  expl_manager_->impostaVia(casa_, t_via_.toSec());
  transitState(PLAN_TRAJ, "triggerCallback");
}

void FastExplorationFSM::CloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr &msg, const nav_msgs::Odometry::ConstSharedPtr &odom_) {
  // UNA NUVOLA OGNI nuvola/ogni (10 dicembre 2026, di serie 1): mappa, frontiere e strato
  // telecamera sono il lavoro piu' pesante del thread unico del nodo (8.7% di un core del Ryzen
  // 9950X a fine missione, cioe' quasi un core intero della Jetson Orin Nano). A 2 su 10 Hz la
  // mappa del pianificatore resta aggiornata ogni 40 cm a 2 m/s.
  static int conta_nuvole = 0;
  if (++conta_nuvole % std::max(1, nuvola_ogni_) != 0) return;
  // callback di message_filters, non creato da ros_compat: il blocco del nodo a mano
  ros_compat::BloccoNodo blocco;
  cronometro::Misura m_nuvola("nuvola");
  ros::Time t1 = ros::Time::now();
  {
    cronometro::Misura m("nuvola.mappa");
    planner_manager_->lidar_map_interface_->updateCloudMapOdometry(msg, odom_);
  }
  if (planner_manager_->lidar_map_interface_->suoloAttivo()) {
    std_msgs::Float64 terreno;
    terreno.data = planner_manager_->lidar_map_interface_->quotaTerreno(
        odom_->pose.pose.position.x, odom_->pose.pose.position.y);
    terreno_pub_.publish(terreno);
  }
  double collision_time;
  bool safe = planner_manager_->checkTrajCollision(collision_time);
  // Porting ROS2: solo in esplorazione. Prima del via il drone e' a terra o in decollo (in MARSIM
  // partiva gia' in volo) e la traiettoria vuota "collideva" col pavimento: EPIC usciva da
  // WAIT_TRIGGER senza via. Al rientro la sicurezza la gestisce statoRientro (missione.cpp).
  if (!safe && inEsplorazione()) {
    transitState(PLAN_TRAJ, "safetyCallback: not safe, time:" + to_string(collision_time), true);
    if (collision_time < fp_->replan_time_ + 0.2)
      stopTraj();
  }
  ros::Time t2 = ros::Time::now();
  ros::Time t3 = ros::Time::now();

  if (planner_manager_->lidar_map_interface_->ld_->lidar_cloud_.points.empty())
    return;
  auto& ld = planner_manager_->lidar_map_interface_->ld_;
  fd_->odom_pos_ = ld->lidar_pose_;
  fd_->odom_vel_ = ld->lidar_vel_;

  fd_->odom_yaw_ = (float)tf::getYaw(odom_->pose.pose.orientation);
  planner_manager_->local_data_.curr_pos_ = fd_->odom_pos_.cast<double>();
  planner_manager_->local_data_.curr_vel_ = fd_->odom_vel_.cast<double>();
  planner_manager_->topo_graph_->odom_node_->center_ = fd_->odom_pos_;
  fd_->have_odom_ = true;
  vector<ClusterInfo::Ptr> new_clusters;
  vector<int> cluster_removed;
  {
    cronometro::Misura m("nuvola.frontiere");
    expl_manager_->frontier_manager_ptr_->updateFrontierClusters(new_clusters, cluster_removed);
  }
  // Porting ROS2, fase 3: celle inquadrate dalla webcam con la posa del corpo di questa scansione.
  {
    cronometro::Misura m("nuvola.foto");
    const auto &o = odom_->pose.pose.orientation;
    expl_manager_->frontier_manager_ptr_->aggiornaFoto(
        fd_->odom_pos_, Eigen::Quaternionf(float(o.w), float(o.x), float(o.y), float(o.z)));
  }
  for (auto &cls : new_clusters) {
    cls->odom_id_ = planner_manager_->topo_graph_->history_odom_nodes_.size() - 1;
  }
  ros::Time t4 = ros::Time::now();

  ROS_INFO_STREAM_THROTTLE(1.0, "cloud odom callback cost: " << "ikd-tree insert:" << (t2 - t1).toSec() * 1000 << "ms  "
                                                             << "update frontier clusters: " << (t4 - t3).toSec() * 1000 << "ms  "
                                                             << "total: " << (t4 - t1).toSec() * 1000 << "ms" << endl);
}

void FastExplorationFSM::transitState(EXPL_STATE new_state, string pos_call, bool red) {
  int pre_s = int(state_);
  state_ = new_state;
  // Porting ROS2: la fine dell'esplorazione si conferma dall'ingresso in FINISH (missione.cpp).
  if (new_state == FINISH && pre_s != int(FINISH))
    t_fine_ = ros::Time::now();
  if (!red) {
    cout << "\033[32m[" + pos_call + "]\033[0m: from " + fd_->state_str_[pre_s] + " to " + fd_->state_str_[int(new_state)] << endl;
  } else {
    cout << "\033[31m[" + pos_call + "]\033[0m: from " + fd_->state_str_[pre_s] + " to " + fd_->state_str_[int(new_state)] << endl;
  }
}

void FastExplorationFSM::stopTraj() {
  replan_pub_.publish(std_msgs::Empty());
  ros::Time time_now = ros::Time::now();
  ros::Time start_time = planner_manager_->local_data_.start_time_;
  double curr_dur = planner_manager_->local_data_.duration_;
  planner_manager_->local_data_.duration_ = min(curr_dur, (time_now - start_time).toSec() + fp_->replan_time_);
  if (planner_manager_->local_data_.duration_ <= (time_now - start_time).toSec())
    fd_->static_state_ = true;
}
