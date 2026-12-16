/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-28 14:48:50
 * @LastEditTime: 2023-12-30 15:02:15
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */
#include <esploratore/cronometro.hpp>
#include <fstream>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <plan_manage/planner_manager.h>
#include <esploratore/ros_compat.hpp>
#include <thread>

namespace fast_planner {
// SECTION interfaces for setup and query

FastPlannerManager::FastPlannerManager() {}

FastPlannerManager::~FastPlannerManager() {
  lidar_map_interface_.reset();
  gcopter_viz_.reset();
  std::cout << "des manager" << std::endl;
}

void FastPlannerManager::printTimeCost(double time_threhold, double time_cost,
                                       string printInfo) {
  if (time_cost > time_threhold) {
    std::cout << "\033[31m " << printInfo << time_cost << " ms" << "\033[0m"
              << std::endl;
  } else {
    std::cout << "\033[32m " << printInfo << time_cost << " ms" << "\033[0m"
              << std::endl;
  }
}

void FastPlannerManager::initPlanModules(
    ros::NodeHandle &nh, ParallelBubbleAstar::Ptr &parallel_path_finder,
    TopoGraph::Ptr &graph) {

  local_data_.traj_id_ = 0;

  lidar_map_interface_ = graph->lidar_map_interface_;
  nh.getParam("max_traj_len", max_traj_len_);
  nh.getParam("lidar_perception/max_ray_length", max_ray_length);
  nh.getParam("lidar_perception/fov_up", fov_up);
  nh.getParam("lidar_perception/fov_down", fov_down);
  nh.getParam("lidar_perception/lidar_pitch", lidar_pitch);

  gcopter_viz_.reset(new Visualizer);
  gcopter_viz_->init(nh);
  gcopter_config_.reset(new GcopterConfig);
  gcopter_config_->init(nh);

  graph_visualizer_.reset(new GraphVisualizer);
  graph_visualizer_->init(nh);
  bubble_path_finder_.reset(new BubbleAstar);
  bubble_path_finder_->init(nh, lidar_map_interface_);
  topo_graph_ = graph;

  parallel_path_finder_ = parallel_path_finder;
  fast_searcher_.reset(new FastSearcher);
  fast_searcher_->init(topo_graph_, bubble_path_finder_);

  // Porting ROS2 (1 dicembre 2026): imbardata attuale dall'odometria dello stack (odometry_topic,
  // come la FSM). EPIC ascoltava /quad_0/lidar_slam/odom di MARSIM, che qui non esiste: curr_yaw_
  // restava 0 e il tempo minimo d'imbardata (calculateTimelb) si contava come se il drone guardasse
  // sempre lungo x (nelle soste il limite restava fermo per secondi mentre il drone girava).
  std::string odom_topic = "odom_world";
  nh.getParam("odometry_topic", odom_topic);
  pos_sub = nh.subscribe(odom_topic, 10, &FastPlannerManager::posCallback, this);
  goal_sub = nh.subscribe("/move_base_simple/goal", 10,
                          &FastPlannerManager::goalCallback, this);
  yaw_state_pub = nh.advertise<std_msgs::Int32>("/quad_0/yaw_state", 10);
}

// test_gs
void FastPlannerManager::posCallback(const nav_msgs::OdometryConstPtr &msg) {

  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);

  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, local_data_.curr_yaw_);
}

void FastPlannerManager::goalCallback(
    const geometry_msgs::PoseStampedConstPtr &msg) {
  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.orientation, quat);

  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, local_data_.end_yaw_);
}

bool FastPlannerManager::checkTrajVelocity() {
  auto traj = local_data_.minco_traj_;
  double duration = local_data_.duration_;
  double curr_time = (ros::Time::now() - local_data_.start_time_).toSec();
  if (!std::isfinite(duration) || duration > 1e3) return false;   // Porting ROS2: vedi checkTrajCollision
  while (curr_time < duration) {
    Vector3d curr_vel = traj.getVel(curr_time);
    if (curr_vel.norm() > gcopter_config_->maxVelMag + 1.0) {
      return false;
    }
    curr_time += 0.3;
  }
  return true;
}

// Porting ROS2 (lidar inclinato, vedi planExploreTraj): angolo massimo, in gradi, fra la velocita'
// orizzontale e la prua nei primi cieco/orizzonte secondi della traiettoria appena calcolata, dove
// la velocita' supera cieco/vel_min.
double FastPlannerManager::angoloCieco() {
  double peggiore = 0.0;
  if (local_data_.minco_yaw_traj_.getPieceNum() <= 0) return 0.0;   // vedi YawTrajOpt
  const double fine = std::min(gcopter_config_->cieco_orizzonte, local_data_.duration_);
  const double fine_yaw = local_data_.minco_yaw_traj_.getTotalDuration();
  for (double t = 0.0; t <= fine; t += 0.1) {
    const Eigen::Vector3d v = local_data_.minco_traj_.getVel(t);
    if (v.head<2>().norm() < gcopter_config_->cieco_vel_min)
      continue;
    double diff = atan2(v.y(), v.x()) - local_data_.minco_yaw_traj_.getPos(std::min(t, fine_yaw)).x();
    angleLimite(diff);
    peggiore = std::max(peggiore, std::fabs(diff));
  }
  return peggiore * 180.0 / M_PI;
}

// Porting ROS2: velocita' orizzontale massima della traiettoria appena calcolata (campioni ogni
// 0.05 s) e quando la raggiunge, per il controllo stretto di planExploreTraj.
double FastPlannerManager::velocitaMassima(double *t_max) const {
  double vmax = 0.0, tm = 0.0;
  const double durata = local_data_.minco_traj_.getTotalDuration();
  if (!std::isfinite(durata) || durata > 1e3) {   // traiettoria non valida (vedi checkTrajCollision)
    if (t_max) *t_max = 0.0;
    return INFINITY;
  }
  for (double t = 0.0; t <= durata; t += 0.05) {
    const double v = local_data_.minco_traj_.getVel(t).head<2>().norm();
    if (v > vmax) { vmax = v; tm = t; }
  }
  if (t_max) *t_max = tm;
  return vmax;
}

bool FastPlannerManager::checkTrajCollision(double &collision_time) {
  PointType target;
  PointVector nearest_point;
  vector<float> PointDist;

  auto traj = local_data_.minco_traj_;
  double duration = local_data_.duration_;
  double curr_time = (ros::Time::now() - local_data_.start_time_).toSec();
  Vector3d last_sphere_cen_;
  // Porting ROS2 (3 dicembre 2026): durata non finita o assurda = traiettoria non valida. Il ciclo
  // qui sotto (EPIC) non finiva piu' con una posizione NaN o un raggio nullo: pianificatore fermo al
  // 100% di CPU nel controllo d'urto, drone senza comandi (cubicle_office, core dump).
  if (!std::isfinite(duration) || duration > 1e3) {
    collision_time = 0.0;
    return false;
  }
  if (curr_time > duration) {
    collision_time = duration;
    return true;
  }

  last_sphere_cen_ = traj.getPos(curr_time);
  double last_radius_ = lidar_map_interface_->getDisToOcc(last_sphere_cen_) -
                        gcopter_config_->dilateRadiusHard;
  while (curr_time < duration) {
    Vector3d curr_pos = traj.getPos(curr_time);
    if (!curr_pos.allFinite()) {   // Porting ROS2: traiettoria degenere, da rifare
      collision_time = curr_time;
      return false;
    }
    if ((curr_pos - last_sphere_cen_).norm() < last_radius_) {
      curr_time += 0.05;
      continue;
    }
    // 超出了上一个球的范围, 更新一个球
    last_radius_ = lidar_map_interface_->getDisToOcc(curr_pos) -
                   gcopter_config_->dilateRadiusHard;
    last_sphere_cen_ = curr_pos;
    if (last_radius_ < 0) {
      collision_time = curr_time;
      return false;
    }
    // Porting ROS2: con un raggio nullo il punto non e' "dentro" la sfera appena fatta e il tempo
    // non avanzava piu'
    if (!(last_radius_ > 1e-3)) curr_time += 0.05;
  }
  return true;
}

bool FastPlannerManager::planExploreTraj(const vector<Eigen::Vector3f> &path,
                                         bool is_static) {

  ros::Time start = ros::Time::now();
  // giro d'ispezione: alla fine si guarda il centro dell'oggetto (ispezione.h)
  if (guarda_attivo_ && !path.empty())
    local_data_.end_yaw_ = std::atan2(guarda_punto_.y() - path.back().y(), guarda_punto_.x() - path.back().x());

  vector<Eigen::Vector3d> path_shorten;
  bool use_shorten_path = false;
  int i = 0;
  int j = 0;
  for (j = path.size() - 1; j > 0; j--) {
    if ((path[j] - path[0]).norm() <= max_traj_len_ / 2.0)
      break;
  }
  double len = 0.0;
  for (i = 1; i < path.size();) {
    len += (path[i] - path[i - 1]).norm();
    if (len > max_traj_len_ || i == path.size() - 1) {
      break;
    }
    i++;
  }
  int end_idx = max(i, j);
  if (end_idx < path.size() - 1) {
    use_shorten_path = true;
  } else {
    use_shorten_path = false;
  }
  for (int i = 0; i <= end_idx; i++) {
    path_shorten.emplace_back(path[i].cast<double>());
  }
  // Porting ROS2: percorso dentro la fascia di volo del progetto (pavimento e tetto del ponte dei
  // comandi), tranne la partenza; gli ostacoli li rivedono i corridoi. NON nelle ricerche A*: il
  // grafo di EPIC ha nodi a ogni quota (centri delle bolle libere), e limitarle alla fascia lo
  // spezzava (cubicle_office, 1 dicembre 2026 14:19: punti di vista tutti "irraggiungibili" dopo
  // 45 s, esplorazione dichiarata finita).
  const double quota_min = lidar_map_interface_->lp_->quota_volo_min_;
  const double quota_max = lidar_map_interface_->lp_->quota_volo_max_;
  // Porting ROS2 (9 dicembre 2026): col volo a quota costante dal suolo (volo/suolo) ogni punto del
  // percorso sta alla quota di volo sopra il terreno che ha sotto, e la fascia dei corridoi segue il
  // terreno del percorso invece di essere fissa.
  const bool suolo = lidar_map_interface_->suoloAttivo();
  double terreno_min = 1e9, terreno_max = -1e9;
  // Quota di volo sopra il terreno di ogni punto: la piu' alta fra la sua e quelle dei TRATTI prima e
  // dopo, campionati ogni 0.3 m (quotaVolo: terreno piu' alto entro volo/terreno_raggio, piu'
  // volo/suolo). Prima solo il punto e quello dopo: in salita il drone restava indietro di 6 cm
  // (mediana, fino a 28) sulla rampa del mondo "rampe", e un tratto fra due punti sul pavimento che
  // tagliava lo spigolo del ripiano (0.6 m) ci passava a 0.85 m (9 dicembre 2026). Cosi' si sale sul
  // tratto prima del gradino e si scende sul tratto dopo (il lato prudente). La meta resta alla sua
  // quota se e' piu' alta, fino a volo/rialzo_max: i punti di vista alti dello strato telecamera.
  std::vector<double> quote_volo(path_shorten.size(), 0.0), tratti(path_shorten.size(), -1e9);
  if (suolo) {
    for (size_t k = 1; k < path_shorten.size(); ++k)
      quote_volo[k] = lidar_map_interface_->quotaVolo(path_shorten[k].x(), path_shorten[k].y());
    // tratti[k]: il massimo sul tratto da k-1 a k (estremi compresi, la partenza no)
    for (size_t k = 1; k < path_shorten.size(); ++k) {
      const Eigen::Vector3d a = path_shorten[k - 1], b = path_shorten[k];
      const int n = std::max(1, int(std::ceil((b - a).head<2>().norm() / 0.3)));
      double m = quote_volo[k];
      for (int c = 1; c < n; ++c) {
        const Eigen::Vector3d q = a + (b - a) * (double(c) / n);
        m = std::max<double>(m, lidar_map_interface_->quotaVolo(q.x(), q.y()));
      }
      tratti[k] = m;
    }
  }
  for (size_t k = 1; k < path_shorten.size(); ++k) {
    if (suolo) {
      double z = std::max(quote_volo[k], tratti[k]);
      if (k + 1 < path_shorten.size()) z = std::max(z, tratti[k + 1]);
      else if (!use_shorten_path && path_shorten[k].z() > z) {
        // meta alta: quanto le lascia il soffitto (il corridoio sta dilateRadiusSoft dagli ostacoli)
        const double bassa = z;
        z = std::min<double>(path_shorten[k].z(), quote_volo[k] + lidar_map_interface_->lp_->rialzo_max_);
        while (z > bassa + 0.05 &&
               lidar_map_interface_->getDisToOcc(Eigen::Vector3d(path_shorten[k].x(), path_shorten[k].y(), z)) <
                   gcopter_config_->dilateRadiusSoft + 0.1)
          z -= 0.1;
        z = std::max(z, bassa);
      }
      // giro d'ispezione: le tappe restano alla loro quota (sopra la cima dell'oggetto, fino a
      // ispezione/rialzo sopra la quota di volo: la decide pianoIspezione)
      if (guarda_attivo_) z = std::max(path_shorten[k].z(), z);
      path_shorten[k].z() = z;
      terreno_min = std::min(terreno_min, path_shorten[k].z());
      terreno_max = std::max(terreno_max, path_shorten[k].z());
    } else {
      // giro d'ispezione: tetto della fascia alzato di ispezione/rialzo (cima degli oggetti)
      path_shorten[k].z() = std::min(std::max(path_shorten[k].z(), quota_min),
                                     guarda_attivo_ ? quota_max + rialzo_ispezione_ : quota_max);
    }
  }
  const double fascia_min = suolo ? terreno_min - 0.3 : quota_min;
  double fascia_max = suolo ? terreno_max + 0.3 : quota_max;
  if (guarda_attivo_ && !suolo)
    for (size_t k = 1; k < path_shorten.size(); ++k) fascia_max = std::max(fascia_max, path_shorten[k].z() + 0.3);

  // PRUA LIBERA (12 dicembre 2026, FastExplorationManager::yawMeta): meta di frontiera senza
  // imbardata imposta (NaN) -> alla fine si guarda dove si va, come nei tratti accorciati; se
  // l'ultimo tratto e' verticale o nullo, si tiene l'imbardata attuale.
  const bool prua_libera = std::isnan(local_data_.end_yaw_);
  if ((use_shorten_path || prua_libera) && !guarda_attivo_) {
    Eigen::Vector3f fwd_dir = path[end_idx] - path[end_idx - 1];
    if (fwd_dir.x() * fwd_dir.x() + fwd_dir.y() * fwd_dir.y() >
        fwd_dir.z() * fwd_dir.z()) {
      local_data_.end_yaw_ = atan2(fwd_dir.y(), fwd_dir.x());
    }
  }
  if (std::isnan(local_data_.end_yaw_)) local_data_.end_yaw_ = local_data_.curr_yaw_;
  // 从小到大
  Eigen::Vector3f min_bd, max_bd;
  for (int i = 0; i < 3; i++) {
    min_bd[i] = path_shorten[0][i];
    max_bd[i] = path_shorten[0][i];
  }
  for (const Eigen::Vector3d &waypoint : path_shorten) {
    for (int i = 0; i < 3; i++) {
      if (waypoint[i] < min_bd[i]) {
        min_bd[i] = waypoint[i];
      }
      if (waypoint[i] > max_bd[i]) {
        max_bd[i] = waypoint[i];
      }
    }
  }
  for (int i = 0; i < 2; i++) {
    min_bd[i] = (min_bd[i] - 3.0); // range
    max_bd[i] = (max_bd[i] + 3.0);
  }
  min_bd[2] -= 1.0;
  max_bd[2] += 1.0;
  // Porting ROS2: fascia di volo del progetto. convexCover restringe tutte le facce del corridoio,
  // anche quelle del riquadro, di DilateRadiusSoft: il riquadro si allarga di tanto perche' la
  // traiettoria resti dentro [quota_volo_min_, quota_volo_max_]. Senza, EPIC pianificava sotto il
  // pavimento del ponte (1.0 m), il ponte alzava il riferimento e il drone non volava piu' la
  // traiettoria controllata (cubicle_office, 1 dicembre 2026: 1196 tagli in una missione).
  // La partenza resta sempre dentro il corridoio, anche se il drone e' uscito dalla fascia.
  const double z0 = path_shorten.front().z();
  min_bd[2] = std::max<double>(min_bd[2], std::min(fascia_min, z0 - 0.05) -
                                              gcopter_config_->dilateRadiusSoft);
  max_bd[2] = std::min<double>(max_bd[2], std::max(fascia_max, z0 + 0.05) +
                                              gcopter_config_->dilateRadiusSoft);

  PointVector Searched_Points;
  lidar_map_interface_->boxSearch(min_bd, max_bd, Searched_Points);

  // 降采样
  std::vector<Eigen::Vector3d> surf_points;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_origin(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_tmp(
      new pcl::PointCloud<pcl::PointXYZ>);
  cloud_origin->points = Searched_Points;
  sor.setInputCloud(cloud_origin);
  sor.setLeafSize(0.2, 0.2, 0.2);
  sor.filter(*cloud_tmp);

  surf_points.reserve(cloud_tmp->points.size());
  for (const pcl::PointXYZ &point : cloud_tmp->points) {
    surf_points.emplace_back(point.x, point.y, point.z);
  }
  // PAVIMENTO VIRTUALE (volo a quota dal suolo, 9 dicembre 2026): nel riquadro dei corridoi un punto
  // ogni 0.2 m a volo/sotto_virtuale m sotto la quota di volo meno DilateRadiusSoft, cioe' la
  // traiettoria resta almeno volo/suolo - volo/sotto_virtuale m sopra il terreno OVUNQUE, non solo
  // nei punti del percorso: MINCO taglia gli angoli dentro i corridoi, e sulla piattaforma di "rampe"
  // passava a 0.85-0.91 m dal suolo tagliandone uno spigolo (run 1546 e 1643). Una fascia di quota
  // sottile per ogni tratto (volo/margine_z) faceva lo stesso ma rendeva i corridoi degeneri sulle
  // rampe ("FIRI WARNING", traiettorie a 2.7 m/s con qualunque tetto: run 1643). Niente punti entro
  // 1 m dalla partenza: il drone puo' essere piu' basso (decollo, discese).
  if (suolo && lidar_map_interface_->lp_->sotto_virtuale_ >= 0.0f) {
    const double alto = lidar_map_interface_->lp_->suolo_ - lidar_map_interface_->lp_->sotto_virtuale_ -
                        gcopter_config_->dilateRadiusSoft;
    const Eigen::Vector3d s0 = path_shorten.front();
    for (double x = min_bd.x(); x <= max_bd.x(); x += 0.2)
      for (double y = min_bd.y(); y <= max_bd.y(); y += 0.2) {
        if ((x - s0.x()) * (x - s0.x()) + (y - s0.y()) * (y - s0.y()) < 1.0) continue;
        const double z = lidar_map_interface_->quotaTerreno(x, y) + alto;
        if (z > min_bd.z() && z < max_bd.z()) surf_points.emplace_back(x, y, z);
      }
  }

  ros::Time point_process_end_stamp = ros::Time::now();

  std::vector<Eigen::MatrixX4d> hPolys; // 多面体飞行走廊

  // Con volo/margine_z >= 0 (volo a quota dal suolo) ogni tratto del corridoio starebbe entro
  // margine_z m dalle quote dei suoi estremi (sfc_gen::convexCover); spenta di serie: sulle rampe
  // rendeva i corridoi degeneri. Il terreno lo tiene il pavimento virtuale qui sopra.
  {
    cronometro::Misura m("fsm.traiettoria.corridoi");
    sfc_gen::convexCover(gcopter_viz_, path_shorten, surf_points,
                         min_bd.cast<double>(), max_bd.cast<double>(), 7.0,
                         gcopter_config_->corridor_size, hPolys, 1e-6,
                         gcopter_config_->dilateRadiusSoft,
                         suolo ? lidar_map_interface_->lp_->margine_z_ : -1.0);
  }
  Eigen::Matrix<double, 3, 4> iniState;
  Eigen::Matrix<double, 3, 4> finState;
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  if (is_static) {
    // TSP、更新地图等会阻塞里程计回调函数，导致这里的数据不准，所以只有static才用
    iniState << local_data_.curr_pos_, Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  } else {
    time_now =
        time_now > local_data_.duration_ ? local_data_.duration_ : time_now;
    Eigen::Vector3d current_pose = local_data_.minco_traj_.getPos(time_now);
    Eigen::Vector3d curr_vel = local_data_.minco_traj_.getVel(time_now);
    Eigen::Vector3d curr_acc = local_data_.minco_traj_.getAcc(time_now);
    Eigen::Vector3d curr_jerk = local_data_.minco_traj_.getJer(time_now);
    iniState << current_pose, curr_vel, curr_acc, curr_jerk;
  }

  Eigen::Vector4d bh;
  bh << iniState.topLeftCorner<3, 1>(), 1.0;
  int start_idx = -1;
  for (int i = hPolys.size() - 1; i >= 0; i--) {
    Eigen::MatrixX4d hp = hPolys[i];
    if ((((hp * bh).array() > -1.0e-6).cast<int>().sum() <= 0)) {
      start_idx = i;
      break;
    }
  }
  if (start_idx == -1) {
    ROS_ERROR("current position not in corridor");
    double time;
    bool safe =
        local_data_.traj_id_ >= 1 && checkTrajCollision(time) && time > 2.0;
    if (!safe)
      return flyToSafeRegion(is_static);
    // Porting ROS2 (9 dicembre 2026): EPIC qui proseguiva (return false commentato) con
    // start_idx = -1, e l'erase qui sotto andava da begin a begin - 1 (comportamento indefinito).
    // La traiettoria in corso e' sicura per oltre 2 s: la si tiene e si ripianifica al giro dopo.
    return false;
  }
  if (start_idx != 0) {
    hPolys.erase(hPolys.begin(), hPolys.begin() + start_idx);
  }
  sfc_gen::shortCut(hPolys);

  // ros::Duration(1.0).sleep();

  ros::Time hpoly_gen_end = ros::Time::now();

  if (hPolys.size() < 2) {
    cout << "hPolys size < 2" << endl;
    return false;
  }
  int front = 0;
  int back = 1;
  while (back < hPolys.size() - 1) {
    bool overlap = overlap =
        geo_utils::overlap(hPolys[front], hPolys[back], 1e-2);
    if (overlap) {
      front += 1;
      back += 1;
    } else {
      break;
    }
  }
  if (front != hPolys.size() - 2) {
    ROS_ERROR("front != hPolys.size() - 2");
    Eigen::Vector3d inner;
    geo_utils::findInterior(hPolys[front], inner);
    finState << inner, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero();
    hPolys.resize(front + 1);
    gcopter_viz_->visualizePolytope(hPolys, true);
  } else {
    // vel_finale_: arrivo in moto sui punti di vista della webcam (vedi planner_manager.h)
    Eigen::Vector3d v_fine = use_shorten_path ? Eigen::Vector3d::Zero() : vel_finale_;
    // VOLO CONTINUO (12 dicembre 2026): un tratto accorciato (percorso oltre max_traj_len_) finiva
    // FERMO nel suo ultimo punto, e ogni meta pure: con mete ogni ~2.7 m e 2 m/s2 la velocita' media in
    // moto non poteva superare ~1.2 m/s (misurata 1.22-1.37 a VEL_MAX 2). Con volo_continuo/tratto > 0
    // il tratto accorciato finisce a quella velocita' lungo il percorso (la ripianificazione arriva
    // prima della fine); le mete li fissa vel_finale_ (fsm_utils.cpp, volo_continuo/frontiera).
    if (use_shorten_path && gcopter_config_->vel_tratto > 0.0 && path_shorten.size() >= 2) {
      Eigen::Vector3d dir = path_shorten.back() - path_shorten[path_shorten.size() - 2];
      dir.z() = 0.0;
      if (dir.norm() > 0.1)
        v_fine = std::min(gcopter_config_->vel_tratto, 0.9 * gcopter_config_->maxVelMag) * dir.normalized();
    }
    finState << path_shorten.back(), v_fine,
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
    gcopter_viz_->visualizePolytope(hPolys);
  }
  vel_finale_.setZero();
  gcopter_viz_->visualizeRoute(path);

  Eigen::VectorXd magnitudeBounds(5);
  Eigen::VectorXd penaltyWeights(5);
  Eigen::VectorXd physicalParams(6);
  magnitudeBounds(0) = gcopter_config_->maxVelMag;
  magnitudeBounds(1) = gcopter_config_->maxBdrMag;
  magnitudeBounds(2) = gcopter_config_->maxTiltAngle;
  magnitudeBounds(3) = gcopter_config_->minThrust;
  magnitudeBounds(4) = gcopter_config_->maxThrust;
  penaltyWeights(0) = (gcopter_config_->chiVec)[0];
  penaltyWeights(1) = (gcopter_config_->chiVec)[1];
  penaltyWeights(2) = (gcopter_config_->chiVec)[2];
  penaltyWeights(3) = (gcopter_config_->chiVec)[3];
  penaltyWeights(4) = (gcopter_config_->chiVec)[4];
  physicalParams(0) = gcopter_config_->vehicleMass;
  physicalParams(1) = gcopter_config_->gravAcc;
  physicalParams(2) = gcopter_config_->horizDrag;
  physicalParams(3) = gcopter_config_->vertDrag;
  physicalParams(4) = gcopter_config_->parasDrag;
  physicalParams(5) = gcopter_config_->speedEps;
  const int quadratureRes = gcopter_config_->integralIntervs;

  // Porting ROS2, lidar inclinato di 45 gradi: alla quota del drone il Mid-360 vede solo entro
  // ~97 gradi dalla prua (dietro guarda il soffitto), e la mappa di EPIC non distingue lo spazio
  // libero da quello mai visto. Se nei primi cieco/orizzonte secondi la velocita' va oltre
  // cieco/angolo_max dalla prua (l'imbardata e' limitata da yaw_max_vel, la traiettoria no), la si
  // rifa' con la velocita' massima dimezzata, fino a cieco/vel_ridotta: piu' lenta, l'imbardata fa
  // in tempo a seguirla. cubicle_office, 1 dicembre 2026: con yaw_max_vel 0.6 il volo con la
  // velocita' a piu' di 60 gradi dalla prua e' passato dal 6-7% al 12-15% del tempo, e in una
  // missione su quattro il drone e' andato di lato all'indietro contro un muro (urto, FAST-LIO perso).
  auto local_data_backup = local_data_;
  double vel_max = gcopter_config_->maxVelMag;
  if (guarda_attivo_) vel_max = std::min(vel_max, vel_ispezione_);
  int rifatte_velocita = 0;
  double v_rifatta = 0.0;
  while (true) {
    magnitudeBounds(0) = vel_max;
    gcopter::GCOPTER_PolytopeSFC gcopter;
    if (!gcopter.setup(
            gcopter_config_->weightT, gcopter_config_->dilateRadiusSoft, iniState,
            finState, hPolys, INFINITY, gcopter_config_->smoothingEps,
            quadratureRes, magnitudeBounds, penaltyWeights, physicalParams)) {
      std::cout << "\n\n\n\n\n\n\n\nsetup failed!" << std::endl;
      local_data_ = local_data_backup;
      return false;
    }
    local_data_ = local_data_backup;
    local_data_.minco_traj_.clear();
    double time_lb;
    calculateTimelb(path_shorten, local_data_.curr_yaw_, local_data_.end_yaw_,
                    time_lb);
    cout << "lower_bd = " << time_lb << endl;
    double costo;
    {
      cronometro::Misura m("fsm.traiettoria.ottimizza");
      costo = gcopter.optimize(local_data_.minco_traj_, gcopter_config_->relCostTol, time_lb);
    }
    // Porting ROS2 (1 dicembre 2026, vedi calculateTimelb): su spostamenti di pochi decimetri con
    // un tempo minimo di qualche secondo (rotazione d'imbardata) l'ottimizzatore puo' fallire di
    // continuo e il drone resta fermo: entro breve/distanza m si usa la traiettoria diretta, con
    // gli stessi controlli d'urto e di velocita' qui sotto.
    const double distanza = (finState.col(0) - iniState.col(0)).norm();
    if (!std::isinf(costo)) traiettorie_nulle_ = 0;
    if (std::isinf(costo) && distanza < gcopter_config_->breve_distanza) {
      const double durata =
          std::max({time_lb, 1.0, 2.0 * distanza / gcopter_config_->maxVelMag + 0.5});
      gcopter.trajectoryBreve(local_data_.minco_traj_, durata);
      costo = 0.0;
      traiettorie_nulle_ = distanza < 0.05 ? traiettorie_nulle_ + 1 : 0;
      ROS_INFO("[breve] ottimizzazione fallita su %.2f m: traiettoria diretta di %.1f s", distanza,
               durata);
    }
    if (!std::isinf(costo)) {
      // Porting ROS2 (3 dicembre 2026): traiettoria degenere (costo o durata non finiti, durata
      // assurda, fine non finita) = ottimizzazione fallita; vedi checkTrajCollision.
      const double dur = local_data_.minco_traj_.getTotalDuration();
      if (!std::isfinite(costo) || !std::isfinite(dur) || dur <= 0.0 || dur > 1e3 ||
          !local_data_.minco_traj_.getPos(dur).allFinite())
        costo = INFINITY;
    }
    if (std::isinf(costo)) {
      std::cout << "optimize failed!" << std::endl;
      local_data_ = local_data_backup;
      return false;
    } else {
      local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
    }
    double time = 10.0;
    if (!checkTrajCollision(time) && time < 1.0) {
      std::cout << "check traj collision failed" << std::endl;
      local_data_ = local_data_backup;
      return false;
    }
    // Porting ROS2 (9 dicembre 2026): qui EPIC chiamava checkTrajVelocity, che conta il tempo da
    // local_data_.start_time_, cioe' dalla partenza della traiettoria VECCHIA (la nuova non ha ancora
    // il suo): controllava un pezzo a caso di quella nuova, e oltre MaxVelMag + 1 m/s la scartava
    // prima che il controllo qui sotto potesse stirarla o rifarla. Prima causa dei piani falliti:
    // 23-27 "check traj velocity failed" a missione (cubicle_office e rampe, 9 dicembre). Resta
    // solo il controllo stretto, sulla traiettoria nuova dall'inizio; checkTrajVelocity serve ancora
    // in EXEC_TRAJ, sulla traiettoria in corso.
    // Porting ROS2 (2 dicembre 2026): la velocita' nell'ottimizzazione e' solo una penalita', e
    // checkTrajVelocity ammette fino a MaxVelMag + 1 m/s. In cubicle_office un rientro e' partito
    // a 1.6-1.7 m/s con MaxVelMag 1.0: PX4 (MPC_XY_VEL_MAX 1.2) e' rimasto 0.6 m indietro, in curva
    // ha tagliato l'angolo contro una parete (urto, FAST-LIO divergente). Oltre il 10% del tetto
    // la traiettoria si rifa' con un tetto piu' basso, al massimo 3 volte, poi si scarta.
    // Se la partenza e' gia' oltre (ereditata dalla traiettoria in corso) si chiede solo di non
    // accelerare: altrimenti ogni nuovo piano veniva scartato e il drone restava sulla vecchia
    // traiettoria veloce (2 dicembre 2026: 77 scarti in una missione, sempre a 1.6-1.8 m/s qualunque
    // fosse il tetto).
    {
      double t_max;
      const double v_traj = velocitaMassima(&t_max);
      const double v0 = iniState.col(1).head<2>().norm();
      const double ammessa = std::max(1.1 * gcopter_config_->maxVelMag, v0 + 0.05);
      // 3 dicembre 2026: se basta poco la traiettoria si STIRA nel tempo (stesso percorso, quindi
      // stessi controlli d'urto, velocita' divise per k) invece di rifarla con un tetto piu' basso,
      // che rallentava tutta la traiettoria (fino a ~0.5 m/s) e dopo 3 tentativi la scartava:
      // cubicle_office 3 dic, 249 rifatte e 75 scartate in una missione. Il drone riparte un po'
      // piu' piano di come andava (v0/k): con k fino a velocita'.stiramento_max (1.3) e' poco.
      const double k_stira = v_traj / (0.98 * ammessa);
      if (v_traj > ammessa && k_stira <= gcopter_config_->stiramento_max) {
        local_data_.minco_traj_.scalaTempo(k_stira);
        local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
        ROS_INFO("[velocita'] traiettoria a %.2f m/s al secondo %.1f (partenza %.2f, tetto %.2f): "
                 "stirata nel tempo di %.2f volte", v_traj, t_max, v0, gcopter_config_->maxVelMag,
                 k_stira);
      } else if (v_traj > ammessa) {
        // 9 dicembre 2026: quasi nessuna traiettoria rifatta veniva poi accettata (153 rifatte =
        // 52 scartate x 3 in una missione): l'ottimizzatore restava a 2.7-3.5 m/s qualunque tetto
        // (corridoio non percorribile dalla velocita' di partenza). Se il tetto piu' basso non ha
        // abbassato la velocita' almeno del 10%, si scarta subito.
        if (rifatte_velocita > 0 && v_traj > 0.9 * v_rifatta) {
          ROS_WARN("[velocita'] traiettoria ancora a %.2f m/s col tetto a %.2f (prima %.2f): scartata",
                   v_traj, vel_max, v_rifatta);
          local_data_ = local_data_backup;
          return false;
        }
        v_rifatta = v_traj;
        if (rifatte_velocita++ < 3) {
          const double nuova = vel_max * std::min(0.85, gcopter_config_->maxVelMag / v_traj);
          ROS_INFO("[velocita'] traiettoria a %.2f m/s al secondo %.1f di %.1f (partenza %.2f, tetto "
                   "%.2f, %d pezzi, %zu punti, %zu corridoi): rifatta col tetto a %.2f", v_traj, t_max,
                   local_data_.duration_, v0, gcopter_config_->maxVelMag,
                   local_data_.minco_traj_.getPieceNum(), path_shorten.size(), hPolys.size(), nuova);
          vel_max = nuova;
          continue;
        }
        ROS_WARN("[velocita'] traiettoria ancora a %.2f m/s (al secondo %.1f, partenza %.2f) dopo 3 "
                 "tentativi: scartata", v_traj, t_max, v0);
        local_data_ = local_data_backup;
        return false;
      }
    }
    if (local_data_.minco_traj_.getPieceNum() <= 0) {
      local_data_ = local_data_backup;
      std::cout << "traj empty!" << std::endl;
      return false;
    }
    if (!YawTrajOpt(local_data_.curr_yaw_, local_data_.end_yaw_, is_static,
                    use_shorten_path)) {
      cout << "yaw_traj_opt failed!" << endl;
      local_data_ = local_data_backup;
      return false;
    }
    const double cieco = angoloCieco();
    if (cieco <= gcopter_config_->cieco_angolo_max ||
        vel_max <= gcopter_config_->cieco_vel_ridotta + 1e-6 || guarda_attivo_) {
      if (vel_max < gcopter_config_->maxVelMag - 1e-6)
        ROS_INFO("[cieco] traiettoria rallentata a %.2f m/s (velocita' a %.0f gradi dalla prua)",
                 vel_max, cieco);
      break;
    }
    vel_max = std::max(gcopter_config_->cieco_vel_ridotta, 0.5 * vel_max);
  }
  gcopter_viz_->visualize(local_data_.minco_traj_, gcopter_config_->maxVelMag);
  ros::Time optimize_end_stamp = ros::Time::now();
  double trajOptimize_time =
      (optimize_end_stamp - hpoly_gen_end).toSec() * 1000;
  local_data_.traj_id_ += 1;
  local_data_.start_time_ = hpoly_gen_end;
  local_data_.start_pos_ = path_shorten.front();
  local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
  return true;
}

void FastPlannerManager::angleLimite(double &angle) {
  // Porting ROS2 (3 dicembre 2026): a tempo costante; i due cicli di EPIC non finivano con un
  // angolo infinito e duravano secondi con uno enorme.
  if (!std::isfinite(angle)) {
    angle = 0.0;
    return;
  }
  angle = std::remainder(angle, 2.0 * M_PI);
}

bool FastPlannerManager::YawTrajOpt(double &start_yaw, double &end_yaw,
                                    bool is_static, bool use_shorten_path) {
  Eigen::Matrix3d iniStateYaw, finStateYaw;
  Eigen::MatrixXd wpsYaw;
  Eigen::VectorXd opt_times_Yaw;
  double end_yaw_temp;
  double init_yaw;
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  double yaw_sp, yaw_sv(0.0), yaw_sa(0.0), yaw_ep(end_yaw), yaw_ev(0.0),
      yaw_ea(0.0);

  // Porting ROS2 (9 dicembre 2026): senza traiettoria d'imbardata in corso (flyToSafeRegion fa solo
  // quella di posizione) getPos leggeva fuori memoria: segmentation fault 2 s dopo il decollo su
  // rampe (run 2026-12-09_1800 e 1831, core dump: Trajectory<5>::locatePieceIdx da YawTrajOpt,
  // dopo un primo piano "current position not in corridor"). Si parte dall'imbardata attuale.
  if (is_static || local_data_.minco_yaw_traj_.getPieceNum() <= 0) {
    yaw_sp = start_yaw;
  } else {
    time_now = time_now > local_data_.minco_yaw_traj_.getTotalDuration()
                   ? local_data_.minco_yaw_traj_.getTotalDuration()
                   : time_now;
    yaw_sp = local_data_.minco_yaw_traj_.getPos(time_now).x();
    yaw_sv = local_data_.minco_yaw_traj_.getVel(time_now).x();
    yaw_sa = local_data_.minco_yaw_traj_.getAcc(time_now).x();
  }
  angleLimite(yaw_sp);
  // Porting ROS2 (9 dicembre 2026): VERSO DI ROTAZIONE COSTANTE. Con la prua opposta a quella
  // voluta la differenza sta a +-pi e il verso piu' corto cambiava segno a ogni ripianificazione
  // (rumore dell'odometria, e i 2e-3 rad casuali qui sotto): il drone oscillava senza girarsi. Su
  // rampe, run 2026-12-09_1813, 10 minuti fermo SULLA meta, girato di 179 gradi, che quindi non
  // risultava mai raggiunta. Oltre pi - 0.3 rad si tiene il verso della rotazione precedente.
  auto versoGiro = [&](double d) {
    angleLimite(d);
    if (segno_giro_ != 0 && std::fabs(d) > M_PI - 0.3 && d * segno_giro_ < 0) d += segno_giro_ * 2.0 * M_PI;
    return d;
  };
  static double yaw_dur = 0.3;
  // double yaw_dur = local_data_.duration_ / 12.0;
  double fwd_time = gcopter_config_->yaw_time_fwd;
  vector<double> look_fwd_wp;
  look_fwd_wp.push_back(yaw_sp);
  // Porting ROS2 (1 dicembre 2026, vedi calculateTimelb): spostamento breve (meno di
  // breve/lunghezza m in orizzontale) o tratto senza moto orizzontale: l'imbardata va verso la
  // finale, al massimo a yaw_max_vel. Prima si girava verso il moto anche per pochi decimetri
  // all'indietro (mezzo giro e ritorno), e da fermo ruotava sempre nello stesso verso a 0.6 volte
  // yaw_max_vel: in cubicle_office soste fino a 62 s con 7 giri d'imbardata e 5 gradi di rotazione
  // netta.
  double lunghezza_xy = 0.0;
  for (double t = yaw_dur; t < local_data_.duration_ + yaw_dur; t += yaw_dur)
    lunghezza_xy += (local_data_.minco_traj_.getPos(min(t, local_data_.duration_)) -
                     local_data_.minco_traj_.getPos(t - yaw_dur))
                        .head<2>()
                        .norm();
  const bool breve = lunghezza_xy < gcopter_config_->breve_lunghezza;
  int k_foto = dev_foto_k_;    // foto in volo: deviazione del campione prima (isteresi)
  bool primo_foto = true;
  for (double t = yaw_dur; t < local_data_.duration_ + yaw_dur; t += yaw_dur) {
    if (t > local_data_.duration_) {
      double delta = local_data_.end_yaw_ - look_fwd_wp.back();
      delta = versoGiro(delta);
      look_fwd_wp.push_back(look_fwd_wp.back() + delta);
      break;
    }
    Eigen::Vector3d p_c = local_data_.minco_traj_.getPos(t);
    double t_fwd = t + fwd_time;
    Eigen::Vector3d p_f =
        local_data_.minco_traj_.getPos(min(t_fwd, local_data_.duration_));
    Eigen::Vector2d dir = p_f.head(2) - p_c.head(2);
    if (breve || dir.norm() < fabs(p_f.z() - p_c.z()) || dir.norm() < 0.05) {
      double delta = local_data_.end_yaw_ - look_fwd_wp.back();
      delta = versoGiro(delta);
      const double passo = yaw_dur * gcopter_config_->yaw_max_vel;
      look_fwd_wp.push_back(look_fwd_wp.back() + std::max(-passo, std::min(passo, delta)));
    } else {
      double yaw = atan2(dir.y(), dir.x());
      // giro d'ispezione: la prua guarda il centro dell'oggetto (ispezione.h)
      if (guarda_attivo_) yaw = atan2(guarda_punto_.y() - p_c.y(), guarda_punto_.x() - p_c.x());
      // Porting ROS2 (3 dicembre 2026): FOTO IN VOLO. In cubicle_office i 3/4 del tempo di
      // missione andavano dietro a mete per la webcam (314 s contro 97 di frontiere, guadagno
      // mediano 10 campioni): nei trasferimenti la prua si gira fino a foto_in_volo gradi dal moto
      // (il lidar inclinato tollera 75 gradi, vedi cieco) verso le zone non fotografate, se cosi'
      // la webcam ne inquadra almeno 2 campioni in piu'.
      if (!guarda_attivo_ && punteggio_foto_ && gcopter_config_->foto_in_volo > 0.0) {
        const double dev = gcopter_config_->foto_in_volo * M_PI / 180.0;
        const Eigen::Vector3f qui = p_c.cast<float>();
        // ISTERESI (12 dicembre 2026): la deviazione si sceglieva da capo a ogni campione (0.3 s) e
        // saltava da un lato all'altro (62% del volo a oltre 0.3 rad/s d'imbardata, 27-36 giri in
        // 340 s). Con foto_in_volo/margine > 0 la deviazione del campione prima (al primo, quella
        // del piano precedente) resta finche' inquadra piu' di margine campioni oltre la prua
        // dritta, e un'altra la sostituisce solo con margine campioni in piu'.
        const int margine = gcopter_config_->foto_in_volo_margine;
        const int base = punteggio_foto_(qui, (float)yaw);
        int k_scelto = 0, migliore = base + 1;
        if (margine > 0 && k_foto != 0) {
          const int n = punteggio_foto_(qui, (float)(yaw + dev * k_foto / 3.0));
          if (n > base + margine) {
            k_scelto = k_foto;
            migliore = n + margine;
          }
        }
        for (int k : {-1, 1, -2, 2, -3, 3}) {
          if (k == k_scelto) continue;
          const int n = punteggio_foto_(qui, (float)(yaw + dev * k / 3.0));
          if (n > migliore) {
            migliore = n;
            k_scelto = k;
          }
        }
        k_foto = k_scelto;
        if (primo_foto) dev_foto_k_ = k_scelto;
        primo_foto = false;
        yaw += dev * k_scelto / 3.0;
      }
      double delta_yaw = yaw - look_fwd_wp.back();
      delta_yaw = versoGiro(delta_yaw);
      look_fwd_wp.push_back(look_fwd_wp.back() + delta_yaw);
    }
  }

  // ARRIVO SENZA STRISCIARE (12 dicembre 2026). La rotazione verso l'imbardata finale cominciava
  // quando il tempo rimasto bastava appena a farla, col drone ancora in moto: sulle mete della
  // webcam (prua verso la zona, spesso di traverso all'arrivo) la velocita' finiva a 80-140 gradi
  // dalla prua, il controllo cieco dimezzava la traiettoria fino a cieco/vel_ridotta e, a ogni
  // ripianificazione (0.7 s), di nuovo: 3-5 s quasi fermi a ogni meta (cubicle_office, run
  // 2026-12-12_1939_s1: 98 rallentamenti, 18% del volo fra 0.15 e 0.5 m/s). Con cieco/cono > 0,
  // nella rotazione verso la finale, dove la traiettoria va oltre cieco/vel_min, l'imbardata resta
  // entro cono gradi dalla velocita', e la rotazione che manca si fa all'arrivo, da fermi: la
  // traiettoria d'imbardata puo' durare piu' di quella di posizione (traj_server tiene la posizione
  // finale e continua a girare). In viaggio (prua avanti, foto in volo) il cono e' cieco/cono_viaggio
  // (0 = nessuno): con 60 gradi anche li' la webcam fotografava meno in volo, piu' mete foto e strada
  // 462-537 m contro 390-472 (run 2026-12-12_2005-2025, 5 contro 4).
  const double D = local_data_.duration_;
  const double cono = guarda_attivo_ ? 0.0 : gcopter_config_->cieco_cono * M_PI / 180.0;
  const double cono_viaggio = guarda_attivo_ ? 0.0 : gcopter_config_->cieco_cono_viaggio * M_PI / 180.0;
  auto nelCono = [&](double y, double t, double prima, double cono) {
    if (cono <= 0.0 || t >= D) return y;
    const Eigen::Vector3d v = local_data_.minco_traj_.getVel(t);
    if (v.head<2>().norm() <= gcopter_config_->cieco_vel_min) return y;
    const double dir = atan2(v.y(), v.x());
    double s = y - dir, p = prima - dir;
    angleLimite(s);
    angleLimite(p);
    if (std::fabs(s) <= cono) return y;
    // dal cono si esce dal lato verso cui si gira; da fuori si rientra dal bordo piu' vicino
    if (std::fabs(p) <= cono) return dir + (versoGiro(y - prima) >= 0.0 ? cono : -cono);
    return dir + (p >= 0.0 ? cono : -cono);
  };
  vector<double> wp;
  double delta_yaw_max = gcopter_config_->yaw_max_vel * yaw_dur;
  std::random_device rd;
  std::mt19937 gen(rd()); // 使用Mersenne Twister作为随机数引擎

  std::normal_distribution<double> dist(0, 2e-3);
  // un passo di yaw_dur verso "verso", al massimo yaw_max_vel
  auto passo = [&](double verso) {
    double delta_yaw = versoGiro(verso - wp.back());
    delta_yaw = std::max(-delta_yaw_max, std::min(delta_yaw_max, delta_yaw));
    wp.push_back(wp.back() + delta_yaw);
  };
  // look_fwd_wp[i] vale a i * yaw_dur; gli ultimi due (l'ultimo campione entro D e la finale) non
  // sono punti di passaggio: l'ultimo pezzo va dall'ultimo punto alla fine
  const int K = (int)look_fwd_wp.size() - 2;
  wp.push_back(look_fwd_wp[0]);
  for (int i = 1; i < K; i++) {
    double last_yaw = wp.back();
    double diff2end_yaw = local_data_.end_yaw_ - last_yaw;
    angleLimite(diff2end_yaw);
    double time2end_yaw = abs(diff2end_yaw) / gcopter_config_->yaw_max_vel;
    double time_last = D - i * yaw_dur;
    if (time_last <= time2end_yaw)
      passo(nelCono(local_data_.end_yaw_ + dist(gen), i * yaw_dur, last_yaw, cono));
    else
      passo(nelCono(look_fwd_wp[i] + dist(gen), i * yaw_dur, last_yaw, cono_viaggio));
  }
  // La rotazione che resta deve stare nell'ultimo pezzo a yaw_max_vel: altrimenti altri passi, dopo
  // D da fermi. Prima l'ultimo pezzo arrivava comunque alla finale entro D, a qualunque velocita'.
  double t_ult = (wp.size() - 1) * yaw_dur;
  double delta2end = versoGiro(local_data_.end_yaw_ - wp.back());
  while (std::fabs(delta2end) > gcopter_config_->yaw_max_vel * std::max(D - t_ult, yaw_dur) + 1e-3 &&
         wp.size() < 400) {
    passo(nelCono(local_data_.end_yaw_, t_ult + yaw_dur, wp.back(), cono));
    t_ult += yaw_dur;
    delta2end = versoGiro(local_data_.end_yaw_ - wp.back());
  }
  const double durata_yaw =
      std::max(D, t_ult + std::max(yaw_dur, std::fabs(delta2end) / gcopter_config_->yaw_max_vel));
  local_data_.end_yaw_ = wp.back() + delta2end;
  {
    const double netto = local_data_.end_yaw_ - wp.front();
    if (std::fabs(netto) > 0.1) segno_giro_ = netto > 0.0 ? 1 : -1;
  }
  yaw_ep = local_data_.end_yaw_;
  iniStateYaw << Eigen::Vector3d(yaw_sp, 0.0, 0.0),
      Eigen::Vector3d(yaw_sv, 0.0, 0.0), Eigen::Vector3d(yaw_sa, 0.0, 0.0);
  finStateYaw << Eigen::Vector3d(yaw_ep, 0.0, 0.0), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero();

  gcopter::GCOPTER_PolytopeSFC gcopter_yaw;
  if (!gcopter_yaw.setup_yaw(gcopter_config_->yaw_rho_vis,
                             gcopter_config_->integralIntervs)) {
    cout << "setup_yaw failed!" << endl;
    return false;
  }
  // punti di passaggio wp[1..M] ogni yaw_dur, ultimo pezzo fino a durata_yaw
  const int M = (int)wp.size() - 1;
  int pieceNUM = M + 1;
  if (M == 0) {
    opt_times_Yaw.resize(2);
    opt_times_Yaw[0] = durata_yaw / 2.0;
    opt_times_Yaw[1] = durata_yaw / 2.0;
    wpsYaw.resize(3, 1);
    wpsYaw(0, 0) = (wp[0] + yaw_ep) / 2.0;
    wpsYaw(1, 0) = 0.0;
    wpsYaw(2, 0) = 0.0;
    pieceNUM = 2;
  } else {
    opt_times_Yaw.resize(pieceNUM);
    for (int i = 0; i < M; i++) {
      opt_times_Yaw[i] = yaw_dur;
    }
    opt_times_Yaw[M] = durata_yaw - M * yaw_dur;
    wpsYaw.resize(3, M);
    for (int i = 1; i <= M; i++) {
      wpsYaw(0, i - 1) = wp[i];
      wpsYaw(1, i - 1) = 0.0;
      wpsYaw(2, i - 1) = 0.0;
    }
  }
  // double dur_yaw = 0.0;
  // for (int i = 0; i < opt_times_Yaw.size(); i++) {
  //   dur_yaw += opt_times_Yaw[i];
  // }
  // cout << "dur_p= " << local_data_.duration_ << " dur_yaw= " << dur_yaw <<
  // endl; cout << "start yaw = " << iniStateYaw.col(0).transpose() << endl;
  // cout << "end yaw = " << finStateYaw.col(0).transpose() << endl;
  // cout << "wpsYaw = " << endl;
  // for (int i = 0; i < wpsYaw.cols(); i++) {
  //   cout << wpsYaw.col(i).transpose()(0) << " ";
  // }
  // cout << endl;

  local_data_.minco_yaw_traj_.clear();
  if (std::isinf(gcopter_yaw.optimize_yaw(iniStateYaw, finStateYaw, pieceNUM,
                                          wpsYaw, opt_times_Yaw,
                                          local_data_.minco_yaw_traj_))) {
    std::cout << "optimize yaw failed!" << std::endl;
    return false;
  }
  return true;
}

bool FastPlannerManager::flyToSafeRegion(bool is_static) {
  Eigen::Vector3f min_bd, max_bd;
  for (int i = 0; i < 3; i++) {
    min_bd[i] = topo_graph_->odom_node_->center_[i] - 2.0;
    max_bd[i] = topo_graph_->odom_node_->center_[i] + 2.0;
  }
  PointVector Searched_Points;
  lidar_map_interface_->boxSearch(min_bd, max_bd, Searched_Points);
  std::vector<Eigen::Vector3d> surf_points;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_origin(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_tmp(
      new pcl::PointCloud<pcl::PointXYZ>);
  cloud_origin->points = Searched_Points;
  sor.setInputCloud(cloud_origin);
  sor.setLeafSize(0.2, 0.2, 0.2);
  sor.filter(*cloud_tmp);

  surf_points.reserve(cloud_tmp->points.size());
  for (const pcl::PointXYZ &point : cloud_tmp->points) {
    surf_points.emplace_back(point.x, point.y, point.z);
  }
  Eigen::Matrix<double, 6, 4> bd = Eigen::Matrix<double, 6, 4>::Zero();
  bd(0, 0) = 1.0;
  bd(1, 0) = -1.0;
  bd(2, 1) = 1.0;
  bd(3, 1) = -1.0;
  bd(4, 2) = 1.0;
  bd(5, 2) = -1.0;
  bd(0, 3) =
      -(std::min(topo_graph_->odom_node_->center_(0) + 2.0f,
                 lidar_map_interface_->lp_->global_map_max_boundary_[0]));
  bd(1, 3) = std::max(topo_graph_->odom_node_->center_(0) - 2.0f,
                      lidar_map_interface_->lp_->global_box_min_boundary_[0]);
  bd(2, 3) =
      -(std::min(topo_graph_->odom_node_->center_(1) + 2.0f,
                 lidar_map_interface_->lp_->global_map_max_boundary_[1]));
  bd(3, 3) = std::max(topo_graph_->odom_node_->center_(1) - 2.0f,
                      lidar_map_interface_->lp_->global_box_min_boundary_[1]);
  // Porting ROS2: in quota dentro la fascia di volo, ma con il drone sempre dentro il riquadro
  // (FIRI parte dalla sua posizione): se e' uscito dalla fascia, la fuga lo riporta verso di essa.
  const float z_odom = topo_graph_->odom_node_->center_(2);
  // col volo a quota dal suolo la fascia e' quella sopra il terreno sotto il drone
  float fascia_alta = lidar_map_interface_->lp_->quota_volo_max_;
  float fascia_bassa = lidar_map_interface_->lp_->quota_volo_min_;
  if (lidar_map_interface_->suoloAttivo()) {
    const float qv = lidar_map_interface_->quotaVolo(topo_graph_->odom_node_->center_(0),
                                                     topo_graph_->odom_node_->center_(1));
    fascia_alta = qv + 0.3f;
    fascia_bassa = qv - 0.3f;
  }
  bd(4, 3) =
      -(std::min({z_odom + 1.0f, lidar_map_interface_->lp_->global_map_max_boundary_[2],
                  std::max(fascia_alta, z_odom + 0.05f)}));
  bd(5, 3) = std::max({z_odom - 1.0f, lidar_map_interface_->lp_->global_box_min_boundary_[2],
                       std::min(fascia_bassa, z_odom - 0.05f)});
  Eigen::Map<const Eigen::Matrix<double, 3, -1, Eigen::ColMajor>> pc(
      surf_points[0].data(), 3, surf_points.size());
  Eigen::MatrixX4d hp;
  firi::firi(bd, pc, topo_graph_->odom_node_->center_.cast<double>(),
             topo_graph_->odom_node_->center_.cast<double>(),
             hp); // 计算出包含a和b的凸包
  std::vector<Eigen::MatrixX4d> hPolys;
  hPolys.push_back(hp);
  hPolys.push_back(hp);
  Eigen::Vector3d inner;
  geo_utils::findInterior(hp, inner);
  Eigen::Vector4d bh;
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  Eigen::Matrix<double, 3, 4> iniState;
  Eigen::Vector3d dir =
      (inner - topo_graph_->odom_node_->center_.cast<double>()).normalized();
  if (is_static) {
    // TSP、更新地图等会阻塞里程计回调函数，导致这里的数据不准，所以只有static才用
    iniState << local_data_.curr_pos_, dir * 0.2, Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero();
    // iniState << topo_graph_->odom_node_->center_, local_data_.curr_vel_,
    // Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  } else {
    time_now =
        time_now > local_data_.duration_ ? local_data_.duration_ : time_now;
    Eigen::Vector3d current_pose = local_data_.minco_traj_.getPos(time_now);
    Eigen::Vector3d curr_vel = local_data_.minco_traj_.getVel(time_now);
    Eigen::Vector3d curr_acc = local_data_.minco_traj_.getAcc(time_now);
    Eigen::Vector3d curr_jerk = local_data_.minco_traj_.getJer(time_now);
    // iniState << current_pose, curr_vel, curr_acc, curr_jerk;
    iniState << current_pose, dir * 0.2, Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero();
  }
  Eigen::Matrix<double, 3, 4> finState;
  ros::Time hpoly_gen_end = ros::Time::now();
  // iniState << topo_graph_->odom_node_->center_, local_data_.curr_vel_,
  // Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  // Porting ROS2 (2 dicembre 2026): la fuga finisce FERMA nel punto interno. EPIC la chiudeva a
  // 1 m/s verso il punto interno (finState con velocita' `dir`): in un corridoio stretto il drone
  // tirava dritto verso la parete opposta, rientrava nel margine, nuova fuga, e cosi' via; in
  // cubicle_office (corridoio di ~1.8 m fra le stanze chiuse) avanti e indietro a 0.9-1.1 m/s per
  // 5 s, poi l'urto (FAST-LIO divergente, atterraggio).
  finState << inner, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  bh << iniState.topLeftCorner<3, 1>(), 1.0;
  int start_idx = -1;
  for (int i = hPolys.size() - 1; i >= 0; i--) {
    Eigen::MatrixX4d hp = hPolys[i];
    if ((((hp * bh).array() > -1.0e-6).cast<int>().sum() <= 0)) {
      start_idx = i;
      break;
    }
  }
  if (start_idx == -1) {
    ROS_ERROR("current position not in corridor");
    return false;
  }
  if (start_idx != 0) {
    hPolys.erase(hPolys.begin(), hPolys.begin() + start_idx);
  }
  sfc_gen::shortCut(hPolys);

  // ros::Duration(1.0).sleep();

  if (hPolys.size() < 2) {
    cout << "hPolys size < 2" << endl;
    return false;
  }
  gcopter_viz_->visualizePolytope(hPolys);
  gcopter::GCOPTER_PolytopeSFC gcopter;
  Eigen::VectorXd magnitudeBounds(5);
  Eigen::VectorXd penaltyWeights(5);
  Eigen::VectorXd physicalParams(6);
  magnitudeBounds(0) = gcopter_config_->maxVelMag;
  magnitudeBounds(1) = gcopter_config_->maxBdrMag;
  magnitudeBounds(2) = gcopter_config_->maxTiltAngle;
  magnitudeBounds(3) = gcopter_config_->minThrust;
  magnitudeBounds(4) = gcopter_config_->maxThrust;
  penaltyWeights(0) = (gcopter_config_->chiVec)[0] * 2.0;
  penaltyWeights(1) = (gcopter_config_->chiVec)[1] / 2.0;
  penaltyWeights(2) = (gcopter_config_->chiVec)[2] / 2.0;
  penaltyWeights(3) = (gcopter_config_->chiVec)[3] / 2.0;
  penaltyWeights(4) = (gcopter_config_->chiVec)[4] / 2.0;
  physicalParams(0) = gcopter_config_->vehicleMass;
  physicalParams(1) = gcopter_config_->gravAcc;
  physicalParams(2) = gcopter_config_->horizDrag;
  physicalParams(3) = gcopter_config_->vertDrag;
  physicalParams(4) = gcopter_config_->parasDrag;
  physicalParams(5) = gcopter_config_->speedEps;
  const int quadratureRes = gcopter_config_->integralIntervs;

  if (!gcopter.setup(
          gcopter_config_->WeightSafeT, gcopter_config_->dilateRadiusSoft,
          iniState, finState, hPolys, INFINITY, gcopter_config_->smoothingEps,
          quadratureRes, magnitudeBounds, penaltyWeights, physicalParams)) {
    std::cout << "\n\n\n\n\n\n\n\nsetup failed!" << std::endl;

    return false;
  }
  auto local_data_backup = local_data_;
  local_data_.minco_traj_.clear();
  if (std::isinf(gcopter.optimize(local_data_.minco_traj_,
                                  gcopter_config_->relCostTol, 0.0))) {
    std::cout << "optimize failed!" << std::endl;
    local_data_ = local_data_backup;
    return false;
  }
  if (local_data_.minco_traj_.getPieceNum() > 0) {
    // ROS_INFO_STREAM(
    // "local_data_.minco_traj_.getPieceNum(): " <<
    // local_data_.minco_traj_.getPieceNum());
    gcopter_viz_->visualize(local_data_.minco_traj_,
                            gcopter_config_->maxVelMag);
  } else {
    local_data_ = local_data_backup;
    std::cout << "traj empty!" << std::endl;
    return false;
  }
  ros::Time optimize_end_stamp = ros::Time::now();
  local_data_.traj_id_ += 1;
  local_data_.start_time_ = hpoly_gen_end;
  local_data_.start_pos_ = topo_graph_->odom_node_->center_.cast<double>();
  local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
  return true;
}

void FastPlannerManager::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg,
                                         const ros::Time &start_time) {
  Eigen::VectorXd durs = local_data_.minco_traj_.getDurations();
  int piece_num = local_data_.minco_traj_.getPieceNum();
  poly_msg.drone_id = 0;
  poly_msg.traj_id = local_data_.traj_id_;
  poly_msg.start_time = start_time;
  poly_msg.order = 7;
  poly_msg.duration.resize(piece_num);
  poly_msg.coef_x.resize(8 * piece_num);
  poly_msg.coef_y.resize(8 * piece_num);
  poly_msg.coef_z.resize(8 * piece_num);
  for (int i = 0; i < piece_num; ++i) {
    poly_msg.duration[i] = durs(i);
    Eigen::Matrix<double, 3, 8> cMat =
        local_data_.minco_traj_.pieces[i].getCoeffMat();
    int i6 = i * 8;
    for (int j = 0; j < 8; j++) {
      poly_msg.coef_x[i6 + j] = cMat(0, j);
      poly_msg.coef_y[i6 + j] = cMat(1, j);
      poly_msg.coef_z[i6 + j] = cMat(2, j);
    }
  }
}

void FastPlannerManager::polyYawTraj2ROSMsg(traj_utils::PolyTraj &poly_msg,
                                            const ros::Time &start_time) {
  Eigen::VectorXd durs = local_data_.minco_yaw_traj_.getDurations();
  int piece_num = local_data_.minco_yaw_traj_.getPieceNum();
  poly_msg.drone_id = 0;
  poly_msg.traj_id = local_data_.traj_id_;
  poly_msg.start_time = start_time;
  poly_msg.order = 5;
  poly_msg.duration.resize(piece_num);
  poly_msg.coef_x.resize(6 * piece_num);
  poly_msg.coef_y.resize(6 * piece_num);
  poly_msg.coef_z.resize(6 * piece_num);
  for (int i = 0; i < piece_num; ++i) {
    poly_msg.duration[i] = durs(i);
    Eigen::Matrix<double, 3, 6> cMat =
        local_data_.minco_yaw_traj_.pieces[i].getCoeffMat();
    int i6 = i * 6;
    for (int j = 0; j < 6; j++) {
      poly_msg.coef_x[i6 + j] = cMat(0, j);
      poly_msg.coef_y[i6 + j] = cMat(1, j);
      poly_msg.coef_z[i6 + j] = cMat(2, j);
    }
  }
}

// Tempo minimo della traiettoria perche' l'imbardata (a yaw_max_vel) passi dall'attuale alla
// direzione del moto e da questa a quella finale.
// Porting ROS2 (1 dicembre 2026): (1) la direzione iniziale era quella del primo tratto del
// percorso, che va dal punto di partenza previsto (0.2 s avanti sulla traiettoria in corso) al
// nodo del drone, cioe' ALL'INDIETRO: mezzo giro in piu' nel conto (5.2 s a 0.6 rad/s) e
// traiettorie brevi stirate; ora e' la direzione verso il primo punto a breve/tratto m, idem
// per la finale; (2) spostamento breve (meno di breve/lunghezza m in orizzontale): l'imbardata va
// dritta alla finale (come YawTrajOpt), senza girarsi verso il moto. cubicle_office col livello
// foto: con le mete vicine il limite arrivava a 5-10 s per pochi decimetri, l'ottimizzatore
// falliva ("line-search step smaller than min_step", 1800-3400 volte a missione, 0 senza foto) e
// il drone girava sul posto (una sosta di 62 s con 7 giri d'imbardata).
void FastPlannerManager::calculateTimelb(
    const vector<Eigen::Vector3d> &path2next_goal, const double &current_yaw,
    const double &goal_yaw, double &time_lb) {
  double lunghezza = 0.0;
  for (size_t i = 1; i < path2next_goal.size(); ++i)
    lunghezza += (path2next_goal[i] - path2next_goal[i - 1]).head<2>().norm();
  if (path2next_goal.size() < 2 || lunghezza < gcopter_config_->breve_lunghezza) {
    double diff = goal_yaw - current_yaw;
    angleLimite(diff);
    time_lb = fabs(diff) / gcopter_config_->yaw_max_vel;
    return;
  }
  // direzione orizzontale da a verso il primo punto a breve/tratto m (nell'ordine dato); false se
  // il moto li' e' soprattutto verticale
  auto direzione = [&](int da, int passo, double &yaw) -> bool {
    const Eigen::Vector3d &a = path2next_goal[da];
    Eigen::Vector3d b = path2next_goal[da + passo];
    for (int k = da + passo; k >= 0 && k < (int)path2next_goal.size(); k += passo) {
      b = path2next_goal[k];
      if ((b - a).head<2>().norm() >= gcopter_config_->breve_tratto) break;
    }
    const Eigen::Vector3d d = passo > 0 ? Eigen::Vector3d(b - a) : Eigen::Vector3d(a - b);
    if (d.head<2>().squaredNorm() < d.z() * d.z()) return false;
    yaw = atan2(d.y(), d.x());
    return true;
  };
  double start2fwd = 0.0, fwd2end = 0.0, yaw;
  if (direzione(0, 1, yaw)) {
    start2fwd = yaw - current_yaw;
    angleLimite(start2fwd);
  }
  if (direzione(path2next_goal.size() - 1, -1, yaw)) {
    fwd2end = goal_yaw - yaw;
    angleLimite(fwd2end);
  }
  time_lb = (fabs(start2fwd) + fabs(fwd2end)) / gcopter_config_->yaw_max_vel;
}
} // namespace fast_planner
