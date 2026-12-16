/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-21 21:31:51
 * @LastEditTime: 2024-03-06 10:28:56
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */

#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <atomic>
#include <epic_planner/fast_exploration_manager.h>
#include <iostream>
#include <memory>
#include <esploratore/ros_compat.hpp>
#include <pointcloud_topo/graph_visualizer.hpp>
#include <c2x_msgs/msg/exploration_ready.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <mutex>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <vector>

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class FastPlannerManager;
class FastExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

// RIENTRO e ATTERRATO (porting ROS2, 30 novembre 2026): EPIC a esplorazione finita restava in
// volo fermo; la missione del progetto rientra alla partenza e chiede l'atterraggio (missione.cpp).
enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, CAUTION, EXEC_TRAJ, FINISH, LAND, RIENTRO, ATTERRATO };

class FastExplorationFSM {
private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FastExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, global_path_update_timer_;
  ros::Subscriber trigger_sub_, map_update_sub_, battary_sub_;
  ros::Publisher stop_pub_, new_pub_, replan_pub_, poly_traj_pub_, heartbeat_pub_, time_cost_pub_, poly_yaw_traj_pub_, static_pub_, state_pub_,
  land_pub_, terreno_pub_;
  double total_time_;

  /*cloud odom callback*/
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry> SyncPolicyCloudOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>> SynchronizerCloudOdom;

  // Porting ROS2: le sottoscrizioni PRIMA del sincronizzatore. I membri si distruggono al
  // contrario della dichiarazione: con l'ordine di EPIC il sincronizzatore si staccava da
  // sottoscrizioni gia' distrutte e il nodo restava bloccato su un mutex alla chiusura.
  shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerCloudOdom sync_cloud_odom_;
  void CloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr &msg, const nav_msgs::Odometry::ConstSharedPtr &odom_);

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call, bool red = false);
  void battaryCallback(const sensor_msgs::BatteryStateConstPtr &msg);
  /* ROS functions */
  void FSMCallback(const ros::TimerEvent &e);
  // void PlannerDebugFSMCallback(const ros::TimerEvent &e);
  void safetyCallback(const ros::TimerEvent &e);
  void updateTopoAndGlobalPath();
  // Giro globale in un thread suo (10 dicembre 2026, vedi cicloGiro); con giro/filo falso nel
  // timer del nodo come in EPIC (globalPathUpdateCallback)
  bool giro_filo_ = true;
  void globalPathUpdateCallback(const ros::TimerEvent &e);
  void cicloGiro();
  std::thread filo_giro_;
  std::atomic<std::thread::id> id_giro_{};    // lo scrive il thread del giro all'inizio
  std::atomic<bool> fermo_giro_{false};
  std::atomic<bool> giro_richiesto_{false};    // un giro subito (callExplorationPlanner)
  double periodo_giro_ = 0.2;                  // giro/periodo
  std::unique_lock<std::mutex> blocco_giro_;   // il blocco del nodo, nel thread del giro
  void triggerCallback(const geometry_msgs::PoseStampedConstPtr &msg);
  void odometryCallback(const nav_msgs::OdometryConstPtr &msg);
  void stopTraj();

  // void goal_cb(const geometry_msgs::PoseStamped::ConstSharedPtr &msg);
  void visualize();
  void pubState();

  /* Contratto con lo stack del progetto (missione.cpp, porting ROS2) */
  int drone_id_ = 1;
  int nuvola_ogni_ = 1;   // nuvola/ogni: una nuvola ogni N per mappa, frontiere e foto (CloudOdomCallback)
  bool volo_pronto_ = false, fine_dichiarata_ = false;
  double tempo_max_esplorazione_ = 0.0, tempo_max_rientro_ = 120.0, conferma_fine_ = 3.0;
  std::string cartella_diagnosi_ = "/tmp";   // missione/cartella_diagnosi (posti in parallelo)
  // fallimenti di fila verso la stessa meta (vedi FastExplorationManager::escludiMeta)
  ros::Time t_fallimenti_;
  Eigen::Vector3f meta_fallita_ = Eigen::Vector3f::Zero();
  ros::Time t_via_, t_fine_, t_rientro_, t_piano_rientro_;
  Eigen::Vector3f casa_ = Eigen::Vector3f::Zero();
  // Meta del rientro nel grafo: un nodo creato nel punto del via a quota di volo, rifatto a ogni
  // tentativo (casa_nostra_), oppure un nodo storico di EPIC (missione.cpp).
  TopoNode::Ptr casa_nodo_;
  bool casa_nostra_ = false;
  std::string percorso_mappa_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr via_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr volo_pronto_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr fine_volo_sub_;
  // oggetti confermati da rileva_oggetti.py e eventi dei giri d'ispezione (ispezione.h)
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr oggetti_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ispezioni_pub_;
  rclcpp::Publisher<c2x_msgs::msg::ExplorationReady>::SharedPtr pronto_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr salva_mappa_srv_;
  void initMissione();
  // Dopo il via e prima della fine: le transizioni automatiche di EPIC valgono solo qui.
  bool inEsplorazione() const;
  void pubblicaPronto();
  void controllaFine();
  void statoRientro();
  void aggiornaCasa();
  int pianificaLungo(vector<Eigen::Vector3f> &percorso);
  void atterra(const std::string &motivo);
  void salvaMappa(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> risposta);

public:
  FastExplorationFSM(/* args */) {}

  ~FastExplorationFSM();

  void init(ros::NodeHandle &nh, FastExplorationManager::Ptr &explorer);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace fast_planner
