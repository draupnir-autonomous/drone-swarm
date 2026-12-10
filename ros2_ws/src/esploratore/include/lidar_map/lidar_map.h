#ifndef _UNIT_SPHERE_H
#define _UNIT_SPHERE_H
#include <esploratore/ros_compat.hpp>
#include "lidar_map/ikd_Tree.h"
#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <memory>
#include <mutex>
#include <array>
#include <cmath>
#include <unordered_map>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <omp.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/range_image/range_image.h>
#include <pcl_conversions/pcl_conversions.h>
using PointType = pcl::PointXYZ;
using PointVector = KD_TREE<PointType>::PointVector;
using namespace std;

template <typename PointType> class KD_TREE;

namespace fast_planner {
struct LIOInterfaceParam;
struct LIOInterfaceData;

class LocalSphere {
public:
  Eigen::Vector3f PreSphereCenter;
  std::vector<double> PreSphere;

  LocalSphere() {};
  ~LocalSphere() {};
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class LIOInterface {
public:
  typedef std::shared_ptr<LIOInterface> Ptr;
  LIOInterface();
  ~LIOInterface();
  void init(ros::NodeHandle &nh);
  bool IsInBox(const Eigen::Vector3f &pos);
  bool IsInBox(const PointType &pos);
  bool IsInMap(const Eigen::Vector3f &pos);
  bool IsInMap(const PointType &pos);

  double getDisToOcc(const PointType &pt);
  double getDisToOcc(const Eigen::Vector3f &pt);
  double getDisToOcc(const Eigen::Vector3d &pt);
  void KNN(const PointType &pt, int k, PointVector &pts, vector<float> &dis);
  void boxSearch(const Eigen::Vector3f &min, const Eigen::Vector3f &max,
                 PointVector &pts);
  // Porting ROS2: tutti i punti della mappa (per il servizio sdf_map/save_map, missione.cpp).
  void puntiMappa(PointVector &punti);
  void updateCloudMapOdometry(const sensor_msgs::PointCloud2ConstPtr &msg,
                              const nav_msgs::Odometry::ConstSharedPtr &odom_);
  // Porting ROS2 (9 dicembre 2026): MAPPA DEL TERRENO per il volo a quota costante dal suolo
  // (volo/suolo m, 0 = spento): per ogni cella orizzontale da volo/terreno_ris m un istogramma delle
  // quote dei punti sotto il sensore (fasce da 5 cm); il suolo e' la superficie piu' ALTA con spazio
  // libero e osservato sopra (nessun punto da 15 a 50 cm piu' su, vedi suoloCella). Cosi' una rampa o
  // un ripiano coi lati aperti contano per la loro
  // superficie e non per il pavimento che si vede sotto (con la superficie piu' bassa il drone volava
  // a 0.9-1.0 m dalla rampa invece di 1.3), e le celle di parete (punti a tutte le quote) non sono
  // suolo. quotaTerreno: quella del punto (mediana delle celle accanto, altrimenti la piu' vicina
  // entro 1 m, altrimenti il suolo della partenza volo/terreno_base); quotaVolo: la piu' alta entro
  // volo/terreno_raggio m piu' volo/suolo (prudente sui gradini: si sale prima di arrivarci).
  float quotaTerreno(float x, float y);
  float quotaVolo(float x, float y);
  bool suoloAttivo() const;
  unique_ptr<LIOInterfaceParam> lp_;
  unique_ptr<LIOInterfaceData> ld_;

private:
  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::PointCloud2, nav_msgs::Odometry>
      SyncPolicyCloudOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>>
      SynchronizerCloudOdom;
  shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerCloudOdom sync_cloud_odom_;
  ros::Publisher update_trigger_puber_;

  KD_TREE<PointType> ikd_Tree_map;
  // mappa del terreno: cella -> istogramma delle quote e suolo calcolato (NaN se nessuno)
  static constexpr int FASCE_TERRENO = 160;          // da -3 a +5 m a 5 cm
  struct CellaTerreno {
    std::array<uint16_t, FASCE_TERRENO> conta{};
    float suolo = NAN;
    bool da_rifare = true;
    float visto_fino = -1e9f;   // quota fino a cui una scansione avrebbe registrato punti qui
  };
  void aggiornaTerreno(const PointVector &punti, float quota_sensore);
  int64_t chiaveTerreno(float x, float y) const;
  float suoloCella(CellaTerreno &c);
  float quotaTerrenoSenzaBlocco(float x, float y);
  std::unordered_map<int64_t, CellaTerreno> terreno_;
  std::mutex mtx_terreno_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// constant
struct LIOInterfaceParam {
  Eigen::Vector3f global_box_min_boundary_, global_box_max_boundary_;
  Eigen::Vector3f global_map_min_boundary_, global_map_max_boundary_;
  // Porting ROS2: fascia di quota del volo (pavimento e tetto del ponte dei comandi), separata
  // dalla zona da esplorare: la usano solo le traiettorie (planner_manager.cpp). NON le ricerche
  // A* sul grafo (IsInMap): spezzava il grafo, vedi planExploreTraj.
  float quota_volo_min_ = -1e9f, quota_volo_max_ = 1e9f;
  // Porting ROS2: volo a quota costante dal suolo (vedi LIOInterface::quotaVolo)
  float suolo_ = 0.0f, terreno_ris_ = 0.2f, terreno_raggio_ = 0.5f, terreno_base_ = 0.0f;
  // Volo a quota dal suolo, traiettorie (planner_manager.cpp, 9 dicembre 2026): quanto la traiettoria
  // puo' scostarsi in quota dai punti del percorso di ogni tratto (volo/margine_z, negativo = spento:
  // corridoi degeneri sulle rampe) e quanto una meta
  // puo' stare sopra la quota di volo (volo/rialzo_max: punti di vista alti dello strato telecamera;
  // sotto il tetto del ponte dei comandi, volo/suolo + 0.7).
  float margine_z_ = -1.0f, rialzo_max_ = 0.65f;
  // pavimento virtuale dei corridoi volo/sotto_virtuale m sotto la quota di volo (negativo = spento)
  float sotto_virtuale_ = 0.3f;
  int box_num_;
  int dead_area_num_;
  vector<Eigen::Vector3f> global_box_min_boundary_vec_;
  vector<Eigen::Vector3f> global_box_max_boundary_vec_;
  vector<Eigen::Vector3f> dead_area_min_boundary_vec_;
  vector<Eigen::Vector3f> dead_area_max_boundary_vec_;
  double lidar_pitch_;

  double max_ray_length_;
  double fov_up, fov_down;
  double fov_vp_up, fov_vp_down;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// variable
struct LIOInterfaceData {
  bool map_update;
  bool first_map_flag_;
  Eigen::Vector3f lidar_pose_;
  Eigen::Quaternionf lidar_q_;
  Eigen::Vector3f lidar_vel_;
  pcl::PointCloud<pcl::PointXYZ> lidar_cloud_;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

inline bool LIOInterface::IsInBox(const Eigen::Vector3f &pos) {
  auto inbox = [&](const Eigen::Vector3f &pt, const Eigen::Vector3f &min,
                   const Eigen::Vector3f &max) -> bool {
    for (int i = 0; i < 3; i++) {
      if (pt(i) < min(i) || pt(i) > max(i))
        return false;
    }
    return true;
  };

  for (int i = 0; i < lp_->dead_area_num_; i++) {
    Eigen::Vector3f min_ = lp_->dead_area_min_boundary_vec_[i];
    Eigen::Vector3f max_ = lp_->dead_area_max_boundary_vec_[i];
    if (inbox(pos, min_, max_))
      return false;
  }

  for (int i = 0; i < lp_->box_num_; i++) {
    Eigen::Vector3f min_ = lp_->global_box_min_boundary_vec_[i];
    Eigen::Vector3f max_ = lp_->global_box_max_boundary_vec_[i];
    if (inbox(pos, min_, max_))
      return true;
  }
  return false;
}
inline bool LIOInterface::IsInMap(const Eigen::Vector3f &pos) {
  if (pos(0) < lp_->global_map_min_boundary_(0) + 1e-4 ||
      pos(1) < lp_->global_map_min_boundary_(1) + 1e-4 ||
      pos(2) < lp_->global_map_min_boundary_(2) + 1e-4)
    return false;
  if (pos(0) > lp_->global_map_max_boundary_(0) - 1e-4 ||
      pos(1) > lp_->global_map_max_boundary_(1) - 1e-4 ||
      pos(2) > lp_->global_map_max_boundary_(2) - 1e-4)
    return false;
  return true;
}

inline bool LIOInterface::IsInBox(const PointType &pos) {
  Eigen::Vector3f p(pos.x, pos.y, pos.z);
  return IsInBox(p);
}

inline bool LIOInterface::IsInMap(const PointType &pos) {
  if (pos.x < lp_->global_map_min_boundary_(0) + 1e-4 ||
      pos.y < lp_->global_map_min_boundary_(1) + 1e-4 ||
      pos.z < lp_->global_map_min_boundary_(2) + 1e-4)
    return false;
  if (pos.x > lp_->global_map_max_boundary_(0) - 1e-4 ||
      pos.y > lp_->global_map_max_boundary_(1) - 1e-4 ||
      pos.z > lp_->global_map_max_boundary_(2) - 1e-4)
    return false;
  return true;
}

} // namespace fast_planner
#endif