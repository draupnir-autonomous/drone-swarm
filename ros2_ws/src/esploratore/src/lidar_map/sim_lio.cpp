/*
If you need to replace with other point cloud data structures, please
re-implement the following interfaces:

1. getDisToOcc: Returns the distance from the specified point to the nearest
obstacle in the map.
2. KNN: Nearest neighbor search. boxSearch: Region search.
3. updateCloudMapOdometry: Point cloud map update. 
4. LIOInterfaceData::Ptr ld: Current frame world coordinate point clouds and
lidar-odometry.

If you need to integrate EPIC with Lidar SLAM algorithm and shares
memory, thread mutual exclusion should be noted.
*/
#include <esploratore/ros_compat.hpp>
#include <lidar_map/lidar_map.h>
#include <pcl/filters/voxel_grid.h>
namespace fast_planner {

bool LIOInterface::suoloAttivo() const { return lp_->suolo_ > 0.0f; }

int64_t LIOInterface::chiaveTerreno(float x, float y) const {
  const int64_t i = (int64_t)std::floor(x / lp_->terreno_ris_);
  const int64_t j = (int64_t)std::floor(y / lp_->terreno_ris_);
  return (i << 32) ^ (j & 0xffffffffLL);
}

// Mappa del terreno (vedi lidar_map.h): ogni punto fino a mezzo metro sopra il sensore (servono anche
// quelli sopra le superfici, per sapere se hanno spazio libero) conta nella fascia della sua quota.
// Solo i punti fino alla quota del sensore: sopra c'e' il soffitto, che non e' suolo. Ogni cella
// ricorda fino a che quota e' stata osservata (visto_fino): sopra, l'istogramma vuoto non vuol dire
// spazio libero.
void LIOInterface::aggiornaTerreno(const PointVector &punti, float quota_sensore) {
  std::lock_guard<std::mutex> blocco(mtx_terreno_);
  for (const auto &p : punti) {
    if (!std::isfinite(p.z) || p.z > quota_sensore) continue;
    const int f = int(std::floor((p.z + 3.0f) / 0.05f));
    if (f < 0 || f >= FASCE_TERRENO) continue;
    auto &c = terreno_[chiaveTerreno(p.x, p.y)];
    if (c.conta[f] < 60000) ++c.conta[f];
    if (quota_sensore > c.visto_fino) c.visto_fino = quota_sensore;
    c.da_rifare = true;
  }
}

// Suolo di una cella: la fascia piu' alta con almeno 3 punti e nessuna fascia occupata da 15 a 50 cm
// sopra, purche' quello spazio sia stato OSSERVATO (sotto visto_fino). Prima si registravano i
// punti fino a 0.5 m sopra il sensore e le fasce oltre la cima dell'istogramma contavano libere: una
// parete (punti a tutte le quote fino al taglio) aveva la "cima" al taglio e sopra spazio "libero".
// La mediana 3x3 di quotaTerreno nascondeva le pareti sottili, non gli incroci: cubicle_office,
// 9 dicembre 2026, suolo a 1.8 m agli incroci dei cubicoli, quota di volo 3.1 m (soffitto a 2.27),
// corridoi impossibili e drone fermo (appena quotaVolo si e' campionata lungo i tratti). Con 50 cm
// di spazio da vedere, dal volo a 1.3 m si riconoscono i gradini fino a ~0.8 m.
float LIOInterface::suoloCella(CellaTerreno &c) {
  if (!c.da_rifare) return c.suolo;
  c.da_rifare = false;
  c.suolo = NAN;
  for (int f = FASCE_TERRENO - 1; f >= 0; --f) {
    if (c.conta[f] < 3) continue;
    if (-3.0f + (f + 10) * 0.05f > c.visto_fino) continue;   // spazio sopra non osservato
    bool libero = true;
    for (int g = f + 3; g <= f + 9 && g < FASCE_TERRENO; ++g)
      if (c.conta[g] >= 2) {
        libero = false;
        break;
      }
    if (libero) {
      c.suolo = -3.0f + (f + 0.5f) * 0.05f;
      break;
    }
  }
  return c.suolo;
}

float LIOInterface::quotaTerrenoSenzaBlocco(float x, float y) {
  const float r = lp_->terreno_ris_;
  float v[9];
  int n = 0;
  for (int a = -1; a <= 1; ++a)
    for (int b = -1; b <= 1; ++b) {
      auto it = terreno_.find(chiaveTerreno(x + a * r, y + b * r));
      if (it == terreno_.end()) continue;
      const float q = suoloCella(it->second);
      if (std::isfinite(q)) v[n++] = q;
    }
  if (n > 0) {
    std::nth_element(v, v + n / 2, v + n);
    return v[n / 2];
  }
  for (int anello = 2; anello * r <= 1.0f + 1e-3f; ++anello) {
    float migliore = NAN, dmin = 1e9f;
    for (int a = -anello; a <= anello; ++a)
      for (int b = -anello; b <= anello; ++b) {
        if (std::max(std::abs(a), std::abs(b)) != anello) continue;
        auto it = terreno_.find(chiaveTerreno(x + a * r, y + b * r));
        if (it == terreno_.end()) continue;
        const float q = suoloCella(it->second);
        const float d = float(a * a + b * b);
        if (std::isfinite(q) && d < dmin) {
          dmin = d;
          migliore = q;
        }
      }
    if (std::isfinite(migliore)) return migliore;
  }
  return lp_->terreno_base_;
}

float LIOInterface::quotaTerreno(float x, float y) {
  std::lock_guard<std::mutex> blocco(mtx_terreno_);
  return quotaTerrenoSenzaBlocco(x, y);
}

float LIOInterface::quotaVolo(float x, float y) {
  std::lock_guard<std::mutex> blocco(mtx_terreno_);
  const float R = lp_->terreno_raggio_, r = lp_->terreno_ris_;
  float massimo = -1e9f;
  for (float a = -R; a <= R + 1e-3f; a += r)
    for (float b = -R; b <= R + 1e-3f; b += r) {
      if (a * a + b * b > R * R + 1e-3f) continue;
      massimo = std::max(massimo, quotaTerrenoSenzaBlocco(x + a, y + b));
    }
  return massimo + lp_->suolo_;
}

double LIOInterface::getDisToOcc(const PointType &pt) {
  PointVector nes_pts;
  vector<float> diss;
  KNN(pt, 1, nes_pts, diss);
  if (nes_pts.size() == 0)
    return 10.0;
  else
    return sqrt(diss[0]);
}
double LIOInterface::getDisToOcc(const Eigen::Vector3d &pt) {
  PointType p;
  p.x = pt.x();
  p.y = pt.y();
  p.z = pt.z();
  return getDisToOcc(p);
}
double LIOInterface::getDisToOcc(const Eigen::Vector3f &pt) {
  PointType p;
  p.x = pt.x();
  p.y = pt.y();
  p.z = pt.z();
  return getDisToOcc(p);
}
void LIOInterface::KNN(const PointType &pt, int k, PointVector &pts,
                       vector<float> &dis) {
  ikd_Tree_map.Nearest_Search(pt, k, pts, dis, 10.0);
}
void LIOInterface::boxSearch(const Eigen::Vector3f &min_bd,
                             const Eigen::Vector3f &max_bd, PointVector &pts) {
  BoxPointType boxpoint;
  for (int i = 0; i < 3; i++) {
    boxpoint.vertex_min[i] = min_bd(i);
    boxpoint.vertex_max[i] = max_bd(i);
  }
  ikd_Tree_map.Box_Search(boxpoint, pts);
}
void LIOInterface::updateCloudMapOdometry(
    const sensor_msgs::PointCloud2ConstPtr &msg,
    const nav_msgs::Odometry::ConstSharedPtr &odom_) {
  ld_->map_update = true;
  static Eigen::Vector3f last_lidar_pose(0, 0, 0);
  Eigen::Vector3f lidar_pos_(odom_->pose.pose.position.x,
                             odom_->pose.pose.position.y,
                             odom_->pose.pose.position.z);
  Eigen::Vector3f lidar_vel_(odom_->twist.twist.linear.x,
                             odom_->twist.twist.linear.y,
                             odom_->twist.twist.linear.z);
  last_lidar_pose = lidar_pos_;
  ld_->lidar_pose_ = lidar_pos_;
  ld_->lidar_vel_ = lidar_vel_;
  Eigen::AngleAxisf y_axis_angle(M_PI / 180.0 * lp_->lidar_pitch_,
                                 Eigen::Vector3f::UnitY());
  Eigen::Quaternionf q_y(y_axis_angle);
  ld_->lidar_q_ = Eigen::Quaternionf(odom_->pose.pose.orientation.w,
                                     odom_->pose.pose.orientation.x,
                                     odom_->pose.pose.orientation.y,
                                     odom_->pose.pose.orientation.z) *
                  q_y;

  pcl::fromROSMsg(*msg, ld_->lidar_cloud_);
  ros::Time start = ros::Time::now();
  // PointVector pcl_map = points.points;
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setLeafSize(0.1, 0.1, 0.1);
  vg.setInputCloud(ld_->lidar_cloud_.makeShared());
  pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_points(
      new pcl::PointCloud<pcl::PointXYZ>);
  vg.filter(*filtered_points);
  PointVector pcl_map = filtered_points->points;

  if (pcl_map.empty())
    return;
  if (suoloAttivo()) aggiornaTerreno(pcl_map, lidar_pos_.z());

  if (ld_->first_map_flag_) {
    // this->ikd_Tree_map(0.3,0.6,0.2);
    this->ikd_Tree_map.set_downsample_param(0.1);
    this->ikd_Tree_map.Build(pcl_map);
    ld_->first_map_flag_ = false;
  } else {
    this->ikd_Tree_map.Add_Points(pcl_map, true);
  }
  ros::Time ikd_update_end_stamp = ros::Time::now();
}

} // namespace fast_planner
namespace fast_planner {
// Porting ROS2: tutti i punti della mappa, per il servizio sdf_map/save_map (missione.cpp).
void LIOInterface::puntiMappa(PointVector &punti) {
  punti.clear();
  if (ld_->first_map_flag_) return;   // mappa non ancora costruita
  ikd_Tree_map.flatten(ikd_Tree_map.Root_Node, punti, NOT_RECORD);
}
}  // namespace fast_planner
