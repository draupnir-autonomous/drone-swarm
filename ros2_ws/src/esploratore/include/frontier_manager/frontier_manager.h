/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-07-12 12:22:06
 * @LastEditTime: 2024-08-05 20:08:38
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */
#pragma once
#include <array>
#include "lidar_map/ikd_Tree.h"
#include <bits/stdc++.h>
#include <frontier_manager/raycast.h>
#include <lidar_map/lidar_map.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pointcloud_topo/graph.h>
#include <esploratore/ros_compat.hpp>
using namespace fast_planner;

enum CELL_STATE { DENSE, SPARSE, UNKNOWN, FRONTIER_DIS, FRONTIER_DIR };

struct Vector3i_Hash {
  std::size_t operator()(const Eigen::Vector3i &v) const {
    std::size_t seed = 0;
    seed ^= std::hash<int>()(v.x()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<int>()(v.y()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<int>()(v.z()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

struct FrontierParam {
  float cluster_radius_;
  float cluster_min_radius_;
  float cluster_direction_radius_;
  int cluster_minmum_point_num_;
  float cell_size_;
  float inv_cell_size_;
  float occ_min_dis_;
  float good_observation_direction_score_;
  float good_observation_trust_length_;
  float update_length_;
  float good_observation_force_trust_length_;
  int dense_cell_cloud_num_;
  int sparse_cell_cloud_num_;
  int noise_cell_range_;
  float cluster_min_size_;
  // Porting ROS2: ogni quanti secondi si riesamina un ammasso giudicato irraggiungibile o non
  // inquadrato (0 = mai, come EPIC), e tempo concesso alla ricerca sul grafo di un punto di vista.
  float riprova_irraggiungibili_ = 5.0f;
  float tempo_ricerca_punti_vista_ = 2e-3f;
  // Riserva senza grafo per i punti di vista degli ammassi (come FastExplorationManager::percorsoDiretto).
  bool riserva_diretta_ = true;
  double tempo_diretto_ = 0.015;
  int max_diretti_ = 4;
  // un punto di vista vicino a una ricerca fallita da meno di ritenta_riserva_ s si salta (0 = si
  // riprova a ogni giro, come prima del 10 dicembre 2026)
  double ritenta_riserva_ = 3.0;
  Eigen::Vector3f map_min_;
  Eigen::Vector3f map_max_;
  Eigen::Vector3i cell_max_cnt_;
  Eigen::Vector3i bits_need_;
  uint8_t idx_byte_size_;
  bool view_cluster_, view_frt_;
};

struct ViewpointParam {
  int sample_pillar_circle_sample_num_, sample_pillar_radius_layer_num_,
      sample_pillar_height_layer_num_;
  float sample_pillar_min_height_, sample_pillar_max_height_,
      sample_pillar_min_radius_, sample_pillar_max_radius_,
      view_direction_range_;
  float fov_up_, fov_down_, lidar_pitch_;
  int consider_range_, global_recluster_size_, local_tsp_size_;
};
struct ByteArrayRaw {
  uint8_t *data;
  static size_t size;

  ByteArrayRaw() { data = new uint8_t[size]; }

  ByteArrayRaw(const ByteArrayRaw &other) {
    data = new uint8_t[size];
    memcpy(data, other.data, size);
  }

  ByteArrayRaw &operator=(const ByteArrayRaw &other) {
    if (this != &other) {
      memcpy(data, other.data, size);
    }
    return *this;
  }

  ~ByteArrayRaw() { delete[] data; }

  bool operator==(const ByteArrayRaw &other) const {
    return memcmp(data, other.data, size) == 0;
  }
};

struct ByteArrayRawHasher {
  size_t operator()(const ByteArrayRaw &arr) const {
    const uint64_t seed = 0xc3a5c85c97cb3127ULL;
    const uint64_t m = 0xc6a4a7935bd1e995ULL;
    const int r = 47;

    size_t h = seed ^ (ByteArrayRaw::size * m);

    // 处理8字节对齐的数据
    const uint64_t *data = reinterpret_cast<const uint64_t *>(arr.data);
    const uint64_t *end = data + (ByteArrayRaw::size / 8);

    while (data != end) {
      uint64_t k = *data++;

      k *= m;
      k ^= k >> r;
      k *= m;

      h ^= k;
      h *= m;
    }

    // 处理剩余字节
    const unsigned char *tail = reinterpret_cast<const unsigned char *>(data);

    switch (ByteArrayRaw::size & 7) {
    case 7:
      h ^= uint64_t(tail[6]) << 48;
    case 6:
      h ^= uint64_t(tail[5]) << 40;
    case 5:
      h ^= uint64_t(tail[4]) << 32;
    case 4:
      h ^= uint64_t(tail[3]) << 24;
    case 3:
      h ^= uint64_t(tail[2]) << 16;
    case 2:
      h ^= uint64_t(tail[1]) << 8;
    case 1:
      h ^= uint64_t(tail[0]);
      h *= m;
    }

    h ^= h >> r;
    h *= m;
    h ^= h >> r;

    return h;
  }
};
struct FrontierData {
  FrontierData() { ByteArrayRaw::size = 8; }
  FrontierData(size_t idx_bytes_size) {
    ByteArrayRaw::size = idx_bytes_size; // 设置全局size
  }
  unordered_map<ByteArrayRaw, uint8_t, ByteArrayRawHasher> label_map_;
  unordered_map<ByteArrayRaw, Eigen::Vector3f, ByteArrayRawHasher> frt_map_;
  vector<bool> is_gap_;
  vector<float> direction_score_;
  vector<bool> is_fov_edge_;
  vector<float> sphere_distance_;
  Eigen::Vector3f updating_aabb_min;
  Eigen::Vector3f updating_aabb_max;
};

struct ViewpointCluster {
  ViewpointCluster() {
    center_ = Eigen::Vector3f::Zero();
    vps_.clear();
  }

  Eigen::Vector3f center_;
  PointVector vps_;
  float distance_;
};

struct ClusterInfo {
  typedef shared_ptr<ClusterInfo> Ptr;
  // index of the frt
  PointVector cells_;
  vector<Eigen::Vector3f> norms_;
  Eigen::Vector3f center_;
  Eigen::Vector3f normal_;
  Eigen::Vector4f view_halfspace_;

  int id_;
  int odom_id_;
  vector<ViewpointCluster> vp_clusters_;
  Eigen::Vector3f best_vp_;
  float best_vp_yaw_;
  float distance_;

  bool is_dormant_;
  bool is_reachable_;
  bool is_new_cluster_;
  // Porting ROS2 (diagnostica, 1 dicembre 2026): perche' l'ammasso e' fuori dal giro globale.
  // 0 nel giro, 1 piccolo (dormiente), 2 nessun punto di vista libero, 3 punti di vista non
  // raggiungibili sul grafo, 4 frontiera non inquadrata da nessun punto di vista, 5 visitato ma
  // ancora frontiera (dormiente).
  int motivo_ = 0;
  double ultimo_esame_ = -1e9;   // Porting ROS2: tempo (s) dell'ultimo esame nel giro globale

  // bbox
  Eigen::Vector3f box_max_;
  Eigen::Vector3f box_min_;
};

// STRATO TELECAMERA (fase 3 di PIANO_EPIC_RL.md, 1 dicembre 2026; vedi strato_foto.cpp). EPIC
// chiude una superficie quando il LIDAR l'ha vista bene, ma la mappa 3D vuole FOTO: la webcam vede
// 90 gradi davanti (50 sul drone vero) e pochi metri, il lidar 360 gradi e 18 m. Qui si tiene il
// conto delle celle di superficie inquadrate davvero dalla webcam (raggi dal suo centro ottico nel
// suo campo, fino alla prima cella con superficie) e si raggruppano quelle viste bene dal lidar ma
// non fotografate in zone, ciascuna con un punto di vista e un'imbardata da cui la webcam le
// inquadra: entrano nel giro globale insieme a quelli delle frontiere.
struct ZonaFoto {
  Eigen::Vector3f centro = Eigen::Vector3f::Zero();
  std::vector<int64_t> chiavi;            // celle della zona
  std::vector<Eigen::Vector3f> campioni;  // un sottoinsieme, per i controlli di vista
  bool ha_vista = false;
  Eigen::Vector3f vista = Eigen::Vector3f::Zero();
  float yaw = 0.0f;
  int punteggio = 0;
  // Diagnostica (scriviZoneFoto): serviva il livello alto (scegliVisteFoto) e candidati scartati
  // attorno alla zona: fuori dalla zona da esplorare, vicini agli ostacoli, mete escluse, fuori dal
  // grafo, con meno di min_copertura campioni a vista libera, livello alto sotto il soffitto.
  bool alta = false;
  std::array<int, 6> scarti{};
};

// Un punto di vista della webcam scelto per coprire i campioni di piu' zone (scegliVisteFoto).
struct VistaFoto {
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  float yaw = 0.0f;
  std::vector<int> zone;   // indici in zone_foto_ di cui copre campioni
  int campioni = 0;        // campioni nuovi coperti quando e' stato scelto
  std::vector<Eigen::Vector3f> punti;  // quei campioni (puntiDiVistaFoto li ricontrolla)
};

struct ParametriFoto {
  bool attiva = false;
  float hfov = 1.5708f;      // campo orizzontale (rad)
  float larghezza = 640.0f, altezza = 480.0f;   // per il rapporto d'aspetto
  float beccheggio = 0.15f;  // verso il basso (rad)
  Eigen::Vector3f offset = Eigen::Vector3f(0.16f, 0.0f, -0.05f);  // centro ottico nel corpo
  float portata = 6.0f;      // oltre, la foto e' poco utile (la mappa colora fino a 8 m)
  int raggi_h = 32, raggi_v = 24;
  int min_celle = 3;         // zone piu' piccole si ignorano
  float quota_min = -0.3f, quota_max = 3.0f;
  int max_zone = 12;         // zone (le piu' vicine) a cui si cerca un punto di vista per giro
  float periodo = 2.0f;      // s fra un ricalcolo delle zone e l'altro
  float blocco = 2.0f;       // lato massimo di una zona (m): le superfici contigue si spezzano
  float raggio_min = 2.0f, raggio_max = 3.5f;   // distanza dei punti di vista dalla zona
  int raggi = 2;             // cerchi di candidati fra raggio_min e raggio_max
  // Col volo a quota dal suolo (un solo livello di candidati): livello in piu', rialzo m sopra, ma
  // solo per le zone che dal livello di volo nessun candidato vede (pareti alte). 0 = spento.
  float rialzo = 0.0f;
  float distanza_ostacoli = 1.2f;               // spazio libero attorno al punto di vista
  float tolleranza_vista = 0.8f;   // ultimo tratto verso il bersaglio non controllato (m)
  int max_viste = 6;         // punti di vista scelti per giro (copertura golosa)
  int min_copertura = 3;     // campioni nuovi sotto cui un punto di vista non si aggiunge
  float vel = 1.0f, vel_imbardata = 0.6f;  // MaxVelMag e yaw_max_vel, per il costo dei candidati
  float tempo_max = 0.03f;   // s di calcolo oltre cui non si passa al gruppo di zone successivo
  int campioni_zona = 8;     // campioni per zona usati nella copertura
  int min_punti = 8;         // punti della mappa lidar (a 0.1 m) sotto cui una cella non si insegue
  float riconta_fantasma = 10.0f;  // s fra un conteggio e l'altro dei punti di una cella fantasma
  float pausa_ogni = 0.02f;  // s di calcolo delle zone fra una pausa e l'altra (giro a fasi)
  float tolleranza_profondita = 0.5f;  // una cella e' inquadrata se non oltre la profondita' + questa
  float raggio_punto = 0.07f;  // estensione di un punto della mappa lidar (voxel da 0.1 m) nello z-buffer
  float vfov() const { return 2.0f * std::atan(std::tan(hfov / 2.0f) * altezza / larghezza); }
};

struct SuperClusterInfo {
  typedef shared_ptr<SuperClusterInfo> Ptr;
  vector<ClusterInfo::Ptr> sons;
  Eigen::Vector3f waypoint;
};

class FrontierManager {
private:
  FrontierParam frtp_;
  FrontierData frtd_;
  ViewpointParam vpp_;
  unordered_set<int> force_recluster_;
  LIOInterface::Ptr
      lidar_map_interface_; // TODO: 改成
                            // sim_lio,去掉不必要的接口,ikd-treeh和odom存储在里面
  TopoGraph::Ptr graph_;
  ros::NodeHandle nh_;
  vector<Eigen::Vector3f> origin_viewpoints_;
  // frontier update functions:
  void update_lidar_pos();
  void update_updating_aabb(const PointVector &new_frt_pts);
  void cluster_frts(const PointVector &frt_new,
                    vector<ClusterInfo::Ptr> &new_clusters,
                    vector<int> &cluster_removed);
  void compute_cluster_info(const PointVector &frt_pts,
                            const vector<Eigen::Vector3f> &frt_norms,
                            ClusterInfo::Ptr cluster);
  bool has_overlap(const Eigen::Vector3f &box_max_,
                   const Eigen::Vector3f &box_min_);
  void project_pts_2_depth_image(PointVector &pts_vec,
                                 vector<float> &depth_img);
  int surface_pos2idx(const PointType &pt); // 2w个点
  Eigen::Vector3f map_min_bd_, map_max_bd_;
  void pos2idx(const PointType &pt, Eigen::Vector3i &idx);
  void pos2idx(const Eigen::Vector3f &pt, Eigen::Vector3i &idx);
  void pos2bytes(const PointType &pt, ByteArrayRaw &bytes);
  void bytes2pos(const ByteArrayRaw &bytes, PointType &pt);

  void idx2bytes(const Eigen::Vector3i &idx, ByteArrayRaw &bytes);
  void idx2pos(const Eigen::Vector3i &idx, PointType &pt);

  void update_lidar_pt_gap(const vector<float> &depth);
  void update_lidar_fov_edge(const vector<float> &depth);
  void computeNormal(const PointVector &local_pts, Eigen::Vector3f &normal);
  void computeNormalCell(const PointVector &local_pts, Eigen::Vector3f &normal,
                         Eigen::Vector3f &center);
  void Sphere_PosToIndex(const Eigen::Vector3f &lidar_center,
                         const Eigen::Vector3f &pos, Eigen::Vector2i &id);
  CELL_STATE get_state(const PointType &pt);
  CELL_STATE get_state(const Eigen::Vector3i &idx);
  bool is_gap_point(const PointType &pt);
  bool is_fov_edge(const PointType &pt);
  void get_cells_2_update(const PointVector &points,
                          vector<Eigen::Vector3i> &cells_2_update);
  void get_pts_in_cells(const vector<Eigen::Vector3i> &cells_2_update,
                        vector<PointVector> &pts_inside);
  void updateHalfSpaces(vector<ClusterInfo::Ptr> &clusters);
  //                                const vector<float> &bubble_radius);
  void selectBestViewpoint(ClusterInfo::Ptr &cluster);
  void initClusterViewpoints(ClusterInfo::Ptr &cluster);
  void removeUnreachableViewpoints(vector<ClusterInfo::Ptr> &clusters);
  bool isInBox(const PointType &pt);
  bool isInBox(const Eigen::Vector3f &pt);
  bool computeSuperClusterInfo(SuperClusterInfo::Ptr &super_cluster);
  void reclusterSuperCluster(SuperClusterInfo::Ptr &super_cluster);

  // Strato telecamera (strato_foto.cpp).
  ParametriFoto fotop_;
  std::unordered_set<int64_t> fotografate_;   // celle abbandonate (vedi zone) o fotografate
  std::unordered_set<int64_t> celle_piene_;   // celle con almeno foto/min_punti punti (calcolaZoneFoto)
  std::unordered_map<int64_t, double> celle_fantasma_;   // celle con meno punti: tempo del conteggio
  // Sotto-celle da meta' lato: con superficie (passate nel cono della webcam) e fotografate. Una cella
  // e' fotografata se lo sono almeno 3/4 delle sue sotto-celle con superficie (cellaFotografata).
  std::unordered_set<int64_t> sotto_note_, sotto_foto_;
  int64_t chiaveSotto(const Eigen::Vector3f &p) const;
  bool cellaFotografata(const Eigen::Vector3i &idx, int64_t chiave);
  std::vector<ZonaFoto> zone_foto_;
  std::vector<VistaFoto> viste_foto_;
public:
  // Mete escluse dal giro (FastExplorationManager::escludiMeta): i punti di vista della webcam
  // entro 0.5 m non si scelgono e non restano per persistenza.
  std::vector<Eigen::Vector3f> mete_escluse_;
  // Giro a fasi (10 dicembre 2026, FastExplorationFSM::cicloGiro): la imposta la FSM col giro in un
  // thread suo, e lascia il blocco del nodo ai callback che aspettano; di serie non fa niente.
  std::function<void()> pausa_giro_ = [] {};
  // ricerche della riserva fallite: posizione del punto di vista e tempo (removeUnreachableViewpoints)
  std::vector<std::pair<Eigen::Vector3f, double>> riserva_fallite_;
  // frazione fotografata della superficie vista (contesto della politica delle mete)
  float frazioneFoto() const { return celle_dense_ ? float(celle_fotografate_) / celle_dense_ : 0.0f; }
private:
  void scegliVisteFoto(const Eigen::Vector3f &pos_drone, float yaw_drone);
  double t_zone_foto_ = -1e9;
  int celle_dense_ = 0, celle_fotografate_ = 0, zone_abbandonate_ = 0;
  bool indiceValido(const Eigen::Vector3i &idx) const;
  int64_t chiaveCella(const Eigen::Vector3i &idx) const;
  bool cellaSuperficie(const Eigen::Vector3i &idx);
  bool vistaLibera(const Eigen::Vector3f &da, const Eigen::Vector3f &a);

public:
  // Porting ROS2 (foto in volo, 3 dicembre 2026): campioni delle zone da fotografare che la webcam
  // inquadra (campo, portata, vista libera) col drone in pos e prua yaw.
  int contaDaFotografare(const Eigen::Vector3f &pos, float yaw);

private:
  int contaInquadrati(const Eigen::Vector3f &cam, float yaw, const std::vector<Eigen::Vector3f> &dirs) const;
  void cercaVistaFoto(ZonaFoto &z, const Eigen::Vector3f &pos_drone);
  void calcolaZoneFoto(const Eigen::Vector3f &pos_drone, float yaw_drone);

public:
  typedef std::shared_ptr<FrontierManager> Ptr;
  // Strato telecamera: segna le celle inquadrate dalla webcam col corpo in (pos, q); aggiunge ai
  // punti di vista del giro quelli delle zone da fotografare; stato per i registri e per l'analisi.
  void initFoto(ros::NodeHandle &nh);
  void aggiornaFoto(const Eigen::Vector3f &pos, const Eigen::Quaternionf &q);
  void puntiDiVistaFoto(const Eigen::Vector3f &pos_drone, float yaw_drone,
                        vector<TopoNode::Ptr> &viewpoints);
  std::string statoFoto() const;
  void scriviZoneFoto(const std::string &percorso);
  void scriviCelleFoto(const std::string &percorso);
  Eigen::Isometry3f transform_world2lidar;

  void init(ros::NodeHandle &nh, LIOInterface::Ptr &lio_interface,
            TopoGraph::Ptr graph);
  // unordered_map<int, ClusterInfo::Ptr> new_clusters_;
  std::list<ClusterInfo::Ptr> cluster_list_;
  void printMemoryCost();

  void viz_pocc();
  void viz_point(PointVector &pts2viz, string topic_name);
  void viz_point(vector<Eigen::Vector3f> &pts2viz, string topic_name);
  void visfrtnorm(const std::vector<Eigen::Vector3f> &centers,
                  const std::vector<Eigen::Vector3f> &normals);
  void visfrtcluster();
  void vizBestViewpoint();
  void updateFrontierClusters(vector<ClusterInfo::Ptr> &cluster_updated,
                              vector<int> &cluster_removed);
  // Porting ROS2: elenco degli ammassi (centro, ingombro, celle, motivo) in un file CSV.
  void scriviAmmassi(const std::string &percorso);
  void generateTSPViewpoints(Eigen::Vector3f &center_pose,
                             vector<TopoNode::Ptr> &viewpoints);
};