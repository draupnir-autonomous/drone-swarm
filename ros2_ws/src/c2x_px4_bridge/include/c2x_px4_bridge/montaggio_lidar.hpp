// Montaggio del lidar (e della sua IMU) sul corpo del drone: posizione e rotazione.
//
// Fino al 30 novembre 2026 il Mid-360 stava in piano sopra il corpo e i ponti conoscevano solo
// la sua posizione (lidar_offset_body). Inclinato di 45 gradi (PIANO_EPIC_RL.md) serve anche
// la rotazione (lidar_rot_body): FAST-LIO stima la posa del SENSORE, e PX4, pianificatore e
// mappa vogliono quella del CORPO.
#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <vector>

namespace c2x {

// Rotazione sensore -> corpo da [rollio, beccheggio, imbardata] in gradi, con la convenzione
// della <pose> SDF: R = Rz(imbardata) * Ry(beccheggio) * Rx(rollio). Beccheggio positivo = muso
// del sensore verso il basso. Un vettore che non ha 3 valori vale l'identita'.
inline Eigen::Quaterniond rotazioneDaGradi(const std::vector<double>& rpy) {
  if (rpy.size() != 3) return Eigen::Quaterniond::Identity();
  const double k = M_PI / 180.0;
  return Eigen::Quaterniond(Eigen::AngleAxisd(rpy[2] * k, Eigen::Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(rpy[1] * k, Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(rpy[0] * k, Eigen::Vector3d::UnitX())).normalized();
}

// Posa del CORPO dalla posa del SENSORE stimata da FAST-LIO, nella terna di FAST-LIO: origine
// nel sensore all'avvio, orientamento del corpo all'avvio (mapping.rot_iniziale = montaggio,
// drone in piano; col sensore in piano e' la regola di serie di FAST-LIO).
//   q_corpo = q_sensore * q_montaggio^-1
//   p_corpo = p_sensore - q_corpo * t_montaggio + t_montaggio
// L'ultimo termine porta l'origine dal sensore al corpo all'avvio, cioe' all'origine locale di
// EKF2: a drone fermo sulla partenza la posa del corpo e' zero. Prima si usava direttamente la
// posa del sensore, giusta per l'assetto col sensore in piano e sbagliata di (I - R) * t in
// posizione (6 cm a 15 gradi di rollio con t = 0.25 m in alto).
inline void corpoDaSensore(const Eigen::Vector3d& p_s, const Eigen::Quaterniond& q_s,
                           const Eigen::Vector3d& t_montaggio, const Eigen::Quaterniond& q_montaggio,
                           Eigen::Vector3d& p_b, Eigen::Quaterniond& q_b) {
  q_b = (q_s * q_montaggio.conjugate()).normalized();
  p_b = p_s - q_b * t_montaggio + t_montaggio;
}

// Lettura di un vettore di 3 valori, con quello di serie se la lunghezza e' sbagliata.
inline Eigen::Vector3d vettore3(const std::vector<double>& v, const Eigen::Vector3d& serie) {
  return v.size() == 3 ? Eigen::Vector3d(v[0], v[1], v[2]) : serie;
}

}  // namespace c2x
