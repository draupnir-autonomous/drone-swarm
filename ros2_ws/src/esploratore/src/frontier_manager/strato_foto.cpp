// STRATO TELECAMERA (fase 3 di PIANO_EPIC_RL.md, 1 dicembre 2026). Vedi ZonaFoto in
// frontier_manager.h. Riprende l'idea di copertura_camera.cpp di C2-Explorer (tag
// c2x-explorer-finale), ma sulle celle di superficie di EPIC (0.4 m) e dentro il suo giro globale,
// invece che in una fase di visita a parte dopo l'esplorazione (che allungava la missione del
// 60-70%).
//
// Perche': in cubicle_office, a esplorazione finita, il 9-10% della mappa 3D restava senza colore
// (run 2026-12-01_1815: pavimento 6.8%, pareti 12-15%, soffitto 7.6%), perche' EPIC chiude una
// superficie quando l'ha vista il lidar, che vede a 360 gradi e fino a 18 m.
//
//  - aggiornaFoto: a ogni scansione, raggi dal centro ottico della webcam nel suo campo visivo, fino
//    alla prima cella con superficie entro la portata: quella cella e' fotografata. Come la
//    colorazione (ricostruisci_mappa.py), conta l'inquadratura con la vista libera, non l'angolo.
//  - calcolaZoneFoto: ogni `periodo` s, le celle viste bene dal lidar (DENSE) ma non fotografate,
//    raggruppate per contiguita' (26 vicini); le zone sotto `min_celle` si ignorano.
//  - cercaVistaFoto: per le `max_zone` zone piu' vicine, posizioni candidate attorno (i cilindri
//    di EPIC: raggi e quote dei suoi punti di vista) e 9 imbardate; vince quella da cui la webcam
//    inquadra piu' campioni della zona con la vista libera.
//  - puntiDiVistaFoto: i punti di vista delle zone entrano nel giro globale con quelli delle
//    frontiere; EPIC finisce solo quando non restano ne' frontiere ne' zone raggiungibili.
//  - Se il drone e' gia' sul punto di vista con l'imbardata giusta e la zona c'e' ancora, quella
//    zona non si fotografa da nessuna parte (sotto le scrivanie, dentro i mobili): abbandonata, come
//    EPIC fa con le frontiere "visitate ma ancora frontiera".
#include <frontier_manager/frontier_manager.h>
#include <esploratore/cronometro.hpp>

#include <fstream>
#include <sstream>

namespace {

Eigen::Matrix3f rotY(float a) {
  Eigen::Matrix3f r;
  r << std::cos(a), 0.0f, std::sin(a), 0.0f, 1.0f, 0.0f, -std::sin(a), 0.0f, std::cos(a);
  return r;
}

Eigen::Matrix3f rotZ(float a) {
  Eigen::Matrix3f r;
  r << std::cos(a), -std::sin(a), 0.0f, std::sin(a), std::cos(a), 0.0f, 0.0f, 0.0f, 1.0f;
  return r;
}

float differenzaAngoli(float a, float b) {
  float d = a - b;
  while (d > M_PI) d -= 2.0f * M_PI;
  while (d < -M_PI) d += 2.0f * M_PI;
  return d;
}

}  // namespace

void FrontierManager::initFoto(ros::NodeHandle &nh) {
  double v;
  int n;
  nh.param("foto/attiva", fotop_.attiva, false);
  nh.param("foto/hfov", v, double(fotop_.hfov)); fotop_.hfov = v;
  nh.param("foto/larghezza", v, double(fotop_.larghezza)); fotop_.larghezza = v;
  nh.param("foto/altezza", v, double(fotop_.altezza)); fotop_.altezza = v;
  nh.param("foto/beccheggio", v, double(fotop_.beccheggio)); fotop_.beccheggio = v;
  nh.param("foto/portata", v, double(fotop_.portata)); fotop_.portata = v;
  nh.param("foto/quota_min", v, double(fotop_.quota_min)); fotop_.quota_min = v;
  nh.param("foto/quota_max", v, double(fotop_.quota_max)); fotop_.quota_max = v;
  nh.param("foto/periodo", v, double(fotop_.periodo)); fotop_.periodo = v;
  nh.param("foto/blocco", v, double(fotop_.blocco)); fotop_.blocco = v;
  nh.param("foto/raggio_punto", v, double(fotop_.raggio_punto)); fotop_.raggio_punto = v;
  nh.param("foto/raggio_min", v, double(fotop_.raggio_min)); fotop_.raggio_min = v;
  nh.param("foto/raggio_max", v, double(fotop_.raggio_max)); fotop_.raggio_max = v;
  nh.param("foto/raggi", n, fotop_.raggi); fotop_.raggi = std::max(1, n);
  nh.param("foto/rialzo", v, double(fotop_.rialzo)); fotop_.rialzo = v;
  nh.param("foto/distanza_ostacoli", v, double(fotop_.distanza_ostacoli)); fotop_.distanza_ostacoli = v;
  nh.param("foto/tolleranza_vista", v, double(fotop_.tolleranza_vista)); fotop_.tolleranza_vista = v;
  nh.param("foto/tolleranza_profondita", v, double(fotop_.tolleranza_profondita));
  fotop_.tolleranza_profondita = v;
  nh.param("foto/raggi_h", n, fotop_.raggi_h); fotop_.raggi_h = n;
  nh.param("foto/raggi_v", n, fotop_.raggi_v); fotop_.raggi_v = n;
  nh.param("foto/min_celle", n, fotop_.min_celle); fotop_.min_celle = n;
  nh.param("foto/max_zone", n, fotop_.max_zone); fotop_.max_zone = n;
  nh.param("foto/max_viste", n, fotop_.max_viste); fotop_.max_viste = n;
  nh.param("foto/min_copertura", n, fotop_.min_copertura); fotop_.min_copertura = n;
  nh.param("foto/campioni_zona", n, fotop_.campioni_zona); fotop_.campioni_zona = n;
  nh.param("foto/min_punti", n, fotop_.min_punti); fotop_.min_punti = n;
  nh.param("foto/riconta_fantasma", v, double(fotop_.riconta_fantasma)); fotop_.riconta_fantasma = v;
  nh.param("foto/pausa_ogni", v, double(fotop_.pausa_ogni)); fotop_.pausa_ogni = v;
  nh.param("MaxVelMag", v, double(fotop_.vel)); fotop_.vel = v;
  nh.param("yaw_max_vel", v, double(fotop_.vel_imbardata)); fotop_.vel_imbardata = v;
  nh.param("foto/tempo_max", v, double(fotop_.tempo_max)); fotop_.tempo_max = v;
  std::vector<double> off;
  if (nh.getParam("foto/offset", off) && off.size() == 3)
    fotop_.offset = Eigen::Vector3f(off[0], off[1], off[2]);
  ROS_INFO("[foto] strato telecamera %s: campo %.0f x %.0f gradi, beccheggio %.1f gradi, centro "
           "ottico (%.2f, %.2f, %.2f) m, portata %.1f m", fotop_.attiva ? "acceso" : "spento",
           fotop_.hfov * 180.0 / M_PI, fotop_.vfov() * 180.0 / M_PI,
           fotop_.beccheggio * 180.0 / M_PI, fotop_.offset.x(), fotop_.offset.y(),
           fotop_.offset.z(), fotop_.portata);
}

bool FrontierManager::indiceValido(const Eigen::Vector3i &idx) const {
  return idx.x() >= 0 && idx.y() >= 0 && idx.z() >= 0 && idx.x() < frtp_.cell_max_cnt_.x() &&
         idx.y() < frtp_.cell_max_cnt_.y() && idx.z() < frtp_.cell_max_cnt_.z();
}

int64_t FrontierManager::chiaveCella(const Eigen::Vector3i &idx) const {
  return (int64_t(idx.x()) << 42) | (int64_t(idx.y()) << 21) | int64_t(idx.z());
}

int64_t FrontierManager::chiaveSotto(const Eigen::Vector3f &p) const {
  const Eigen::Vector3i i = ((p - frtp_.map_min_) * (2.0f * frtp_.inv_cell_size_)).array().floor().cast<int>();
  return (int64_t(i.x() + 4) << 42) | (int64_t(i.y() + 4) << 21) | int64_t(i.z() + 4);
}

// Una cella da 0.4 m conta come fotografata se e' stata abbandonata, o se almeno 3/4 delle sue
// sotto-celle con superficie sono state fotografate. Prima bastava un punto inquadrato per l'intera
// cella: lo strato contava 99% quando la mappa colorava il 94% (1 dicembre 2026).
bool FrontierManager::cellaFotografata(const Eigen::Vector3i &idx, int64_t chiave) {
  if (fotografate_.count(chiave)) return true;
  PointType pt;
  idx2pos(idx, pt);
  const float q = 0.25f * frtp_.cell_size_;
  // sotto-celle note e fotografate; strati: quali quote (sotto, sopra) hanno sotto-celle note
  auto conta = [&](const PointType &c, int &note, int &foto, bool &basso, bool &alto) {
    note = foto = 0;
    basso = alto = false;
    for (int dx = -1; dx <= 1; dx += 2)
      for (int dy = -1; dy <= 1; dy += 2)
        for (int dz = -1; dz <= 1; dz += 2) {
          const int64_t k = chiaveSotto(Eigen::Vector3f(c.x + dx * q, c.y + dy * q, c.z + dz * q));
          if (!sotto_note_.count(k)) continue;
          ++note;
          foto += sotto_foto_.count(k);
          (dz < 0 ? basso : alto) = true;
        }
  };
  int note, foto;
  bool basso, alto;
  conta(pt, note, foto, basso, alto);
  if (note > 0 && 4 * foto >= 3 * note) return true;
  // FETTA SOTTILE DI UNA SUPERFICIE ORIZZONTALE (10 dicembre 2026): la cella ha punti in un solo
  // strato di quota, quello verso la cella accanto in verticale, e quella e' fotografata: e' la
  // frangia della stessa superficie oltre il confine delle celle. Il soffitto di cubicle_office (2.27
  // m) ha punti fino a 2.40, e quelli oltre 2.3 stavano nelle celle 2.3-2.7: visti da sotto, di
  // sbieco, restavano dietro il soffitto nello z-buffer e non risultavano mai fotografati (a fine
  // missione tutte le 339 celle ancora da inseguire, run 1725; zone di soffitto visitate e
  // abbandonate). Prima prova (9 dic): ogni punto fotografato segnava anche 8 cm sopra e sotto, ma
  // cosi' passava per fotografata anche la fascia di parete sopra il bordo dell'inquadratura (run
  // 1924: superfici grige date per fotografate da 341-551 a 824 campioni).
  if (note > 0 && basso != alto) {
    PointType v = pt;
    v.z += basso ? -frtp_.cell_size_ : frtp_.cell_size_;
    int note_v, foto_v;
    bool b_v, a_v;
    conta(v, note_v, foto_v, b_v, a_v);
    // la superficie continua oltre il confine: punti della cella accanto nello strato di confine
    const bool continua = basso ? a_v : b_v;
    if (continua && note_v > 0 && 4 * foto_v >= 3 * note_v) return true;
  }
  return false;
}

bool FrontierManager::cellaSuperficie(const Eigen::Vector3i &idx) {
  return indiceValido(idx) && get_state(idx) != UNKNOWN;
}

// Come la colorazione della mappa 3D (ricostruisci_mappa.py): i PUNTI della mappa lidar (uno ogni
// 10 cm) dentro il cono della webcam si proiettano su un'immagine di 4x raggi_h per 4x raggi_v celle;
// un punto e' inquadrato se non sta oltre il piu' vicino della sua cella di piu' di 0.15 + 0.05 d m
// (la colorazione usa 0.04 + 0.03 d sulla superficie ricostruita), e la cella da 0.4 m che lo
// contiene e' fotografata. Prima si tracciavano raggi sulle celle da 0.4 m: un raggio che scende di
// sbieco entra nello strato di celle del pavimento oltre un metro prima del pavimento vero, e lo strato
// contava fotografato il 63-73% delle superfici quando la mappa ne colorava l'85-95% (1 dicembre
// 2026), mandando il drone a guardare zone gia' fatte. Ogni due scansioni (5 Hz): la webcam salva
// 2-3 fotogrammi chiave al secondo.
// Ogni punto occupa nello z-buffer il disco di raggio foto/raggio_punto che rappresenta (6-7 pixel a
// 1 m, 2 a 3 m): un punto solo per pixel lasciava le pareti TRASPARENTI (punti ogni 10 cm, pixel da
// 2.5 cm a 3 m: una parete copriva un pixel su 16) e lo strato segnava fotografate le superfici
// DIETRO le pareti sottili. 2 dic 2026, cubicle_office (rete, 99.1% del fotografabile): tutte le
// superfici fotografabili mancate erano celle che lo strato dava per fotografate (317 su 317
// nell'angolo nord-ovest), viste solo attraverso una parete da 0.2 m.
void FrontierManager::aggiornaFoto(const Eigen::Vector3f &pos, const Eigen::Quaternionf &q) {
  if (!fotop_.attiva) return;
  static int scansioni = 0;
  if (++scansioni % 2) return;
  const Eigen::Matrix3f r = q.normalized().toRotationMatrix();
  const Eigen::Matrix3f rc = r * rotY(fotop_.beccheggio);
  const Eigen::Matrix3f rct = rc.transpose();
  const Eigen::Vector3f c = pos + r * fotop_.offset;
  const float th = std::tan(0.5f * fotop_.hfov), tv = std::tan(0.5f * fotop_.vfov());
  // Riquadro del cono: centro ottico e i quattro spigoli lontani.
  Eigen::Vector3f lo = c, hi = c;
  for (int sx = -1; sx <= 1; sx += 2)
    for (int sy = -1; sy <= 1; sy += 2) {
      const Eigen::Vector3f d = rc * Eigen::Vector3f(1.0f, sx * th, sy * tv).normalized();
      lo = lo.cwiseMin(c + d * fotop_.portata);
      hi = hi.cwiseMax(c + d * fotop_.portata);
    }
  PointVector pts;
  lidar_map_interface_->boxSearch(lo, hi, pts);
  const int nh = 4 * fotop_.raggi_h, nv = 4 * fotop_.raggi_v;
  std::vector<float> zbuf(nh * nv, std::numeric_limits<float>::max());
  // raggio del disco di un punto, in pixel, a 1 m di profondita' (u e w vanno da -1 a 1)
  const float disco_h = fotop_.raggio_punto * 0.5f * nh / th, disco_v = fotop_.raggio_punto * 0.5f * nv / tv;
  struct Visto { int pix; float dist; Eigen::Vector3f p; };
  std::vector<Visto> visti;
  visti.reserve(pts.size());
  for (const auto &pt : pts) {
    const Eigen::Vector3f p(pt.x, pt.y, pt.z);
    sotto_note_.insert(chiaveSotto(p));
    const Eigen::Vector3f v = p - c;
    const float dist = v.norm();
    if (dist > fotop_.portata || dist < 0.2f) continue;
    const Eigen::Vector3f dc = rct * v;
    if (dc.x() <= 0.05f) continue;
    const float u = dc.y() / dc.x() / th, w = dc.z() / dc.x() / tv;
    if (std::fabs(u) >= 1.0f || std::fabs(w) >= 1.0f) continue;
    const int iu = int((u + 1.0f) * 0.5f * nh), iw = int((w + 1.0f) * 0.5f * nv);
    const int ru = std::min(int(disco_h / dc.x()), 16), rw = std::min(int(disco_v / dc.x()), 16);
    for (int a = std::max(0, iu - ru); a <= std::min(nh - 1, iu + ru); ++a)
      for (int b = std::max(0, iw - rw); b <= std::min(nv - 1, iw + rw); ++b)
        zbuf[a * nv + b] = std::min(zbuf[a * nv + b], dist);
    visti.push_back({iu * nv + iw, dist, p});
  }
  for (const auto &vv : visti) {
    if (vv.dist > zbuf[vv.pix] + 0.15f + 0.05f * vv.dist) continue;
    sotto_foto_.insert(chiaveSotto(vv.p));
  }
}

// Vista libera fra due punti sulle celle di superficie: nessuna cella con superficie fra i due,
// tolto l'ultimo tratto di tolleranza_vista m: arrivando di sbieco le celle vicine al bersaglio sono
// la sua stessa parete o lo stesso pavimento (celle da 0.4 m), e con 0.3 m quasi nessuna zona trovava
// un punto di vista (0-5 su 267, 1 dicembre 2026).
int FrontierManager::contaDaFotografare(const Eigen::Vector3f &pos, float yaw) {
  if (!fotop_.attiva || zone_foto_.empty()) return 0;
  const Eigen::Matrix3f r = rotZ(yaw);
  const Eigen::Matrix3f rct = (r * rotY(fotop_.beccheggio)).transpose();
  const Eigen::Vector3f c = pos + r * fotop_.offset;
  const float mezzo_h = 0.45f * fotop_.hfov, mezzo_v = 0.45f * fotop_.vfov();
  int n = 0;
  for (const auto &z : zone_foto_) {
    if ((z.centro - c).norm() > fotop_.portata + fotop_.blocco) continue;
    for (const auto &s : z.campioni) {
      const Eigen::Vector3f v = s - c;
      const float l = v.norm();
      if (l > fotop_.portata || l < 0.3f) continue;
      const Eigen::Vector3f dc = rct * v;
      if (dc.x() <= 0.0f) continue;
      if (std::fabs(std::atan2(dc.y(), dc.x())) > mezzo_h ||
          std::fabs(std::atan2(dc.z(), std::hypot(dc.x(), dc.y()))) > mezzo_v)
        continue;
      if (vistaLibera(c, s)) ++n;
    }
  }
  return n;
}

bool FrontierManager::vistaLibera(const Eigen::Vector3f &da, const Eigen::Vector3f &a) {
  Eigen::Vector3f d = a - da;
  const float l = d.norm();
  if (l < 1e-3f) return true;
  d /= l;
  const float passo = frtp_.cell_size_ * 0.5f;
  Eigen::Vector3i idx, ultimo(-1, -1, -1);
  for (float s = passo; s < l - std::max(fotop_.tolleranza_vista, frtp_.cell_size_ * 0.75f); s += passo) {
    pos2idx(Eigen::Vector3f(da + d * s), idx);
    if (idx == ultimo) continue;
    ultimo = idx;
    if (!indiceValido(idx) || cellaSuperficie(idx)) return false;
  }
  return true;
}

// Quante direzioni (versori dalla telecamera) cadono nel campo della webcam con imbardata yaw, con
// un po' di margine dai bordi dell'immagine.
int FrontierManager::contaInquadrati(const Eigen::Vector3f &, float yaw,
                                     const std::vector<Eigen::Vector3f> &dirs) const {
  const Eigen::Matrix3f rc = rotZ(yaw) * rotY(fotop_.beccheggio);
  const float mezzo_h = 0.45f * fotop_.hfov, mezzo_v = 0.45f * fotop_.vfov();
  int n = 0;
  for (const auto &d : dirs) {
    const Eigen::Vector3f dc = rc.transpose() * d;
    if (dc.x() <= 0.0f) continue;
    const float az = std::atan2(dc.y(), dc.x());
    const float el = std::atan2(dc.z(), std::hypot(dc.x(), dc.y()));
    if (std::fabs(az) <= mezzo_h && std::fabs(el) <= mezzo_v) ++n;
  }
  return n;
}

void FrontierManager::cercaVistaFoto(ZonaFoto &z, const Eigen::Vector3f &pos_drone) {
  z.ha_vista = false;
  z.punteggio = 0;
  float dist_migliore = std::numeric_limits<float>::max();
  const int nq = std::max(1, vpp_.sample_pillar_height_layer_num_);
  const int nr = std::max(1, vpp_.sample_pillar_radius_layer_num_);
  const int na = std::max(4, vpp_.sample_pillar_circle_sample_num_);
  // Raggi e spazio libero propri: piu' lontani e piu' larghi di quelli di EPIC per il lidar. Col
  // lidar inclinato, un punto di vista a 0.9 m da un pannello con la prua verso di esso lasciava a
  // FAST-LIO meno di 500 punti agganciati (cubicle_office, 1 dicembre 2026: atterraggio d'emergenza).
  const float rmin = fotop_.raggio_min;
  const float rmax = std::min(fotop_.raggio_max, fotop_.portata - 0.5f);
  std::vector<Eigen::Vector3f> dirs;
  for (int iq = 0; iq < nq; ++iq) {
    const float h = nq == 1 ? vpp_.sample_pillar_min_height_
                            : vpp_.sample_pillar_min_height_ +
                                  (vpp_.sample_pillar_max_height_ - vpp_.sample_pillar_min_height_) * iq / (nq - 1);
    for (int ir = 0; ir < nr; ++ir) {
      const float r = nr == 1 ? rmin : rmin + (rmax - rmin) * ir / (nr - 1);
      for (int ia = 0; ia < na; ++ia) {
        const float a = 2.0f * M_PI * ia / na;
        Eigen::Vector3f p(z.centro.x() + r * std::cos(a), z.centro.y() + r * std::sin(a), h);
        if (lidar_map_interface_->suoloAttivo()) {   // volo a quota dal suolo: un solo strato
          if (iq > 0) continue;
          p.z() = lidar_map_interface_->quotaTerreno(p.x(), p.y()) + lidar_map_interface_->lp_->suolo_;
        }
        if (!lidar_map_interface_->IsInBox(p) ||
            lidar_map_interface_->getDisToOcc(p) < fotop_.distanza_ostacoli)
          continue;
        Eigen::Vector3i gi;
        graph_->getIndex(p, gi);
        if (graph_->getRegionNode(gi) == nullptr) continue;
        dirs.clear();
        for (const auto &s : z.campioni) {
          const Eigen::Vector3f v = s - p;
          const float l = v.norm();
          if (l > fotop_.portata || l < 0.3f || !vistaLibera(p, s)) continue;
          dirs.push_back(v / l);
        }
        if (dirs.size() < 2) continue;
        const float dist = (p - pos_drone).norm();
        for (int k = 0; k <= 8; ++k) {
          const float yaw = k < 8 ? float(M_PI) * k / 4.0f
                                  : std::atan2(z.centro.y() - p.y(), z.centro.x() - p.x());
          const int n = contaInquadrati(p, yaw, dirs);
          if (n > z.punteggio || (n == z.punteggio && n > 0 && dist < dist_migliore)) {
            z.punteggio = n;
            dist_migliore = dist;
            z.vista = p;
            z.yaw = yaw;
          }
        }
      }
    }
  }
  z.ha_vista = z.punteggio >= std::max(2, int(std::ceil(0.3 * z.campioni.size())));
}

void FrontierManager::calcolaZoneFoto(const Eigen::Vector3f &pos_drone, float yaw_drone) {
  // Celle con superficie (in qualunque stato: anche quelle viste male dal lidar, che la mappa 3D
  // colora lo stesso), nella fascia di quota, non ancora fotografate. Con le sole celle viste bene
  // lo strato contava 98-99% quando la mappa colorava il 91-92% (1 dicembre 2026): le superfici viste
  // da lontano restavano frontiere del lidar, e se EPIC le abbandonava nessuno le fotografava.
  // CELLE FANTASMA (9 dicembre 2026): celle con pochi punti nella mappa lidar (punti sparsi, doppie
  // superfici della stima) non si inseguono e non contano. A fine missione l'88% delle celle "da
  // fotografare" non aveva superficie nella mappa 3D colorata (che le scarta): mediana 4 punti contro
  // 21 delle superfici vere (cubicle_office, run 1654). Con meno di 8 punti se ne tolgono il 70%,
  // contro l'1% delle superfici rimaste davvero senza foto (run 1637 e 1654). Le celle piene si
  // ricordano (i punti non calano); le altre si ricontano a ogni ricalcolo.
  // A FASI (10 dicembre 2026): col giro globale in un thread suo (FastExplorationFSM::cicloGiro) questo
  // calcolo era la fase piu' lunga in cui traiettorie e mappa aspettavano il blocco del nodo: fino a
  // 300 ms con la Jetson emulata per thread (run 2026-12-10_1453), 40 sul PC. (1) Le celle note nella
  // fascia di quota si prendono dalla griglia in una volta (nelle pause la griglia cambia, e una tabella
  // non si scorre a pezzi); (2) il resto a fette di foto/pausa_ogni s con le pause del giro; (3) le zone
  // in un vettore a parte, e solo dopo la pausa insieme ai punti di vista (che le indicano per indice:
  // contaDaFotografare e il resto vedono sempre le une e gli altri dello stesso ricalcolo). Una cella
  // fantasma si riconta ogni foto/riconta_fantasma s, non a ogni ricalcolo: i suoi punti crescono solo
  // se il lidar ci torna, e con le altre celle erano il grosso del conteggio (boxSearch).
  std::vector<Eigen::Vector3f> centri;
  {
    cronometro::Misura m("giro.zone_foto.griglia");
    centri.reserve(frtd_.label_map_.size() / 2);
    for (auto &kv : frtd_.label_map_) {
      if (kv.second == UNKNOWN) continue;
      PointType pt;
      bytes2pos(kv.first, pt);
      if (pt.z < fotop_.quota_min || pt.z > fotop_.quota_max) continue;
      centri.emplace_back(pt.x, pt.y, pt.z);
    }
  }
  std::unordered_map<int64_t, Eigen::Vector3i> da_fare;
  int dense = 0;
  PointVector punti_cella;
  const float meta = 0.5f * frtp_.cell_size_;
  const double adesso = ros::Time::now().toSec();
  cronometro::Misura *m_celle = new cronometro::Misura("giro.zone_foto.celle");
  auto t_fetta = ros::WallTime::now();
  for (size_t i = 0; i < centri.size(); ++i) {
    if ((i & 127) == 0 && (ros::WallTime::now() - t_fetta).toSec() > fotop_.pausa_ogni) {
      pausa_giro_();
      t_fetta = ros::WallTime::now();
    }
    const Eigen::Vector3f &c = centri[i];
    Eigen::Vector3i idx;
    pos2idx(c, idx);
    const int64_t k = chiaveCella(idx);
    const bool fatta = cellaFotografata(idx, k);
    if (!fatta && fotop_.min_punti > 0 && !celle_piene_.count(k)) {
      const auto f = celle_fantasma_.find(k);
      if (f != celle_fantasma_.end() && adesso - f->second < fotop_.riconta_fantasma) continue;
      lidar_map_interface_->boxSearch(c - Eigen::Vector3f::Constant(meta), c + Eigen::Vector3f::Constant(meta),
                                      punti_cella);
      if ((int)punti_cella.size() < fotop_.min_punti) {
        celle_fantasma_[k] = adesso;
        continue;
      }
      celle_piene_.insert(k);
      celle_fantasma_.erase(k);
    }
    ++dense;
    if (!fatta) da_fare.emplace(k, idx);
  }
  delete m_celle;
  celle_dense_ = dense;
  celle_fotografate_ = celle_dense_ - int(da_fare.size());

  // Zone: componenti connesse (26 vicini) DENTRO blocchi di `blocco` m. Senza blocchi le superfici
  // contigue non fotografate (mezzo pavimento, un soffitto) facevano 1-5 zone enormi, e un punto di
  // vista ne inquadrava una parte minima (prima prova, 1 dicembre 2026).
  const int lato = std::max(1, int(std::round(fotop_.blocco / frtp_.cell_size_)));
  auto blocco = [&](const Eigen::Vector3i &c) {
    return Eigen::Vector3i(c.x() / lato, c.y() / lato, c.z() / lato);
  };
  std::vector<ZonaFoto> zone;   // in zone_foto_ dopo la pausa, coi punti di vista (vedi sopra)
  cronometro::Misura *m_zone = new cronometro::Misura("giro.zone_foto.zone");
  std::unordered_set<int64_t> visto;
  std::vector<Eigen::Vector3i> coda;
  for (auto &kv : da_fare) {
    if (visto.count(kv.first)) continue;
    visto.insert(kv.first);
    coda.assign(1, kv.second);
    for (size_t q = 0; q < coda.size(); ++q) {
      const Eigen::Vector3i c = coda[q];
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
          for (int dz = -1; dz <= 1; ++dz) {
            const Eigen::Vector3i nb = c + Eigen::Vector3i(dx, dy, dz);
            if (!indiceValido(nb) || blocco(nb) != blocco(kv.second)) continue;
            const int64_t k = chiaveCella(nb);
            if (da_fare.count(k) && !visto.count(k)) {
              visto.insert(k);
              coda.push_back(nb);
            }
          }
    }
    if (int(coda.size()) < fotop_.min_celle) continue;
    ZonaFoto z;
    for (const auto &c : coda) {
      PointType pt;
      idx2pos(c, pt);
      z.centro += Eigen::Vector3f(pt.x, pt.y, pt.z);
      z.chiavi.push_back(chiaveCella(c));
    }
    z.centro /= float(coda.size());
    const size_t nc = std::min<size_t>(16, coda.size());
    for (size_t s = 0; s < nc; ++s) {
      PointType pt;
      idx2pos(coda[s * coda.size() / nc], pt);
      z.campioni.emplace_back(pt.x, pt.y, pt.z);
    }
    zone.push_back(std::move(z));
  }
  delete m_zone;
  pausa_giro_();

  // Punti di vista per le zone piu' vicine, scelti per coprirne piu' d'una (scegliVisteFoto).
  cronometro::Misura m_viste("giro.zone_foto.viste");
  zone_foto_.swap(zone);
  std::sort(zone_foto_.begin(), zone_foto_.end(), [&](const ZonaFoto &a, const ZonaFoto &b) {
    return (a.centro - pos_drone).squaredNorm() < (b.centro - pos_drone).squaredNorm();
  });
  scegliVisteFoto(pos_drone, yaw_drone);

  // Gia' su un punto di vista, con l'imbardata giusta, e le sue zone ci sono ancora: da li' non si
  // fotografano (sotto le scrivanie, dentro i mobili). Abbandonate.
  for (auto &v : viste_foto_) {
    if ((v.p - pos_drone).norm() > 0.5f || std::fabs(differenzaAngoli(v.yaw, yaw_drone)) > 0.4f)
      continue;
    for (const int zi : v.zone) {
      for (const auto k : zone_foto_[zi].chiavi) fotografate_.insert(k);
      zone_foto_[zi].ha_vista = false;
      ++zone_abbandonate_;
    }
    v.campioni = 0;
  }
  viste_foto_.erase(std::remove_if(viste_foto_.begin(), viste_foto_.end(),
                                   [](const VistaFoto &v) { return v.campioni == 0; }),
                    viste_foto_.end());
}

// PUNTI DI VISTA PER PIU' ZONE (1 dicembre 2026). Prima un punto di vista per zona (2 m): tante
// fermate brevi, ciascuna con la sua rotazione d'imbardata (98% fotografato ma in 505-545 s). Qui:
// candidati sui cilindri attorno alle zone, ciascuno con 9 imbardate; per ogni candidato i
// campioni delle zone del gruppo inquadrati con la vista libera; poi copertura golosa: il
// candidato che copre piu' campioni nuovi (a parita', quello che costa meno), via quei campioni, e
// cosi' via fino a max_viste o a meno di min_copertura campioni nuovi. Le zone si prendono a
// gruppi di max_zone, dalle piu' vicine, finche' i punti di vista non sono max_viste o il tempo
// (foto/tempo_max) non finisce: con le sole max_zone piu' vicine, se quelle non avevano punti di
// vista utili le altre non ne ricevevano mai (cubicle_office, 1 dicembre 2026: missione finita
// al 94% con un angolo intero, 600 celle, mai considerato).
void FrontierManager::scegliVisteFoto(const Eigen::Vector3f &pos_drone, float yaw_drone) {
  const std::vector<VistaFoto> precedenti = std::move(viste_foto_);
  std::vector<char> ripresa(precedenti.size(), 0);
  viste_foto_.clear();
  for (auto &z : zone_foto_) z.ha_vista = false;
  // costo in secondi: il viaggio dal drone e la rotazione d'imbardata all'arrivo, se ci si
  // arriva in linea retta guardando avanti
  auto costo = [&](const Eigen::Vector3f &p, float yaw) {
    const Eigen::Vector3f d = p - pos_drone;
    const float l = d.head<2>().norm();
    const float arrivo = l > 0.5f ? std::atan2(d.y(), d.x()) : yaw_drone;
    return d.norm() / fotop_.vel + std::fabs(differenzaAngoli(yaw, arrivo)) / fotop_.vel_imbardata;
  };
  // Dentro la zona da esplorare con distanza_ostacoli di margine dal bordo (orizzontale): oltre i
  // muri esterni la mappa non ha punti e un punto di vista li' sembra libero (cubicle_office,
  // 2 dicembre 2026: punti di vista a y = 15.9 oltre il muro a 15.5, irraggiungibili, angolo in
  // alto a destra mai fotografato).
  auto dentroConMargine = [&](const Eigen::Vector3f &p) {
    const float m = fotop_.distanza_ostacoli;
    for (float dx : {-m, m})
      for (float dy : {-m, m})
        if (!lidar_map_interface_->IsInBox(Eigen::Vector3f(p.x() + dx, p.y() + dy, p.z())))
          return false;
    return true;
  };
  auto escluso = [&](const Eigen::Vector3f &p) {
    for (const auto &e : mete_escluse_)
      if ((p - e).norm() < 0.5f) return true;
    return false;
  };
  // SPAZIO LIBERO ATTORNO AL CANDIDATO (9 dicembre 2026): distanza_ostacoli in ORIZZONTALE (pareti,
  // pannelli: e' per FAST-LIO, vedi cercaVistaFoto), entro 0.6 m di quota; in 3D basta il margine
  // dei corridoi (DilateRadiusSoft 0.6 + 0.1). Prima era 3D: col volo a 1.3 m dal suolo in
  // cubicle_office il soffitto (2.27 m) sta a 0.97 m, e appena entrava nella mappa ogni candidato era
  // "vicino agli ostacoli": missioni finite con 70-90 zone senza punto di vista (run
  // 2026-12-09_1637, 48 candidati scartati su 48 per zona), 96-99% del fotografabile invece del 99.9%
  // del volo a due quote (1.1 e 1.8 m, run 1234).
  PointVector vicini;
  auto liberoAttorno = [&](const Eigen::Vector3f &p) {
    if (lidar_map_interface_->getDisToOcc(p) < 0.7) return false;
    const float r = fotop_.distanza_ostacoli;
    lidar_map_interface_->boxSearch(p - Eigen::Vector3f(r, r, 0.6f), p + Eigen::Vector3f(r, r, 0.6f), vicini);
    for (const auto &q : vicini)
      if ((q.x - p.x()) * (q.x - p.x()) + (q.y - p.y()) * (q.y - p.y()) < r * r) return false;
    return true;
  };
  const int nq = 2, nr = std::max(2, fotop_.raggi), na = 8;
  const float hmin = vpp_.sample_pillar_min_height_, hmax = vpp_.sample_pillar_max_height_;
  const float rmin = fotop_.raggio_min, rmax = std::min(fotop_.raggio_max, fotop_.portata - 0.5f);
  const float mezzo_h = 0.45f * fotop_.hfov, mezzo_v = 0.45f * fotop_.vfov();
  const bool suolo = lidar_map_interface_->suoloAttivo();
  const ros::WallTime t0 = ros::WallTime::now();
  for (int z0 = 0; z0 < (int)zone_foto_.size() && (int)viste_foto_.size() < fotop_.max_viste;
       z0 += fotop_.max_zone) {
    if (z0 > 0 && (ros::WallTime::now() - t0).toSec() > fotop_.tempo_max) break;
    const int z1 = std::min<int>(z0 + fotop_.max_zone, zone_foto_.size());
    struct Campione { Eigen::Vector3f p; int zona; };
    std::vector<Campione> camp;
    for (int zi = z0; zi < z1; ++zi) {
      const auto &z = zone_foto_[zi];
      const size_t n = std::min<size_t>(fotop_.campioni_zona, z.campioni.size());
      for (size_t s = 0; s < n; ++s) camp.push_back({z.campioni[s * z.campioni.size() / n], zi});
    }
    struct Candidato {
      Eigen::Vector3f p; float yaw; std::vector<int> visti; float costo; int vecchio;
    };
    std::vector<Candidato> cand;
    std::vector<int> vis;
    std::vector<Eigen::Vector3f> dirs;
    // Candidati sui cerchi attorno alla zona zi. Col volo a quota dal suolo un solo livello, alla
    // quota di volo sopra il terreno del candidato piu' `alzo` (livello alto: costa la salita e la
    // discesa); senza, i due livelli dei punti di vista di EPIC.
    auto candidatiZona = [&](int zi, float alzo) {
      ZonaFoto &zona = zone_foto_[zi];
      const Eigen::Vector3f &centro = zona.centro;
      float zona_alta = -1e9f;
      for (const auto &c : zona.campioni) zona_alta = std::max(zona_alta, c.z());
      for (int iq = 0; iq < nq; ++iq)
        for (int ir = 0; ir < nr; ++ir)
          for (int ia = 0; ia < na; ++ia) {
            const float h = hmin + (hmax - hmin) * iq / (nq - 1);
            const float r = rmin + (rmax - rmin) * ir / (nr - 1);
            const float a = 2.0f * M_PI * ia / na;
            Eigen::Vector3f p(centro.x() + r * std::cos(a), centro.y() + r * std::sin(a), h);
            if (suolo) {
              if (iq > 0) continue;
              p.z() = lidar_map_interface_->quotaTerreno(p.x(), p.y()) + lidar_map_interface_->lp_->suolo_ + alzo;
              // livello alto solo sotto pareti che salgono almeno distanza_ostacoli piu' su: il
              // soffitto sopra il candidato puo' non essere ancora nella mappa (cubicle_office,
              // soffitto a 2.27 m: un punto di vista a 1.9 m sembrava libero)
              if (alzo > 0.0f && zona_alta < p.z() + fotop_.distanza_ostacoli) { ++zona.scarti[5]; continue; }
            }
            if (!dentroConMargine(p)) { ++zona.scarti[0]; continue; }
            if (!liberoAttorno(p)) { ++zona.scarti[1]; continue; }
            if (escluso(p)) { ++zona.scarti[2]; continue; }
            Eigen::Vector3i gi;
            graph_->getIndex(p, gi);
            if (graph_->getRegionNode(gi) == nullptr) { ++zona.scarti[3]; continue; }
            vis.clear();
            dirs.clear();
            for (int s = 0; s < (int)camp.size(); ++s) {
              const Eigen::Vector3f v = camp[s].p - p;
              const float l = v.norm();
              if (l > fotop_.portata || l < 0.3f || !vistaLibera(p, camp[s].p)) continue;
              vis.push_back(s);
              dirs.push_back(v / l);
            }
            if ((int)vis.size() < fotop_.min_copertura) { ++zona.scarti[4]; continue; }
            for (int y = 0; y <= 8; ++y) {
              const float yaw = y < 8 ? float(M_PI) * y / 4.0f
                                      : std::atan2(centro.y() - p.y(), centro.x() - p.x());
              const Eigen::Matrix3f rct = (rotZ(yaw) * rotY(fotop_.beccheggio)).transpose();
              Candidato c{p, yaw, {}, costo(p, yaw) + 2.0f * alzo / fotop_.vel, -1};
              for (size_t m = 0; m < dirs.size(); ++m) {
                const Eigen::Vector3f dc = rct * dirs[m];
                if (dc.x() <= 0.0f) continue;
                if (std::fabs(std::atan2(dc.y(), dc.x())) <= mezzo_h &&
                    std::fabs(std::atan2(dc.z(), std::hypot(dc.x(), dc.y()))) <= mezzo_v)
                  c.visti.push_back(vis[m]);
              }
              if ((int)c.visti.size() >= fotop_.min_copertura) cand.push_back(std::move(c));
            }
          }
    };
    for (int zi = z0; zi < z1; ++zi) candidatiZona(zi, 0.0f);
    // LIVELLO ALTO SOLO DOVE SERVE (9 dicembre 2026): col volo a quota unica (1.3 m dal suolo) le
    // pareti alte delle zone strette non entrano nel campo della webcam da nessun candidato (meno
    // di 25 gradi sopra l'orizzonte: da 2-3.5 m non si vede oltre 2.4-2.9 m). Per le zone di cui il
    // livello di volo non vede nemmeno meta' dei campioni, candidati anche foto/rialzo m piu' su.
    if (suolo && fotop_.rialzo > 0.0f) {
      std::vector<char> visto(camp.size(), 0);
      for (const auto &c : cand)
        for (const int s : c.visti) visto[s] = 1;
      std::vector<int> tot(z1 - z0, 0), ok(z1 - z0, 0);
      for (int s = 0; s < (int)camp.size(); ++s) {
        ++tot[camp[s].zona - z0];
        ok[camp[s].zona - z0] += visto[s];
      }
      for (int zi = z0; zi < z1; ++zi)
        if (2 * ok[zi - z0] < tot[zi - z0]) {
          zone_foto_[zi].alta = true;
          candidatiZona(zi, fotop_.rialzo);
        }
    }
    // I punti di vista del giro precedente che coprono ancora almeno min_copertura campioni del
    // gruppo restano (si scelgono per primi): ricalcolati da zero ogni `periodo` s si spostavano di
    // poco a ogni giro, e il drone li inseguiva con brevi spostamenti e grandi rotazioni.
    for (int pi = 0; pi < (int)precedenti.size(); ++pi) {
      if (ripresa[pi] || escluso(precedenti[pi].p)) continue;
      const auto &pv = precedenti[pi];
      const Eigen::Matrix3f rct = (rotZ(pv.yaw) * rotY(fotop_.beccheggio)).transpose();
      Candidato c{pv.p, pv.yaw, {}, costo(pv.p, pv.yaw), pi};
      for (int s = 0; s < (int)camp.size(); ++s) {
        const Eigen::Vector3f v = camp[s].p - pv.p;
        const float l = v.norm();
        if (l > fotop_.portata || l < 0.3f) continue;
        const Eigen::Vector3f dc = rct * (v / l);
        if (dc.x() <= 0.0f || std::fabs(std::atan2(dc.y(), dc.x())) > mezzo_h ||
            std::fabs(std::atan2(dc.z(), std::hypot(dc.x(), dc.y()))) > mezzo_v ||
            !vistaLibera(pv.p, camp[s].p))
          continue;
        c.visti.push_back(s);
      }
      if ((int)c.visti.size() >= fotop_.min_copertura) cand.push_back(std::move(c));
    }
    // Copertura golosa: il candidato che copre piu' campioni nuovi, a parita' quello che costa
    // meno (viaggio e rotazione, prima solo la distanza); prima i punti di vista precedenti.
    std::vector<char> coperto(camp.size(), 0);
    for (int fase = 0; (int)viste_foto_.size() < fotop_.max_viste && fase < 2;) {
      int migliore = -1, nmax = 0;
      float cmin = std::numeric_limits<float>::max();
      for (int c = 0; c < (int)cand.size(); ++c) {
        if (fase == 0 && cand[c].vecchio < 0) continue;
        int n = 0;
        for (const int s : cand[c].visti) n += !coperto[s];
        if (n > nmax || (n == nmax && n > 0 && cand[c].costo < cmin)) {
          nmax = n;
          cmin = cand[c].costo;
          migliore = c;
        }
      }
      if (migliore < 0 || nmax < fotop_.min_copertura) {
        ++fase;
        continue;
      }
      if (cand[migliore].vecchio >= 0) ripresa[cand[migliore].vecchio] = 1;
      VistaFoto v;
      v.p = cand[migliore].p;
      v.yaw = cand[migliore].yaw;
      v.campioni = nmax;
      std::set<int> zs;
      for (const int s : cand[migliore].visti)
        if (!coperto[s]) {
          coperto[s] = 1;
          zs.insert(camp[s].zona);
          v.punti.push_back(camp[s].p);
        }
      v.zone.assign(zs.begin(), zs.end());
      for (const int zi : v.zone) {
        zone_foto_[zi].ha_vista = true;
        zone_foto_[zi].vista = v.p;
        zone_foto_[zi].yaw = v.yaw;
        zone_foto_[zi].punteggio = nmax;
      }
      viste_foto_.push_back(std::move(v));
    }
  }
}

void FrontierManager::puntiDiVistaFoto(const Eigen::Vector3f &pos_drone, float yaw_drone,
                                       vector<TopoNode::Ptr> &viewpoints) {
  if (!fotop_.attiva) return;
  const double adesso = ros::Time::now().toSec();
  if (adesso - t_zone_foto_ >= fotop_.periodo) {
    t_zone_foto_ = adesso;
    pausa_giro_();   // il ricalcolo delle zone e' una fase a se' (giro a fasi)
    cronometro::Misura m("giro.zone_foto");
    calcolaZoneFoto(pos_drone, yaw_drone);
  }
  // Fra un ricalcolo e l'altro un punto di vista i cui campioni sono ormai fotografati si toglie
  // subito: prima il drone, appena fatta la foto, restava li' fino al ricalcolo (fino a `periodo` s).
  viste_foto_.erase(
      std::remove_if(viste_foto_.begin(), viste_foto_.end(),
                     [&](const VistaFoto &v) {
                       int restano = 0;
                       for (const auto &c : v.punti) {
                         Eigen::Vector3i idx;
                         pos2idx(c, idx);
                         restano += indiceValido(idx) && !cellaFotografata(idx, chiaveCella(idx));
                       }
                       return restano < fotop_.min_copertura;
                     }),
      viste_foto_.end());
  for (const auto &v : viste_foto_) {
    TopoNode::Ptr vp = make_shared<TopoNode>();
    vp->is_viewpoint_ = true;
    vp->center_ = v.p;
    vp->yaw_ = v.yaw;
    vp->tipo_ = 1;
    vp->guadagno_ = float(v.punti.size());
    viewpoints.push_back(vp);
  }
}

std::string FrontierManager::statoFoto() const {
  if (!fotop_.attiva) return "foto: spento";
  int con_vista = 0;
  for (const auto &z : zone_foto_) con_vista += z.ha_vista;
  std::ostringstream s;
  s << "foto: superfici " << celle_dense_ << ", fotografate " << celle_fotografate_ << " ("
    << (celle_dense_ ? 100 * celle_fotografate_ / celle_dense_ : 0) << "%), zone " << zone_foto_.size()
    << ", coperte " << con_vista << " da " << viste_foto_.size() << " punti di vista, abbandonate "
    << zone_abbandonate_;
  return s.str();
}

// Diagnostica di fine missione: ogni cella con superficie della griglia di EPIC nella fascia di quota,
// col suo stato per lo strato telecamera (0 da fotografare, 1 fotografata, 2 abbandonata). Con la
// mappa 3D colorata si vede se una superficie rimasta grigia non era nella griglia (vista solo
// oltre update_length), era contata fotografata, abbandonata o mai servita.
void FrontierManager::scriviCelleFoto(const std::string &percorso) {
  std::ofstream f(percorso);
  f << "x,y,z,stato_epic,foto\n";
  for (auto &kv : frtd_.label_map_) {
    if (kv.second == UNKNOWN) continue;
    PointType pt;
    bytes2pos(kv.first, pt);
    if (pt.z < fotop_.quota_min || pt.z > fotop_.quota_max) continue;
    Eigen::Vector3i idx;
    pos2idx(pt, idx);
    const int64_t k = chiaveCella(idx);
    const int foto = fotografate_.count(k) ? 2 : (cellaFotografata(idx, k) ? 1 : 0);
    f << pt.x << ',' << pt.y << ',' << pt.z << ',' << int(kv.second) << ',' << foto << '\n';
  }
}

void FrontierManager::scriviZoneFoto(const std::string &percorso) {
  std::ofstream f(percorso);
  f << "x,y,z,celle,ha_vista,vista_x,vista_y,vista_z,yaw,punteggio,alta,fuori,vicini,esclusi,"
       "senza_grafo,pochi_visti,soffitto\n";
  for (const auto &z : zone_foto_) {
    f << z.centro.x() << ',' << z.centro.y() << ',' << z.centro.z() << ',' << z.chiavi.size() << ','
      << z.ha_vista << ',' << z.vista.x() << ',' << z.vista.y() << ',' << z.vista.z() << ',' << z.yaw
      << ',' << z.punteggio << ',' << z.alta;
    for (const int n : z.scarti) f << ',' << n;
    f << '\n';
  }
}
