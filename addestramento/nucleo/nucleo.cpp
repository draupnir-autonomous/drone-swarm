// Nucleo dell'ambiente di addestramento (fase 4 di PIANO_EPIC_RL.md): mondo a voxel, lidar Mid-360
// inclinato, webcam, percorsi. Modulo Python `nucleo_esplorazione` (pybind11), compilato da
// addestramento/compila.sh su ogni macchina.
//
// Tutto in una griglia di voxel (di serie 0.2 m) del mondo VERO (occupato si/no, da mondi.py) e
// della CONOSCENZA del drone:
//   stato     0 sconosciuto, 1 libero visto, 2 occupato visto (dal lidar)
//   foto      1 se il voxel (di superficie) e' stato inquadrato dalla webcam entro la portata
//   superficie (vera) = occupato con almeno un vicino (6-connesso) libero
// Il lidar e la webcam tracciano raggi voxel per voxel (Amanatides-Woo) nel mondo vero: il primo
// voxel occupato ferma il raggio. I percorsi sono A* su una griglia 2D della fascia di volo, con la
// distanza dagli ostacoli calcolata in Python (mondi.py).
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace py = pybind11;

namespace {

struct V3 {
  double x, y, z;
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(double s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline double norma(V3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

// Rotazioni come in ROS/SDF: beccheggio positivo = muso in giu'.
inline V3 ruotaY(V3 d, double b) {
  const double c = std::cos(b), s = std::sin(b);
  return {c * d.x + s * d.z, d.y, -s * d.x + c * d.z};
}
inline V3 ruotaZ(V3 d, double y) {
  const double c = std::cos(y), s = std::sin(y);
  return {c * d.x - s * d.y, s * d.x + c * d.y, d.z};
}

}  // namespace

class Esplorazione {
 public:
  // occupato: array (nx, ny, nz) uint8 del mondo vero; origine: angolo minimo; ris: lato del voxel.
  Esplorazione(py::array_t<uint8_t, py::array::c_style | py::array::forcecast> occupato,
               std::array<double, 3> origine, double ris)
      : ris_(ris) {
    if (occupato.ndim() != 3) throw std::runtime_error("occupato deve essere (nx, ny, nz)");
    nx_ = occupato.shape(0);
    ny_ = occupato.shape(1);
    nz_ = occupato.shape(2);
    o_ = {origine[0], origine[1], origine[2]};
    const size_t n = size_t(nx_) * ny_ * nz_;
    vero_.assign(occupato.data(), occupato.data() + n);
    // l'array numpy e' (x, y, z) in ordine C: indice = (ix * ny + iy) * nz + iz
    stato_.assign(n, 0);
    foto_.assign(n, 0);
    superficie_.assign(n, 0);
    for (int ix = 0; ix < nx_; ++ix)
      for (int iy = 0; iy < ny_; ++iy)
        for (int iz = 0; iz < nz_; ++iz) {
          const size_t i = indice(ix, iy, iz);
          if (!vero_[i]) continue;
          static const int d[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
          for (const auto &v : d) {
            const int jx = ix + v[0], jy = iy + v[1], jz = iz + v[2];
            if (dentro(jx, jy, jz) && !vero_[indice(jx, jy, jz)]) {
              superficie_[i] = 1;
              break;
            }
          }
        }
  }

  // Raggi del lidar nella terna del sensore: azimut in [-pi, pi), elevazione in [elev_min,
  // elev_max] (Mid-360: -7..+52 gradi; in Gazebo 300 x 64 raggi). Montaggio: posizione nel corpo e
  // beccheggio (45 gradi in avanti e in basso).
  void imposta_lidar(int n_azimut, int n_elevazione, double elev_min, double elev_max,
                     std::array<double, 3> posizione, double beccheggio, double portata_min,
                     double portata_max) {
    raggi_lidar_.clear();
    for (int a = 0; a < n_azimut; ++a)
      for (int e = 0; e < n_elevazione; ++e) {
        const double az = -M_PI + 2.0 * M_PI * a / n_azimut;
        const double el = elev_min + (elev_max - elev_min) * e / std::max(1, n_elevazione - 1);
        raggi_lidar_.push_back(ruotaY({std::cos(el) * std::cos(az), std::cos(el) * std::sin(az),
                                       std::sin(el)},
                                      beccheggio));
      }
    lidar_pos_ = {posizione[0], posizione[1], posizione[2]};
    lidar_min_ = portata_min;
    lidar_max_ = portata_max;
  }

  // Webcam: campo orizzontale (rad), raggi per lato (larghezza x altezza dell'immagine ridotta),
  // rapporto altezza/larghezza dell'immagine vera, posizione nel corpo, beccheggio verso il basso,
  // portata (la mappa 3D colora fino a 8 m; lo strato telecamera del nodo usa foto.portata).
  void imposta_camera(double hfov, int raggi_h, int raggi_v, double aspetto,
                      std::array<double, 3> posizione, double beccheggio, double portata) {
    raggi_camera_.clear();
    const double th = std::tan(hfov / 2.0), tv = th * aspetto;
    for (int v = 0; v < raggi_v; ++v)
      for (int h = 0; h < raggi_h; ++h) {
        const double u = -1.0 + 2.0 * (h + 0.5) / raggi_h, w = -1.0 + 2.0 * (v + 0.5) / raggi_v;
        V3 d{1.0, -u * th, -w * tv};
        raggi_camera_.push_back(ruotaY((1.0 / norma(d)) * d, beccheggio));
      }
    cam_pos_ = {posizione[0], posizione[1], posizione[2]};
    cam_portata_ = portata;
    cam_hfov_ = hfov;
    cam_vfov_ = 2.0 * std::atan(tv);
    cam_beccheggio_ = beccheggio;
  }

  // Una scansione dal corpo in (x, y, z) con imbardata yaw. Ritorna i voxel di superficie visti
  // per la prima volta.
  int lidar(std::array<double, 3> corpo, double yaw) {
    const V3 p = V3{corpo[0], corpo[1], corpo[2]} + ruotaZ(lidar_pos_, yaw);
    int nuovi = 0;
    for (const V3 &dr : raggi_lidar_) nuovi += traccia(p, ruotaZ(dr, yaw), lidar_min_, lidar_max_);
    return nuovi;
  }

  // Un fotogramma: i voxel di superficie colpiti per primi dai raggi della webcam entro la portata
  // diventano fotografati. Come la mappa 3D (ricostruisci_mappa.py colora alla fine la superficie
  // del lidar con tutti i fotogrammi), una foto vale anche se il lidar quel voxel lo vede dopo; il
  // foto% si conta sui voxel visti (conteggi). Ritorna quanti voxel gia' visti diventano
  // fotografati ora.
  int camera(std::array<double, 3> corpo, double yaw) {
    const V3 p = V3{corpo[0], corpo[1], corpo[2]} + ruotaZ(cam_pos_, yaw);
    int nuovi = 0;
    for (const V3 &dr : raggi_camera_) {
      size_t colpito;
      if (!primo_occupato(p, ruotaZ(dr, yaw), cam_portata_, colpito)) continue;
      if (superficie_[colpito] && !foto_[colpito]) {
        foto_[colpito] = 1;
        nuovi += stato_[colpito] == 2;
      }
    }
    return nuovi;
  }

  // Quanti dei punti dati (n x 3) la webcam inquadra dal corpo in `corpo` con imbardata yaw: dentro
  // il cono (frazione `margine` del campo), entro la portata, con la vista libera nel mondo vero
  // fino a `tolleranza` m dal punto (il punto sta su una superficie).
  int inquadrati(std::array<double, 3> corpo, double yaw,
                 py::array_t<double, py::array::c_style | py::array::forcecast> punti,
                 double margine, double tolleranza) const {
    const V3 p = V3{corpo[0], corpo[1], corpo[2]} + ruotaZ(cam_pos_, yaw);
    const double mh = margine * cam_hfov_ / 2.0, mv = margine * cam_vfov_ / 2.0;
    auto P = punti.unchecked<2>();
    int n = 0;
    for (py::ssize_t k = 0; k < P.shape(0); ++k) {
      const V3 q{P(k, 0), P(k, 1), P(k, 2)};
      V3 d = q - p;
      const double l = norma(d);
      if (l < 0.3 || l > cam_portata_) continue;
      // nella terna della webcam: prima l'imbardata, poi il beccheggio
      const V3 dc = ruotaY(ruotaZ(d, -yaw), -cam_beccheggio_);
      if (dc.x <= 0.0) continue;
      if (std::fabs(std::atan2(dc.y, dc.x)) > mh) continue;
      if (std::fabs(std::atan2(dc.z, std::hypot(dc.x, dc.y))) > mv) continue;
      if (!vista_libera(p, q, tolleranza)) continue;
      ++n;
    }
    return n;
  }

  // Matrice (n_yaw, n_punti): 1 se la webcam dal corpo in `corpo` con l'imbardata yaws[k] inquadra
  // il punto j (stesse prove di `inquadrati`); la vista libera si traccia una volta sola per punto.
  py::array_t<uint8_t> inquadrati_yaw(std::array<double, 3> corpo,
                                      py::array_t<double, py::array::c_style | py::array::forcecast> yaws,
                                      py::array_t<double, py::array::c_style | py::array::forcecast> punti,
                                      double margine, double tolleranza) const {
    auto Y = yaws.unchecked<1>();
    auto P = punti.unchecked<2>();
    const py::ssize_t ny = Y.shape(0), np_ = P.shape(0);
    py::array_t<uint8_t> out({ny, np_});
    auto O = out.mutable_unchecked<2>();
    const double mh = margine * cam_hfov_ / 2.0, mv = margine * cam_vfov_ / 2.0;
    const V3 c{corpo[0], corpo[1], corpo[2]};
    for (py::ssize_t j = 0; j < np_; ++j) {
      const V3 q{P(j, 0), P(j, 1), P(j, 2)};
      // la posizione della webcam dipende poco dall'imbardata (16 cm avanti): la vista libera si
      // prova dal centro del corpo
      const double l = norma(q - c);
      const bool libera = l >= 0.3 && l <= cam_portata_ && vista_libera(c, q, tolleranza);
      for (py::ssize_t k = 0; k < ny; ++k) {
        O(k, j) = 0;
        if (!libera) continue;
        const double yaw = Y(k);
        const V3 p = c + ruotaZ(cam_pos_, yaw);
        const V3 dc = ruotaY(ruotaZ(q - p, -yaw), -cam_beccheggio_);
        if (dc.x <= 0.0) continue;
        if (std::fabs(std::atan2(dc.y, dc.x)) > mh) continue;
        if (std::fabs(std::atan2(dc.z, std::hypot(dc.x, dc.y))) > mv) continue;
        O(k, j) = 1;
      }
    }
    return out;
  }

  // Quanti dei punti si vedono da q (vista libera nel mondo vero fino a `tolleranza` m dal punto).
  int visibili(std::array<double, 3> q,
               py::array_t<double, py::array::c_style | py::array::forcecast> punti,
               double tolleranza) const {
    auto P = punti.unchecked<2>();
    const V3 a{q[0], q[1], q[2]};
    int n = 0;
    for (py::ssize_t j = 0; j < P.shape(0); ++j) n += vista_libera(a, {P(j, 0), P(j, 1), P(j, 2)}, tolleranza);
    return n;
  }

  // Vista libera nel mondo vero da a a b, trascurando gli ultimi `tolleranza` m.
  bool vista_libera(V3 a, V3 b, double tolleranza) const {
    V3 d = b - a;
    const double l = norma(d);
    if (l <= tolleranza) return true;
    size_t colpito;
    return !primo_occupato(a, (1.0 / l) * d, l - tolleranza, colpito);
  }
  bool vista_libera_py(std::array<double, 3> a, std::array<double, 3> b, double tolleranza) const {
    return vista_libera({a[0], a[1], a[2]}, {b[0], b[1], b[2]}, tolleranza);
  }

  // A* 8-connesso su una griglia 2D (nx2, ny2) di celle percorribili (uint8), con origine e lato
  // propri. Ritorna (lunghezza in m, percorso n x 2); lunghezza infinita se non c'e' percorso.
  static py::tuple astar(py::array_t<uint8_t, py::array::c_style | py::array::forcecast> libero,
                         std::array<double, 2> origine, double lato, std::array<double, 2> da,
                         std::array<double, 2> a) {
    auto L = libero.unchecked<2>();
    const int nx = L.shape(0), ny = L.shape(1);
    auto cella = [&](std::array<double, 2> p, int &ix, int &iy) {
      ix = int(std::floor((p[0] - origine[0]) / lato));
      iy = int(std::floor((p[1] - origine[1]) / lato));
      return ix >= 0 && iy >= 0 && ix < nx && iy < ny;
    };
    int sx, sy, gx, gy;
    const double inf = std::numeric_limits<double>::infinity();
    if (!cella(da, sx, sy) || !cella(a, gx, gy)) return py::make_tuple(inf, py::array_t<double>());
    // partenza o arrivo fuori dalle celle percorribili: la piu' vicina percorribile entro 1 m
    auto aggancia = [&](int &ix, int &iy) {
      if (L(ix, iy)) return true;
      const int r = int(std::ceil(1.0 / lato));
      double migliore = inf;
      int bx = -1, by = -1;
      for (int dx = -r; dx <= r; ++dx)
        for (int dy = -r; dy <= r; ++dy) {
          const int jx = ix + dx, jy = iy + dy;
          if (jx < 0 || jy < 0 || jx >= nx || jy >= ny || !L(jx, jy)) continue;
          const double d2 = dx * dx + dy * dy;
          if (d2 < migliore) { migliore = d2; bx = jx; by = jy; }
        }
      if (bx < 0) return false;
      ix = bx; iy = by;
      return true;
    };
    if (!aggancia(sx, sy) || !aggancia(gx, gy)) return py::make_tuple(inf, py::array_t<double>());
    std::vector<double> g(size_t(nx) * ny, inf);
    std::vector<int> padre(size_t(nx) * ny, -1);
    using Elem = std::pair<double, int>;
    std::priority_queue<Elem, std::vector<Elem>, std::greater<Elem>> aperti;
    auto h = [&](int ix, int iy) { return lato * std::hypot(ix - gx, iy - gy); };
    const int s = sx * ny + sy, goal = gx * ny + gy;
    g[s] = 0.0;
    aperti.push({h(sx, sy), s});
    static const int d8[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    while (!aperti.empty()) {
      const auto [f, c] = aperti.top();
      aperti.pop();
      if (c == goal) break;
      const int cx = c / ny, cy = c % ny;
      if (f - h(cx, cy) > g[c] + 1e-9) continue;
      for (const auto &d : d8) {
        const int jx = cx + d[0], jy = cy + d[1];
        if (jx < 0 || jy < 0 || jx >= nx || jy >= ny || !L(jx, jy)) continue;
        if (d[0] && d[1] && (!L(cx + d[0], cy) || !L(cx, cy + d[1]))) continue;  // niente spigoli
        const int j = jx * ny + jy;
        const double gn = g[c] + lato * ((d[0] && d[1]) ? M_SQRT2 : 1.0);
        if (gn < g[j]) {
          g[j] = gn;
          padre[j] = c;
          aperti.push({gn + h(jx, jy), j});
        }
      }
    }
    if (!std::isfinite(g[goal])) return py::make_tuple(inf, py::array_t<double>());
    std::vector<int> celle;
    for (int c = goal; c != -1; c = padre[c]) celle.push_back(c);
    std::reverse(celle.begin(), celle.end());
    py::array_t<double> perc({py::ssize_t(celle.size()), py::ssize_t(2)});
    auto P = perc.mutable_unchecked<2>();
    for (size_t k = 0; k < celle.size(); ++k) {
      P(k, 0) = origine[0] + (celle[k] / ny + 0.5) * lato;
      P(k, 1) = origine[1] + (celle[k] % ny + 0.5) * lato;
    }
    return py::make_tuple(g[goal], perc);
  }

  // Dijkstra 8-connesso dalla posizione `da` su tutte le celle percorribili: distanze di percorso
  // in m (infinito dove non si arriva), per il costo di tutti i candidati con una ricerca sola.
  static py::array_t<double> dijkstra(
      py::array_t<uint8_t, py::array::c_style | py::array::forcecast> libero,
      std::array<double, 2> origine, double lato, std::array<double, 2> da) {
    auto L = libero.unchecked<2>();
    const int nx = L.shape(0), ny = L.shape(1);
    const double inf = std::numeric_limits<double>::infinity();
    py::array_t<double> out({py::ssize_t(nx), py::ssize_t(ny)});
    auto D = out.mutable_unchecked<2>();
    for (int i = 0; i < nx; ++i)
      for (int j = 0; j < ny; ++j) D(i, j) = inf;
    int sx = int(std::floor((da[0] - origine[0]) / lato)), sy = int(std::floor((da[1] - origine[1]) / lato));
    if (sx < 0 || sy < 0 || sx >= nx || sy >= ny) return out;
    if (!L(sx, sy)) {  // partenza fuori dalle celle percorribili: la piu' vicina entro 1 m
      const int r = int(std::ceil(1.0 / lato));
      double migliore = inf;
      int bx = -1, by = -1;
      for (int dx = -r; dx <= r; ++dx)
        for (int dy = -r; dy <= r; ++dy) {
          const int jx = sx + dx, jy = sy + dy;
          if (jx < 0 || jy < 0 || jx >= nx || jy >= ny || !L(jx, jy)) continue;
          if (dx * dx + dy * dy < migliore) { migliore = dx * dx + dy * dy; bx = jx; by = jy; }
        }
      if (bx < 0) return out;
      sx = bx; sy = by;
    }
    using Elem = std::pair<double, int>;
    std::priority_queue<Elem, std::vector<Elem>, std::greater<Elem>> q;
    D(sx, sy) = 0.0;
    q.push({0.0, sx * ny + sy});
    static const int d8[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    while (!q.empty()) {
      const auto [g, c] = q.top();
      q.pop();
      const int cx = c / ny, cy = c % ny;
      if (g > D(cx, cy) + 1e-12) continue;
      for (const auto &d : d8) {
        const int jx = cx + d[0], jy = cy + d[1];
        if (jx < 0 || jy < 0 || jx >= nx || jy >= ny || !L(jx, jy)) continue;
        if (d[0] && d[1] && (!L(cx + d[0], cy) || !L(cx, cy + d[1]))) continue;
        const double gn = g + lato * ((d[0] && d[1]) ? M_SQRT2 : 1.0);
        if (gn < D(jx, jy)) { D(jx, jy) = gn; q.push({gn, jx * ny + jy}); }
      }
    }
    return out;
  }

  // Distanza euclidea 2D (in celle) di ogni cella dalla piu' vicina bloccata (Felzenszwalb e
  // Huttenlocher, esatta): per la mappa 2D della fascia di volo (mondi.py). Senza scipy, che con
  // il numpy 2 dell'utente non si carica.
  static py::array_t<double> distanza_2d(
      py::array_t<uint8_t, py::array::c_style | py::array::forcecast> bloccato) {
    auto B = bloccato.unchecked<2>();
    const int nx = B.shape(0), ny = B.shape(1);
    const double inf = 1e20;
    std::vector<double> f(size_t(nx) * ny);
    for (int i = 0; i < nx; ++i)
      for (int j = 0; j < ny; ++j) f[size_t(i) * ny + j] = B(i, j) ? 0.0 : inf;
    // trasformata 1D dei quadrati delle distanze
    auto dt1 = [&](std::vector<double> &a, int n) {
      std::vector<double> d(n), z(n + 1);
      std::vector<int> v(n);
      int k = 0;
      v[0] = 0; z[0] = -inf; z[1] = inf;
      for (int q = 1; q < n; ++q) {
        double s;
        while (true) {
          s = ((a[q] + double(q) * q) - (a[v[k]] + double(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
          if (s <= z[k] && k > 0) --k; else break;
        }
        if (s <= z[k]) { v[k] = q; z[k] = -inf; z[k + 1] = inf; continue; }
        ++k; v[k] = q; z[k] = s; z[k + 1] = inf;
      }
      k = 0;
      for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        d[q] = double(q - v[k]) * (q - v[k]) + a[v[k]];
      }
      a.swap(d);
    };
    std::vector<double> riga;
    for (int i = 0; i < nx; ++i) {           // lungo y
      riga.assign(f.begin() + size_t(i) * ny, f.begin() + size_t(i + 1) * ny);
      dt1(riga, ny);
      std::copy(riga.begin(), riga.end(), f.begin() + size_t(i) * ny);
    }
    std::vector<double> col(nx);
    for (int j = 0; j < ny; ++j) {           // lungo x
      for (int i = 0; i < nx; ++i) col[i] = f[size_t(i) * ny + j];
      dt1(col, nx);
      for (int i = 0; i < nx; ++i) f[size_t(i) * ny + j] = col[i];
    }
    py::array_t<double> out({py::ssize_t(nx), py::ssize_t(ny)});
    auto O = out.mutable_unchecked<2>();
    for (int i = 0; i < nx; ++i)
      for (int j = 0; j < ny; ++j) O(i, j) = std::sqrt(std::min(f[size_t(i) * ny + j], 1e12));
    return out;
  }

  // Viste numpy (copie) degli stati, per le frontiere e le zone da fotografare (in Python).
  py::array_t<uint8_t> stato() const { return copia(stato_); }
  py::array_t<uint8_t> foto() const { return copia(foto_); }
  py::array_t<uint8_t> superficie() const { return copia(superficie_); }
  void azzera() {
    std::fill(stato_.begin(), stato_.end(), 0);
    std::fill(foto_.begin(), foto_.end(), 0);
  }

  // Conteggi: superficie vista dal lidar e fotografata (come la mappa 3D: foto% = fotografata /
  // vista), superficie vera.
  py::tuple conteggi() const {
    long vista = 0, fot = 0, vera = 0;
    for (size_t i = 0; i < vero_.size(); ++i) {
      if (!superficie_[i]) continue;
      ++vera;
      if (stato_[i] != 2) continue;
      ++vista;
      if (foto_[i]) ++fot;
    }
    return py::make_tuple(vista, fot, vera);
  }

  py::tuple forma() const { return py::make_tuple(nx_, ny_, nz_); }

 private:
  inline size_t indice(int ix, int iy, int iz) const { return (size_t(ix) * ny_ + iy) * nz_ + iz; }
  inline bool dentro(int ix, int iy, int iz) const {
    return ix >= 0 && iy >= 0 && iz >= 0 && ix < nx_ && iy < ny_ && iz < nz_;
  }

  py::array_t<uint8_t> copia(const std::vector<uint8_t> &v) const {
    py::array_t<uint8_t> a({py::ssize_t(nx_), py::ssize_t(ny_), py::ssize_t(nz_)});
    std::copy(v.begin(), v.end(), a.mutable_data());
    return a;
  }

  // Attraversamento dei voxel (Amanatides-Woo) da p lungo la direzione unitaria d, da 0 a portata.
  // visita(i, t) per ogni voxel; si ferma quando visita ritorna false. Ritorna false se esce.
  template <class F>
  bool attraversa(V3 p, V3 d, double portata, F visita) const {
    double fx = (p.x - o_.x) / ris_, fy = (p.y - o_.y) / ris_, fz = (p.z - o_.z) / ris_;
    int ix = int(std::floor(fx)), iy = int(std::floor(fy)), iz = int(std::floor(fz));
    const int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1, sz = d.z > 0 ? 1 : -1;
    const double inf = std::numeric_limits<double>::infinity();
    const double dtx = d.x != 0 ? ris_ / std::fabs(d.x) : inf;
    const double dty = d.y != 0 ? ris_ / std::fabs(d.y) : inf;
    const double dtz = d.z != 0 ? ris_ / std::fabs(d.z) : inf;
    double tx = d.x != 0 ? ((sx > 0 ? (ix + 1 - fx) : (fx - ix)) * ris_) / std::fabs(d.x) : inf;
    double ty = d.y != 0 ? ((sy > 0 ? (iy + 1 - fy) : (fy - iy)) * ris_) / std::fabs(d.y) : inf;
    double tz = d.z != 0 ? ((sz > 0 ? (iz + 1 - fz) : (fz - iz)) * ris_) / std::fabs(d.z) : inf;
    double t = 0.0;
    while (t <= portata) {
      if (!dentro(ix, iy, iz)) return false;
      if (!visita(indice(ix, iy, iz), t)) return true;
      if (tx < ty && tx < tz) { t = tx; tx += dtx; ix += sx; }
      else if (ty < tz) { t = ty; ty += dty; iy += sy; }
      else { t = tz; tz += dtz; iz += sz; }
    }
    return false;
  }

  bool primo_occupato(V3 p, V3 d, double portata, size_t &colpito) const {
    bool trovato = false;
    attraversa(p, d, portata, [&](size_t i, double) {
      if (vero_[i]) { colpito = i; trovato = true; return false; }
      return true;
    });
    return trovato;
  }

  // Un raggio del lidar: liberi i voxel attraversati (oltre la portata minima), occupato visto il
  // primo colpito. Ritorna 1 se questo e' un voxel di superficie visto per la prima volta.
  int traccia(V3 p, V3 d, double pmin, double pmax) {
    int nuovo = 0;
    attraversa(p, d, pmax, [&](size_t i, double t) {
      if (vero_[i]) {
        if (stato_[i] != 2) { nuovo = superficie_[i]; stato_[i] = 2; }
        return false;
      }
      if (t >= pmin && stato_[i] == 0) stato_[i] = 1;
      return true;
    });
    return nuovo;
  }

  int nx_ = 0, ny_ = 0, nz_ = 0;
  V3 o_{0, 0, 0};
  double ris_;
  std::vector<uint8_t> vero_, stato_, foto_, superficie_;
  std::vector<V3> raggi_lidar_, raggi_camera_;
  V3 lidar_pos_{0, 0, 0}, cam_pos_{0, 0, 0};
  double lidar_min_ = 0.1, lidar_max_ = 40.0, cam_portata_ = 8.0;
  double cam_hfov_ = M_PI / 2, cam_vfov_ = 1.2, cam_beccheggio_ = 0.0;
};

PYBIND11_MODULE(nucleo_esplorazione, m) {
  m.doc() = "Nucleo dell'ambiente di addestramento: mondo a voxel, lidar, webcam, A* 2D";
  py::class_<Esplorazione>(m, "Esplorazione")
      .def(py::init<py::array_t<uint8_t, py::array::c_style | py::array::forcecast>,
                    std::array<double, 3>, double>(),
           py::arg("occupato"), py::arg("origine"), py::arg("ris"))
      .def("imposta_lidar", &Esplorazione::imposta_lidar, py::arg("n_azimut"),
           py::arg("n_elevazione"), py::arg("elev_min"), py::arg("elev_max"), py::arg("posizione"),
           py::arg("beccheggio"), py::arg("portata_min"), py::arg("portata_max"))
      .def("imposta_camera", &Esplorazione::imposta_camera, py::arg("hfov"), py::arg("raggi_h"),
           py::arg("raggi_v"), py::arg("aspetto"), py::arg("posizione"), py::arg("beccheggio"),
           py::arg("portata"))
      .def("lidar", &Esplorazione::lidar, py::arg("corpo"), py::arg("yaw"))
      .def("camera", &Esplorazione::camera, py::arg("corpo"), py::arg("yaw"))
      .def("inquadrati", &Esplorazione::inquadrati, py::arg("corpo"), py::arg("yaw"),
           py::arg("punti"), py::arg("margine") = 0.9, py::arg("tolleranza") = 0.3)
      .def("inquadrati_yaw", &Esplorazione::inquadrati_yaw, py::arg("corpo"), py::arg("yaws"),
           py::arg("punti"), py::arg("margine") = 0.9, py::arg("tolleranza") = 0.3)
      .def("visibili", &Esplorazione::visibili, py::arg("q"), py::arg("punti"),
           py::arg("tolleranza") = 0.3)
      .def("vista_libera", &Esplorazione::vista_libera_py, py::arg("a"), py::arg("b"),
           py::arg("tolleranza") = 0.3)
      .def_static("distanza_2d", &Esplorazione::distanza_2d, py::arg("bloccato"))
      .def_static("dijkstra", &Esplorazione::dijkstra, py::arg("libero"), py::arg("origine"),
                  py::arg("lato"), py::arg("da"))
      .def_static("astar", &Esplorazione::astar, py::arg("libero"), py::arg("origine"),
                  py::arg("lato"), py::arg("da"), py::arg("a"))
      .def("stato", &Esplorazione::stato)
      .def("foto", &Esplorazione::foto)
      .def("superficie", &Esplorazione::superficie)
      .def("azzera", &Esplorazione::azzera)
      .def("conteggi", &Esplorazione::conteggi)
      .def("forma", &Esplorazione::forma);
}
