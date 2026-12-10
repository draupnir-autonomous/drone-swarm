// Inferenza della politica ad attenzione (vedi politica.h). Formato del file dei pesi
// (addestramento/esporta.py), tutto little endian:
//   8 byte "PMETE001", int32 d, teste, strati, ff, n_cand, n_cont, float32 clip, poi le matrici
//   float32 in ordine di riga, con le forme di PyTorch (uscita, ingresso):
//   emb_cand.w (d, n_cand), emb_cand.b (d), emb_cont.w (d, n_cont), emb_cont.b (d),
//   per strato: ln1.w, ln1.b (d), in_proj.w (3d, d), in_proj.b (3d), out_proj.w (d, d),
//   out_proj.b (d), ln2.w, ln2.b (d), lin1.w (ff, d), lin1.b (ff), lin2.w (d, ff), lin2.b (d);
//   q.w (d, d), k.w (d, d).
// Come nn.TransformerEncoderLayer(norm_first=True, activation=relu, layer_norm_eps=1e-5).
#include "epic_planner/politica.h"

#include <cmath>
#include <cstring>
#include <fstream>

namespace esploratore {

namespace {

bool leggi(std::ifstream &f, float *dati, size_t n) {
  f.read(reinterpret_cast<char *>(dati), std::streamsize(n * sizeof(float)));
  return bool(f);
}

bool matrice(std::ifstream &f, Eigen::MatrixXf &m, int righe, int colonne) {
  std::vector<float> tmp(size_t(righe) * colonne);
  if (!leggi(f, tmp.data(), tmp.size())) return false;
  m = Eigen::Map<Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(
      tmp.data(), righe, colonne);
  return true;
}

bool vettore(std::ifstream &f, Eigen::VectorXf &v, int n) {
  v.resize(n);
  return leggi(f, v.data(), size_t(n));
}

}  // namespace

bool PoliticaMete::carica(const std::string &file, std::string *errore) {
  pronta_ = false;
  auto sbaglio = [&](const std::string &e) {
    if (errore) *errore = e;
    return false;
  };
  std::ifstream f(file, std::ios::binary);
  if (!f) return sbaglio("file non trovato: " + file);
  char magia[8];
  f.read(magia, 8);
  if (!f || std::memcmp(magia, "PMETE001", 8) != 0) return sbaglio("formato sconosciuto");
  int32_t h[6];
  f.read(reinterpret_cast<char *>(h), sizeof(h));
  f.read(reinterpret_cast<char *>(&clip_), sizeof(float));
  if (!f) return sbaglio("intestazione troncata");
  d_ = h[0]; teste_ = h[1]; strati_ = h[2]; ff_ = h[3]; n_cand_ = h[4]; n_cont_ = h[5];
  if (d_ <= 0 || teste_ <= 0 || d_ % teste_ != 0 || strati_ <= 0 || ff_ <= 0 || n_cand_ <= 0 ||
      n_cont_ <= 0 || d_ > 4096 || strati_ > 64)
    return sbaglio("dimensioni non valide");
  bool ok = matrice(f, emb_cand_w_, d_, n_cand_) && vettore(f, emb_cand_b_, d_) &&
            matrice(f, emb_cont_w_, d_, n_cont_) && vettore(f, emb_cont_b_, d_);
  s_.assign(strati_, Strato());
  for (auto &s : s_)
    ok = ok && vettore(f, s.ln1_w, d_) && vettore(f, s.ln1_b, d_) && matrice(f, s.in_w, 3 * d_, d_) &&
         vettore(f, s.in_b, 3 * d_) && matrice(f, s.out_w, d_, d_) && vettore(f, s.out_b, d_) &&
         vettore(f, s.ln2_w, d_) && vettore(f, s.ln2_b, d_) && matrice(f, s.l1_w, ff_, d_) &&
         vettore(f, s.l1_b, ff_) && matrice(f, s.l2_w, d_, ff_) && vettore(f, s.l2_b, d_);
  ok = ok && matrice(f, q_w_, d_, d_) && matrice(f, k_w_, d_, d_);
  if (!ok) return sbaglio("pesi troncati");
  char resto;
  if (f.read(&resto, 1)) return sbaglio("byte in piu' in fondo al file");
  pronta_ = true;
  return true;
}

void PoliticaMete::normaStrato(Eigen::MatrixXf &x, const Eigen::VectorXf &w, const Eigen::VectorXf &b) {
  for (int i = 0; i < x.rows(); ++i) {
    const float media = x.row(i).mean();
    const float var = (x.row(i).array() - media).square().mean();
    x.row(i) = (((x.row(i).array() - media) / std::sqrt(var + 1e-5f)) * w.transpose().array() +
                b.transpose().array()).matrix();
  }
}

Eigen::VectorXf PoliticaMete::logit(const Eigen::MatrixXf &X, const Eigen::VectorXf &c) const {
  const int n = int(X.rows());
  Eigen::VectorXf out(n);
  if (!pronta_ || n == 0 || X.cols() != n_cand_ || c.size() != n_cont_) {
    out.setZero();
    return out;
  }
  // token 0 = contesto, 1..n = candidati; una riga per token
  Eigen::MatrixXf h(n + 1, d_);
  h.row(0) = (emb_cont_w_ * c + emb_cont_b_).transpose();
  h.bottomRows(n) = (X * emb_cand_w_.transpose()).rowwise() + emb_cand_b_.transpose();
  const int dh = d_ / teste_;
  const float scala = 1.0f / std::sqrt(float(dh));
  for (const auto &s : s_) {
    Eigen::MatrixXf y = h;
    normaStrato(y, s.ln1_w, s.ln1_b);
    const Eigen::MatrixXf qkv = (y * s.in_w.transpose()).rowwise() + s.in_b.transpose();
    Eigen::MatrixXf att(n + 1, d_);
    for (int t = 0; t < teste_; ++t) {
      const auto Q = qkv.middleCols(t * dh, dh);
      const auto K = qkv.middleCols(d_ + t * dh, dh);
      const auto V = qkv.middleCols(2 * d_ + t * dh, dh);
      Eigen::MatrixXf A = (Q * K.transpose()) * scala;
      for (int i = 0; i < A.rows(); ++i) {
        const float m = A.row(i).maxCoeff();
        A.row(i) = (A.row(i).array() - m).exp().matrix();
        A.row(i) /= A.row(i).sum();
      }
      att.middleCols(t * dh, dh) = A * V;
    }
    h += (att * s.out_w.transpose()).rowwise() + s.out_b.transpose();
    y = h;
    normaStrato(y, s.ln2_w, s.ln2_b);
    Eigen::MatrixXf z = ((y * s.l1_w.transpose()).rowwise() + s.l1_b.transpose()).cwiseMax(0.0f);
    h += (z * s.l2_w.transpose()).rowwise() + s.l2_b.transpose();
  }
  const Eigen::VectorXf q = q_w_ * h.row(0).transpose();
  const Eigen::MatrixXf k = h.bottomRows(n) * k_w_.transpose();
  out = (k * q) / std::sqrt(float(d_));
  for (int i = 0; i < n; ++i) out(i) = clip_ * std::tanh(out(i));
  return out;
}

}  // namespace esploratore
