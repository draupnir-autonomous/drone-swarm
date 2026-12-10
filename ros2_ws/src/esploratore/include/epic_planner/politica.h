// Politica ad attenzione per la scelta della meta (fase 4-5 di PIANO_EPIC_RL.md), in sola
// inferenza: la rete di addestramento/rete.py (encoder transformer pre-norm sui candidati, decoder a
// puntatore) con i pesi esportati da addestramento/esporta.py. Solo Eigen: niente ONNX Runtime
// sul Jetson. Una decisione con 30 candidati: qualche decimo di ms.
#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace esploratore {

class PoliticaMete {
 public:
  // Legge il file dei pesi; false (e la politica resta spenta) se manca o non e' valido.
  bool carica(const std::string &file, std::string *errore = nullptr);
  bool pronta() const { return pronta_; }
  int caratteristiche() const { return n_cand_; }
  int contesto() const { return n_cont_; }

  // X: una riga per candidato (caratteristiche come Ambiente.osserva), c: contesto.
  // Ritorna un logit per candidato (il piu' alto e' la meta).
  Eigen::VectorXf logit(const Eigen::MatrixXf &X, const Eigen::VectorXf &c) const;

 private:
  struct Strato {
    Eigen::VectorXf ln1_w, ln1_b, ln2_w, ln2_b;
    Eigen::MatrixXf in_w;   // (3d, d): Q, K, V
    Eigen::VectorXf in_b;
    Eigen::MatrixXf out_w;  // (d, d)
    Eigen::VectorXf out_b;
    Eigen::MatrixXf l1_w;   // (ff, d)
    Eigen::VectorXf l1_b;
    Eigen::MatrixXf l2_w;   // (d, ff)
    Eigen::VectorXf l2_b;
  };
  static void normaStrato(Eigen::MatrixXf &x, const Eigen::VectorXf &w, const Eigen::VectorXf &b);

  bool pronta_ = false;
  int d_ = 0, teste_ = 0, strati_ = 0, ff_ = 0, n_cand_ = 0, n_cont_ = 0;
  float clip_ = 10.0f;
  Eigen::MatrixXf emb_cand_w_, emb_cont_w_, q_w_, k_w_;
  Eigen::VectorXf emb_cand_b_, emb_cont_b_;
  std::vector<Strato> s_;
};

}  // namespace esploratore
