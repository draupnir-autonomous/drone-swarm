#!/usr/bin/env python3
"""Pesi della politica (rete.py) nel file binario che legge il nodo (esploratore/politica.cpp), e la
stessa inferenza in numpy per controllarla.

Uso:
  esporta.py modelli/ppo.pt modelli/politica.bin     (vuole PyTorch)
  esporta.py --prova                                  pesi a caso: confronto numpy / C++ (politica.cpp)

Formato: vedi l'intestazione di ros2_ws/src/esploratore/src/epic_planner/politica.cpp.
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile

import numpy as np

QUI = os.path.dirname(os.path.abspath(__file__))
SORGENTI = os.path.join(os.path.dirname(QUI), 'ros2_ws', 'src', 'esploratore')
CHIAVI_STRATO = ['norm1.weight', 'norm1.bias', 'self_attn.in_proj_weight', 'self_attn.in_proj_bias',
                 'self_attn.out_proj.weight', 'self_attn.out_proj.bias', 'norm2.weight', 'norm2.bias',
                 'linear1.weight', 'linear1.bias', 'linear2.weight', 'linear2.bias']


def scrivi(pesi, dim, file):
    """pesi: dizionario con le chiavi dello state_dict di rete.Politica (array numpy)."""
    d, teste, strati, ff, n_cand, n_cont, clip = dim
    with open(file, 'wb') as f:
        f.write(b'PMETE001')
        f.write(struct.pack('<6if', d, teste, strati, ff, n_cand, n_cont, clip))
        ordine = ['emb_cand.weight', 'emb_cand.bias', 'emb_cont.weight', 'emb_cont.bias']
        for s in range(strati):
            ordine += [f'encoder.layers.{s}.{k}' for k in CHIAVI_STRATO]
        ordine += ['q.weight', 'k.weight']
        for k in ordine:
            f.write(np.ascontiguousarray(pesi[k], dtype='<f4').tobytes())


def logit_numpy(pesi, dim, X, c):
    """La stessa inferenza di politica.cpp (e di rete.Politica in eval) in numpy."""
    d, teste, strati, ff, _, _, clip = dim

    def ln(x, w, b):
        m = x.mean(1, keepdims=True)
        v = ((x - m) ** 2).mean(1, keepdims=True)
        return (x - m) / np.sqrt(v + 1e-5) * w + b

    h = np.vstack([pesi['emb_cont.weight'] @ c + pesi['emb_cont.bias'],
                   X @ pesi['emb_cand.weight'].T + pesi['emb_cand.bias']])
    dh = d // teste
    for s in range(strati):
        p = {k: pesi[f'encoder.layers.{s}.{k}'] for k in CHIAVI_STRATO}
        y = ln(h, p['norm1.weight'], p['norm1.bias'])
        qkv = y @ p['self_attn.in_proj_weight'].T + p['self_attn.in_proj_bias']
        att = np.zeros_like(h)
        for t in range(teste):
            Q = qkv[:, t * dh:(t + 1) * dh]
            K = qkv[:, d + t * dh:d + (t + 1) * dh]
            V = qkv[:, 2 * d + t * dh:2 * d + (t + 1) * dh]
            A = Q @ K.T / np.sqrt(dh)
            A = np.exp(A - A.max(1, keepdims=True))
            A /= A.sum(1, keepdims=True)
            att[:, t * dh:(t + 1) * dh] = A @ V
        h = h + att @ p['self_attn.out_proj.weight'].T + p['self_attn.out_proj.bias']
        y = ln(h, p['norm2.weight'], p['norm2.bias'])
        h = h + np.maximum(y @ p['linear1.weight'].T + p['linear1.bias'], 0) @ p['linear2.weight'].T + p['linear2.bias']
    q = pesi['q.weight'] @ h[0]
    k = h[1:] @ pesi['k.weight'].T
    return clip * np.tanh(k @ q / np.sqrt(d))


def pesi_a_caso(dim, rng):
    d, teste, strati, ff, n_cand, n_cont, _ = dim
    r = lambda *f: rng.normal(0, 0.08, f).astype(np.float32)   # noqa: E731  (logit non saturi)
    p = {'emb_cand.weight': r(d, n_cand), 'emb_cand.bias': r(d), 'emb_cont.weight': r(d, n_cont),
         'emb_cont.bias': r(d), 'q.weight': r(d, d), 'k.weight': r(d, d)}
    for s in range(strati):
        forme = [(d,), (d,), (3 * d, d), (3 * d,), (d, d), (d,), (d,), (d,), (ff, d), (ff,), (d, ff), (d,)]
        for k, f in zip(CHIAVI_STRATO, forme):
            p[f'encoder.layers.{s}.{k}'] = r(*f) + (1.0 if k.endswith('norm1.weight') or k.endswith('norm2.weight') else 0.0)
    return p


PROVA_CPP = r'''
#include "epic_planner/politica.h"
#include <cstdio>
#include <fstream>
int main(int argc, char **argv) {
  esploratore::PoliticaMete p;
  std::string err;
  if (!p.carica(argv[1], &err)) { std::printf("errore %s\n", err.c_str()); return 1; }
  std::ifstream f(argv[2], std::ios::binary);
  int n; f.read((char *)&n, 4);
  Eigen::MatrixXf X(n, p.caratteristiche()); Eigen::VectorXf c(p.contesto());
  for (int i = 0; i < n; ++i) for (int j = 0; j < X.cols(); ++j) f.read((char *)&X(i, j), 4);
  for (int j = 0; j < c.size(); ++j) f.read((char *)&c(j), 4);
  Eigen::VectorXf l = p.logit(X, c);
  for (int i = 0; i < n; ++i) std::printf("%.6f\n", l(i));
  return 0;
}
'''


def prova():
    rng = np.random.default_rng(0)
    dim = (128, 4, 3, 256, 10, 3, 10.0)
    pesi = pesi_a_caso(dim, rng)
    X = rng.normal(0, 1, (23, 10)).astype(np.float32)
    c = rng.normal(0, 1, 3).astype(np.float32)
    atteso = logit_numpy(pesi, dim, X, c)
    with tempfile.TemporaryDirectory() as tmp:
        scrivi(pesi, dim, os.path.join(tmp, 'p.bin'))
        with open(os.path.join(tmp, 'x.bin'), 'wb') as f:
            f.write(struct.pack('<i', len(X)) + X.astype('<f4').tobytes() + c.astype('<f4').tobytes())
        with open(os.path.join(tmp, 'prova.cpp'), 'w') as f:
            f.write(PROVA_CPP)
        eseguibile = os.path.join(tmp, 'prova')
        subprocess.run(['c++', '-O2', '-std=c++17', '-I', os.path.join(SORGENTI, 'include'),
                        '-I', '/usr/include/eigen3', os.path.join(tmp, 'prova.cpp'),
                        os.path.join(SORGENTI, 'src', 'epic_planner', 'politica.cpp'), '-o', eseguibile],
                       check=True)
        uscita = subprocess.run([eseguibile, os.path.join(tmp, 'p.bin'), os.path.join(tmp, 'x.bin')],
                                capture_output=True, text=True, check=True).stdout
    cpp = np.array([float(x) for x in uscita.split()])
    errore = np.abs(cpp - atteso).max()
    print(f'logit numpy {np.round(atteso[:5], 4)} ...\nlogit C++   {np.round(cpp[:5], 4)} ...\n'
          f'differenza massima {errore:.2e} su {len(X)} candidati: {"OK" if errore < 1e-3 else "NO"}')
    return errore < 1e-3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('modello', nargs='?')
    ap.add_argument('uscita', nargs='?')
    ap.add_argument('--prova', action='store_true')
    a = ap.parse_args()
    if a.prova:
        sys.exit(0 if prova() else 1)
    import torch
    sys.path.insert(0, QUI)
    from rete import N_CAND, N_CONT, Politica
    rete = Politica()
    rete.load_state_dict(torch.load(a.modello, map_location='cpu'))
    rete.eval()
    pesi = {k: v.detach().numpy() for k, v in rete.state_dict().items()}
    strati = len(rete.encoder.layers)
    dim = (rete.d, rete.encoder.layers[0].self_attn.num_heads, strati,
           rete.encoder.layers[0].linear1.out_features, N_CAND, N_CONT, rete.clip)
    scrivi(pesi, dim, a.uscita)
    # controllo: la rete di PyTorch e l'inferenza in numpy danno gli stessi logit
    X = np.random.default_rng(1).normal(0, 1, (17, N_CAND)).astype(np.float32)
    c = np.random.default_rng(2).normal(0, 1, N_CONT).astype(np.float32)
    with torch.no_grad():
        lt, _ = rete(torch.as_tensor(X)[None], torch.as_tensor(c)[None], torch.ones(1, len(X), dtype=torch.bool))
    errore = np.abs(lt[0].numpy() - logit_numpy(pesi, dim, X, c)).max()
    print(f'{a.uscita}: {os.path.getsize(a.uscita) / 1e6:.2f} MB, differenza PyTorch/numpy {errore:.2e}')


if __name__ == '__main__':
    main()
