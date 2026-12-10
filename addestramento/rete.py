#!/usr/bin/env python3
"""Politica ad attenzione per la scelta della meta (fase 4 di PIANO_EPIC_RL.md).

Come ARiADNE / Yang et al., in piccolo: un token per candidato (caratteristiche di
Ambiente.osserva: posizione nella terna del drone, costo del percorso, rotazioni, tipo,
guadagno, distanza dalla partenza) piu' un token di contesto (foto%, superficie vista, tempo);
encoder transformer (attenzione fra tutti i candidati: sa dove sono gli altri, quindi "pensa al
giro"), decoder a puntatore (il contesto interroga i candidati: probabilita' di ognuno), critico
dal contesto. ~0.4 M parametri con dimensione 128: pochi ms su CPU, anche sul Jetson.
"""
import torch
import torch.nn as nn

N_CAND = 10      # caratteristiche per candidato (Ambiente.osserva)
N_CONT = 3       # caratteristiche di contesto


class Politica(nn.Module):
    def __init__(self, d=128, teste=4, strati=3, ff=256, clip=10.0):
        super().__init__()
        self.emb_cand = nn.Linear(N_CAND, d)
        self.emb_cont = nn.Linear(N_CONT, d)
        strato = nn.TransformerEncoderLayer(d, teste, ff, dropout=0.0, batch_first=True, norm_first=True)
        self.encoder = nn.TransformerEncoder(strato, strati)
        self.q = nn.Linear(d, d, bias=False)
        self.k = nn.Linear(d, d, bias=False)
        self.valore = nn.Sequential(nn.Linear(2 * d, d), nn.ReLU(), nn.Linear(d, 1))
        self.clip = clip
        self.d = d

    def forward(self, X, C, maschera):
        """X (B, N, N_CAND), C (B, N_CONT), maschera (B, N) True = candidato vero.
        Ritorna logit (B, N) (-inf sui posti vuoti) e valore (B,)."""
        h = torch.cat([self.emb_cont(C)[:, None], self.emb_cand(X)], dim=1)
        pad = torch.cat([torch.zeros_like(maschera[:, :1]), ~maschera], dim=1)
        h = self.encoder(h, src_key_padding_mask=pad)
        hc, hk = h[:, 0], h[:, 1:]
        logit = torch.einsum('bd,bnd->bn', self.q(hc), self.k(hk)) / self.d ** 0.5
        logit = self.clip * torch.tanh(logit)
        logit = logit.masked_fill(~maschera, float('-inf'))
        media = (hk * maschera[..., None]).sum(1) / maschera.sum(1, keepdim=True).clamp(min=1)
        v = self.valore(torch.cat([hc, media], dim=-1)).squeeze(-1)
        return logit, v


def impacca(osservazioni, dispositivo='cpu'):
    """Lista di (X (n, N_CAND), C (N_CONT,)) -> tensori con riempimento."""
    n = max(len(x) for x, _ in osservazioni)
    B = len(osservazioni)
    X = torch.zeros(B, max(n, 1), N_CAND)
    M = torch.zeros(B, max(n, 1), dtype=torch.bool)
    C = torch.zeros(B, N_CONT)
    for b, (x, c) in enumerate(osservazioni):
        if len(x):
            X[b, :len(x)] = torch.as_tensor(x)
            M[b, :len(x)] = True
        C[b] = torch.as_tensor(c)
    return X.to(dispositivo), C.to(dispositivo), M.to(dispositivo)
