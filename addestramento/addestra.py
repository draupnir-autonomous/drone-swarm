#!/usr/bin/env python3
"""Addestramento della politica ad attenzione (fase 4 di PIANO_EPIC_RL.md).

  imita   imitazione del maestro ATSP sugli esempi di dati.py (entropia incrociata)
  ppo     rinforzo (PPO) partendo dall'imitazione, su uffici generati a caso, in parallelo
  valuta  la politica contro l'ATSP sui mondi mai visti (cubicle_office, office_small) e su
          uffici a caso con semi mai usati: tempo al 97% di foto, tempo totale, foto% finale

Uso:
  addestra.py imita  [--dati dati/imitazione] [--epoche 20]
  addestra.py ppo    [--partenza modelli/imitazione.pt] [--iterazioni 300] [--processi 24]
  addestra.py valuta [--modello modelli/ppo.pt]
"""
import argparse
import glob
import math
import multiprocessing as mp
import os
import time

import numpy as np
import torch
import torch.nn.functional as F

from rete import Politica, impacca

QUI = os.path.dirname(os.path.abspath(__file__))
MODELLI = os.path.join(QUI, 'modelli')


def dispositivo():
    return 'cuda' if torch.cuda.is_available() else 'cpu'


# ---------------------------------------------------------------- imitazione
def carica_esempi(cartella, k_max=30):
    """Esempi (X, contesto, scelta). Come Ambiente.osserva: solo i k_max candidati piu' vicini per
    percorso (colonna 3); la scelta del maestro ATSP e' sempre fra quelli (giro sui 30 piu'
    vicini). Il guadagno relativo (colonna 8) si ricalcola sui candidati tenuti; il numero di
    candidati nel contesto resta quello di tutti, come nel nodo."""
    esempi = []
    for f in sorted(glob.glob(os.path.join(cartella, '*.npz'))):
        d = np.load(f)
        X, I, C, K = d['X'], d['inizi'], d['contesto'], d['scelta']
        fine = np.append(I[1:], len(X))
        for i in range(len(I)):
            x = X[I[i]:fine[i]]
            ordine = np.argsort(x[:, 3], kind='stable')[:k_max]
            if int(K[i]) not in ordine:
                continue
            x = x[ordine].copy()
            for tipo, col in ((0, 6), (1, 7)):
                m = x[:, col] > 0.5
                if m.any() and x[m, 8].max() > 0:
                    x[m, 8] /= x[m, 8].max()
            esempi.append((x, C[i], int(np.flatnonzero(ordine == int(K[i]))[0])))
    return esempi


def imita(a):
    dev = dispositivo()
    esempi = carica_esempi(a.dati)
    rng = np.random.default_rng(0)
    rng.shuffle(esempi)
    n_val = max(1, len(esempi) // 20)
    val, train = esempi[:n_val], esempi[n_val:]
    print(f'esempi: {len(train)} per addestrare, {len(val)} per verificare ({dev})')
    rete = Politica().to(dev)
    opt = torch.optim.Adam(rete.parameters(), lr=a.lr)
    migliore = 0.0
    for ep in range(a.epoche):
        rete.train()
        rng.shuffle(train)
        perdita_tot, n = 0.0, 0
        for b in range(0, len(train), a.lotto):
            lotto = train[b:b + a.lotto]
            X, C, M = impacca([(x, c) for x, c, _ in lotto], dev)
            k = torch.tensor([s for _, _, s in lotto], device=dev)
            logit, _ = rete(X, C, M)
            perdita = F.cross_entropy(logit, k)
            opt.zero_grad()
            perdita.backward()
            torch.nn.utils.clip_grad_norm_(rete.parameters(), 1.0)
            opt.step()
            perdita_tot += perdita.item() * len(lotto)
            n += len(lotto)
        rete.eval()
        giusti = 0
        with torch.no_grad():
            for b in range(0, len(val), 512):
                lotto = val[b:b + 512]
                X, C, M = impacca([(x, c) for x, c, _ in lotto], dev)
                logit, _ = rete(X, C, M)
                giusti += (logit.argmax(1).cpu().numpy() == np.array([s for _, _, s in lotto])).sum()
        acc = giusti / len(val)
        print(f'epoca {ep + 1}: perdita {perdita_tot / n:.3f}, accordo col maestro {100 * acc:.1f}%', flush=True)
        if acc > migliore:
            migliore = acc
            os.makedirs(MODELLI, exist_ok=True)
            torch.save(rete.state_dict(), os.path.join(MODELLI, 'imitazione.pt'))


# ----------------------------------------------------------- ambienti paralleli
def lavoratore(conn, seme_base, mondo_fisso):
    import mondi
    from ambiente import Ambiente, Parametri
    rng = np.random.default_rng(seme_base)
    amb = None
    while True:
        cmd, arg = conn.recv()
        if cmd == 'reset':
            seme = int(rng.integers(1 << 30))
            m = mondi.da_gazebo(mondo_fisso) if mondo_fisso else mondi.genera_ufficio(np.random.default_rng(seme))
            amb = Ambiente(m, Parametri(), seme)
            conn.send((amb.osserva(), False, 0.0, None))
        elif cmd == 'passo':
            r, fine = amb.passo_osservato(arg)
            info = None
            if fine:
                vista, foto, _ = amb.conteggi()
                info = {'tempo': amb.t, 'foto': 100.0 * foto / max(vista, 1)}
            conn.send((amb.osserva() if not fine else (np.zeros((0, 10), np.float32), np.zeros(3, np.float32)),
                       fine, r, info))
        elif cmd == 'fine':
            break


class Parallelo:
    def __init__(self, n, seme=0, mondo_fisso=''):
        ctx = mp.get_context('fork')
        self.conn, self.proc = [], []
        for i in range(n):
            a, b = ctx.Pipe()
            p = ctx.Process(target=lavoratore, args=(b, seme * 1000 + i, mondo_fisso), daemon=True)
            p.start()
            self.conn.append(a)
            self.proc.append(p)

    def reset(self, i):
        self.conn[i].send(('reset', None))
        return self.conn[i].recv()

    def manda(self, i, k):
        self.conn[i].send(('passo', int(k)))

    def ricevi(self, i):
        return self.conn[i].recv()

    def chiudi(self):
        for c in self.conn:
            c.send(('fine', None))


# ------------------------------------------------------------------------ PPO
def ppo(a):
    dev = dispositivo()
    rete = Politica().to(dev)
    if a.partenza and os.path.exists(a.partenza):
        rete.load_state_dict(torch.load(a.partenza, map_location=dev))
        print('partenza da', a.partenza)
    opt = torch.optim.Adam(rete.parameters(), lr=a.lr)
    # guinzaglio: KL verso la rete di partenza (imitazione), congelata
    ancora = Politica().to(dev)
    ancora.load_state_dict(rete.state_dict())
    ancora.eval()
    for q in ancora.parameters():
        q.requires_grad_(False)
    migliore = None
    env = Parallelo(a.processi, seme=a.seme)
    obs = [env.reset(i)[0] for i in range(a.processi)]
    finiti = []
    t0 = time.time()
    for it in range(a.iterazioni):
        # raccolta: a.passi decisioni per ambiente
        buf = {k: [] for k in ('obs', 'azione', 'logp', 'valore', 'ricompensa', 'fine', 'amb')}
        for _ in range(a.passi):
            vivi = [i for i in range(a.processi) if len(obs[i][0]) > 0]
            X, C, M = impacca([obs[i] for i in vivi], dev)
            with torch.no_grad():
                logit, v = rete(X, C, M)
                dist = torch.distributions.Categorical(logits=logit)
                az = dist.sample()
                lp = dist.log_prob(az)
            for j, i in enumerate(vivi):
                env.manda(i, az[j].item())
            for j, i in enumerate(vivi):
                nuovo, fine, r, info = env.ricevi(i)
                buf['obs'].append(obs[i]); buf['azione'].append(az[j].item()); buf['logp'].append(lp[j].item())
                buf['valore'].append(v[j].item()); buf['ricompensa'].append(r); buf['fine'].append(fine)
                buf['amb'].append(i)
                if fine:
                    finiti.append(info)
                    nuovo = env.reset(i)[0]
                obs[i] = nuovo
        # vantaggi (GAE) per ambiente, nell'ordine di raccolta
        n = len(buf['ricompensa'])
        vant = np.zeros(n, np.float32)
        ritorni = np.zeros(n, np.float32)
        with torch.no_grad():
            X, C, M = impacca([obs[i] if len(obs[i][0]) else (np.zeros((1, 10), np.float32), obs[i][1])
                               for i in range(a.processi)], dev)
            _, v_ultimo = rete(X, C, M)
        for i in range(a.processi):
            idx = [k for k in range(n) if buf['amb'][k] == i]
            prossimo_v, gae = v_ultimo[i].item(), 0.0
            for k in reversed(idx):
                nonfine = 0.0 if buf['fine'][k] else 1.0
                delta = buf['ricompensa'][k] + a.gamma * prossimo_v * nonfine - buf['valore'][k]
                gae = delta + a.gamma * a.lam * nonfine * gae
                vant[k] = gae
                ritorni[k] = gae + buf['valore'][k]
                prossimo_v = buf['valore'][k]
        vant_t = torch.as_tensor((vant - vant.mean()) / (vant.std() + 1e-8), device=dev)
        rit_t = torch.as_tensor(ritorni, device=dev)
        az_t = torch.as_tensor(buf['azione'], device=dev)
        lp_t = torch.as_tensor(buf['logp'], device=dev)
        for _ in range(a.epoche_ppo):
            perm = np.random.permutation(n)
            for b in range(0, n, a.lotto):
                sel = perm[b:b + a.lotto]
                X, C, M = impacca([buf['obs'][k] for k in sel], dev)
                logit, v = rete(X, C, M)
                dist = torch.distributions.Categorical(logits=logit)
                lp = dist.log_prob(az_t[sel])
                rapporto = torch.exp(lp - lp_t[sel])
                s1 = rapporto * vant_t[sel]
                s2 = torch.clamp(rapporto, 1 - a.clip, 1 + a.clip) * vant_t[sel]
                perdita_v = F.mse_loss(v, rit_t[sel])
                if it < a.riscaldamento:
                    # prime iterazioni: solo il critico (vantaggi sensati prima di toccare la politica)
                    perdita = perdita_v
                else:
                    with torch.no_grad():
                        logit_a, _ = ancora(X, C, M)
                    pa = torch.softmax(logit_a, -1)
                    kl = (pa * (torch.log_softmax(logit_a, -1) - torch.log_softmax(logit, -1))
                          ).nan_to_num(0.0).sum(-1).mean()
                    perdita = (-torch.min(s1, s2).mean() + 0.5 * perdita_v
                               - a.entropia * dist.entropy().mean() + a.kl * kl)
                opt.zero_grad()
                perdita.backward()
                torch.nn.utils.clip_grad_norm_(rete.parameters(), 0.5)
                opt.step()
        if finiti:
            ult = finiti[-50:]
            print(f'iterazione {it + 1}: episodi finiti {len(finiti)}, ultimi {len(ult)}: tempo '
                  f'{np.mean([f["tempo"] for f in ult]):.0f} s, foto {np.mean([f["foto"] for f in ult]):.1f}% '
                  f'({time.time() - t0:.0f} s)', flush=True)
        if (it + 1) % 10 == 0:
            os.makedirs(MODELLI, exist_ok=True)
            torch.save(rete.state_dict(), os.path.join(MODELLI, 'ppo.pt'))
        if a.valuta_ogni and (it + 1) % a.valuta_ogni == 0 and it >= a.riscaldamento:
            # prova deterministica su mondi fissi: si tiene il modello migliore (tempo al 97%)
            rete.eval()
            punteggio = prova_rapida(rete, dev)
            rete.train()
            print(f'iterazione {it + 1}: prova deterministica, tempo medio al 97% {punteggio:.0f} s'
                  + (' (migliore)' if migliore is None or punteggio < migliore else ''), flush=True)
            if migliore is None or punteggio < migliore:
                migliore = punteggio
                torch.save(rete.state_dict(), os.path.join(MODELLI, 'ppo_migliore.pt'))
    env.chiudi()


def prova_rapida(rete, dev, semi=(910000, 910001, 910002, 910003)):
    """Tempo medio al 97% (o la fine, se non ci arriva) della rete su uffici a caso fissi (diversi
    da quelli della valutazione finale)."""
    import mondi
    from ambiente import Ambiente, Parametri
    from maestri import episodio, tempo_a
    tempi = []
    for s_ in semi:
        r = episodio(Ambiente(mondi.genera_ufficio(np.random.default_rng(s_)), Parametri(), 0),
                     scelta_rete(rete, dev))
        t97 = tempo_a(r['storia'], 97.0)
        tempi.append(t97 if t97 is not None else r['tempo'])
    return float(np.mean(tempi))


# --------------------------------------------------------------------- valuta
def scelta_rete(rete, dev):
    def f(amb):
        X, C = amb.osserva()
        Xt, Ct, Mt = impacca([(X, C)], dev)
        with torch.no_grad():
            logit, _ = rete(Xt, Ct, Mt)
        return amb.indici_osservati[int(logit.argmax(1).item())]
    return f


def valuta(a):
    import mondi
    from ambiente import Ambiente, Parametri
    from maestri import episodio, maestro_atsp, tempo_a
    dev = dispositivo()
    rete = Politica().to(dev)
    rete.load_state_dict(torch.load(a.modello, map_location=dev))
    rete.eval()
    mondi_prova = [('cubicle_office', lambda: mondi.da_gazebo('cubicle_office')),
                   ('office_small', lambda: mondi.da_gazebo('office_small'))]
    for s in range(a.casuali):
        mondi_prova.append((f'ufficio_{900000 + s}', lambda s=s: mondi.genera_ufficio(np.random.default_rng(900000 + s))))
    righe = []
    for nome, crea in mondi_prova:
        m = crea()
        r_atsp = episodio(Ambiente(m, Parametri(), 0), maestro_atsp)
        r_rete = episodio(Ambiente(m, Parametri(), 0), scelta_rete(rete, dev))
        t1, t2 = tempo_a(r_atsp['storia'], 97), tempo_a(r_rete['storia'], 97)
        righe.append((nome, r_atsp, r_rete, t1, t2))
        print(f'{nome:18s} ATSP: 97% a {t1 if t1 is None else round(t1)} s, fine {r_atsp["tempo"]:.0f} s, '
              f'foto {r_atsp["foto"]:.1f}%, percorso {r_atsp["percorso"]:.0f} m | RETE: 97% a '
              f'{t2 if t2 is None else round(t2)} s, fine {r_rete["tempo"]:.0f} s, foto {r_rete["foto"]:.1f}%, '
              f'percorso {r_rete["percorso"]:.0f} m', flush=True)
    ok = [(t1, t2) for _, _, _, t1, t2 in righe if t1 and t2]
    if ok:
        print(f'tempo al 97%: rete / ATSP = {np.mean([t2 / t1 for t1, t2 in ok]):.3f} (media su {len(ok)} mondi)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('comando', choices=['imita', 'ppo', 'valuta'])
    ap.add_argument('--dati', default=os.path.join(QUI, 'dati', 'imitazione'))
    ap.add_argument('--epoche', type=int, default=20)
    ap.add_argument('--lotto', type=int, default=256)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--partenza', default=os.path.join(MODELLI, 'imitazione.pt'))
    ap.add_argument('--iterazioni', type=int, default=300)
    ap.add_argument('--processi', type=int, default=24)
    ap.add_argument('--passi', type=int, default=16)
    ap.add_argument('--epoche_ppo', type=int, default=4)
    ap.add_argument('--gamma', type=float, default=0.99)
    ap.add_argument('--lam', type=float, default=0.95)
    ap.add_argument('--clip', type=float, default=0.2)
    ap.add_argument('--entropia', type=float, default=0.01)
    ap.add_argument('--seme', type=int, default=0)
    ap.add_argument('--riscaldamento', type=int, default=20, help='iterazioni di solo critico')
    ap.add_argument('--kl', type=float, default=0.5, help='peso della KL verso la rete di partenza')
    ap.add_argument('--valuta_ogni', type=int, default=25)
    ap.add_argument('--modello', default=os.path.join(MODELLI, 'ppo.pt'))
    ap.add_argument('--casuali', type=int, default=6)
    a = ap.parse_args()
    {'imita': imita, 'ppo': ppo, 'valuta': valuta}[a.comando](a)


if __name__ == '__main__':
    main()
