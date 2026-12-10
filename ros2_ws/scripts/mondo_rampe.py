#!/usr/bin/env python3
"""MONDO "rampe" (9 dicembre 2026): stanza con pavimento a piu' livelli per provare l'inseguimento
del terreno (il drone a quota costante dal suolo, VOLO_SUOLO / volo.suolo del pianificatore).

Stanza 20 x 16 m (x da -10 a 10, y da -8 a 8), pareti alte 3 m (il drone a 1.3 m dal suolo sulla
piattaforma sta a 1.9 m), nessun soffitto:
  - piattaforma alta 0.6 m, x 2..7, y -3.5..2.5;
  - rampa in SALITA verso la piattaforma dal lato ovest: x -2..2, y -1.5..1.5 (0 -> 0.6 m, 8.5 gradi);
  - rampa in DISCESA dalla piattaforma verso sud: x 3..6, y -3.5..-7.5 (0.6 -> 0 m);
  - sugli altri lati la piattaforma finisce con un GRADINO netto di 0.6 m;
  - due pareti interne (x = -5 per y < 1, y = 4.5 per x < -1) perche' l'esplorazione abbia
    corridoi e stanze;
  - partenza in piano in (-8, -6), prua verso +x (TARATI in prepara_mondo.py).
Testata (fisica, luce, coordinate sferiche per PX4) come office_small.sdf, da cui si copia.

Uso: mondo_rampe.py  -> ros2_ws/src/c2x_worlds/worlds/rampe.sdf
"""
import math
import os
import re

QUI = os.path.dirname(os.path.abspath(__file__))
MONDI = os.path.join(os.path.dirname(QUI), 'src', 'c2x_worlds', 'worlds')
H_PARETI = 3.0
SPESSORE = 0.2


def scatola(nome, centro, dimensioni, rpy=(0.0, 0.0, 0.0), colore=(0.55, 0.55, 0.6)):
    x, y, z = centro
    sx, sy, sz = dimensioni
    r, p, yw = rpy
    c = ' '.join(f'{v:.3f}' for v in colore)
    posa = f'{x:.4f} {y:.4f} {z:.4f} {r:.5f} {p:.5f} {yw:.5f}'
    geo = f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
    return (f'      <collision name="c_{nome}">\n        <pose>{posa}</pose>\n        {geo}\n      </collision>\n'
            f'      <visual name="v_{nome}">\n        <pose>{posa}</pose>\n        {geo}\n'
            f'        <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material>\n      </visual>\n')


def parete(nome, x0, y0, x1, y1):
    """Parete da (x0, y0) a (x1, y1), lungo x o lungo y."""
    if abs(y1 - y0) < 1e-6:
        return scatola(nome, ((x0 + x1) / 2, y0, H_PARETI / 2), (abs(x1 - x0) + SPESSORE, SPESSORE, H_PARETI))
    return scatola(nome, (x0, (y0 + y1) / 2, H_PARETI / 2), (SPESSORE, abs(y1 - y0) + SPESSORE, H_PARETI))


def rampa_x(nome, x_basso, x_alto, y0, y1, h, t=0.1):
    """Rampa che sale lungo +x da quota 0 in x_basso a quota h in x_alto (larga da y0 a y1)."""
    lung = x_alto - x_basso
    th = math.atan2(h, lung)
    L = math.hypot(lung, h)
    # centro della faccia superiore, poi mezzo spessore lungo la normale (-sin, 0, cos)
    cx, cz = (x_basso + x_alto) / 2 + t / 2 * math.sin(th), h / 2 - t / 2 * math.cos(th)
    return scatola(nome, (cx, (y0 + y1) / 2, cz), (L, abs(y1 - y0), t), rpy=(0.0, -th, 0.0),
                   colore=(0.75, 0.6, 0.45))


def rampa_y(nome, y_basso, y_alto, x0, x1, h, t=0.1):
    """Rampa che sale lungo +y da quota 0 in y_basso a quota h in y_alto (larga da x0 a x1)."""
    lung = y_alto - y_basso
    th = math.atan2(h, lung)
    L = math.hypot(lung, h)
    cy, cz = (y_basso + y_alto) / 2 + t / 2 * math.sin(th), h / 2 - t / 2 * math.cos(th)
    return scatola(nome, ((x0 + x1) / 2, cy, cz), (abs(x1 - x0), L, t), rpy=(th, 0.0, 0.0),
                   colore=(0.75, 0.6, 0.45))


def main():
    base = open(os.path.join(MONDI, 'office_small.sdf')).read()
    testa = base[:base.index('<model name="ground_plane">')]
    testa = re.sub(r'<!-- GENERATO DA.*?-->\n', '', testa, flags=re.S)
    testa = testa.replace('<world name="office_small">', '<world name="rampe">')
    testa = testa.replace('<?xml version="1.0" encoding="UTF-8"?>\n',
                          '<?xml version="1.0" encoding="UTF-8"?>\n<!-- GENERATO DA scripts/mondo_rampe.py - '
                          'non modificare a mano. Pavimento a piu\' livelli per l\'inseguimento del terreno. -->\n', 1)
    terra = """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.75 0.75 0.75 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse></material>
        </visual>
      </link>
    </model>

"""
    corpo = ''
    # perimetro
    corpo += parete('nord', -10, 8, 10, 8) + parete('sud', -10, -8, 10, -8)
    corpo += parete('ovest', -10, -8, -10, 8) + parete('est', 10, -8, 10, 8)
    # pareti interne
    corpo += parete('divisorio_x', -5, -8, -5, 1) + parete('divisorio_y', -10, 4.5, -1, 4.5)
    corpo += parete('nicchia', 6.5, 4.5, 6.5, 8)
    # piattaforma alta 0.6 m
    corpo += scatola('piattaforma', (4.5, -0.5, 0.3), (5.0, 6.0, 0.6), colore=(0.65, 0.55, 0.5))
    # rampe
    corpo += rampa_x('rampa_salita', -2.0, 2.0, -1.5, 1.5, 0.6)
    corpo += rampa_y('rampa_discesa', -7.5, -3.5, 3.0, 6.0, 0.6)
    edificio = f'    <model name="building">\n      <static>true</static>\n      <link name="link">\n{corpo}      </link>\n    </model>\n'
    sdf = testa + terra + edificio + '  </world>\n</sdf>\n'
    uscita = os.path.join(MONDI, 'rampe.sdf')
    open(uscita, 'w').write(sdf)
    print(f'{uscita}: {sdf.count("<collision")} collisioni')


if __name__ == '__main__':
    main()
