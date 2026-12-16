#!/usr/bin/env python3
"""DISEGNI DXF DI UN RILIEVO (16 dicembre 2026, PIANO_RILIEVI.md): piante e sezioni che si aprono in AutoCAD,
LibreCAD, QCAD, BricsCAD. DXF R12 testuale scritto dal programma (ezdxf e' da chiedere all'utente): strati con
colore, linee, polilinee, punti, cerchi e testi. Unita': metri. Solo caratteri ASCII nei testi (R12).
"""


class Dxf:
    def __init__(self):
        self.strati = {}       # nome -> colore AutoCAD (1 rosso, 2 giallo, 3 verde, 4 ciano, 5 blu, 7 nero/bianco, 8 grigio)
        self.entita = []

    def strato(self, nome, colore=7):
        self.strati[nome] = colore

    def _gruppi(self, *coppie):
        self.entita.append(''.join(f'{c}\n{v}\n' for c, v in coppie))

    @staticmethod
    def _n(x):
        return '%.4f' % float(x)

    def linea(self, a, b, strato='0'):
        self._gruppi((0, 'LINE'), (8, strato), (10, self._n(a[0])), (20, self._n(a[1])),
                     (30, self._n(a[2] if len(a) > 2 else 0)), (11, self._n(b[0])), (21, self._n(b[1])),
                     (31, self._n(b[2] if len(b) > 2 else 0)))

    def polilinea(self, punti, strato='0', chiusa=False):
        testo = [(0, 'POLYLINE'), (8, strato), (66, 1), (70, 1 if chiusa else 0), (10, '0.0'), (20, '0.0'), (30, '0.0')]
        for p in punti:
            testo += [(0, 'VERTEX'), (8, strato), (10, self._n(p[0])), (20, self._n(p[1])), (30, '0.0')]
        testo += [(0, 'SEQEND'), (8, strato)]
        self._gruppi(*testo)

    def punto(self, p, strato='0'):
        self._gruppi((0, 'POINT'), (8, strato), (10, self._n(p[0])), (20, self._n(p[1])),
                     (30, self._n(p[2] if len(p) > 2 else 0)))

    def cerchio(self, c, raggio, strato='0'):
        self._gruppi((0, 'CIRCLE'), (8, strato), (10, self._n(c[0])), (20, self._n(c[1])), (30, '0.0'),
                     (40, self._n(raggio)))

    def testo(self, p, altezza, s, strato='0'):
        s = ''.join(c if 32 <= ord(c) < 127 else '?' for c in str(s))
        self._gruppi((0, 'TEXT'), (8, strato), (10, self._n(p[0])), (20, self._n(p[1])), (30, '0.0'),
                     (40, self._n(altezza)), (1, s))

    def salva(self, percorso):
        with open(percorso, 'w', encoding='ascii') as f:
            f.write('0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n6\n0\nENDSEC\n')
            f.write(f'0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n{len(self.strati) + 1}\n')
            for nome, colore in [('0', 7)] + list(self.strati.items()):
                f.write(f'0\nLAYER\n2\n{nome}\n70\n0\n62\n{colore}\n6\nCONTINUOUS\n')
            f.write('0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n')
            f.write(''.join(self.entita))
            f.write('0\nENDSEC\n0\nEOF\n')
        return len(self.entita)
