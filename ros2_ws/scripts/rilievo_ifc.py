#!/usr/bin/env python3
"""MODELLO IFC4 DI UN RILIEVO (16 dicembre 2026, PIANO_RILIEVI.md).

IFC e' il formato aperto del BIM (ISO 16739): lo aprono Revit, Archicad, Tekla, BlenderBIM e i visori gratuiti.
Qui e' scritto dal programma, senza librerie (IfcOpenShell e' da chiedere all'utente): un file STEP (ISO 10303-21)
con progetto, sito, edificio e un piano, e gli elementi del rilievo come OGGETTI con la loro forma parametrica,
non come mesh:
  parete      IfcWall           rettangolo (lunghezza x spessore) estruso per l'altezza, lungo il suo asse
  solaio      IfcSlab           contorno qualsiasi estruso per lo spessore
  pilastro    IfcColumn         rettangolo o cerchio estruso per l'altezza
  trave       IfcBeam           rettangolo estruso lungo l'asse fra due punti
  tubo        IfcPipeSegment    cerchio (o corona circolare) estruso lungo l'asse
  serbatoio   IfcTank           cerchio estruso per l'altezza
  generico    IfcBuildingElementProxy  superficie a triangoli (cio' che non e' una forma semplice)
Ogni elemento porta le quantita' standard (Qto_*BaseQuantities: lunghezza, larghezza, altezza, aree, volumi), le
proprieta' del rilievo (Pset_Rilievo: scostamento dalla nuvola, spessore dedotto...) e un colore.
Unita': metri. Coordinate: quelle della nuvola (mondo della missione).
"""
import datetime
import uuid

import numpy as np

CARATTERI = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$'


def guid():
    """GlobalId IFC: 128 bit in 22 caratteri dell'alfabeto IFC."""
    n = uuid.uuid4().int
    s = []
    for _ in range(22):
        s.append(CARATTERI[n % 64])
        n //= 64
    return ''.join(reversed(s))


def r(x):
    """Numero reale STEP (sempre col punto: 2. e non 2)."""
    s = ('%.6f' % float(x)).rstrip('0')
    return '0.' if s in ('-0.', '') else s


def t(s):
    """Stringa STEP: apici raddoppiati, lettere non ASCII come \\X2\\hhhh\\X0\\."""
    if s is None:
        return '$'
    fuori = []
    for c in str(s):
        if c == "'":
            fuori.append("''")
        elif c == '\\':
            fuori.append('\\\\')
        elif ord(c) < 128:
            fuori.append(c)
        else:
            fuori.append('\\X2\\%04X\\X0\\' % ord(c))
    return "'" + ''.join(fuori) + "'"


def valore(v):
    if isinstance(v, (bool, np.bool_)):
        return 'IFCBOOLEAN(%s)' % ('.T.' if v else '.F.')
    if isinstance(v, (int, float, np.integer, np.floating)):
        return 'IFCREAL(%s)' % r(v)
    return 'IFCLABEL(%s)' % t(v)


# colori per tipo (rosso, verde, blu da 0 a 1)
COLORI = {'IFCWALL': (0.85, 0.82, 0.75), 'IFCSLAB': (0.6, 0.6, 0.62), 'IFCCOLUMN': (0.75, 0.7, 0.6),
          'IFCBEAM': (0.7, 0.55, 0.4), 'IFCPIPESEGMENT': (0.35, 0.55, 0.8), 'IFCTANK': (0.5, 0.7, 0.5),
          'IFCBUILDINGELEMENTPROXY': (0.65, 0.65, 0.7)}


class Ifc:
    def __init__(self, progetto='Rilievo', sito='Sito', edificio='Struttura', piano='Rilievo'):
        self.righe = []
        self.elementi = []
        self.stili = {}
        z, x = self._dir(0, 0, 1), self._dir(1, 0, 0)
        self.z, self.x = z, x
        self.origine = self._e('IFCCARTESIANPOINT((0.,0.,0.))')
        self.asse0 = self._e(f'IFCAXIS2PLACEMENT3D({self.origine},{z},{x})')
        contesto = self._e(f"IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,{self.asse0},$)")
        self.corpo = self._e(f"IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,{contesto},$,.MODEL_VIEW.,$)")
        unita = [self._e(f'IFCSIUNIT(*,.{u}.,$,.{n}.)') for u, n in
                 (('LENGTHUNIT', 'METRE'), ('AREAUNIT', 'SQUARE_METRE'), ('VOLUMEUNIT', 'CUBIC_METRE'),
                  ('PLANEANGLEUNIT', 'RADIAN'))]
        assegna = self._e('IFCUNITASSIGNMENT((%s))' % ','.join(unita))
        self.progetto = self._e(f"IFCPROJECT('{guid()}',$,{t(progetto)},$,$,$,$,({contesto}),{assegna})")
        p_sito = self._e(f'IFCLOCALPLACEMENT($,{self.asse0})')
        self.sito = self._e(f"IFCSITE('{guid()}',$,{t(sito)},$,$,{p_sito},$,$,.ELEMENT.,$,$,$,$,$)")
        p_edif = self._e(f'IFCLOCALPLACEMENT({p_sito},{self.asse0})')
        self.edificio = self._e(f"IFCBUILDING('{guid()}',$,{t(edificio)},$,$,{p_edif},$,$,.ELEMENT.,$,$,$)")
        self.p_piano = self._e(f'IFCLOCALPLACEMENT({p_edif},{self.asse0})')
        self.piano = self._e(f"IFCBUILDINGSTOREY('{guid()}',$,{t(piano)},$,$,{self.p_piano},$,$,.ELEMENT.,0.)")
        for padre, figlio in ((self.progetto, self.sito), (self.sito, self.edificio), (self.edificio, self.piano)):
            self._e(f"IFCRELAGGREGATES('{guid()}',$,$,$,{padre},({figlio}))")

    # --- mattoni ---
    def _e(self, testo):
        self.righe.append(testo)
        return '#%d' % len(self.righe)

    def _pt(self, *c):
        return self._e('IFCCARTESIANPOINT((%s))' % ','.join(r(v) for v in c))

    def _dir(self, *c):
        return self._e('IFCDIRECTION((%s))' % ','.join(r(v) for v in c))

    def _posa(self, origine, asse_z=(0, 0, 1), asse_x=(1, 0, 0)):
        """Posizionamento locale (rispetto al piano) con origine e assi dati."""
        a = self._e(f'IFCAXIS2PLACEMENT3D({self._pt(*origine)},{self._dir(*asse_z)},{self._dir(*asse_x)})')
        return self._e(f'IFCLOCALPLACEMENT({self.p_piano},{a})')

    def _estruso(self, profilo, profondita):
        return self._e(f'IFCEXTRUDEDAREASOLID({profilo},{self.asse0},{self.z},{r(profondita)})')

    def _stile(self, classe, colore=None):
        c = tuple(colore) if colore is not None else COLORI.get(classe, (0.7, 0.7, 0.7))
        chiave = tuple(round(v, 3) for v in c)
        if chiave not in self.stili:
            rgb = self._e('IFCCOLOURRGB($,%s,%s,%s)' % tuple(r(v) for v in chiave))
            ombra = self._e(f'IFCSURFACESTYLESHADING({rgb},0.)')
            self.stili[chiave] = self._e(f"IFCSURFACESTYLE($,.BOTH.,({ombra}))")
        return self.stili[chiave]

    def _elemento(self, classe, nome, posa, solido, tipo_rappr, predefinito, quantita=None, nome_qto=None,
                  proprieta=None, colore=None):
        self._e(f'IFCSTYLEDITEM({solido},({self._stile(classe, colore)}),$)')
        rappr = self._e(f"IFCSHAPEREPRESENTATION({self.corpo},'Body',{t(tipo_rappr)},({solido}))")
        forma = self._e(f'IFCPRODUCTDEFINITIONSHAPE($,$,({rappr}))')
        el = self._e(f"{classe}('{guid()}',$,{t(nome)},$,$,{posa},{forma},$,.{predefinito}.)")
        if quantita:
            q = []
            for n, (tipo, v) in quantita.items():
                q.append(self._e(f'IFCQUANTITY{tipo}({t(n)},$,$,{r(v)},$)'))
            qto = self._e(f"IFCELEMENTQUANTITY('{guid()}',$,{t(nome_qto)},$,$,({','.join(q)}))")
            self._e(f"IFCRELDEFINESBYPROPERTIES('{guid()}',$,$,$,({el}),{qto})")
        if proprieta:
            p = [self._e(f'IFCPROPERTYSINGLEVALUE({t(n)},$,{valore(v)},$)') for n, v in proprieta.items()]
            pset = self._e(f"IFCPROPERTYSET('{guid()}',$,'Pset_Rilievo',$,({','.join(p)}))")
            self._e(f"IFCRELDEFINESBYPROPERTIES('{guid()}',$,$,$,({el}),{pset})")
        self.elementi.append(el)
        return el

    def _rettangolo(self, lx, ly, cx=0.0, cy=0.0):
        pos = self._e(f'IFCAXIS2PLACEMENT2D({self._e("IFCCARTESIANPOINT((%s,%s))" % (r(cx), r(cy)))},$)')
        return self._e(f'IFCRECTANGLEPROFILEDEF(.AREA.,$,{pos},{r(lx)},{r(ly)})')

    def _cerchio(self, raggio, spessore=None):
        pos = self._e(f'IFCAXIS2PLACEMENT2D({self._e("IFCCARTESIANPOINT((0.,0.))")},$)')
        if spessore:
            return self._e(f'IFCCIRCLEHOLLOWPROFILEDEF(.AREA.,$,{pos},{r(raggio)},{r(spessore)})')
        return self._e(f'IFCCIRCLEPROFILEDEF(.AREA.,$,{pos},{r(raggio)})')

    @staticmethod
    def _assi(p0, p1):
        """Asse z lungo p0 -> p1 e un asse x perpendicolare (orizzontale se possibile)."""
        d = np.asarray(p1, float) - np.asarray(p0, float)
        lun = float(np.linalg.norm(d))
        z = d / max(lun, 1e-9)
        x = np.cross([0, 0, 1], z)
        if np.linalg.norm(x) < 1e-6:
            x = np.array([1.0, 0, 0])
        x /= np.linalg.norm(x)
        return z, x, lun

    # --- elementi ---
    def parete(self, nome, p0, direzione, lunghezza, spessore, base, altezza, proprieta=None, colore=None):
        """Parete con l'asse da p0 (x, y) lungo direzione (dx, dy), base alla quota base."""
        d = np.array([direzione[0], direzione[1], 0.0])
        d /= np.linalg.norm(d)
        posa = self._posa((p0[0], p0[1], base), (0, 0, 1), d)
        solido = self._estruso(self._rettangolo(lunghezza, spessore, lunghezza / 2, 0), altezza)
        q = {'Length': ('LENGTH', lunghezza), 'Width': ('LENGTH', spessore), 'Height': ('LENGTH', altezza),
             'GrossSideArea': ('AREA', lunghezza * altezza), 'GrossVolume': ('VOLUME', lunghezza * spessore * altezza)}
        return self._elemento('IFCWALL', nome, posa, solido, 'SweptSolid', 'STANDARD', q, 'Qto_WallBaseQuantities',
                              proprieta, colore)

    def solaio(self, nome, contorno, quota_sopra, spessore, proprieta=None, colore=None):
        """Solaio (o pavimento) col contorno [(x, y), ...] e la faccia superiore a quota_sopra."""
        pts = [self._e('IFCCARTESIANPOINT((%s,%s))' % (r(x), r(y))) for x, y in contorno]
        linea = self._e('IFCPOLYLINE((%s))' % ','.join(pts + [pts[0]]))
        profilo = self._e(f'IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,{linea})')
        posa = self._posa((0, 0, quota_sopra - spessore))
        solido = self._estruso(profilo, spessore)
        c = np.asarray(contorno, float)
        area = 0.5 * abs(float(np.dot(c[:, 0], np.roll(c[:, 1], 1)) - np.dot(c[:, 1], np.roll(c[:, 0], 1))))
        q = {'Depth': ('LENGTH', spessore), 'GrossArea': ('AREA', area), 'GrossVolume': ('VOLUME', area * spessore)}
        return self._elemento('IFCSLAB', nome, posa, solido, 'SweptSolid', 'FLOOR', q, 'Qto_SlabBaseQuantities',
                              proprieta, colore)

    def pilastro(self, nome, centro, base, altezza, lati=None, raggio=None, direzione=(1, 0), proprieta=None, colore=None):
        posa = self._posa((centro[0], centro[1], base), (0, 0, 1), (direzione[0], direzione[1], 0))
        if raggio:
            profilo, area = self._cerchio(raggio), np.pi * raggio ** 2
        else:
            profilo, area = self._rettangolo(lati[0], lati[1]), lati[0] * lati[1]
        q = {'Length': ('LENGTH', altezza), 'CrossSectionArea': ('AREA', area), 'GrossVolume': ('VOLUME', area * altezza)}
        return self._elemento('IFCCOLUMN', nome, posa, self._estruso(profilo, altezza), 'SweptSolid', 'COLUMN', q,
                              'Qto_ColumnBaseQuantities', proprieta, colore)

    def trave(self, nome, p0, p1, larghezza, altezza_sezione, proprieta=None, colore=None):
        z, x, lun = self._assi(p0, p1)
        posa = self._posa(p0, z, x)
        q = {'Length': ('LENGTH', lun), 'CrossSectionArea': ('AREA', larghezza * altezza_sezione),
             'GrossVolume': ('VOLUME', lun * larghezza * altezza_sezione)}
        return self._elemento('IFCBEAM', nome, posa, self._estruso(self._rettangolo(larghezza, altezza_sezione), lun),
                              'SweptSolid', 'BEAM', q, 'Qto_BeamBaseQuantities', proprieta, colore)

    def tubo(self, nome, p0, p1, diametro, spessore=None, proprieta=None, colore=None):
        z, x, lun = self._assi(p0, p1)
        posa = self._posa(p0, z, x)
        q = {'Length': ('LENGTH', lun), 'OuterSurfaceArea': ('AREA', np.pi * diametro * lun)}
        return self._elemento('IFCPIPESEGMENT', nome, posa, self._estruso(self._cerchio(diametro / 2, spessore), lun),
                              'SweptSolid', 'RIGIDSEGMENT', q, 'Qto_PipeSegmentBaseQuantities', proprieta, colore)

    def serbatoio(self, nome, centro_base, raggio, altezza, proprieta=None, colore=None):
        posa = self._posa(centro_base)
        q = {'NominalCapacity': ('VOLUME', np.pi * raggio ** 2 * altezza)}
        return self._elemento('IFCTANK', nome, posa, self._estruso(self._cerchio(raggio), altezza), 'SweptSolid',
                              'STORAGE', q, 'Qto_TankBaseQuantities', proprieta, colore)

    def profilo_estruso(self, nome, punti2d, origine, direzione, lunghezza, su=(0, 0, 1), proprieta=None,
                        colore=None, trasparente=False):
        """Sezione chiusa qualsiasi (punti2d nel piano perpendicolare a direzione: x lungo su x direzione, y lungo
        su) estrusa per lunghezza lungo direzione: per esempio la sagoma di progetto di una galleria."""
        dz = np.asarray(direzione, float)
        dz /= np.linalg.norm(dz)
        dy = np.asarray(su, float)
        dx = np.cross(dy, dz)
        dx /= np.linalg.norm(dx)
        pts = [self._e('IFCCARTESIANPOINT((%s,%s))' % (r(x), r(y))) for x, y in punti2d]
        linea = self._e('IFCPOLYLINE((%s))' % ','.join(pts + [pts[0]]))
        profilo = self._e(f'IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,{linea})')
        posa = self._posa(origine, dz, dx)
        solido = self._estruso(profilo, lunghezza)
        if trasparente:
            c = tuple(colore) if colore is not None else (0.8, 0.3, 0.3)
            rgb = self._e('IFCCOLOURRGB($,%s,%s,%s)' % tuple(r(v) for v in c))
            ombra = self._e(f'IFCSURFACESTYLESHADING({rgb},0.7)')
            stile = self._e(f"IFCSURFACESTYLE($,.BOTH.,({ombra}))")
            self._e(f'IFCSTYLEDITEM({solido},({stile}),$)')
            rappr = self._e(f"IFCSHAPEREPRESENTATION({self.corpo},'Body','SweptSolid',({solido}))")
            forma = self._e(f'IFCPRODUCTDEFINITIONSHAPE($,$,({rappr}))')
            el = self._e(f"IFCBUILDINGELEMENTPROXY('{guid()}',$,{t(nome)},$,$,{posa},{forma},$,.NOTDEFINED.)")
            if proprieta:
                p = [self._e(f'IFCPROPERTYSINGLEVALUE({t(n)},$,{valore(v)},$)') for n, v in proprieta.items()]
                pset = self._e(f"IFCPROPERTYSET('{guid()}',$,'Pset_Rilievo',$,({','.join(p)}))")
                self._e(f"IFCRELDEFINESBYPROPERTIES('{guid()}',$,$,$,({el}),{pset})")
            self.elementi.append(el)
            return el
        return self._elemento('IFCBUILDINGELEMENTPROXY', nome, posa, solido, 'SweptSolid', 'NOTDEFINED', None, None,
                              proprieta, colore)

    def generico(self, nome, vertici, triangoli, proprieta=None, colore=None):
        """Cio' che non e' una forma semplice: superficie a triangoli (coordinate del mondo)."""
        v = np.asarray(vertici, float)
        lista = self._e('IFCCARTESIANPOINTLIST3D((%s))' % ','.join(
            '(%s,%s,%s)' % (r(a), r(b), r(c)) for a, b, c in v))
        facce = ','.join('(%d,%d,%d)' % (a + 1, b + 1, c + 1) for a, b, c in np.asarray(triangoli, int))
        solido = self._e(f'IFCTRIANGULATEDFACESET({lista},$,$,({facce}),$)')
        return self._elemento('IFCBUILDINGELEMENTPROXY', nome, self._posa((0, 0, 0)), solido, 'Tessellation',
                              'NOTDEFINED', None, None, proprieta, colore)

    def salva(self, percorso, nome_file='modello.ifc'):
        self._e(f"IFCRELCONTAINEDINSPATIALSTRUCTURE('{guid()}',$,$,$,({','.join(self.elementi)}),{self.piano})")
        ora = datetime.datetime.now().strftime('%Y-%m-%dT%H:%M:%S')
        with open(percorso, 'w', encoding='ascii') as f:
            f.write('ISO-10303-21;\nHEADER;\n'
                    "FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');\n"
                    f"FILE_NAME({t(nome_file)},'{ora}',(''),(''),'rilievo.py','rilievo.py','');\n"
                    "FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n")
            for i, riga in enumerate(self.righe, 1):
                f.write(f'#{i}={riga};\n')
            f.write('ENDSEC;\nEND-ISO-10303-21;\n')
        return len(self.righe)
