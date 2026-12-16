#!/usr/bin/env python3
"""WEBCAM SIMULATA (15 dicembre 2026, fase 1 di PIANO_DRONE_PC.md: "il drone raccoglie, il PC produce").

La telecamera di Gazebo da' immagini grezze (2560 x 1440 RGB a 30 fps, 11 MB l'una); la webcam TOALLIN del
drone vero da' JPEG (MJPEG), che cattura_webcam.py pubblica come arrivano (sensor_msgs/CompressedImage).
Questo nodo comprime in JPEG le immagini della simulazione e le ripubblica come la webcam vera, con la stessa
marca temporale. Con BAG_COMPLETO=1 (run_multi_exploration.sh) registratore della mappa, riconoscimento degli
oggetti e registrazione del volo usano queste foto, come farebbero sul drone, e dal_volo.sh rifa' tutto sul PC
partendo dalla registrazione.

Qualita' 92: quella con cui registra_mappa.py comprimeva le foto grezze della simulazione, quindi le foto
salvate restano quelle di prima. Comprimono --fili thread (PIL rilascia il GIL mentre comprime: una foto
2560 x 1440 costa ~25 ms); le foto escono nell'ordine in cui sono arrivate. Se la compressione resta indietro
di piu' di --arretrate foto si scarta la piu' vecchia in attesa e lo si conta (la webcam vera non aspetta).
Le marche temporali sono quelle della telecamera: il nodo non ha bisogno dell'orologio simulato.

Uso (con ROS caricato): comprimi_camera.py --ingresso /drone_1/camera/image
                        --uscita /drone_1/camera/image/compressed [--qualita 92] [--fili 4]
"""
import argparse
import io
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import rclpy
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

# codifica ROS -> (modo PIL, modo dei byte grezzi)
MODI = {'rgb8': ('RGB', 'RGB'), 'bgr8': ('RGB', 'BGR'), 'mono8': ('L', 'L')}


def comprimi(m, qualita):
    """JPEG di un sensor_msgs/Image (rgb8, bgr8, mono8); None se il formato non e' gestito."""
    if m.encoding not in MODI or m.width == 0:
        return None
    modo, grezzo = MODI[m.encoding]
    im = PILImage.frombuffer(modo, (m.width, m.height), memoryview(m.data), 'raw', grezzo, m.step, 1)
    buf = io.BytesIO()
    im.save(buf, format='JPEG', quality=qualita)
    return buf.getvalue()


class Compressore(Node):
    def __init__(self, a):
        super().__init__('comprimi_camera')
        self.a = a
        self.fili = ThreadPoolExecutor(max_workers=a.fili)
        self.coda = deque()               # (intestazione, futuro) nell'ordine di arrivo
        self.conti = {'ricevute': 0, 'pubblicate': 0, 'scartate': 0, 'formato': 0}
        aff = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(CompressedImage, a.uscita, aff)
        self.create_subscription(Image, a.ingresso, self.su_foto, aff)
        self.create_timer(0.005, self.pubblica)
        self.create_timer(10.0, self.resoconto)
        self.get_logger().info(f'{a.ingresso} -> {a.uscita} (JPEG qualita\' {a.qualita}, {a.fili} fili)')

    def su_foto(self, m):
        self.conti['ricevute'] += 1
        if len(self.coda) >= self.a.arretrate:
            _, vecchio = self.coda.popleft()
            vecchio.cancel()
            self.conti['scartate'] += 1
        self.coda.append((m.header, self.fili.submit(comprimi, m, self.a.qualita)))

    def pubblica(self):
        while self.coda and self.coda[0][1].done():
            intestazione, futuro = self.coda.popleft()
            if futuro.cancelled():
                continue
            jpeg = futuro.result()
            if jpeg is None:
                self.conti['formato'] += 1
                continue
            c = CompressedImage()
            c.header = intestazione
            c.format = 'jpeg'
            c.data = jpeg
            self.pub.publish(c)
            self.conti['pubblicate'] += 1

    def resoconto(self):
        self.get_logger().info('foto ricevute {ricevute}, pubblicate {pubblicate}, scartate perche\' in '
                               'ritardo {scartate}, formato non gestito {formato}'.format(**self.conti))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ingresso', default='/drone_1/camera/image')
    ap.add_argument('--uscita', default='/drone_1/camera/image/compressed')
    ap.add_argument('--qualita', type=int, default=92)
    ap.add_argument('--fili', type=int, default=4)
    ap.add_argument('--arretrate', type=int, default=30, help='foto in attesa oltre le quali si scarta la piu\' vecchia')
    a = ap.parse_args()
    rclpy.init()
    nodo = Compressore(a)
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    nodo.resoconto()
    nodo.fili.shutdown(wait=False, cancel_futures=True)
    nodo.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
