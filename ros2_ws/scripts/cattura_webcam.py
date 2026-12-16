#!/usr/bin/env python3
"""WEBCAM DEL DRONE VERO A PIENA RISOLUZIONE (14 dicembre 2026, richiesta dell'utente: "utilizza la
risoluzione massima ... ha una frequenza di 30 fps, utilizzali tutti").

La TOALLIN 2K montata dritta manda 2560x1440 a 30 fps solo in MJPEG: in USB 2.0 il formato non
compresso (YUYV) a quella risoluzione fa pochi fotogrammi al secondo, e cam2image (OpenCV) sceglie
YUYV prima di MJPEG. Qui ffmpeg legge l'MJPEG del dispositivo V4L2 e lo passa SENZA decodificarlo:
ogni fotogramma JPEG diventa un sensor_msgs/CompressedImage (format "jpeg") su --topic, marcato con
l'ora d'arrivo meno --ritardo. Chi lo usa decodifica solo cio' che gli serve: registra_mappa.py
--compresso salva i JPEG come sono (niente ricompressione), rileva_oggetti.py --compresso li decodifica
gia' ridotti (draft di Pillow, 2560x1440 -> 640x360 nella trasformata).

TELECAMERA A INFRAROSSI (--ir_dev, facoltativa): le webcam "Windows Hello" come la TOALLIN hanno una
seconda telecamera nel vicino infrarosso, monocromatica e a bassa risoluzione, con un illuminatore a LED
per il riconoscimento del viso a meno di un metro. Su Linux compare come un altro /dev/videoN in formato
GREY e l'illuminatore di solito resta SPENTO (lo accende linux-enable-ir-emitter): all'aperto basta il
vicino infrarosso del sole, al chiuso senza illuminatore e' buia. Si pubblica come sensor_msgs/Image mono8
su --ir_topic; registra_mappa.py la salva accanto alle foto a colori (--ir), gemello_digitale.py la usa
dove le foto a colori sono troppo scure. NON PROVATA sulla webcam vera (14 dicembre 2026): formato,
risoluzione e dispositivo vanno letti prima con
    v4l2-ctl --list-devices
    v4l2-ctl -d /dev/video0 --list-formats-ext      (MJPG 2560x1440 30 fps?)
    v4l2-ctl -d /dev/video2 --list-formats-ext      (GREY 640x360?)
e una prova a terra: cattura_webcam.py --prova 60 salva 60 fotogrammi (e 60 a infrarossi) in --cartella.

Uso: cattura_webcam.py [--dev /dev/video0] [--larghezza 2560] [--altezza 1440] [--hz 30]
                       [--ir_dev /dev/video2 --ir_larghezza 640 --ir_altezza 360]
"""
import argparse
import io
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

INIZIO, FINE = b'\xff\xd8', b'\xff\xd9'


def comando_ffmpeg(dev, formato, w, h, hz, uscita, filtro=None, finta=False):
    c = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin']
    if finta:      # prova senza webcam: immagine di prova di ffmpeg, compressa come farebbe la webcam
        c += ['-re', '-f', 'lavfi', '-i', f'testsrc2=size={w}x{h}:rate={hz}']
    else:
        c += ['-f', 'v4l2', '-input_format', formato, '-video_size', f'{w}x{h}', '-framerate', str(hz), '-i', dev]
    if uscita == 'jpeg':
        c += (['-c:v', 'mjpeg', '-q:v', '4'] if finta else ['-c:v', 'copy'] + (['-bsf:v', filtro] if filtro else [])) \
            + ['-f', 'mjpeg', 'pipe:1']
    else:
        c += ['-f', 'rawvideo', '-pix_fmt', 'gray', 'pipe:1']
    return c


class Cattura(Node):
    def __init__(self, a):
        super().__init__('cattura_webcam')
        self.a = a
        qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(CompressedImage, a.topic, qos)
        self.pub_ir = self.create_publisher(Image, a.ir_topic, qos) if a.ir_dev else None
        self.fine = False
        self.conti = {'rgb': 0, 'ir': 0}
        self.processi = []
        self.salvati = {'rgb': 0, 'ir': 0}
        if a.prova:
            os.makedirs(a.cartella, exist_ok=True)

    def ora(self):
        return self.get_clock().now()

    def marca(self, msg):
        t = self.ora().nanoseconds * 1e-9 - self.a.ritardo
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int((t - int(t)) * 1e9)

    def avvia(self, comando):
        p = subprocess.Popen(comando, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        self.processi.append(p)
        threading.Thread(target=self._errori, args=(p,), daemon=True).start()
        return p

    def _errori(self, p):
        for riga in iter(p.stderr.readline, b''):
            self.get_logger().warning('[cattura_webcam] ffmpeg: ' + riga.decode(errors='replace').strip())

    def leggi_jpeg(self):
        """Fotogrammi MJPEG uno dopo l'altro (SOI ... EOI) dalla pipe di ffmpeg; ffmpeg che si ferma
        (webcam staccata e riattaccata) si riavvia."""
        a = self.a
        filtro = None
        while not self.fine:
            p = self.avvia(comando_ffmpeg(a.dev, 'mjpeg', a.larghezza, a.altezza, a.hz, 'jpeg', filtro, a.finta))
            buf, controllato, riparti = b'', False, False
            while not self.fine and not riparti:
                pezzo = p.stdout.read(1 << 20)
                if not pezzo:
                    break
                buf += pezzo
                while True:
                    i = buf.find(INIZIO)
                    if i < 0:
                        buf = buf[-1:]          # un 0xFF in fondo puo' essere meta' dell'inizio del prossimo
                        break
                    j = buf.find(FINE, i + 2)
                    if j < 0:
                        buf = buf[i:]
                        break
                    jpeg, buf = buf[i:j + 2], buf[j + 2:]
                    if not controllato:
                        controllato = True
                        # Alcune webcam UVC mandano JPEG senza tabelle di Huffman (MJPEG "AVI1"): la
                        # libjpeg di Pillow di solito usa quelle standard; se non ce la fa, le aggiunge ffmpeg
                        if not self.decodificabile(jpeg) and filtro is None:
                            self.get_logger().warning('[cattura_webcam] JPEG non decodificabile: riparto col '
                                                      'filtro mjpeg2jpeg (tabelle di Huffman)')
                            filtro, riparti = 'mjpeg2jpeg', True
                            break
                    self.pubblica_jpeg(jpeg)
            if p.poll() is None:
                p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
            if riparti or self.fine:
                continue
            self.get_logger().error(f'[cattura_webcam] ffmpeg finito ({p.returncode}): riprovo fra 2 s')
            time.sleep(2.0)

    @staticmethod
    def decodificabile(jpeg):
        try:
            from PIL import Image as PILImage
            im = PILImage.open(io.BytesIO(jpeg))
            im.draft('RGB', (im.size[0] // 8, im.size[1] // 8))
            im.load()
            return True
        except Exception:  # noqa: BLE001
            return False

    def pubblica_jpeg(self, jpeg):
        m = CompressedImage()
        self.marca(m)
        m.header.frame_id = 'telecamera'
        m.format = 'jpeg'
        m.data = jpeg
        self.pub.publish(m)
        self.conti['rgb'] += 1
        if self.a.prova and self.salvati['rgb'] < self.a.prova:
            with open(os.path.join(self.a.cartella, f'rgb_{self.salvati["rgb"]:04d}.jpg'), 'wb') as f:
                f.write(jpeg)
            self.salvati['rgb'] += 1

    def leggi_ir(self):
        a = self.a
        n = a.ir_larghezza * a.ir_altezza
        while not self.fine:
            p = self.avvia(comando_ffmpeg(a.ir_dev, 'gray', a.ir_larghezza, a.ir_altezza, a.ir_hz, 'grigio',
                                          finta=a.finta))
            while not self.fine:
                dati = b''
                while len(dati) < n:
                    pezzo = p.stdout.read(n - len(dati))
                    if not pezzo:
                        break
                    dati += pezzo
                if len(dati) < n:
                    break
                m = Image()
                self.marca(m)
                m.header.frame_id = 'telecamera_ir'
                m.width, m.height, m.step, m.encoding = a.ir_larghezza, a.ir_altezza, a.ir_larghezza, 'mono8'
                m.data = dati
                self.pub_ir.publish(m)
                self.conti['ir'] += 1
                if self.a.prova and self.salvati['ir'] < self.a.prova:
                    from PIL import Image as PILImage
                    PILImage.frombytes('L', (a.ir_larghezza, a.ir_altezza), dati).save(
                        os.path.join(self.a.cartella, f'ir_{self.salvati["ir"]:04d}.png'))
                    self.salvati['ir'] += 1
            if not self.fine:
                p.wait(timeout=2)
                self.get_logger().error(f'[cattura_webcam] ffmpeg (infrarossi) finito ({p.returncode}): '
                                        'riprovo fra 2 s')
                time.sleep(2.0)

    def ferma(self):
        self.fine = True
        for p in self.processi:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dev', default='/dev/video0')
    ap.add_argument('--larghezza', type=int, default=2560)
    ap.add_argument('--altezza', type=int, default=1440)
    ap.add_argument('--hz', type=float, default=30.0)
    ap.add_argument('--topic', default='/camera/image_raw/compressed')
    ap.add_argument('--ritardo', type=float, default=0.0,
                    help='s fra lo scatto e l\'arrivo del fotogramma (lo tolgono anche i consumatori con '
                         'cam_ritardo: tenerne uno solo)')
    ap.add_argument('--ir_dev', default='', help='telecamera a infrarossi (es. /dev/video2), vuoto = niente')
    ap.add_argument('--ir_larghezza', type=int, default=640)
    ap.add_argument('--ir_altezza', type=int, default=360)
    ap.add_argument('--ir_hz', type=float, default=30.0)
    ap.add_argument('--ir_topic', default='/camera_ir/image_raw')
    ap.add_argument('--prova', type=int, default=0, help='salva i primi N fotogrammi in --cartella (prova a terra)')
    ap.add_argument('--cartella', default='prova_webcam')
    ap.add_argument('--finta', action='store_true', help='senza webcam: immagine di prova di ffmpeg (per provare '
                                                         'il nodo e i consumatori)')
    a = ap.parse_args()
    if shutil.which('ffmpeg') is None:
        sys.exit('[cattura_webcam] ffmpeg non installato (sudo apt-get install ffmpeg v4l-utils)')
    for dev in [a.dev] + ([a.ir_dev] if a.ir_dev else []):
        if not a.finta and not os.path.exists(dev):
            sys.exit(f'[cattura_webcam] {dev} non esiste (v4l2-ctl --list-devices)')
    rclpy.init(args=['cattura_webcam'])
    nodo = Cattura(a)
    fili = [threading.Thread(target=nodo.leggi_jpeg, daemon=True)]
    if a.ir_dev:
        fili.append(threading.Thread(target=nodo.leggi_ir, daemon=True))
    for f in fili:
        f.start()

    def stop(*_):
        nodo.ferma()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    ultimo, conti0 = time.time(), dict(nodo.conti)
    try:
        while not nodo.fine and rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.5)
            if time.time() - ultimo >= 10.0:
                dt = time.time() - ultimo
                nodo.get_logger().info('[cattura_webcam] ' + ', '.join(
                    f'{k} {(nodo.conti[k] - conti0[k]) / dt:.1f} fps' for k in nodo.conti
                    if k == 'rgb' or a.ir_dev))
                ultimo, conti0 = time.time(), dict(nodo.conti)
            if a.prova and nodo.salvati['rgb'] >= a.prova and (not a.ir_dev or nodo.salvati['ir'] >= a.prova):
                print(f'[cattura_webcam] prova: {nodo.salvati} fotogrammi in {a.cartella}', flush=True)
                break
    finally:
        nodo.ferma()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
