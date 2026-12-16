"""Stack di volo per drone su PX4 (SITL + Gazebo, o drone vero).

Per ogni drone i in 1..drone_num avvia, nel namespace /drone_i:
  * i ponti verso PX4 di c2x_px4_bridge: odometria (odom_world), nuvola in terna mondo
    (map_ros/cloud), comandi offboard (position_cmd -> TrajectorySetpoint) con decollo,
    giro iniziale, filtro di sicurezza sul lidar e atterraggio (land_request);
  * senza GPS (odom_source:=lio) FAST-LIO e il ponte della stima verso EKF2;
  * in simulazione i ponti Gazebo di lidar e IMU e l'adattatore della nuvola per FAST-LIO.

IL PIANIFICATORE DI ESPLORAZIONE NON C'E' ANCORA (30 novembre 2026): C2-Explorer e' stato
tolto (ultimo stato nel tag git c2x-explorer-finale) e il nuovo, EPIC + scelta delle mete
con rete ad attenzione (PIANO_EPIC_RL.md), si aggancia nel punto segnato "PIANIFICATORE"
qui sotto. Finche' manca, parte:=missione arma, decolla, fa il giro iniziale e resta in
hovering: il ponte dei comandi tiene la quota di decollo finche' non arriva un riferimento.

Drone i = istanza PX4 SITL i-1 (namespace /px4_<i-1>, /fmu senza prefisso per i=1),
MAV_SYS_ID i, modello Gazebo "x500_mid360_<i-1>". PX4 e Gazebo li avvia
scripts/run_multi_exploration.sh.

DRONE VERO (reale:=true, scripts/run_reale_exploration.sh): lo stesso stack per un drone
solo, a tempo reale e senza nulla di Gazebo. FAST-LIO legge il driver del Livox Mid-360
(/livox/lidar, /livox/imu) con scripts/collaudo/fast_lio_mid360.yaml, e la nuvola per la
mappa e' quella di FAST-LIO stesso (vedi il ramo reale piu' sotto).
parte:=stima|missione divide lo stack in due lanci: prima stima e ponte verso PX4, poi,
dopo i controlli a terra e il consenso dell'operatore, il resto (il ponte dei comandi arma
e decolla appena parte).
parte:=rigioco (15 dicembre 2026, scripts/dal_volo.sh): sul PC, dopo il volo, la catena della
stima rigiocata dalla registrazione del volo (BAG_COMPLETO=1): adattatore, FAST-LIO, odometria e
nuvole nel mondo, con gli stessi parametri del volo; niente Gazebo, PX4 ne' pianificatore.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, TimerAction
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

import math
import os
import xml.etree.ElementTree as ET

import yaml

def _lidar_gz_topic(world: str, instance: int) -> str:
    """Gazebo's default topic for this vehicle's lidar point cloud.

    c2x_description's x500_mid360 deliberately leaves <topic> unset so that gz
    derives a name containing the spawned model name, which PX4 makes unique
    per instance ("x500_mid360_<instance>").
    """
    return (f'/world/{world}/model/x500_mid360_{instance}'
            f'/link/lidar_sensor_link/sensor/mid360/scan/points')


def _imu_gz_topic(world: str, instance: int) -> str:
    """Argomento Gazebo della IMU co-locata col lidar.

    Stessa logica del lidar: nessun <topic> esplicito nel modello, cosi' gz
    deriva un nome che contiene gia' quello del modello ed e' unico per
    velivolo. La IMU sta dentro lidar_sensor_link, quindi il percorso e'
    identico a quello della nuvola fino al nome del sensore.
    """
    return (f'/world/{world}/model/x500_mid360_{instance}'
            f'/link/lidar_sensor_link/sensor/lidar_imu/imu')


def _parse_spawn_poses(raw: str, drone_num: int):
    """Parse "x,y,z,yaw;x,y,z,yaw;..." into one (x, y, z, yaw) tuple per drone.

    These must be the same poses the vehicles were spawned at
    (PX4_GZ_MODEL_POSE). PX4 reports local position relative to each vehicle's
    own EKF origin, which sits at its spawn point, so without this every drone
    would believe it is at (0, 0, 0) and the shared world frame the exploration
    stack assumes would collapse. Missing entries default to the origin.
    """
    poses = []
    for chunk in (c for c in raw.split(';') if c.strip()):
        parts = [float(v) for v in chunk.split(',')]
        parts += [0.0] * (4 - len(parts))
        poses.append(tuple(parts[:4]))
    while len(poses) < drone_num:
        poses.append((0.0, 0.0, 0.0, 0.0))
    return poses


# NODI CRITICI: se uno di questi termina (crash, eccezione), si spegne l'intero
# stack invece di lasciarlo zoppo. Con C2-Explorer, morto il pianificatore, il server
# di traiettoria ripeteva l'ultimo punto e il drone restava in hovering per sempre;
# morto il ponte dei comandi, nessuno lo avrebbe fatto atterrare.
# Spegnendo tutto, PX4 perde il collegamento offboard e dopo COM_OF_LOSS_T
# (1 s) esegue COM_OBL_RC_ACT = 4, cioe' ATTERRA (airframe 22000).
def critico():
    return {'on_exit': Shutdown(reason='nodo critico terminato: stack spento, PX4 atterra')}


# Nodi che restano con C2X_SOLO_STIMA=1: ponti di lidar e IMU, adattatore, stimatore, ponte
# della stima verso PX4.
# OpenMP (10 dicembre 2026): di serie GNU OpenMP fa girare a vuoto i thread fra una regione parallela e
# l'altra; sul PC i tre thread del pianificatore bruciavano cosi' il 12% di un core ciascuno, e sulla
# Jetson Orin Nano (6 core) rubano CPU a FAST-LIO. Qui dormono.
AMBIENTE_OMP = {'OMP_WAIT_POLICY': 'PASSIVE'}

SOLO_STIMA = {'parameter_bridge', 'lidar_lio_adapter', 'fastlio_mapping', 'lio_to_px4_bridge'}
# parte:=stima tiene questi nodi, parte:=missione tutti gli altri, parte:=tutto (di serie)
# l'intero stack in un lancio solo.
# parte:=rigioco (scripts/dal_volo.sh) tiene solo la catena che dai dati grezzi del volo fa posa e
# nuvole nel mondo; l'orologio lo da' ros2 bag play --clock (use_sim_time resta quello del volo).
RIGIOCO = {'lidar_lio_adapter', 'fastlio_mapping', 'odometry_bridge', 'cloud_transform_bridge'}
PARTI = ('tutto', 'stima', 'missione', 'rigioco')

# Campo verticale del Mid-360, nella terna del sensore: da -7 a +52 gradi, vero e simulato
# (il modello x500_mid360 era +-50 fino al 30 novembre 2026). Lo usano il recinto virtuale e la
# diagnostica aperto/chiuso del ponte nuvole, e lo usera' il modello di visibilita' del
# pianificatore.
MID360_SU_GRADI = 52.0
MID360_GIU_GRADI = -7.0


def _montaggio_dal_modello():
    """Posizione (m) e rotazione [rollio, beccheggio, imbardata] (gradi) del lidar sul corpo,
    lette dal modello x500_mid360 (lidar_sensor_link rispetto a base_link).

    In simulazione e' l'UNICA fonte: modello, FAST-LIO (mapping.rot_iniziale) e ponti
    (lidar_offset_body, lidar_rot_body) restano d'accordo per costruzione. Il lidar e'
    inclinato di 45 gradi dal 30 novembre 2026 (PIANO_EPIC_RL.md)."""
    sdf = os.path.join(get_package_share_directory('c2x_description'),
                       'models', 'x500_mid360', 'model.sdf')
    for link in ET.parse(sdf).getroot().iter('link'):
        if link.get('name') == 'lidar_sensor_link':
            posa = link.find('pose')
            if posa is None or posa.get('relative_to', 'base_link') != 'base_link':
                break
            v = [float(x) for x in posa.text.split()]
            v += [0.0] * (6 - len(v))
            return v[:3], [math.degrees(a) for a in v[3:6]]
    raise RuntimeError(f'posa di lidar_sensor_link rispetto a base_link non trovata in {sdf}')


def _telecamera_dal_modello():
    """Centro ottico [x, y, z] (m), beccheggio verso il basso (rad), campo orizzontale (rad) e
    immagine (larghezza, altezza) della webcam del modello x500_mid360 (camera_link rispetto a
    base_link): per lo strato telecamera di EPIC (fase 3), come _montaggio_dal_modello per il lidar."""
    sdf = os.path.join(get_package_share_directory('c2x_description'),
                       'models', 'x500_mid360', 'model.sdf')
    for link in ET.parse(sdf).getroot().iter('link'):
        if link.get('name') != 'camera_link':
            continue
        posa = link.find('pose')
        hfov, w, h = link.find('.//horizontal_fov'), link.find('.//width'), link.find('.//height')
        if posa is None or posa.get('relative_to', 'base_link') != 'base_link' or hfov is None:
            break
        v = [float(x) for x in posa.text.split()] + [0.0] * 6
        return (v[:3], v[4], float(hfov.text), float(w.text) if w is not None else 640.0,
                float(h.text) if h is not None else 480.0)
    raise RuntimeError(f'posa o campo di camera_link non trovati in {sdf}')


def _telecamera_reale():
    """La webcam del drone vero, dalle misure che run_reale_exploration.sh passa nell'ambiente
    (CAMERA_POS, CAMERA_GIU in gradi, CAMERA_HFOV in gradi; misure_drone.json del collaudo) e
    l'immagine chiesta alla webcam (CAMERA_LARGHEZZA x CAMERA_ALTEZZA, di serie 640x480): lo strato
    foto ne ricava il campo verticale, che per la TOALLIN 2K in 16:9 e' 54 gradi, non 4:3."""
    pos = [float(v) for v in os.environ.get('CAMERA_POS', '0.16,0,-0.05').split(',')]
    giu = math.radians(float(os.environ.get('CAMERA_GIU', '0')))
    hfov = math.radians(float(os.environ.get('CAMERA_HFOV', '50')))
    w, h = float(os.environ.get('CAMERA_LARGHEZZA', '640')), float(os.environ.get('CAMERA_ALTEZZA', '480'))
    # CAMERA_RUOTA=90/-90: webcam in verticale, fotogrammi raddrizzati (registra_mappa.py --ruota);
    # il formato chiesto alla webcam resta orizzontale, l'immagine usata e' verticale
    if os.environ.get('CAMERA_RUOTA', '0') not in ('', '0'):
        w, h = h, w
    return pos, giu, hfov, w, h


def _parse_vettore(raw: str, nome: str):
    parti = [float(v) for v in raw.split(',') if v.strip()]
    if len(parti) != 3:
        raise RuntimeError(f'{nome} vuole "x,y,z", ricevuto "{raw}"')
    return parti


def _zona(percorso):
    """Zona da esplorare dal file di prepara_mondo.py / prepara_reale.py (parametri ROS zona.*).

    Restituisce (min, max, tempo_max) con min e max [x, y, z]; None se manca il file."""
    if not percorso:
        return None
    dati = yaml.safe_load(open(percorso)) or {}
    par = next((v['ros__parameters'] for v in dati.values()
                if isinstance(v, dict) and isinstance(v.get('ros__parameters'), dict)), {})
    try:
        lo = [float(par[f'zona.min_{a}']) for a in 'xyz']
        hi = [float(par[f'zona.max_{a}']) for a in 'xyz']
    except KeyError as e:
        raise RuntimeError(f'{percorso}: manca {e} (zona da esplorare)')
    return lo, hi, float(par.get('esplorazione.tempo_max', 0.0))


def _filtra_parte(nodi, parte):
    if parte == 'tutto':
        return nodi
    if parte == 'rigioco':      # le azioni che non sono nodi (SetParameter) restano
        return [n for n in nodi if getattr(n, 'node_executable', None) in RIGIOCO | {None}]
    tieni = parte == 'stima'
    return [n for n in nodi if (getattr(n, 'node_executable', '') in SOLO_STIMA) == tieni]


def _fast_lio_mid360_predefinito():
    # Con --symlink-install questo file e' un collegamento ai sorgenti:
    # <ws>/src/drone_bringup/launch/ -> <ws>/scripts/collaudo/fast_lio_mid360.yaml.
    # Lo script di avvio passa comunque il percorso (fast_lio_config).
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.realpath(__file__)))))
    return os.path.join(ws, 'scripts', 'collaudo', 'fast_lio_mid360.yaml')


def _parametri_da_ambiente(testo):
    """'nome=valore,nome=valore' -> dizionario di parametri ROS (bool, int, float o stringa)."""
    par = {}
    for coppia in filter(None, (c.strip() for c in testo.split(','))):
        nome, _, val = coppia.partition('=')
        if val.lower() in ('true', 'false'):
            par[nome.strip()] = val.lower() == 'true'
            continue
        for tipo in (int, float):
            try:
                par[nome.strip()] = tipo(val)
                break
            except ValueError:
                pass
        else:
            par[nome.strip()] = val
    if par:
        print(f'[esplorazione.launch] parametri di EPIC da EPIC_PARAMETRI: {par}')
    return par


def _nodi_epic(ns, drone_id, max_vel, quota_minima, max_flight_z, lidar_rot, zona, telecamera):
    """EPIC (pacchetto esploratore): pianificatore e server di traiettoria, critici tutti e due.

    Il montaggio del lidar per EPIC e' solo un beccheggio (lidar_perception.lidar_pitch): vale
    per il nostro (0, 45, 0); con rollio o imbardata si avvisa."""
    if abs(lidar_rot[0]) > 1e-6 or abs(lidar_rot[2]) > 1e-6:
        print(f'[esplorazione.launch] ATTENZIONE: EPIC usa solo il beccheggio del lidar, '
              f'rollio {lidar_rot[0]} e imbardata {lidar_rot[2]} ignorati')
    lo, hi, tempo_max = zona
    # posto (missioni in parallelo, C2X_TMP da run_multi_exploration.sh): file di lavoro suoi
    cartella_tmp = os.environ.get('C2X_TMP') or '/tmp'
    cartella_lkh = os.path.join(cartella_tmp, f'esploratore_lkh_{drone_id}')
    os.makedirs(cartella_lkh, exist_ok=True)
    config = os.path.join(get_package_share_directory('esploratore'), 'config', 'esploratore.yaml')
    return [
        Node(
            package='esploratore',
            executable='esploratore_node',
            **critico(),
            name='esploratore',
            namespace=ns,
            output='screen',
            # thread OpenMP che dormono fra una regione e l'altra, e quanti (include/esploratore/cpu.hpp)
            additional_env=AMBIENTE_OMP | {'ESPLORATORE_FILI': os.environ.get('FILI_PIANIFICATORE', '4')},
            parameters=[config, {
                'giro.periodo': float(os.environ.get('PERIODO_GIRO', 0.2)),
                # GIRO_FILO=0: giro globale nel thread del nodo come in EPIC, invece che in un
                # thread suo (FastExplorationFSM::cicloGiro), per i confronti
                'giro.filo': os.environ.get('GIRO_FILO', '1') != '0',
                'nuvola.ogni': int(os.environ.get('NUVOLA_OGNI', 1)),
                'missione.drone_id': drone_id,
                'missione.percorso_mappa': os.path.join(cartella_tmp, f'c2x_explored_map_drone{drone_id}.pcd'),
                'missione.cartella_diagnosi': cartella_tmp,
                'esplorazione.tempo_max': tempo_max,
                'exploration.tsp_dir': cartella_lkh,
                'box_num': 1,
                'box_0.down': lo,
                'box_0.up': hi,
                'lidar_perception.lidar_pitch': float(lidar_rot[1]),
                'MaxVelMag': max_vel,
                # Profilo veloce (run_multi_exploration.sh, VEL_MAX > 1): l'inclinazione massima
                # delle traiettorie segue quella di PX4 (di serie 0.35 rad = 20 gradi, esploratore.yaml).
                # 14 dicembre 2026: al massimo 0.2 rad (11.5 gradi), il valore migliore misurato per FAST-LIO a
                # 2 m/s (10 dicembre: 6.8 cm d'errore; 0.3 nessun guadagno e assetto peggiore); PX4 tiene il
                # suo tetto (PX4_TILT_MAX) per le correzioni.
                **({'MaxTiltAngle': min(0.2, math.radians(float(os.environ['PX4_TILT_MAX'])))}
                   if os.environ.get('PX4_TILT_MAX') else {}),
                # Imbardata massima (rad/s): di serie quella di esploratore.yaml; IMBARDATA_MAX la
                # cambia per le prove (la usano anche i costi dello strato telecamera).
                **({'yaw_max_vel': float(os.environ['IMBARDATA_MAX'])}
                   if os.environ.get('IMBARDATA_MAX') else {}),
                # VOLO_SUOLO (m, 9 dicembre 2026): volo a quota costante dal SUOLO, anche su rampe e
                # gradini (mappa del terreno di EPIC, LIOInterface::quotaVolo). Il ponte riceve la
                # quota del terreno (quota_terreno) e conta pavimento e tetto del riferimento dal suolo.
                # Con un pavimento non piano NON usare PAVIMENTO_PIATTO (vincolo di FAST-LIO).
                **({'volo.suolo': float(os.environ['VOLO_SUOLO'])} if os.environ.get('VOLO_SUOLO') else {}),
                # Peso del tempo d'imbardata nel giro globale (global_planning.w_yawdir), per le prove.
                **({'global_planning.w_yawdir': float(os.environ['PESO_IMBARDATA_GIRO'])}
                   if os.environ.get('PESO_IMBARDATA_GIRO') else {}),
                # Rete delle mete (fase 5): il file del pacchetto; si accende con
                # EPIC_PARAMETRI="politica.attiva=true"
                'politica.file': os.path.join(get_package_share_directory('esploratore'), 'modelli',
                                              'politica_mete.bin'),
                # OGGETTI (14 dicembre 2026, run_multi_exploration.sh): classi della missione da
                # ispezionare; rileva_oggetti.py le riconosce e il pianificatore ci gira intorno
                # (esploratore, include/epic_planner/ispezione.h)
                **({'ispezione.attiva': True} if os.environ.get('OGGETTI') else {}),
                # Altri parametri di EPIC per le prove, senza toccare esploratore.yaml:
                # EPIC_PARAMETRI="FrontierManager.update_length=25.0,foto.max_viste=8" (col punto per
                # i parametri decimali: 25 sarebbe un intero e ROS non lo darebbe a un double)
                **_parametri_da_ambiente(os.environ.get('EPIC_PARAMETRI', '')),
                'ViewpointManager.sample_pillar_max_height': max(1.2, max_flight_z - 0.2),
                # Fascia di volo per grafo e corridoi (la zona box_0 resta per le frontiere): il
                # pavimento del ponte meno 0.1 m, perche' il drone che lo insegue con lo scarto
                # di PX4 resti dentro, e il tetto del ponte. Vedi quota_minima.
                'volo.quota_min': quota_minima - 0.1,
                'volo.quota_max': max_flight_z,
                # Strato telecamera (fase 3): webcam dal modello (o dalle misure sul drone vero).
                'foto.offset': [float(v) for v in telecamera[0]],
                'foto.beccheggio': float(telecamera[1]),
                'foto.hfov': float(telecamera[2]),
                'foto.larghezza': float(telecamera[3]),
                'foto.altezza': float(telecamera[4]),
            }],
        ),
        Node(
            package='esploratore',
            executable='esploratore_traj_server',
            **critico(),
            name='esploratore_traj_server',
            namespace=ns,
            output='log',
            parameters=[{'odometry_topic': 'odom_world', 'fsm.replan_time': 0.2}],
        ),
    ]


def launch_setup(context, *args, **kwargs):
    drone_num = int(LaunchConfiguration('drone_num').perform(context))
    # Sorgente della posa: "px4" (EKF di bordo, con GPS simulato) oppure "lio"
    # (FAST-LIO su lidar+IMU, che e' cio' che funziona senza GPS).
    odom_source = LaunchConfiguration('odom_source').perform(context)
    if odom_source not in ('px4', 'lio'):
        # 'livo' (FAST-LIVO2) e' stato provato, scartato e tolto: ultimo stato nel tag
        # git c2x-explorer-finale.
        raise RuntimeError(f"odom_source:={odom_source} non valida ('px4' o 'lio')")
    world = LaunchConfiguration('world').perform(context)
    # Tetto di velocita' per il pianificatore (EPIC: MaxVelMag).
    max_vel = float(LaunchConfiguration('max_vel').perform(context))
    # Inclinazione massima di PX4 (airframe 22000: 20 gradi senza GPS; profilo veloce PX4_TILT_MAX).
    tilt_px4 = float(os.environ.get('PX4_TILT_MAX', 20.0))
    max_flight_z = float(LaunchConfiguration('max_flight_z').perform(context))
    # PAVIMENTO DI VOLO, in coordinate mondo (0 = terreno sotto la partenza): il ponte
    # non fa scendere il riferimento sotto (min_flight_z). Lo stesso valore va dato ai
    # percorsi del pianificatore: con C2-Explorer lo conosceva all'inizio solo il ponte,
    # e il pianificatore mandava il drone sotto la piattaforma del parco giochi a 0.6 m
    # (18 ottobre 2026).
    # QUOTA_MINIMA (3 dicembre 2026) per le prove: piu' in alto il lidar a 45 gradi vede piu' pareti
    # e meno pavimento (a ~1 m, imbardando veloce, FAST-LIO e' slittato in quota in cubicle_office) e
    # la webcam inquadra meglio la parte alta delle pareti.
    quota_minima = float(os.environ.get('QUOTA_MINIMA', 1.0))
    # Limiti di quota del riferimento nel ponte dei comandi. Con VOLO_SUOLO (9 dicembre 2026) contati
    # dal SUOLO: pavimento 10 cm sotto la quota voluta (nel mondo "rampe" il riferimento di EPIC restava
    # 0.2-0.3 m sotto su rampe e bordi: il ponte lo rialza di continuo), minimo 40 cm sotto, tetto 0.7 m
    # sopra. Senza, i valori assoluti di sempre.
    suolo_env = os.environ.get('VOLO_SUOLO')
    ponte_min = float(suolo_env) - 0.1 if suolo_env else quota_minima
    ponte_min_duro = float(suolo_env) - 0.4 if suolo_env else quota_minima - 0.2
    ponte_max = float(suolo_env) + 0.7 if suolo_env else max_flight_z
    # Con OGGETTI il giro d'ispezione sale fino a ispezione/rialzo (1.2 m) sopra la quota di volo per
    # vedere la cima degli oggetti (il tetto di un'auto): il tetto del ponte dal suolo sale con lui.
    if os.environ.get('OGGETTI'):
        ponte_max = float(suolo_env) + 1.3 if suolo_env else max_flight_z + 1.3
    initial_spin_rate = float(LaunchConfiguration('initial_spin_rate').perform(context))
    pianificatore = LaunchConfiguration('pianificatore').perform(context)
    if pianificatore not in ('nessuno', 'volo_prova', 'epic'):
        raise RuntimeError(f"pianificatore:={pianificatore} non valido ('nessuno', 'volo_prova' o 'epic')")
    zona = _zona(LaunchConfiguration('zona_config').perform(context))
    if pianificatore == 'epic' and zona is None:
        raise RuntimeError('pianificatore:=epic vuole zona_config:= (zona da esplorare)')
    spawn_poses = _parse_spawn_poses(
        LaunchConfiguration('spawn_poses').perform(context), drone_num)

    # Drone vero o simulazione, e quale parte dello stack (vedi la nota in testa).
    reale = LaunchConfiguration('reale').perform(context).lower() in ('1', 'true')
    recinto_virtuale = LaunchConfiguration('recinto_virtuale').perform(context).lower() in ('1', 'true')
    parte = LaunchConfiguration('parte').perform(context)
    # C2X_SOLO_STIMA=1 (collaudo in simulazione, run_multi_exploration.sh SOLO_STIMA=1) e'
    # la stessa cosa di parte:=stima.
    if os.environ.get('C2X_SOLO_STIMA') == '1':
        parte = 'stima'
    if parte not in PARTI:
        raise RuntimeError(f'parte:={parte} non valida (una fra {", ".join(PARTI)})')
    if reale:
        # Sul drone vero: un velivolo solo (driver Livox e PX4 senza namespace), e senza
        # GPS al chiuso la posa viene solo da FAST-LIO.
        if drone_num != 1:
            raise RuntimeError('reale:=true vuole drone_num:=1')
        if odom_source != 'lio':
            raise RuntimeError('reale:=true vuole odom_source:=lio (FAST-LIO)')
        fast_lio_reale = (LaunchConfiguration('fast_lio_config').perform(context)
                          or _fast_lio_mid360_predefinito())
        if not os.path.isfile(fast_lio_reale):
            raise RuntimeError(f'configurazione di FAST-LIO non trovata: {fast_lio_reale}')
        lidar_offset = _parse_vettore(LaunchConfiguration('lidar_offset').perform(context),
                                      'lidar_offset')
        lidar_rot = _parse_vettore(LaunchConfiguration('lidar_rot').perform(context), 'lidar_rot')
    else:
        lidar_offset, lidar_rot = _montaggio_dal_modello()
    # Montaggio del lidar sul corpo per i ponti che passano fra terna del sensore e del corpo
    # (c2x_px4_bridge/montaggio_lidar.hpp).
    montaggio = {'lidar_offset_body': lidar_offset, 'lidar_rot_body': lidar_rot}

    # TUTTO LO STACK A TEMPO SIMULATO (sciame, ottobre 2026). Fino a qui solo FAST-LIO
    # usava il tempo di Gazebo e il resto l'orologio di parete: con un drone il Jetson
    # tiene la simulazione a RTF 0.85-0.9 e lo scarto si notava poco, con tre droni
    # scende sotto 0.4 e traiettorie, tetti di tempo e ripianificazioni scorrevano 2-3
    # volte piu' in fretta della fisica (il riferimento scappava avanti al drone, il
    # tetto di 1200 s di esplorazione ne valeva ~400 di volo). LEGGIMI lo segnava come
    # "da sistemare prima di riprendere il multi-drone". A tempo simulato lo stack vede
    # il mondo come lo vedrebbe in volo vero, qualunque sia il RTF: con tre droni su un
    # solo Jetson e' come dare a ogni drone il proprio calcolatore, come nella realta'.
    # I timer restano a parete (create_wall_timer): ticchettano piu' spesso per secondo
    # simulato, e i tetti di tempo di calcolo (ricerca, ottimizzatore) restano di CPU.
    # tempo_sim:=false torna al comportamento di prima. Sul drone vero non c'e' un
    # orologio simulato: tutto gira a tempo reale.
    tempo_sim = (not reale and
                 LaunchConfiguration('tempo_sim').perform(context).lower() in ('1', 'true'))
    nodes = [
        *([SetParameter(name='use_sim_time', value=True)] if tempo_sim else []),
        # OROLOGIO DELLA SIMULAZIONE verso ROS: serve a FAST-LIO (lidar e IMU sono
        # marcati col tempo di Gazebo) e, con tempo_sim, a tutto lo stack. Il ponte
        # stesso resta sull'orologio di parete: e' lui a pubblicare /clock.
        *([] if reale else [Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            output='log',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            parameters=[{'use_sim_time': False}],
        )]),
    ]

    # Ritardo di avvio per drone: i nodi del drone N partono N*stagger secondi
    # dopo gli altri.
    #
    # In ROS2 i nodi si trovano fra loro per scoperta dinamica: si annunciano
    # sulla rete e devono accoppiarsi a due a due. Facendone partire una
    # trentina nello stesso istante l'annuncio diventa un'ondata, e sotto carico
    # qualche coppia non si forma: circa una run su tre partiva con un drone che
    # non riceveva MAI l'odometria, mentre gli altri due volavano - con le tre
    # istanze PX4 tutte sane e tutti i ponti avviati. Scaglionare distribuisce
    # gli annunci nel tempo invece di concentrarli.
    stagger = float(LaunchConfiguration('startup_stagger').perform(context))
    nodes = _filtra_parte(nodes, parte)

    for drone_id in range(1, drone_num + 1):
        ns = f'/drone_{drone_id}'
        instance = drone_id - 1
        drone_nodes = []
        # PX4 leaves instance 0 unnamespaced and prefixes the rest with
        # /px4_<instance> (ROMFS/px4fmu_common/init.d-posix/rcS).
        px4_ns = '' if instance == 0 else f'/px4_{instance}'
        sx, sy, sz, syaw = spawn_poses[drone_id - 1]
        spawn_params = {'spawn_x': sx, 'spawn_y': sy, 'spawn_z': sz, 'spawn_yaw': syaw}

        if odom_source == 'lio':
            # PROVATO E SCARTATO: pianificatore rallentato a 0.25 m/s in volo
            # cieco (con MPC_XY_VEL_MAX a 0.5). Su 4 run e' risultato PEGGIORE:
            # errore di posizione da 0.470 a 0.753 m, latenza da 0.309 a 0.434 s.
            # Il motivo e' che non ha rallentato il drone: velocita' vera 1.1-1.5
            # m/s con un piano da 0.25, perche' la velocita' la detta l'errore di
            # stima inseguito dal controllore, non il piano. Ha solo cambiato la
            # traiettoria, peggiorandola.
            # FAST-LIO gira a TEMPO DI SIMULAZIONE, perche' lidar e IMU sono
            # entrambi marcati da Gazebo. Il rientro all'orologio di parete
            # avviene in odometry_bridge, in un punto solo.
            if reale:
                # DRONE VERO: FAST-LIO sul driver del Mid-360 (CustomMsg su /livox/lidar,
                # IMU interna su /livox/imu: lo dice fast_lio_mid360.yaml), a tempo reale.
                # La nuvola per la mappa e per il filtro di sicurezza del ponte dei comandi
                # e' la scansione di FAST-LIO in terna corpo (/cloud_registered_body): il
                # driver pubblica CustomMsg, che cloud_transform_bridge non legge, e quella
                # nuvola e' gia' raddrizzata dal moto e marcata con lo STESSO istante della
                # stima (lidar_end_time), cioe' la coppia nuvola-posa che
                # cloud_transform_bridge cerca. E' sottocampionata come l'ingresso di
                # FAST-LIO (point_filter_num 3, punti oltre blind 0.5 m).
                drone_nodes.append(Node(
                    package='fast_lio',
                    executable='fastlio_mapping',
                    **critico(),
                    name='fast_lio',
                    namespace=ns,
                    additional_env=AMBIENTE_OMP,
                    output='log',
                    parameters=[
                        fast_lio_reale,
                        {'use_sim_time': False,
                         'publish.scan_publish_en': True,
                         'publish.scan_bodyframe_pub_en': True,
                         # Terna del mondo = corpo all'avvio (vedi IMU_Processing.hpp), SOLO
                         # col lidar ruotato: presuppone il drone in piano al decollo, e su un
                         # terreno in pendenza scambierebbe la pendenza per deriva
                         # dell'accelerometro. Col Mid-360 dritto FAST-LIO resta come prima.
                         **({'mapping.rot_iniziale': lidar_rot} if any(lidar_rot) else {})},
                    ],
                    remappings=[('/Odometry', f'{ns}/lio/odometry'),
                                ('/cloud_registered', f'{ns}/lio/cloud'),
                                ('/cloud_registered_body', f'{ns}/lidar/points'),
                                ('/path', f'{ns}/lio/path'),
                                ('/lio_salute', f'{ns}/lio/salute')],
                ))
            else:
                drone_nodes.append(Node(
                    package='fast_lio',
                    executable='fastlio_mapping',
                    **critico(),
                    name='fast_lio',
                    namespace=ns,
                    additional_env=AMBIENTE_OMP,
                    output='log',
                    parameters=[
                        os.path.join(get_package_share_directory('fast_lio'),
                                     'config', 'c2x_sim.yaml'),
                        {'use_sim_time': True,
                         'common.lid_topic': f'{ns}/lidar/points_lio',
                         'common.imu_topic': f'{ns}/lidar/imu',
                         # IMU inclinata col lidar: terna del mondo = corpo all'avvio (nota 4
                         # in c2x_sim.yaml)
                         'mapping.rot_iniziale': lidar_rot,
                         # PAVIMENTO_PIATTO=1 (9 dicembre 2026, SOLO AL CHIUSO): vincolo del
                         # pavimento piatto (nota 5 in c2x_sim.yaml). La quota del pavimento nella
                         # terna di FAST-LIO (origine = sensore alla partenza) e' meno la quota del
                         # corpo appoggiato (partenza) piu' quella del lidar sul corpo (modello).
                         # Col vincolo anche mappa e scansione a 0.15 m invece di 0.2 (nota 6 in
                         # c2x_sim.yaml): senza vincolo 0.15 faceva derivare la quota.
                         **({'mapping.pavimento_piatto': True,
                             'mapping.pavimento_quota': -(spawn_poses[drone_id - 1][2] + lidar_offset[2]),
                             'filter_size_surf': 0.15, 'filter_size_map': 0.15}
                            if os.environ.get('PAVIMENTO_PIATTO') == '1' else {}),
                         # Prove senza toccare c2x_sim.yaml:
                         # FASTLIO_PARAMETRI="mapping.acc_cov=0.01,point_filter_num=1"
                         **_parametri_da_ambiente(os.environ.get('FASTLIO_PARAMETRI', ''))},
                    ],
                    remappings=[('/Odometry', f'{ns}/lio/odometry'),
                                ('/cloud_registered', f'{ns}/lio/cloud'),
                                ('/path', f'{ns}/lio/path'),
                                ('/lio_salute', f'{ns}/lio/salute')],
                ))
            # La stessa stima va anche DENTRO l'autopilota come visione esterna:
            # e' cio' che permette a EKF2 di funzionare con EKF2_GPS_CTRL a zero.
            # Si passa l'odometria di FAST-LIO senza lo scostamento di spawn, la cui
            # origine coincide con l'origine locale di EKF2 (entrambe la posa di
            # partenza), portata dal sensore al corpo (montaggio).
            drone_nodes.append(Node(
                package='c2x_px4_bridge',
                executable='lio_to_px4_bridge',
                **critico(),
                name='lio_to_px4_bridge',
                namespace=ns,
                output='log',
                # Salute della stima (punti agganciati da FAST-LIO, vedi il ponte):
                # SALUTE_MIN_AGGANCIATI=0 disattiva l'atterraggio per stima degradata. Di serie
                # 500 col lidar in piano, 250 col lidar inclinato (1 dicembre 2026): davanti e
                # inclinato vede soprattutto avanti-in-basso, e entrando in una zona nuova (un
                # angolo di cubicle_office) gli agganciati scendevano a 450-490 con la stima giusta
                # (errore 6-8 cm): due atterraggi d'emergenza falsi. Il guasto vero misurato (parco
                # col cielo, ottobre 2026) stava a 141. Da rimisurare sul drone vero inclinato.
                parameters=[dict(montaggio, px4_ns=px4_ns, lio_topic=f'{ns}/lio/odometry',
                                 salute_topic=f'{ns}/lio/salute',
                                 salute_min_agganciati=float(os.environ.get(
                                     'SALUTE_MIN_AGGANCIATI',
                                     250 if any(abs(a) > 1e-6 for a in lidar_rot) else 500)))],
            ))

        # Sensori simulati: nuvola e IMU del lidar da Gazebo, piu' l'adattatore che prepara
        # la nuvola per FAST-LIO. Sul drone vero ci sono il driver Livox e FAST-LIO (sopra).
        if not reale:
            drone_nodes += [
                Node(
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    name=f'lidar_bridge_{drone_id}',
                    output='log',
                    arguments=[
                        _lidar_gz_topic(world, instance) +
                        '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                    ],
                    remappings=[(_lidar_gz_topic(world, instance), f'{ns}/lidar/points')],
                ),
                Node(
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    name=f'imu_bridge_{drone_id}',
                    output='log',
                    arguments=[
                        _imu_gz_topic(world, instance) + '@sensor_msgs/msg/Imu[gz.msgs.IMU',
                    ],
                    remappings=[(_imu_gz_topic(world, instance), f'{ns}/lidar/imu')],
                ),
                Node(
                    package='c2x_px4_bridge',
                    executable='lidar_lio_adapter',
                    name='lidar_lio_adapter',
                    namespace=ns,
                    output='log',
                    # Copia la nuvola con i suoi istanti: nessun orologio. drone_id/drone_num:
                    # toglie i compagni dalla nuvola di FAST-LIO (vedi l'adattatore).
                    parameters=[dict(montaggio, use_sim_time=False, drone_id=drone_id,
                                     drone_num=drone_num)],
                ),
            ]
        drone_nodes += [
            Node(
                package='c2x_px4_bridge',
                executable='odometry_bridge',
                **critico(),
                name='odometry_bridge',
                namespace=ns,
                output='log',
                parameters=[dict(spawn_params, **montaggio, px4_ns=px4_ns,
                                 odom_source=odom_source,
                                 lio_topic=f'{ns}/lio/odometry')],
            ),
            Node(
                package='c2x_px4_bridge',
                executable='cloud_transform_bridge',
                name='cloud_transform_bridge',
                namespace=ns,
                output='log',
                # Senza GPS ogni nuvola viene posata con la posa di FAST-LIO della
                # STESSA scansione (vedi cloud_transform_bridge.cpp); col GPS la
                # posa di PX4 viene interpolata all'istante della scansione.
                # Sul drone vero la nuvola e' in terna corpo di FAST-LIO, cioe' dell'IMU del
                # Mid-360: lidar_offset e' dove sta rispetto al punto di riferimento del drone
                # (quello a spawn_z da terra), in x avanti, y sinistra, z su, e lidar_rot come
                # e' ruotato. In simulazione li dice il modello x500_mid360.
                # drone_id/drone_num: toglie dalla nuvola i punti sui compagni (vedi
                # peer_filter_radius nel ponte), che altrimenti finiscono in mappa.
                # recinto_virtuale (campo aperto): punti virtuali nelle direzioni senza
                # ritorni, per liberare lo spazio dove il lidar guarda il cielo (vedi il ponte).
                # Campo verticale del sensore (nella sua terna): Mid-360, vero e simulato.
                parameters=[dict(spawn_params, **montaggio, drone_id=drone_id,
                                 drone_num=drone_num,
                                 lio_topic=(f'{ns}/lio/odometry' if odom_source == 'lio' else ''),
                                 lidar_fov_giu=MID360_GIU_GRADI, lidar_fov_su=MID360_SU_GRADI,
                                 **({'recinto_virtuale': True} if recinto_virtuale else {}))],
            ),
            Node(
                package='c2x_px4_bridge',
                executable='position_command_bridge',
                **critico(),
                name='position_command_bridge',
                namespace=ns,
                output='log',
                # MAV_SYS_ID of SITL instance i is i+1, so drone_id doubles as
                # the target system id.
                # drone_id also feeds the inter-drone separation layer: it needs
                # to know which DroneState is its own, and which side yields.
                #
                # ATTENZIONE, NUOVO PIANIFICATORE: le fermate del ponte (peer_hold,
                # filtro di sicurezza, frenata) funzionano solo se chi genera il
                # riferimento riscala il tempo della traiettoria sull'errore di
                # inseguimento, come faceva il traj_server di C2-Explorer (sotto).
                #
                # enable_peer_hold era spento perche' fermare il velivolo non
                # fermava traj_server, che continuava a valutare la B-spline sul
                # tempo di parete: ogni fermata lasciava il drone indietro
                # rispetto al proprio piano, e un drone che trascina invalida
                # proprio la separazione fra traiettorie che deve tenerli
                # distanti. Quel presupposto non vale piu': traj_server ora
                # riscala il tempo della traiettoria sull'errore di inseguimento
                # (traj_server.cpp, track_err_free/track_err_stop) e lo ferma del
                # tutto a 1 m di scarto, quindi il piano aspetta il velivolo
                # invece di scappargli via.
                # Serve perche' nei corridoi dell'ufficio il solo termine di
                # sciame dell'ottimizzatore - un costo morbido sulle traiettorie
                # pianificate - non basta: i droni si sono scontrati fra loro a
                # 0.74 m di distanza, con i ribaltamenti a coppie separate da
                # 0.32 s.
                # enable_lidar_hold riacceso per la stessa ragione: il motivo per
                # cui era spento (fermata -> piano che scappa) e' risolto dal
                # riscalamento temporale. Serve perche' in esplorazione si vola
                # verso il confine del noto, e la geometria non ancora mappata il
                # pianificatore non puo' evitarla: misurato sulla verita' del
                # simulatore, il margine mediano e' 1.1 m ma in alcuni voli
                # scende a 0.10-0.20 m, cioe' dentro l'ingombro delle eliche,
                # per lo 0.9-1.6% del tempo di volo. Sono quelle escursioni brevi
                # a distruggere i droni.
                # Le soglie 0.55/0.75 erano inservibili: la nuvola e' filtrata a
                # 0.5 m dal sensore, quindi la finestra di rilevamento era di 5 cm.
                #
                # ATTENZIONE: i valori qui sotto VINCONO sui default del sorgente
                # C++ (position_command_bridge.cpp dichiara 1.80/2.10). Quei
                # default non sono mai stati in volo: li avevo alzati per far
                # tornare il conto del tempo di collisione - il criterio chiedeva
                # 1.17 m di spazio di arresto e ne concedeva 0.80 - e per una
                # decina di campagne ho creduto fossero attivi. Il guadagno vero
                # sulle fermate anticipate viene dal filtro a banda verticale
                # (proximity_band_z), che invece non e' scavalcato qui.
                # Vanno provate a 1.80/2.10 da sole, non insieme ad altro.
                #
                # FILTRO DI SICUREZZA CONTINUO al posto della fermata su lidar
                # (enable_lidar_hold): la fermata congelava e rilasciava il
                # riferimento a soglie di distanza, e vicino ai muri si
                # accendeva e spegneva piu' volte al secondo - causa diretta
                # dell'urto nella run BASE_GPS 2 (vedi position_command_bridge,
                # enable_safety_filter). Il filtro limita solo la componente
                # del moto diretta verso l'ostacolo, senza mai fermare.
                # safety_dist 0.5 m resta sotto frontier.min_candidate_clearance
                # (0.6 m): i punti di vista restano raggiungibili.
                # max_flight_z: tetto di quota del riferimento. Senza, dopo una
                # divergenza della stima (BASE_LIO 3) il riferimento e' salito a
                # 5.8 m con il soffitto a 2.3.
                parameters=[
                    dict(spawn_params, px4_ns=px4_ns, target_system=drone_id, drone_id=drone_id,
                         enable_peer_hold=True, enable_lidar_hold=False,
                         enable_safety_filter=True, safety_dist=0.5, safety_slow_dist=0.9,
                         # Limite di frenata sul VELIVOLO (vedi enable_brake_governor
                         # nel ponte): con 1.5 m/s2 e 0.3 s di ritardo ci si deve
                         # poter fermare prima che un ostacolo sul percorso arrivi
                         # a 0.45 m dal centro (eliche a 0.35).
                         enable_brake_governor=True,
                         # PROVATO E SCARTATO: enable_proximity_speed (riferimento e
                         # anticipo a 0.5 m/s a 0.6 m dagli ostacoli, fino a 1.2 a
                         # 0.9 m). 5 run: margine minimo vero 0.35-0.55 m (mediana
                         # 0.40) e missione 284-364 s (mediana 333), contro 0.40-0.69
                         # (0.54) e 281-311 s (304) senza. Rallentare il riferimento
                         # vicino ai muri allarga il distacco dalla traiettoria e
                         # moltiplica le ripianificazioni proprio li'.
                         obstacle_stop_dist=0.80, obstacle_resume_dist=1.05,
                         # Corsie dell'incrocio fra droni (vedi cross_low_z nel ponte): 0.70 e
                         # 1.70 invece di 0.50 e 1.50, sempre un metro fra loro. Con la corsia
                         # bassa a 0.50 un drone dello sciame e' sceso a 0.29 m dal pavimento
                         # (office_small, ottobre 2026), inseguendola con lo scarto di PX4.
                         cross_low_z=0.70, cross_high_z=1.70,
                         max_flight_z=ponte_max,
                         # Pavimento del riferimento (vedi quota_minima) e quota sotto
                         # cui nemmeno filtro di sicurezza e limite di frenata lo
                         # possono spingere (vedi min_flight_z_hard nel ponte).
                         min_flight_z=ponte_min, min_flight_z_hard=ponte_min_duro,
                         # VOLO_SUOLO: pavimento e tetto del riferimento contati dal suolo (vedi ponte_min)
                         terreno_relativo=bool(os.environ.get('VOLO_SUOLO')),
                         # Distanza massima del riferimento dal velivolo (vedi
                         # max_setpoint_jump nel ponte): 0.65 invece di 1.0 (17
                         # ottobre 2026, cubicle_office senza GPS, 5 run contro 8):
                         # scarto drone-riferimento al 99 percentile 0.59 m invece di
                         # 0.70, margine minimo vero 0.41-0.64 m invece di 0.35-0.69,
                         # missione invariata (media 306 s). Il limitatore interviene
                         # solo sugli episodi (0.40 con la rampa a 0.6 era scartato
                         # perche' restava sempre attivo). SALTO_RIFERIMENTO lo cambia.
                         max_setpoint_jump=float(os.environ.get('SALTO_RIFERIMENTO',
                                                                0.65 * max(1.0, max_vel))),
                         # PROFILO VELOCE (3 dicembre 2026, VEL_MAX > 1): i limiti del ponte tarati a
                         # 1 m/s crescono con la velocita' pianificata, altrimenti diventano il tetto
                         # vero del volo: il riferimento avanza al piu' a setpoint_slew_speed (1.6
                         # m/s di serie) e sta al piu' max_setpoint_jump davanti al drone, e il
                         # limite di frenata si basa sull'inclinazione di PX4 (1.5 m/s2 a 20 gradi).
                         setpoint_slew_speed=max(1.6, 1.6 * max_vel),
                         brake_gov_accel=1.5 * math.tan(math.radians(tilt_px4)) / math.tan(math.radians(20.0)),
                         brake_gov_range=max(2.5, (1.2 * max_vel) ** 2 / (2 * 1.5 * math.tan(math.radians(tilt_px4))
                                                                        / math.tan(math.radians(20.0)))
                                             + 0.3 * 1.2 * max_vel + 0.95),
                         # Giro di 360 gradi a quota di decollo prima del via
                         # (rad/s, 0 = nessun giro): vedi position_command_bridge.
                         initial_spin_rate=initial_spin_rate,
                         # Senza GPS l'odometria arriva da FAST-LIO a 10 Hz, e
                         # 0.5 s (il default, tarato sui 100 Hz di PX4) sono
                         # solo 5 messaggi: nelle run BASE_LIO il riferimento
                         # veniva congelato fino a 105 volte per buchi di
                         # 0.50-0.52 s, cioe' normale variabilita' della cadenza.
                         odom_timeout=(1.0 if odom_source == 'lio' else 0.5))
                ],
            ),
            # PIANIFICATORE (da fare, PIANO_EPIC_RL.md): un nodo per drone in questo
            # namespace. Contratto con ponti e script, lo stesso di C2-Explorer:
            #   legge  odom_world (Odometry), map_ros/cloud (nuvola in terna mondo),
            #          volo_pronto (Bool, decollo e giro conclusi), flight_terminated,
            #          il via su /move_base_simple/goal (assoluto: uno per tutti i droni);
            #   scrive position_cmd (c2x_msgs/PositionCommand, 50-100 Hz, posizione,
            #          velocita', accelerazione e imbardata della traiettoria),
            #          exploration_ready (c2x_msgs/ExplorationReady, transient_local,
            #          letto da scripts/wait_ready.py), land_request a missione finita;
            #   nel registro le righe che gli script cercano: "WAIT_TRIGGER to PLAN_TRAJ"
            #   (partito), "WAIT_TRIGGER to FINISH" (niente da esplorare), "has finished
            #   exploration" (finito); il servizio sdf_map/save_map per salvare la mappa.
            # Parametri da passargli: zona_config (zona da esplorare, file di parametri
            # ROS zona.* scritto da prepara_mondo.py / prepara_reale.py), max_vel,
            # quota_minima, max_flight_z, drone_id/num.
            # Va marcato **critico(): se muore, lo stack si spegne e PX4 atterra.
            *([Node(
                # VOLO DI PROVA (pianificatore:=volo_prova): percorso fisso, stesso
                # contratto (drone_bringup/scripts/volo_prova.py). Per provare stima e
                # mappa finche' il pianificatore vero non c'e'; VOLO_PROVA_LATO e
                # VOLO_PROVA_VERSO (+1 a sinistra della prua, -1 a destra) scelgono il
                # quadrato, che deve stare nello spazio libero.
                package='drone_bringup',
                executable='volo_prova.py',
                **critico(),
                name='volo_prova',
                namespace=ns,
                output='screen',
                # VOLO_PROVA_ACC (m/s2, di serie 1.5) e VOLO_PROVA_IMB (rad/s, di serie 0.6): prove di
                # FAST-LIO ad accelerazione e imbardata note (3 dicembre 2026, verso il volo veloce).
                parameters=[{'drone_id': drone_id, 'max_vel': max_vel,
                             'max_acc': float(os.environ.get('VOLO_PROVA_ACC', 1.5)),
                             'max_yaw_rate': float(os.environ.get('VOLO_PROVA_IMB', 0.6)),
                             'lato': float(os.environ.get('VOLO_PROVA_LATO', 3.0)),
                             'verso': float(os.environ.get('VOLO_PROVA_VERSO', 1.0)),
                             'quota_bassa': quota_minima + 0.2,
                             'quota_alta': min(max_flight_z - 0.2, quota_minima + 0.8)}],
            )] if pianificatore == 'volo_prova' else []),
            *(_nodi_epic(ns, drone_id, max_vel, quota_minima, max_flight_z, lidar_rot, zona,
                         _telecamera_reale() if reale else _telecamera_dal_modello())
              if pianificatore == 'epic' else []),
        ]

        # parte:=stima (o C2X_SOLO_STIMA=1, scripts/collaudo, ottobre 2026): solo sensori,
        # stimatore e ponte della stima verso PX4, come sul drone vero durante il collaudo.
        # Niente pianificatore ne' ponte dei comandi: a comandare PX4 e' solo
        # scripts/collaudo/collaudo.py. parte:=missione: tutto il resto, da avviare quando la
        # stima gira gia' (scripts/run_reale_exploration.sh).
        drone_nodes = _filtra_parte(drone_nodes, parte)

        # Il drone 1 parte subito, gli altri a scaglioni. TimerAction ritarda
        # l'avvio dell'intero gruppo di nodi di quel drone, non solo di uno.
        delay = stagger * (drone_id - 1)
        if delay > 0.0:
            nodes.append(TimerAction(period=delay, actions=drone_nodes))
        else:
            nodes += drone_nodes

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'drone_num', default_value='3',
            description='Number of UAVs; drone i uses PX4 SITL instance i-1.'),
        DeclareLaunchArgument(
            'odom_source', default_value='px4',
            description="Sorgente della posa: 'px4' usa l'EKF di bordo, che in "
                        "simulazione riceve un GPS quasi perfetto; 'lio' usa FAST-LIO "
                        "su lidar+IMU, che e' cio' che funziona in un edificio senza GPS. "
                        "Con 'lio' viene avviato un nodo FAST-LIO per drone."),
        DeclareLaunchArgument(
            'pianificatore', default_value='nessuno',
            description="'nessuno' = solo ponti e stima (il drone decolla, fa il giro e resta in "
                        "hovering); 'volo_prova' = percorso fisso di prova "
                        "(drone_bringup/scripts/volo_prova.py); 'epic' = EPIC (pacchetto esploratore)."),
        DeclareLaunchArgument(
            'zona_config', default_value='',
            description='File di parametri ROS (zona.min_x ... zona.max_z) con la zona da esplorare, '
                        'scritto da scripts/prepara_mondo.py o scripts/collaudo/prepara_reale.py: '
                        'lo legge il pianificatore.'),
        DeclareLaunchArgument(
            'world', default_value='empty_room',
            description='Gazebo world name; used to build the per-vehicle lidar topic.'),
        DeclareLaunchArgument(
            'startup_stagger', default_value='3.0',
            description='Secondi di ritardo fra l\'avvio dei nodi di un drone e '
                        'quelli del successivo. 0 li avvia tutti insieme, che e\' '
                        'la condizione in cui circa una run su tre partiva con un '
                        'drone che non riceveva mai l\'odometria.'),
        DeclareLaunchArgument(
            'max_vel', default_value='0.6',
            description='Tetto di velocita\' (m/s) del pianificatore di esplorazione.'),
        DeclareLaunchArgument(
            'initial_spin_rate', default_value='0.5',
            description='Velocita\' (rad/s) del giro di 360 gradi fatto a quota di decollo prima '
                        'di partire con l\'esplorazione; 0 = nessun giro. 0.5 = un giro in 12.6 s.'),
        DeclareLaunchArgument(
            'max_flight_z', default_value='2.0',
            description='Quota massima (m, mondo) che il riferimento puo\' chiedere. Deve stare '
                        'sotto il soffitto della scena e sopra la quota di rientro (1.8 m).'),
        DeclareLaunchArgument(
            'spawn_poses', default_value='0,0,0,0;0,1.5,0,0;0,-1.5,0,0',
            description='"x,y,z,yaw" per drone, semicolon-separated. Must match the '
                        'PX4_GZ_MODEL_POSE each vehicle was spawned with - PX4 reports '
                        'position relative to its own spawn point.'),
        DeclareLaunchArgument(
            'tempo_sim', default_value='true',
            description='true = tutti i nodi a tempo simulato (use_sim_time), indispensabile con '
                        'piu\' droni sul Jetson (RTF < 0.4); false = solo FAST-LIO, il resto '
                        'sull\'orologio di parete (comportamento fino a ottobre 2026). Ignorato '
                        'con reale:=true.'),
        DeclareLaunchArgument(
            'reale', default_value='false',
            description='true = drone VERO (un drone solo, odom_source:=lio): FAST-LIO sul driver '
                        'Livox Mid-360, tempo reale, nessun ponte Gazebo. Lo avvia '
                        'scripts/run_reale_exploration.sh.'),
        DeclareLaunchArgument(
            'parte', default_value='tutto',
            description="'tutto' = l'intero stack; 'stima' = sensori, stimatore e ponte della stima "
                        "verso PX4; 'missione' = tutto il resto (ponte dei comandi, che arma e "
                        "decolla appena parte, e pianificatore), con la stima gia' avviata; 'rigioco' = "
                        "sul PC, la stima rigiocata dalla registrazione del volo (scripts/dal_volo.sh)."),
        DeclareLaunchArgument(
            'fast_lio_config', default_value='',
            description='Solo reale: configurazione di FAST-LIO per il Mid-360 (vuoto = '
                        'scripts/collaudo/fast_lio_mid360.yaml dello spazio di lavoro).'),
        DeclareLaunchArgument(
            'lidar_offset', default_value='0,0,0.10',
            description='Solo reale: posizione "x,y,z" (m; x avanti, y sinistra, z su) del Mid-360 '
                        'rispetto al punto di riferimento del drone, quello che spawn_poses mette '
                        'a quota z da terra. Va misurata sul drone.'),
        DeclareLaunchArgument(
            'lidar_rot', default_value='0,0,0',
            description='Solo reale: rotazione "rollio,beccheggio,imbardata" (gradi, beccheggio '
                        'positivo = muso in basso) del Mid-360 sul drone. Oggi il Mid-360S vero e\' '
                        'montato dritto (0,0,0); col supporto a 45 gradi: 0,45,0. In simulazione '
                        'posizione e rotazione si leggono dal modello x500_mid360.'),
        DeclareLaunchArgument(
            'recinto_virtuale', default_value='false',
            description='true = campo aperto: nelle direzioni in cui il lidar non riceve nulla '
                        '(cielo, orizzonte libero) punti virtuali liberano lo spazio nella mappa del '
                        'pianificatore, come farebbe un recinto vero (cloud_transform_bridge). '
                        'Senza, in un campo aperto le frontiere non si chiudono.'),
        OpaqueFunction(function=launch_setup),
    ])
