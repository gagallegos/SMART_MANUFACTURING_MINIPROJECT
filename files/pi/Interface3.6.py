"""Control del brazo por gestos: cámara -> detector de mano -> RandomForest -> MQTT.

Uso:    python Interface2.2.py [--fullscreen] [--usb] [--no-preview] [--broker IP]
                      [--backend auto|tflite|mediapipe]
Teclas: F11 pantalla completa · Esc salir de pantalla completa

Archivos necesarios junto a este script:
    hand_landmarker.task   (los dos modelos de mano de MediaPipe; solo se leen, no hace falta MediaPipe)
    modelo_gestos.pkl      (RandomForest entrenado)
"""
import argparse
import importlib
import json
import math
import os
import pickle
import queue
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import messagebox
import warnings
import zipfile

import cv2
import numpy as np
from PIL import Image, ImageTk

# el modelo se entrenó con nombres de columnas; aquí se predice con arreglos numpy
warnings.filterwarnings("ignore", message="X does not have valid feature names")

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

try:
    from picamera2 import Picamera2
except ImportError:
    Picamera2 = None

# ---- Configuración ----------------------------------------------------------
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
HAND_MODEL = os.path.join(BASE_DIR, "hand_landmarker.task")
GESTURE_MODEL = os.path.join(BASE_DIR, "modelo_gestos.pkl")

MQTT_BROKER = "192.168.0.164"   # en la Raspberry usa --broker <IP de la laptop>
MQTT_PORT = 1883
MQTT_TOPIC = "rob_arm/gestures"
ROBOT_TOPIC = "rob_arm/control"  # comandos del brazo (texto plano, el ESP32 lee aquí)
MQTT_CONFIG_TOPIC = "rob_arm/config"   # aquí se publica la velocidad de los servos
ESTOP_CMD = "paro"             # el firmware congela todos los servos donde estén
RESUME_GESTURE = "fist"        # este gesto levanta el paro (Node-RED reenvía el movimiento)
HALT_GESTURE = "palm"          # este gesto también detiene las rutinas de la Pi

# Velocidad = milisegundos por grado (menos ms = más rápido). El rango de 5 a 200 ms se reparte
# parejo entre las 5 opciones: 100% = 15 ms (el más rápido) ... 10% = 200 ms (el más lento).
DEFAULT_MS = 15
SPEEDS = (10, 25, 50, 75, 100)
SPEED_MS = {10: 80, 25: 50, 50: 30, 75: 15, 100: 8}
SERVOS = ("base", "hombro", "codo", "muneca", "giro", "pinza")
SERVO_LABELS = {"base": "Base", "hombro": "Hombro", "codo": "Codo",
                "muneca": "Muñeca", "giro": "Giro", "pinza": "Pinza"}

# Rutinas del usuario: cada paso es un gesto (el mismo que mandaría la mano) y una espera.
# Se guardan en este archivo junto al script y se cargan al abrir el programa.
USER_ROUTINES_FILE = os.path.join(BASE_DIR, "rutinas_usuario.json")
# Gestos que Node-RED convierte en movimiento. fist (continuar) y palm (detener) no van aquí.
GESTURES = ("ok", "one finger", "victoria", "like", "loser", "left", "right",
            "tree finger", "four finger", "down", "qi", "open clip", "close clip", "left gun")
# ---- Modo LIBRE: mientras el gesto se mantiene, el servo avanza hacia el extremo; al soltarlo, "paro".
# gesto -> (servo, angulo extremo). Rangos del firmware: base 0-180, hombro 20-150, codo 0-180,
# muneca 10-180, giro 0-180, pinza 20-150. Si un gesto mueve al reves, cambia aqui los dos extremos.
JOG = {
    "left": ("base", 0),          "right": ("base", 180),
    "down": ("hombro", 150),      "left gun": ("hombro", 20),
    "tree finger": ("codo", 0),   "four finger": ("codo", 180),
    "like": ("muneca", 180),      "loser": ("muneca", 10),
    "one finger": ("giro", 180),  "victoria": ("giro", 0),
    "open clip": ("pinza", 20),   "close clip": ("pinza", 150),
}
JOG_RELEASE_FRAMES = 2        # cuadros sin el gesto antes de soltar (evita parpadeos)
MODE_TOPIC = "rob_arm/modo"   # retenido: libre | rutinas | camara (el dashboard lo muestra)
MODES = (("libre", "Free move"), ("rutinas", "Routines"), ("camara", "Camera"))
MODE_COLOR = {"libre": "#38bdf8", "rutinas": "#fbbf24", "camara": "#a78bfa"}
MODE_INFO = {"libre": "Hold a gesture to move one joint.\nRelease it to stop.",
             "rutinas": "Gestures and saved routines\nrun the arm.",
             "camara": "Pick a colored cap and\nplace it in a box."}
CAM_TOPIC = "rob_arm/camara/objetivo"    # retenido: {"tapa","caja","activo"}; lo lee quien hace la vision
CAM_COLORS = (("rojo", "Red", "#f87171"), ("verde", "Green", "#4ade80"),
              ("azul", "Blue", "#38bdf8"), ("amarillo", "Yellow", "#fbbf24"))
WAIT_CHOICES = (500, 1000, 2000, 3000)   # ms de espera después de cada paso
MAX_USER_STEPS = 30


NO_TRIGGER = "none"                     # opción "sin gesto disparador" en la ventana


def load_user_routines():
    """{nombre: {"trigger": gesto o None, "steps": [[gesto, espera_ms], ...]}}.
    Lee también el formato anterior (solo la lista de pasos). Si el archivo falta o está
    dañado, devuelve lo que se pueda leer (o {}), nunca truena."""
    try:
        with open(USER_ROUTINES_FILE, encoding="utf-8") as f:
            raw = json.load(f)
    except (OSError, ValueError):
        return {}
    out, used = {}, set()
    if isinstance(raw, dict):
        for name, item in raw.items():
            trigger = None
            if isinstance(item, dict):                       # formato nuevo
                trigger, item = item.get("trigger"), item.get("steps")
            try:
                steps = [[g, max(0, min(int(w), 60000))] for g, w in item if g in GESTURES]
            except (TypeError, ValueError):
                continue
            if not steps:
                continue
            if (not isinstance(trigger, str) or trigger.lower() in GESTURES
                    or trigger.lower() in (RESUME_GESTURE, HALT_GESTURE)
                    or trigger.lower() in used):
                trigger = None                               # inválido o repetido: sin gesto
            else:
                used.add(trigger.lower())
            out[str(name)] = {"trigger": trigger, "steps": steps}
    return out


def save_user_routines(routines):
    """Guarda escribiendo a un archivo temporal y renombrando: un apagón a medias no lo daña."""
    tmp = USER_ROUTINES_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(routines, f, ensure_ascii=False, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, USER_ROUTINES_FILE)


# Rutinas del brazo: lista de (comando, espera en ms después de enviarlo)
ROUTINES = {
    "heart": [
        ("codo90",1000),
        ("hombro90",1000),
        ("codo45", 1000),
        ("pinza145", 1000),
        ("pinza90", 1000),
        ("pinza145", 1000),
        ("pinza90", 1000),
        ("pinza145", 1000),
        ("pinza90", 0),
    ],
    "liu": [
        ("codo90",1000),
        ("hombro90",1000),
        ( "base80", 1000),
        ( "codo10",  1000 ),
        ( "base120", 1000 ),
        ( "codo40", 1000 ),
        ( "codo10", 1000 ),
        ( "base80", 1000 ),
        ( "codo40", 1000 ),
        ( "codo10",  1000 ),
        ( "base120", 1000 ),
        ( "codo40", 1000 ),
        ( "codo10", 1000 ),
        ( "base80", 1000 ),
        ( "codo40", 0 )       
    ],
}

FRAME_SIZE = (640, 480)      # resolución de captura (el video nunca se agranda más que esto)
HALT_FRAMES = 14             # el gesto de paro (palm) exige mas cuadros: evita paros falsos
STABLE_FRAMES = 8            # cuadros seguidos iguales antes de enviar
TRIGGER_FRAMES = 15          # cuadros seguidos para un gesto disparador de rutina (más estricto)
HAND_CONF = 0.6              # confianza mínima para aceptar que hay una mano
MIN_CONFIDENCE = 0.6         # por debajo, el cuadro se ignora (sube si hay falsos positivos)
VIDEO_MAX_SCALE = 2.0         # cuanto puede agrandarse el video para llenar la ventana
COMPACT_W, COMPACT_H = 860, 540   # pantallas mas chicas que esto usan el diseno compacto (Pi tactil)
POLL_MS = 50                 # cada cuánto la ventana lee el resultado
MAX_LOG_LINES = 200

# Conexiones entre los 21 puntos de la mano (para dibujar el esqueleto sobre el video)
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]

# ---- Apariencia (la misma del código de referencia) --------------------------
BG, PANEL, PANEL_2 = "#0e1116", "#161a22", "#1f2530"
BORDER, TEXT, MUTED = "#2a3140", "#e6e9ef", "#8791a3"
ACCENT, OK, WARN, ERR = "#38bdf8", "#4ade80", "#fbbf24", "#f87171"
PAD, SIDE_W, BAR_W = 10, 300, 216


def pick_font(root, candidates, default):
    try:
        families = set(tkfont.families(root))
    except Exception:
        return default
    return next((n for n in candidates if n in families), default)


# ---- Cámara -----------------------------------------------------------------
class Camera:
    """Picamera2 (CSI) si está disponible; si no, webcam USB con OpenCV."""

    def __init__(self, force_usb=False):
        self.picam = self.cap = None
        if Picamera2 is not None and not force_usb:
            self.picam = Picamera2()
            self.picam.configure(self.picam.create_video_configuration(
                main={"size": FRAME_SIZE, "format": "RGB888"}))
            self.picam.start()
            self.name = "Picamera2 (CSI)"
        else:
            backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(0, backend)
            if not self.cap.isOpened():
                raise RuntimeError("No se pudo abrir la cámara 0")
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_SIZE[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_SIZE[1])
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.name = "USB"

    def read(self):
        """Devuelve un cuadro BGR (como OpenCV) o None."""
        if self.picam is not None:
            return self.picam.capture_array()  # 'RGB888' de Picamera2 ya viene en orden BGR
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        if self.cap is not None:
            self.cap.release()
        if self.picam is not None:
            self.picam.stop()
            self.picam.close()


# ---- Detección de mano ------------------------------------------------------
# Devuelve 21 puntos (x, y, z) normalizados a la imagen, igual que MediaPipe.
#   - TFLiteHands: corre los dos modelos .tflite de hand_landmarker.task directamente
#     (sirve en la Raspberry Pi 4, donde MediaPipe 1.x se cae por AES / Python 3.13).
#   - MediaPipeHands: la API de MediaPipe (laptop, o Pi con MediaPipe 0.10.18).
DET_SIZE, LM_SIZE = 192, 224
Z_NORMALIZE = 0.4  # kLandmarksNormalizeZ de MediaPipe


def make_anchors():
    """Anclas SSD del detector de palma (2016 centros; el tamaño es fijo)."""
    strides = (8, 16, 16, 16)
    anchors, layer = [], 0
    while layer < len(strides):
        last = layer
        while last < len(strides) and strides[last] == strides[layer]:
            last += 1
        per_cell = 2 * (last - layer)
        fm = math.ceil(DET_SIZE / strides[layer])
        for y in range(fm):
            for x in range(fm):
                anchors.extend([((x + 0.5) / fm, (y + 0.5) / fm)] * per_cell)
        layer = last
    return np.array(anchors, dtype=np.float32)


def load_interpreter():
    """Intérprete TFLite instalado (ai-edge-litert, tflite-runtime o tensorflow), o None."""
    for name in ("ai_edge_litert.interpreter", "tflite_runtime.interpreter"):
        try:
            return importlib.import_module(name).Interpreter
        except ImportError:
            pass
    try:
        import tensorflow as tf
        return tf.lite.Interpreter
    except ImportError:
        return None


class TFLiteNet:
    """Un modelo .tflite ejecutado con un intérprete TFLite."""

    def __init__(self, interpreter_cls, data, threads=4):
        self.it = interpreter_cls(model_content=data, num_threads=threads)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]["index"]
        outs = sorted(self.it.get_output_details(), key=lambda d: d["name"])
        self.outs = [d["index"] for d in outs]       # Identity, Identity_1, ...

    def __call__(self, x):
        self.it.set_tensor(self.inp, x)
        self.it.invoke()
        return [self.it.get_tensor(i) for i in self.outs]


class CvNet:
    """Respaldo sin instalar nada extra: el .tflite con OpenCV DNN (más lento)."""

    def __init__(self, data, outputs):
        self.net = cv2.dnn.readNetFromTFLite(np.frombuffer(data, np.uint8))
        self.outputs = outputs

    def __call__(self, x):
        self.net.setInput(np.ascontiguousarray(x.transpose(0, 3, 1, 2)))
        return [np.asarray(self.net.forward(n)) for n in self.outputs]


class TFLiteHands:
    def __init__(self, task_path, interpreter_cls=None):
        with zipfile.ZipFile(task_path) as z:   # el .task es un zip con los dos modelos
            det = z.read("hand_detector.tflite")
            lm = z.read("hand_landmarks_detector.tflite")
        if interpreter_cls is not None:
            self.det, self.lm = TFLiteNet(interpreter_cls, det), TFLiteNet(interpreter_cls, lm)
            self.runtime = "TFLite"
        else:
            self.det = CvNet(det, ["Identity", "Identity_1"])
            self.lm = CvNet(lm, ["Identity", "Identity_1"])
            self.runtime = "TFLite vía OpenCV"
        self.anchors = make_anchors()

    @staticmethod
    def _crop(rgb, cx, cy, w_px, h_px, rot, out):
        """Recorte rotado de out x out (ceros fuera de la imagen), valores 0..1."""
        c, s = math.cos(rot), math.sin(rot)

        def pt(u, v):
            dx, dy = (u - 0.5) * w_px, (v - 0.5) * h_px
            return [cx + dx * c - dy * s, cy + dx * s + dy * c]

        src = np.float32([pt(0, 0), pt(1, 0), pt(0, 1)])
        dst = np.float32([[0, 0], [out, 0], [0, out]])
        m = cv2.getAffineTransform(dst, src)       # salida -> entrada
        img = cv2.warpAffine(rgb, m, (out, out), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        return (img.astype(np.float32) / 255.0)[None]

    def _palm(self, rgb):
        """Mejor palma como (cx, cy, ancho, alto, rotación) normalizados, o None."""
        h, w = rgb.shape[:2]
        side = max(w, h)
        x = self._crop(rgb, w / 2, h / 2, side, side, 0.0, DET_SIZE)   # cuadrado con bordes negros
        a, b = self.det(x)
        raw, score = (a, b) if a.shape[-1] == 18 else (b, a)
        raw, score = raw.reshape(-1, 18), score.reshape(-1)
        prob = 1.0 / (1.0 + np.exp(-np.clip(score, -100, 100)))
        keep = np.where(prob >= HAND_CONF)[0]
        if keep.size == 0:
            return None
        anc = self.anchors[keep]
        r = raw[keep] / DET_SIZE
        cx, cy = r[:, 0] + anc[:, 0], r[:, 1] + anc[:, 1]
        bw, bh = r[:, 2], r[:, 3]
        boxes = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], 1)
        kps = r[:, 4:18].reshape(-1, 7, 2) + anc[:, None, :]
        p = prob[keep]
        # NMS ponderado: se queda con la mejor y promedia las que se le traslapan
        b0 = boxes[int(p.argmax())]
        iw = np.clip(np.minimum(b0[2], boxes[:, 2]) - np.maximum(b0[0], boxes[:, 0]), 0, None)
        ih = np.clip(np.minimum(b0[3], boxes[:, 3]) - np.maximum(b0[1], boxes[:, 1]), 0, None)
        inter = iw * ih
        union = ((b0[2] - b0[0]) * (b0[3] - b0[1])
                 + (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1]) - inter)
        sel = inter / union > 0.3
        wgt = p[sel][:, None]
        box = (boxes[sel] * wgt).sum(0) / wgt.sum()
        kp = (kps[sel] * wgt[:, :, None]).sum(0) / wgt.sum()
        # quitar el relleno del cuadrado: coordenadas del cuadrado -> coordenadas de la imagen
        padx, pady = (side - w) / 2 / side, (side - h) / 2 / side

        def fix(px, py):
            return (px - padx) / (1 - 2 * padx), (py - pady) / (1 - 2 * pady)

        x0, y0 = fix(box[0], box[1])
        x1, y1 = fix(box[2], box[3])
        k0, k2 = fix(*kp[0]), fix(*kp[2])
        rw, rh = x1 - x0, y1 - y0
        rcx, rcy = x0 + rw / 2, y0 + rh / 2
        # la mano se endereza usando muñeca (punto 0) -> base del dedo medio (punto 2)
        rot = math.pi / 2 - math.atan2(-(k2[1] * h - k0[1] * h), k2[0] * w - k0[0] * w)
        rot -= 2 * math.pi * math.floor((rot + math.pi) / (2 * math.pi))
        # ROI de la mano: subirlo un poco, hacerlo cuadrado y agrandarlo 2.6 veces
        c, s = math.cos(rot), math.sin(rot)
        rcx += (-h * rh * -0.5 * s) / w
        rcy += (h * rh * -0.5 * c) / h
        long_side = max(rw * w, rh * h)
        return rcx, rcy, long_side / w * 2.6, long_side / h * 2.6, rot

    def detect(self, rgb):
        """21 puntos (x, y, z) normalizados a la imagen, o None si no hay mano."""
        h, w = rgb.shape[:2]
        palm = self._palm(rgb)
        if palm is None:
            return None
        cx, cy, rw, rh, rot = palm
        x = self._crop(rgb, cx * w, cy * h, rw * w, rh * h, rot, LM_SIZE)
        pts, presence = self.lm(x)[:2]
        if float(np.ravel(presence)[0]) < HAND_CONF:
            return None
        pts = pts.reshape(21, 3) / LM_SIZE
        pts[:, 2] /= Z_NORMALIZE
        c, s = math.cos(rot), math.sin(rot)
        lx, ly = pts[:, 0] - 0.5, pts[:, 1] - 0.5
        out = np.empty((21, 3))
        out[:, 0] = (c * lx - s * ly) * rw + cx
        out[:, 1] = (s * lx + c * ly) * rh + cy
        out[:, 2] = pts[:, 2] * rw
        return out

    def close(self):
        pass


class MediaPipeHands:
    def __init__(self, task_path):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision
        self.mp = mp
        self.runtime = "MediaPipe"
        self.t0, self.last_ts = time.monotonic(), -1
        self.landmarker = vision.HandLandmarker.create_from_options(
            vision.HandLandmarkerOptions(
                base_options=mp_python.BaseOptions(model_asset_path=task_path),
                running_mode=vision.RunningMode.VIDEO,  # sigue la mano entre cuadros: más rápido
                num_hands=1,
                min_hand_detection_confidence=HAND_CONF,
                min_hand_presence_confidence=HAND_CONF,
                min_tracking_confidence=HAND_CONF))

    def detect(self, rgb):
        ts = max(int((time.monotonic() - self.t0) * 1000), self.last_ts + 1)
        self.last_ts = ts
        result = self.landmarker.detect_for_video(
            self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb), ts)
        if not result.hand_landmarks:
            return None
        return np.array([[p.x, p.y, p.z] for p in result.hand_landmarks[0]])

    def close(self):
        self.landmarker.close()


def cpu_lacks_aes():
    """True en una Raspberry Pi 4 (sin AES): ahí MediaPipe 1.x se cae con 'Illegal instruction'."""
    try:
        with open("/proc/cpuinfo") as f:
            for line in f:
                if line.lower().startswith("features"):
                    return " aes" not in " " + line.split(":", 1)[1].lower()
    except OSError:
        pass
    return False


def make_hands(backend):
    interpreter = load_interpreter()
    if backend == "auto":
        # MediaPipe solo si el procesador lo soporta y no hay un intérprete TFLite a mano
        backend = "tflite" if (interpreter is not None or cpu_lacks_aes()) else "mediapipe"
    if backend == "tflite":
        return TFLiteHands(HAND_MODEL, interpreter)
    return MediaPipeHands(HAND_MODEL)


# ---- Motor: cámara + detección + clasificación + MQTT (hilo aparte) ----------
class GestureEngine(threading.Thread):
    def __init__(self, camera, preview=True, broker=MQTT_BROKER, port=MQTT_PORT, topic=MQTT_TOPIC,
                 backend="auto"):
        super().__init__(daemon=True)
        self.camera = camera
        self.preview = preview
        self.broker, self.port, self.topic = broker, port, topic
        self.stop_event = threading.Event()
        self.lock = threading.Lock()

        self.events = queue.Queue()      # mensajes para la ventana: ("sent" | "err", texto)
        self._last_err = {}              # para no repetir el mismo error cien veces

        with open(GESTURE_MODEL, "rb") as f:
            self.clf = pickle.load(f)
        self.clf.n_jobs = 1  # una sola muestra por cuadro: evita el costo de paralelizar
        self.classes = [str(c) for c in self.clf.classes_]

        self.hands = make_hands(backend)

        # estado de estabilidad
        self.candidate = None
        self.count = 0
        self.stable = None
        self.sent_ok = True
        self.hand = False
        self.current = None              # (gesto, porcentaje) de lo que se ve ahora mismo
        # estado compartido con la ventana
        self.preview_box = FRAME_SIZE    # espacio disponible para el video (lo fija la ventana)
        self.frame = None
        self.mqtt_state = "off"
        self.paused = False                       # True tras un paro: las rutinas no arrancan
        self.routine_cancel = threading.Event()   # corta la rutina en curso
        self.cmd_lock = threading.Lock()          # orden: ningún paso sale después del paro
        self.triggers = {}                        # gesto (minúsculas) -> (nombre, pasos)
        self.mode = "inicio"                      # inicio | libre | rutinas | camara
        self.cam_target = {"tapa": "rojo", "caja": "rojo", "activo": False}
        self.jog = None                           # gesto de movimiento libre que se mantiene
        self.jog_miss = 0

        self.log("sent", "Cámara activa: " + camera.name)
        self.log("sent", "Detector de mano: " + self.hands.runtime)
        self.mqtt_client = self._start_mqtt()

    # -- Mensajes --
    def log(self, kind, text):
        self.events.put((kind, text))

    def log_once(self, key, text):
        if self._last_err.get(key) != text:
            self._last_err[key] = text
            self.log("err", text)

    # -- MQTT --
    def _start_mqtt(self):
        if mqtt is None:
            self.log_once("mqtt", "paho-mqtt no instalado: no se enviarán gestos")
            return None
        try:
            try:
                client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
            except AttributeError:  # paho 1.x
                client = mqtt.Client()
            client.on_connect = self._on_connect
            client.on_disconnect = self._on_disconnect
            client.on_connect_fail = self._on_connect_fail
            client.reconnect_delay_set(min_delay=1, max_delay=30)
            client.connect_async(self.broker, self.port, 60)  # no bloquea, reintenta solo
            client.loop_start()
            self.mqtt_state = "connecting"
            return client
        except Exception as e:
            self.log_once("mqtt", "MQTT: %s" % e)
            return None

    # Estos callbacks corren en el hilo de paho: solo registran estado y mensajes.
    def _on_connect(self, client, userdata, flags, rc, *args):
        failed = rc.is_failure if hasattr(rc, "is_failure") else rc != 0
        if failed:
            self.mqtt_state = "off"
            self.log_once("mqtt", "El broker rechazó la conexión (%s)" % rc)
        else:
            self.mqtt_state = "on"
            self._last_err.pop("mqtt", None)
            self.log("sent", "MQTT conectado a %s:%s  (tema %s)" % (self.broker, self.port, self.topic))

    def _on_disconnect(self, client, userdata, *args):
        self.mqtt_state = "connecting"
        self.log_once("mqtt", "MQTT desconectado, reintentando…")

    def _on_connect_fail(self, client, userdata, *args):
        self.log_once("mqtt", "No hay broker en %s:%s (¿Mosquitto está corriendo?)"
                      % (self.broker, self.port))

    def publish(self, gesture, confidence):
        """Publica el gesto. Devuelve True si paho aceptó el mensaje."""
        name = gesture.upper()
        if self.mqtt_client is None:
            self.log("err", "No se envió %s: MQTT no disponible" % name)
            return False
        payload = json.dumps({"gesture": name, "confidence": confidence, "timestamp": time.time()})
        try:
            info = self.mqtt_client.publish(self.topic, payload)
        except Exception as e:
            self.log("err", "No se envió %s: %s" % (name, e))
            return False
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self.log("err", "No se envió %s (sin conexión con el broker)" % name)
            return False
        self.log("sent", "→ %s (%d%%)  enviado a %s" % (name, confidence, self.topic))
        return True

    # -- Rutinas del brazo --
    def send_cmd(self, cmd, topic=ROBOT_TOPIC, qos=0):
        """Publica un comando en TEXTO PLANO (base50), que es lo que entiende el ESP32.
        Antes se mandaba con json.dumps (con comillas) y el firmware lo rechazaba."""
        if self.mqtt_client is None:
            self.log("err", "No se envió %s: MQTT no disponible" % cmd)
            return False
        try:
            info = self.mqtt_client.publish(topic, str(cmd), qos=qos)
        except Exception as e:
            self.log("err", "No se envió %s: %s" % (cmd, e))
            return False
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self.log("err", "No se envió %s (sin conexión con el broker)" % cmd)
            return False
        self.log("sent", "→ %s  enviado a %s" % (cmd, topic))
        return True

    def set_speed(self, servo, pct):
        """Manda la velocidad, ej. 'todos15' o 'base103'. servo: 'todos' o el nombre del servo."""
        return self.send_cmd("%s%d" % (servo, SPEED_MS[pct]), MQTT_CONFIG_TOPIC)

    def emergency_stop(self):
        """PARO DE EMERGENCIA: corta la rutina y manda 'paro' a rob_arm/control."""
        with self.cmd_lock:                       # ningún paso de rutina sale después de esto
            self.paused = True
            self.routine_cancel.set()
            ok = self.send_cmd(ESTOP_CMD, ROBOT_TOPIC, qos=1)
        if ok:
            self.log("err", "PARO DE EMERGENCIA enviado. Haz el gesto %s para continuar"
                     % RESUME_GESTURE.upper())
        return ok

    def halt_local(self):
        """Gesto de alto (palm): corta la rutina de la Pi; Node-RED manda el 'paro' al brazo."""
        with self.cmd_lock:
            self.paused = True
            self.routine_cancel.set()

    def _wait_or_cancel(self, ms):
        """Espera ms; True si hay que abortar (paro o cierre del programa)."""
        end = time.monotonic() + ms / 1000.0
        while time.monotonic() < end:
            if self.stop_event.is_set() or self.routine_cancel.is_set():
                return True
            time.sleep(0.02)
        return False

    def set_triggers(self, routines):
        """Rutinas del usuario con gesto asignado: {gesto en minúsculas: (nombre, pasos)}."""
        self.triggers = {r["trigger"].lower(): (name, r["steps"])
                         for name, r in routines.items() if r.get("trigger")}

    def send_gesture(self, gesture):
        """Paso de una rutina del usuario: se manda a rubi2/gestures como si lo hiciera la mano
        (mismo JSON que publish), y Node-RED lo convierte en movimiento."""
        return self.publish(gesture, 100)

    def start_routine(self, key, label, steps=None, send=None):
        """Lanza la rutina en un hilo aparte para no congelar la ventana.
        Rutinas fijas: key de ROUTINES (comandos). Del usuario: steps=[[gesto, ms], ...] y
        send=self.send_gesture. Devuelve True si arrancó."""
        if self.paused:
            self.log("err", "En paro: haz el gesto %s para continuar" % RESUME_GESTURE.upper())
            return False
        if getattr(self, "routine_thread", None) is not None and self.routine_thread.is_alive():
            self.log("err", "Ya hay una rutina en curso; espera a que termine")
            return False
        if steps is None:
            steps = ROUTINES.get(key, [])
        if not steps:
            self.log("err", "Rutina %s sin comandos definidos todavía" % label)
            return False
        self.routine_cancel.clear()
        self.routine_thread = threading.Thread(target=self._run_routine, args=(steps, label, send),
                                               daemon=True)
        self.routine_thread.start()
        return True

    def _run_routine(self, steps, label, send=None):
        send = send or self.send_cmd
        self.log("sent", "Rutina %s: inicio" % label)
        for cmd, wait_ms in steps:
            with self.cmd_lock:
                if self.stop_event.is_set() or self.routine_cancel.is_set() or not send(cmd):
                    self.log("err", "Rutina %s interrumpida" % label)
                    return
            if wait_ms and self._wait_or_cancel(wait_ms):
                self.log("err", "Rutina %s interrumpida" % label)
                return
        self.log("sent", "Rutina %s: terminada" % label)

    # -- Clasificación --
    def classify(self, points):
        """Misma normalización que reconocer_gestos.py (la usada al entrenar)."""
        coords = np.asarray(points, dtype=np.float64)
        coords = coords - coords[0]              # relativo a la muñeca
        peak = np.abs(coords).max()
        if peak > 0:
            coords /= peak
        proba = self.clf.predict_proba(coords.reshape(1, -1))[0]
        best = int(proba.argmax())
        self.current = (self.classes[best], int(round(proba[best] * 100)))
        return self.classes[best] if proba[best] >= MIN_CONFIDENCE else None

    # -- Modos --
    def set_mode(self, mode):
        if mode == self.mode:
            return
        self._jog_stop()
        self.mode = mode
        self.paused = False                       # un paro de otro modo no debe bloquear este
        self.candidate, self.count, self.stable = None, 0, None
        self.log("sent", "Modo: %s" % mode)
        try:
            self.mqtt_client.publish(MODE_TOPIC, mode, qos=1, retain=True)
        except Exception as e:
            self.log("err", "No se publicó el modo: %s" % e)

    def go_home(self):
        """Volver a la pantalla de inicio: corta rutinas y movimiento libre y frena el brazo."""
        self.routine_cancel.set()
        self.jog = None
        self.set_cam_target(activo=False)
        self.send_cmd(ESTOP_CMD, ROBOT_TOPIC, qos=1)     # congela donde esté; no deja el paro activado
        self.set_mode("inicio")

    def set_cam_target(self, tapa=None, caja=None, activo=None):
        t = self.cam_target
        if tapa is not None: t["tapa"] = tapa
        if caja is not None: t["caja"] = caja
        if activo is not None: t["activo"] = activo
        try:
            self.mqtt_client.publish(CAM_TOPIC, json.dumps(t), qos=1, retain=True)
        except Exception as e:
            self.log("err", "No se publicó el objetivo de cámara: %s" % e)
        self.log("sent", "Cámara: tapa %s → caja %s%s" % (t["tapa"], t["caja"], "" if t["activo"] else " (en pausa)"))

    def _jog_start(self, g):
        servo, ang = JOG[g]
        if self.jog is not None:                  # cambio de gesto: primero se frena el anterior
            self.send_cmd(ESTOP_CMD, ROBOT_TOPIC, qos=1)
        self.jog, self.jog_miss = g, 0
        self.send_cmd("%s%d" % (servo, ang), ROBOT_TOPIC)

    def _jog_stop(self):
        if self.jog is not None:
            self.jog = None
            self.send_cmd(ESTOP_CMD, ROBOT_TOPIC, qos=1)   # congela los servos donde estan

    def _update_libre(self, hand, gesture):
        """Mano mantenida = servo en movimiento; mano fuera o gesto distinto = paro. palm/fist = paro/continuar."""
        g = gesture.lower() if (hand and gesture) else None
        self.hand = hand                          # sin esto el panel decia siempre "Sin mano"
        if not hand:
            self.current = None
        if self.jog is not None:                  # soltar
            if g == self.jog:
                self.jog_miss = 0
            else:
                self.jog_miss += 1
                if self.jog_miss >= JOG_RELEASE_FRAMES:
                    self._jog_stop()
        if g is not None and g == self.candidate:
            self.count += 1
        else:
            self.candidate, self.count = g, (1 if g else 0)
        if g not in (HALT_GESTURE, RESUME_GESTURE):
            self.stable = None
        if g is None or self.count < (HALT_FRAMES if g == HALT_GESTURE else STABLE_FRAMES):
            return
        if g == HALT_GESTURE and self.stable != g:
            self.stable = g
            self.jog = None
            self.send_cmd(ESTOP_CMD, ROBOT_TOPIC, qos=1)   # solo frena; NO deja el paro activado
        elif g == RESUME_GESTURE and self.stable != g:
            self.stable = g
            self.paused = False
            self.log("sent", "Paro levantado")
        elif g in JOG and g != self.jog and not self.paused:
            self._jog_start(g)

    def update(self, hand, gesture):
        if self.mode == "libre":
            return self._update_libre(hand, gesture)
        if self.mode in ("camara", "inicio"):     # sin gestos: la camara aun no mueve el brazo / estamos en el menu
            self.hand = hand
            return
        self.hand = hand
        if not hand:                              # sin mano: se reinicia todo
            self.candidate, self.count, self.stable = None, 0, None
            self.current = None
            return
        if gesture is None:                       # duda: no cuenta, pero no re-envía el mismo gesto
            self.candidate, self.count = None, 0
            return
        if gesture == self.candidate:
            self.count += 1
        else:
            self.candidate, self.count = gesture, 1
        trigger = self.triggers.get(gesture.lower())      # (nombre, pasos) o None
        need = TRIGGER_FRAMES if trigger else (HALT_FRAMES if gesture.lower() == HALT_GESTURE else STABLE_FRAMES)
        if self.count >= need and gesture != self.stable:
            self.stable = gesture
            if trigger:                                   # gesto disparador: solo lanza la rutina
                name, steps = trigger
                self.log("sent", "Gesto %s → rutina %s" % (gesture.upper(), name))
                self.sent_ok = self.start_routine(None, name, steps=steps, send=self.send_gesture)
                return
            self.sent_ok = self.publish(gesture, self.current[1])
            if gesture.lower() == RESUME_GESTURE:
                self.paused = False               # Node-RED reenvía el movimiento pendiente
            elif gesture.lower() == HALT_GESTURE:
                self.halt_local()

    # -- Bucle del hilo --
    def run(self):
        try:
            while not self.stop_event.is_set():
                try:
                    frame = self.camera.read()
                    if frame is None:
                        self.log_once("cam", "Sin señal de la cámara")
                        time.sleep(0.05)
                        continue
                    self._last_err.pop("cam", None)
                    frame = cv2.flip(frame, 1)  # espejo, igual que al capturar el dataset
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    points = self.hands.detect(rgb)
                    if points is not None:
                        self.update(True, self.classify(points))
                    else:
                        self.update(False, None)
                    if self.preview:
                        if points is not None:
                            self._draw_landmarks(rgb, points)
                        small = self._fit(rgb)
                        with self.lock:
                            self.frame = small
                    self._last_err.pop("loop", None)
                except Exception as e:  # un fallo puntual no debe matar el hilo
                    self.log_once("loop", "%s: %s" % (type(e).__name__, e))
                    time.sleep(0.05)
        finally:
            self.camera.close()
            self.hands.close()
            if self.mqtt_client is not None:
                self.mqtt_client.loop_stop()
                self.mqtt_client.disconnect()

    @staticmethod
    def _draw_landmarks(rgb, points):
        """Dibuja el esqueleto de la mano sobre el cuadro (RGB, en el mismo cuadro espejado)."""
        h, w = rgb.shape[:2]
        pts = [(int(x * w), int(y * h)) for x, y, _ in points]
        for a, b in HAND_CONNECTIONS:
            cv2.line(rgb, pts[a], pts[b], (0, 128, 255), 2, cv2.LINE_AA)
        for pt in pts:
            cv2.circle(rgb, pt, 4, (255, 255, 0), -1, cv2.LINE_AA)

    def _fit(self, rgb):
        """Ajusta el video al espacio de la ventana: se reduce o se agranda (hasta 2x) conservando la proporción."""
        bw, bh = self.preview_box
        h, w = rgb.shape[:2]
        scale = min(bw / w, bh / h, VIDEO_MAX_SCALE)
        size = (max(1, int(w * scale)), max(1, int(h * scale)))
        if size == (w, h):
            return rgb
        return cv2.resize(rgb, size, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)

    def stop(self):
        self.stop_event.set()
        self.join(timeout=3)

    def snapshot(self):
        """(texto, porcentaje, color, estado_mqtt, cuadro) para la ventana."""
        cur = self.current
        if not self.hand or cur is None:
            text, pct, color = "Sin mano", None, MUTED
        else:
            name, pct = cur
            text = name.upper()
            if self.paused:
                text += "  · PARO: haz FIST"
            if name == self.stable:
                color = OK if self.sent_ok else WARN
            elif pct >= MIN_CONFIDENCE * 100:
                color = TEXT                      # confirmando…
            else:
                color = MUTED                     # poca confianza: se ignora
        with self.lock:
            frame = self.frame
        return text, pct, color, self.mqtt_state, frame


# ---- Iconos dibujados con Canvas (sin archivos de imagen) ----------------------
def round_rect(cv, x1, y1, x2, y2, r, **kw):
    pts = [x1 + r, y1, x2 - r, y1, x2, y1, x2, y1 + r, x2, y2 - r, x2, y2, x2 - r, y2,
           x1 + r, y2, x1, y2, x1, y2 - r, x1, y1 + r, x1, y1]
    return cv.create_polygon(pts, smooth=True, **kw)


def draw_icon(cv, kind, cx, cy, size, color, tag="icon"):
    """Iconos de linea: libre = brazo con articulaciones, rutinas = bucle con play, camara = lente."""
    u, w = size / 100.0, max(2, int(size / 22))
    L = lambda pts, **k: cv.create_line([(cx + x * u) if i % 2 == 0 else (cy + x * u)
                                         for i, x in enumerate(pts)], fill=color, width=w,
                                        capstyle="round", joinstyle="round", tags=tag, **k)
    O = lambda x, y, r, fill="": cv.create_oval(cx + (x - r) * u, cy + (y - r) * u, cx + (x + r) * u,
                                                cy + (y + r) * u, outline=color, width=w, fill=fill, tags=tag)
    if kind == "libre":
        L([-50, 45, 50, 45])                              # base
        L([-12, 45, -12, 30])
        L([-12, 30, -30, -10, 20, -35])                   # dos segmentos
        L([20, -35, 42, -22]); L([20, -35, 40, -48])      # pinza
        O(-12, 30, 7, fill=BG); O(-30, -10, 7, fill=BG); O(20, -35, 7, fill=BG)
    elif kind == "rutinas":
        cv.create_arc(cx - 42 * u, cy - 42 * u, cx + 42 * u, cy + 42 * u, start=40, extent=270,
                      style="arc", outline=color, width=w, tags=tag)
        L([30, -40, 44, -26, 22, -22])                    # punta de la flecha del bucle
        cv.create_polygon([cx - 10 * u, cy - 18 * u, cx - 10 * u, cy + 18 * u, cx + 20 * u, cy],
                          fill=color, outline=color, tags=tag)   # play
    else:  # camara
        round_rect(cv, cx - 48 * u, cy - 28 * u, cx + 48 * u, cy + 38 * u, 10 * u, outline=color,
                   width=w, fill="", tags=tag)
        L([-20, -28, -14, -42, 14, -42, 20, -28])         # visor
        O(0, 5, 22); O(0, 5, 9, fill=color)
        L([-36, -14, -28, -14])


# ---- Ventana ----------------------------------------------------------------
class App:
    MQTT_LOOK = {"on": ("● MQTT conectado", OK),
                 "connecting": ("● MQTT conectando…", WARN),
                 "off": ("● MQTT sin conexión", ERR)}

    def __init__(self, root, engine, fullscreen=False):
        self.root, self.engine = root, engine
        self.shown = {}
        self._last_frame = None
        self._err_unseen = 0
        self.active_log = "sent"

        self.ui_font = pick_font(root, ("Inter", "Roboto", "Noto Sans", "DejaVu Sans",
                                        "Liberation Sans"), "Helvetica")
        self.mono_font = pick_font(root, ("DejaVu Sans Mono", "Liberation Mono", "Noto Sans Mono",
                                          "Consolas"), "Courier")

        root.title("Gesture Control-Robot Arm")
        root.configure(bg=BG)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry("%dx%d" % (min(1024, sw), min(620, sh)))
        root.minsize(min(760, sw), min(440, sh))
        if fullscreen or sw <= 820:  # pantallas pequeñas (p. ej. táctil de 800x480)
            root.attributes("-fullscreen", True)
        self.compact = sw <= COMPACT_W or sh <= COMPACT_H
        self.side_w = 270 if self.compact else SIDE_W
        self.log_page = False
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)
        root.bind("<F11>", lambda e: self.toggle_fullscreen())
        root.bind("<Escape>", lambda e: root.attributes("-fullscreen", False))
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.servo_pct = {s: None for s in SERVOS}   # None = sin elegir (default 15 ms)
        self.all_btns, self.servo_btns, self.servo_lbl = {}, {}, {}
        self.speed_win = None

        self.user_routines = load_user_routines()    # se guardan para siempre en el JSON
        self.engine.set_triggers(self.user_routines)
        self.routine_win = None
        self.rt_name = self.rt_steps_lb = self.rt_saved_lb = self.rt_status = None
        self.rt_trigger = None
        self.rt_wait_btns = {}
        self.steps, self.step_wait, self.editing = [], 1000, None

        self.build_header()
        self.build_body()
        self.build_home()
        self.show_home(initial=True)
        self.refresh_speed()
        self.poll()

    # ---- Construcción ----
    def card(self, parent):
        return tk.Frame(parent, bg=PANEL, highlightthickness=1,
                        highlightbackground=BORDER, highlightcolor=BORDER)

    def build_header(self):
        header = tk.Frame(self.root, bg=BG)
        header.grid(row=0, column=0, sticky="ew", padx=PAD, pady=(PAD, 0))
        self.btn_home = tk.Button(header, text="←  Home", command=self.show_home, bg=PANEL_2, fg=TEXT,
                                  activebackground=BORDER, activeforeground=TEXT, relief="flat", bd=0,
                                  highlightthickness=0, cursor="hand2", font=(self.ui_font, 11, "bold"),
                                  padx=16, pady=8)
        self.btn_log = tk.Button(header, text="Log", command=self.toggle_log, bg=PANEL_2, fg=TEXT,
                                 activebackground=BORDER, activeforeground=TEXT, relief="flat", bd=0,
                                 highlightthickness=0, cursor="hand2", font=(self.ui_font, 10, "bold"),
                                 padx=12, pady=6)
        self.mode_icon = tk.Canvas(header, width=34, height=34, bg=BG, highlightthickness=0)
        self.title_lbl = tk.Label(header, text="Gesture Control", bg=BG, fg=TEXT,
                                  font=(self.ui_font, 15, "bold"))
        self.title_lbl.pack(side="left")
        if not self.compact:
            tk.Label(header, text="Robot Arm", bg=BG, fg=MUTED,
                     font=(self.ui_font, 10)).pack(side="left", padx=(10, 0), pady=(5, 0))
            tk.Button(header, text="Full Screen", command=self.toggle_fullscreen, bg=PANEL_2, fg=TEXT,
                      activebackground=PANEL_2, activeforeground=TEXT, relief="flat", bd=0,
                      highlightthickness=0, cursor="hand2", font=(self.ui_font, 10, "bold"),
                      padx=12, pady=6).pack(side="right")
        self.lbl_mqtt = tk.Label(header, text="● MQTT", bg=PANEL, fg=MUTED, padx=10, pady=4,
                                 font=(self.ui_font, 9))
        self.lbl_mqtt.pack(side="right", padx=8)
        # Paro de emergencia: manda "paro" a rob_arm/control y corta la rutina en curso
        self.btn_estop = tk.Button(header, text="⏻  PARO DE EMERGENCIA", bg=ERR, fg="#0e1116",
                                   command=self.engine.emergency_stop,
                                   activebackground="#ef4444", activeforeground="#0e1116",
                                   relief="flat", bd=0, highlightthickness=0, cursor="hand2",
                                   font=(self.ui_font, 10, "bold"), padx=14, pady=6)
        self.btn_estop.pack(side="right", padx=(0, 8))

    def build_body(self):
        body = tk.Frame(self.root, bg=BG)
        body.grid(row=1, column=0, sticky="nsew", padx=PAD, pady=PAD)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)

        if self.engine.preview:
            border = tk.Frame(body, bg=BORDER)
            border.grid(row=0, column=0, sticky="nsew", padx=(0, PAD))
            self.video_canvas = tk.Canvas(border, bg="black", highlightthickness=0)
            self.video_canvas.pack(fill="both", expand=True, padx=1, pady=1)
            self.video_item = self.video_canvas.create_image(0, 0, anchor="center", state="hidden")
            self.video_msg = self.video_canvas.create_text(
                0, 0, text="Esperando cámara…", fill=MUTED, font=(self.ui_font, 12))
            self.video_canvas.bind("<Configure>", self.on_video_resize)
            right = tk.Frame(body, bg=BG, width=self.side_w)
            right.grid(row=0, column=1, sticky="ns")
            right.grid_propagate(False)
        else:
            right = tk.Frame(body, bg=BG)
            right.grid(row=0, column=0, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(2, weight=1)
        self.body = body
        self.build_gesture_card(right).grid(row=0, column=0, sticky="ew")
        self.controls_card = self.build_controls_card(right)
        self.controls_card.grid(row=1, column=0, sticky="ew", pady=(PAD, 0))
        self.camera_card = self.build_camera_card(right)
        self.log_card = self.build_log_card(right)
        if not self.compact:
            self.log_card.grid(row=2, column=0, sticky="nsew", pady=(PAD, 0))

    def build_controls_card(self, parent):
        """Velocidad de los servos (All Servos / More options) y rutinas."""
        card = self.card(parent)
        head = tk.Frame(card, bg=PANEL)
        head.pack(fill="x", padx=14, pady=(12, 4))
        tk.Label(head, text="ALL SERVOS", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(side="left")
        self.lbl_speed = tk.Label(head, text="", bg=PANEL, fg=MUTED, font=(self.ui_font, 8))
        self.lbl_speed.pack(side="right")
        row = tk.Frame(card, bg=PANEL)
        row.pack(fill="x", padx=14)
        row.columnconfigure(tuple(range(len(SPEEDS))), weight=1, uniform="spd")
        self.all_btns = {}
        for c, pct in enumerate(SPEEDS):
            b = self.speed_button(row, "%d%%" % pct, lambda p=pct: self.choose_speed("todos", p))
            b.grid(row=0, column=c, sticky="ew",
                   padx=(0 if c == 0 else 2, 0 if c == len(SPEEDS) - 1 else 2))
            self.all_btns[pct] = b
        tk.Button(card, text="More options…", command=self.open_speed_window, bg=PANEL,
                  fg=ACCENT, activebackground=PANEL_2, activeforeground=ACCENT, relief="flat",
                  bd=0, highlightthickness=0, cursor="hand2",
                  font=(self.ui_font, 9, "bold"), pady=4).pack(fill="x", padx=14, pady=(4, 0))

        rhead = self.rhead = tk.Frame(card, bg=PANEL)
        rhead.pack(fill="x", padx=14, pady=(14, 4))
        tk.Label(rhead, text="ROUTINES", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(side="left")
        tk.Button(rhead, text="My routines…", command=self.open_routine_window, bg=PANEL,
                  fg=ACCENT, activebackground=PANEL_2, activeforeground=ACCENT, relief="flat",
                  bd=0, highlightthickness=0, cursor="hand2",
                  font=(self.ui_font, 9, "bold")).pack(side="right")
        grid = self.rgrid = tk.Frame(card, bg=PANEL)
        grid.pack(fill="x", padx=14, pady=(0, 14))
        grid.columnconfigure((0, 1), weight=1, uniform="rut")
        self.routine_buttons = {}
        routine_keys = {"Hello": "heart", "Six-Seven": "liu"}  
        for i, name in enumerate(("Hello", "Six-Seven")):
            key = routine_keys.get(name)
            cmd = (lambda k=key, n=name: self.engine.start_routine(k, n)) if key else None
            b = tk.Button(grid, text=name, bg=PANEL_2, fg=TEXT, activebackground=BORDER,
                          activeforeground=TEXT, relief="flat", bd=0, highlightthickness=0,
                          cursor="hand2", font=(self.ui_font, 10, "bold"), pady=8, command=cmd)
            b.grid(row=i // 2, column=i % 2, sticky="ew",
                   padx=(0, 4) if i % 2 == 0 else (4, 0), pady=(0, 6) if i < 2 else 0)
            self.routine_buttons[name] = b
        # Free move: que gesto mueve cada servo (sale de la tabla JOG)
        guide = self.guide = tk.Frame(card, bg=PANEL)
        tk.Label(guide, text="HOLD A GESTURE", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 4))
        by = {}
        for g, (servo, ang) in JOG.items():
            by.setdefault(servo, []).append((ang, g))
        for r, (servo, items) in enumerate(by.items(), start=1):
            items.sort()
            tk.Label(guide, text=servo, bg=PANEL, fg=TEXT, anchor="w", width=7,
                     font=(self.ui_font, 9, "bold")).grid(row=r, column=0, sticky="w")
            tk.Label(guide, text="◀ " + items[0][1], bg=PANEL, fg=MUTED, anchor="w",
                     font=(self.ui_font, 9)).grid(row=r, column=1, sticky="w", padx=(0, 10))
            tk.Label(guide, text=items[-1][1] + " ▶", bg=PANEL, fg=MUTED, anchor="w",
                     font=(self.ui_font, 9)).grid(row=r, column=2, sticky="w")
        return card

    # ---- Velocidad de los servos ----
    # ---- Pantallas: inicio y modos ----
    def build_home(self):
        home = self.home = tk.Frame(self.root, bg=BG)
        home.columnconfigure((0, 1, 2), weight=1, uniform="tile")
        home.rowconfigure(1, weight=1)
        tk.Label(home, text="Robot Arm", bg=BG, fg=TEXT,
                 font=(self.ui_font, 22, "bold")).grid(row=0, column=0, columnspan=3, pady=(20, 0))
        tk.Label(home, text="Choose how you want to control it", bg=BG, fg=MUTED,
                 font=(self.ui_font, 11)).grid(row=0, column=0, columnspan=3, pady=(76, 0), sticky="n")
        self.tiles = {}
        for c, (key, label) in enumerate(MODES):
            cv = tk.Canvas(home, bg=BG, highlightthickness=0, cursor="hand2")
            cv.grid(row=1, column=c, sticky="nsew", padx=PAD, pady=(56, 28))
            self.tiles[key] = cv
            cv.bind("<Configure>", lambda e, k=key: self.draw_tile(k, False))
            cv.bind("<Enter>", lambda e, k=key: self.draw_tile(k, True))
            cv.bind("<Leave>", lambda e, k=key: self.draw_tile(k, False))
            cv.bind("<Button-1>", lambda e, k=key: self.open_mode(k))

    def draw_tile(self, key, hover):
        cv = self.tiles[key]
        w, h = cv.winfo_width(), cv.winfo_height()
        if w < 20 or h < 20:
            return
        cv.delete("all")
        col = MODE_COLOR[key]
        round_rect(cv, 2, 2, w - 2, h - 2, 18, fill=PANEL_2 if hover else PANEL,
                   outline=col if hover else BORDER, width=2)
        size = min(w * 0.42, h * 0.34)
        cv.create_oval(w / 2 - size * 0.78, h * 0.34 - size * 0.78, w / 2 + size * 0.78,
                       h * 0.34 + size * 0.78, fill=BG, outline="")
        draw_icon(cv, key, w / 2, h * 0.34, size, col)
        label = dict(MODES)[key]
        cv.create_text(w / 2, h * 0.64, text=label, fill=TEXT, font=(self.ui_font, 16, "bold"))
        cv.create_text(w / 2, h * 0.78, text=MODE_INFO[key], fill=MUTED, justify="center",
                       font=(self.ui_font, 10), width=w - 40)

    def show_home(self, initial=False):
        if not initial:
            self.engine.go_home()
        self.body.grid_remove()
        self.btn_home.pack_forget()
        self.btn_log.pack_forget()
        self.mode_icon.pack_forget()
        self.title_lbl.configure(text="Gesture Control", fg=TEXT)
        self.home.grid(row=1, column=0, sticky="nsew", padx=PAD, pady=PAD)

    def open_mode(self, mode):
        self.home.grid_remove()
        self.btn_home.pack(side="left", padx=(0, 12), before=self.title_lbl)
        col = MODE_COLOR[mode]
        self.mode_icon.delete("all")
        draw_icon(self.mode_icon, mode, 17, 17, 30, col)
        self.mode_icon.pack(side="left", padx=(0, 6), before=self.title_lbl)
        if self.compact:
            self.btn_log.pack(side="right", padx=(0, 8))
        self.title_lbl.configure(text=dict(MODES)[mode], fg=col)
        self.body.grid(row=1, column=0, sticky="nsew", padx=PAD, pady=PAD)
        self.engine.set_mode(mode)
        # Free move: velocidad sin rutinas. Routines: velocidad + rutinas. Camera: solo la tarjeta de cámara.
        self.log_page = False
        self.layout_right()
        if mode != "camara":
            if mode == "libre":
                self.rhead.pack_forget(); self.rgrid.pack_forget()
                self.guide.pack(fill="x", padx=14, pady=(10, 12))
            else:
                self.guide.pack_forget()
                self.rhead.pack(fill="x", padx=14, pady=(14, 4)); self.rgrid.pack(fill="x", padx=14, pady=(0, 14))

    def layout_right(self):
        """Columna derecha. En pantallas chicas el registro (log) va en otra 'pagina' con un boton en la cabecera."""
        mode = self.engine.mode
        main, other = ((self.camera_card, self.controls_card) if mode == "camara"
                       else (self.controls_card, self.camera_card))
        other.grid_remove()
        if self.compact and self.log_page:
            main.grid_remove()
            self.log_card.grid(row=1, column=0, rowspan=2, sticky="nsew", pady=(PAD, 0))
        else:
            if self.compact:
                self.log_card.grid_remove()
            main.grid(row=1, column=0, sticky="ew", pady=(PAD, 0))
        if self.compact:
            self.btn_log.configure(text="Controls" if self.log_page else "Log")

    def toggle_log(self):
        self.log_page = not self.log_page
        self.layout_right()

    def build_camera_card(self, parent):
        card = self.card(parent)
        self.cam_btns = {"tapa": {}, "caja": {}}
        self.cam_same = tk.BooleanVar(value=True)
        for which, title in (("tapa", "CAP COLOR"), ("caja", "BOX COLOR")):
            tk.Label(card, text=title, bg=PANEL, fg=MUTED, anchor="w",
                     font=(self.ui_font, 8, "bold")).pack(fill="x", padx=14, pady=(12, 4))
            row = tk.Frame(card, bg=PANEL)
            row.pack(fill="x", padx=14)
            row.columnconfigure((0, 1, 2, 3), weight=1, uniform="col" + which)
            for c, (key, label, color) in enumerate(CAM_COLORS):
                b = tk.Button(row, text=label, bg=PANEL_2, fg=TEXT, activebackground=color,
                              activeforeground=BG, relief="flat", bd=0, highlightthickness=2,
                              highlightbackground=PANEL_2, highlightcolor=color, cursor="hand2",
                              font=(self.ui_font, 10, "bold"), pady=6 if self.compact else 12,
                              command=lambda w=which, k=key: self.pick_color(w, k))
                b.grid(row=0, column=c, sticky="ew", padx=2)
                self.cam_btns[which][key] = b
        tk.Checkbutton(card, text="Box = same color as the cap", variable=self.cam_same, bg=PANEL, fg=TEXT,
                       selectcolor=PANEL_2, activebackground=PANEL, activeforeground=TEXT, bd=0,
                       highlightthickness=0, font=(self.ui_font, 10), anchor="w",
                       command=lambda: self.pick_color("tapa", self.engine.cam_target["tapa"])
                       ).pack(fill="x", padx=14, pady=(10, 0))
        self.btn_cam_go = tk.Button(card, text="START", command=self.toggle_camera, bg=OK, fg=BG,
                                    activebackground=OK, activeforeground=BG, relief="flat", bd=0,
                                    highlightthickness=0, cursor="hand2", font=(self.ui_font, 12, "bold"), pady=12)
        self.btn_cam_go.pack(fill="x", padx=14, pady=(12, 4))
        if not self.compact:
            tk.Label(card, text="Publishes the target to %s.\nThe arm only moves once the vision side is running." % CAM_TOPIC,
                     bg=PANEL, fg=MUTED, justify="left", font=(self.ui_font, 8)).pack(fill="x", padx=14, pady=(0, 12))
        else:
            tk.Frame(card, bg=PANEL, height=8).pack()
        self.refresh_camera()
        return card

    def pick_color(self, which, key):
        t = self.engine.cam_target
        if which == "tapa":
            self.engine.set_cam_target(tapa=key, caja=key if self.cam_same.get() else t["caja"])
        else:
            self.cam_same.set(False)
            self.engine.set_cam_target(caja=key)
        self.refresh_camera()

    def toggle_camera(self):
        self.engine.set_cam_target(activo=not self.engine.cam_target["activo"])
        self.refresh_camera()

    def refresh_camera(self):
        t = self.engine.cam_target
        for which in ("tapa", "caja"):
            for key, b in self.cam_btns[which].items():
                on = (t[which] == key)
                col = {k: c for k, _, c in CAM_COLORS}[key]
                b.configure(bg=col if on else PANEL_2, fg=BG if on else TEXT, highlightbackground=col if on else PANEL_2)
        on = t["activo"]
        self.btn_cam_go.configure(text="STOP" if on else "START", bg=ERR if on else OK, activebackground=ERR if on else OK)

    def speed_button(self, parent, text, command, width=None, pady=6):
        return tk.Button(parent, text=text, command=command, width=width, bg=PANEL_2, fg=TEXT,
                         activebackground=BORDER, activeforeground=TEXT, relief="flat", bd=0,
                         highlightthickness=0, cursor="hand2", font=(self.ui_font, 9, "bold"),
                         pady=pady)

    @staticmethod
    def paint(btn, on):
        btn.configure(bg=ACCENT if on else PANEL_2, fg=BG if on else TEXT,
                      activebackground=ACCENT if on else BORDER,
                      activeforeground=BG if on else TEXT)

    def choose_speed(self, servo, pct):
        """servo: 'todos' o el nombre de un servo; pct: 10, 25, 50, 75 o 100."""
        if not self.engine.set_speed(servo, pct):
            return                                   # no se envió: no se marca como elegido
        for s in (SERVOS if servo == "todos" else (servo,)):
            self.servo_pct[s] = pct
        self.refresh_speed()

    def refresh_speed(self):
        """Marca los botones elegidos en la pantalla principal y en la ventana de opciones."""
        chosen = set(self.servo_pct.values())
        common = next(iter(chosen)) if len(chosen) == 1 else None
        for pct, b in self.all_btns.items():
            self.paint(b, pct == common)
        if len(chosen) > 1:
            info = "custom"
        elif common is None:
            info = "default %d ms" % DEFAULT_MS
        else:
            info = "%d ms/deg" % SPEED_MS[common]
        self.lbl_speed.configure(text=info)
        for servo, btns in self.servo_btns.items():
            pct = self.servo_pct[servo]
            for p, b in btns.items():
                self.paint(b, p == pct)
            self.servo_lbl[servo].configure(
                text="%d ms" % (DEFAULT_MS if pct is None else SPEED_MS[pct]))

    def open_speed_window(self):
        if self.speed_win is not None and self.speed_win.winfo_exists():
            self.speed_win.lift()
            return
        win = self.speed_win = tk.Toplevel(self.root)
        win.title("Servo speed")
        win.configure(bg=BG)
        win.transient(self.root)
        win.resizable(False, False)
        win.protocol("WM_DELETE_WINDOW", self.close_speed_window)
        m = PAD + 4
        tk.Label(win, text="SERVO SPEED", bg=BG, fg=TEXT, anchor="w",
                 font=(self.ui_font, 13, "bold")).pack(fill="x", padx=m, pady=(m, 0))
        tk.Label(win, text="Choose an option to change the velocity of each servo.\n"
                           "If none is chosen, the default is %d ms per degree." % DEFAULT_MS,
                 bg=BG, fg=MUTED, anchor="w", justify="left",
                 font=(self.ui_font, 10)).pack(fill="x", padx=m, pady=(2, 8))
        card = self.card(win)
        card.pack(padx=m)
        self.servo_btns, self.servo_lbl = {}, {}
        for r, servo in enumerate(SERVOS):
            tk.Label(card, text=SERVO_LABELS[servo], width=8, anchor="w", bg=PANEL, fg=TEXT,
                     font=(self.ui_font, 10, "bold")).grid(row=r, column=0, padx=(14, 6), pady=4)
            self.servo_btns[servo] = {}
            for c, pct in enumerate(SPEEDS):
                b = self.speed_button(card, "%d%%" % pct,
                                      lambda s=servo, p=pct: self.choose_speed(s, p), width=5)
                b.grid(row=r, column=c + 1, padx=2, pady=4)
                self.servo_btns[servo][pct] = b
            lbl = tk.Label(card, text="", width=7, anchor="e", bg=PANEL, fg=MUTED,
                           font=(self.mono_font, 9))
            lbl.grid(row=r, column=len(SPEEDS) + 1, padx=(6, 14))
            self.servo_lbl[servo] = lbl
        tk.Label(win, text="Higher %% = faster:  100%% = %d ms per degree,  10%% = %d ms per degree."
                           % (SPEED_MS[100], SPEED_MS[10]), bg=BG, fg=MUTED, anchor="w",
                 font=(self.ui_font, 9)).pack(fill="x", padx=m, pady=(8, 0))
        self.speed_button(win, "Close", self.close_speed_window, width=10).pack(pady=m)
        self.refresh_speed()
        win.update_idletasks()
        x = self.root.winfo_rootx() + max(0, (self.root.winfo_width() - win.winfo_width()) // 2)
        y = self.root.winfo_rooty() + max(0, (self.root.winfo_height() - win.winfo_height()) // 2)
        win.geometry("+%d+%d" % (x, y))

    def close_speed_window(self):
        self.servo_btns, self.servo_lbl = {}, {}
        if self.speed_win is not None and self.speed_win.winfo_exists():
            self.speed_win.destroy()
        self.speed_win = None

    # ---- Rutinas del usuario (ventana "My routines") ----
    def free_gestures(self):
        """Clases del modelo que no son de los 14 fijos ni fist/palm: sirven de disparador."""
        fixed = set(GESTURES) | {RESUME_GESTURE, HALT_GESTURE}
        return [c for c in self.engine.classes if c.lower() not in fixed]

    def make_listbox(self, parent, height, width=34):
        lb = tk.Listbox(parent, height=height, width=width, bg="#0b0d12", fg=TEXT,
                        selectbackground=ACCENT, selectforeground=BG, relief="flat", bd=0,
                        highlightthickness=1, highlightbackground=BORDER, activestyle="none",
                        exportselection=False, font=(self.mono_font, 9))
        lb.pack(fill="x", padx=14)
        return lb

    def rt_say(self, text, color=MUTED):
        if self.rt_status is not None:
            self.rt_status.configure(text=text, fg=color)

    def open_routine_window(self):
        if self.routine_win is not None and self.routine_win.winfo_exists():
            self.routine_win.lift()
            return
        win = self.routine_win = tk.Toplevel(self.root)
        win.title("My routines")
        win.configure(bg=BG)
        win.transient(self.root)
        win.resizable(False, False)
        win.protocol("WM_DELETE_WINDOW", self.close_routine_window)
        self.steps, self.step_wait, self.editing = [], 1000, None
        m = PAD + 4

        head = tk.Frame(win, bg=BG)
        head.pack(fill="x", padx=m, pady=(m, 0))
        tk.Label(head, text="MY ROUTINES", bg=BG, fg=TEXT,
                 font=(self.ui_font, 13, "bold")).pack(side="left")
        tk.Button(head, text="⏻  PARO DE EMERGENCIA", command=self.engine.emergency_stop,
                  bg=ERR, fg=BG, activebackground="#ef4444", activeforeground=BG, relief="flat",
                  bd=0, highlightthickness=0, cursor="hand2", font=(self.ui_font, 10, "bold"),
                  padx=12, pady=4).pack(side="right")
        tk.Label(win, text="Add gestures one by one; each step is sent as if you made it with "
                           "your hand. Routines stay saved on this device.", bg=BG, fg=MUTED,
                 anchor="w", justify="left", wraplength=720,
                 font=(self.ui_font, 9)).pack(fill="x", padx=m, pady=(2, 8))

        body = tk.Frame(win, bg=BG)
        body.pack(padx=m)
        left, right = self.card(body), self.card(body)
        left.grid(row=0, column=0, sticky="n")
        right.grid(row=0, column=1, sticky="n", padx=(PAD, 0))

        # -- izquierda: nombre + gesto disparador, gestos, espera --
        top = tk.Frame(left, bg=PANEL)
        top.pack(fill="x", padx=14, pady=(12, 0))
        top.columnconfigure(0, weight=1)
        tk.Label(top, text="NAME", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).grid(row=0, column=0, sticky="w")
        tk.Label(top, text="TRIGGER GESTURE", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).grid(row=0, column=1, sticky="w", padx=(8, 0))
        self.rt_name = tk.Entry(top, bg=PANEL_2, fg=TEXT, insertbackground=TEXT, relief="flat",
                                bd=0, highlightthickness=1, highlightbackground=BORDER,
                                highlightcolor=ACCENT, font=(self.ui_font, 11))
        self.rt_name.grid(row=1, column=0, sticky="ew", ipady=5)
        free = self.free_gestures()
        self.rt_trigger = tk.StringVar(value=NO_TRIGGER)
        if free:
            menu = tk.OptionMenu(top, self.rt_trigger, NO_TRIGGER, *free)
            menu.configure(width=12, bg=PANEL_2, fg=TEXT, activebackground=BORDER,
                           activeforeground=TEXT, relief="flat", bd=0, highlightthickness=0,
                           anchor="w", font=(self.ui_font, 10))
            menu["menu"].configure(bg=PANEL_2, fg=TEXT, activebackground=ACCENT,
                                   activeforeground=BG, bd=0, font=(self.ui_font, 10))
            menu.grid(row=1, column=1, sticky="ew", padx=(8, 0), ipady=2)
        else:
            tk.Label(top, text="none available", bg=PANEL, fg=MUTED,
                     font=(self.ui_font, 9)).grid(row=1, column=1, padx=(8, 0))
        tk.Label(left, text="ADD A GESTURE", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(fill="x", padx=14, pady=(12, 4))
        pal = tk.Frame(left, bg=PANEL)
        pal.pack(padx=14)
        for i, g in enumerate(GESTURES):
            self.speed_button(pal, g, lambda g=g: self.add_step(g), width=10, pady=4).grid(
                row=i // 5, column=i % 5, padx=2, pady=2)
        tk.Label(left, text="WAIT AFTER EACH STEP", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(fill="x", padx=14, pady=(12, 4))
        wrow = tk.Frame(left, bg=PANEL)
        wrow.pack(fill="x", padx=14, pady=(0, 14))
        self.rt_wait_btns = {}
        for ms in WAIT_CHOICES:
            b = self.speed_button(wrow, "%g s" % (ms / 1000), lambda v=ms: self.set_wait(v),
                                  width=6, pady=4)
            b.pack(side="left", padx=(0, 4))
            self.rt_wait_btns[ms] = b
        self.set_wait(self.step_wait)

        # -- derecha: pasos y rutinas guardadas --
        tk.Label(right, text="STEPS", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(fill="x", padx=14, pady=(12, 4))
        self.rt_steps_lb = self.make_listbox(right, 6)
        row = tk.Frame(right, bg=PANEL)
        row.pack(fill="x", padx=14, pady=(4, 0))
        self.speed_button(row, "Undo last", self.undo_step, pady=4).pack(
            side="left", fill="x", expand=True, padx=(0, 2))
        self.speed_button(row, "Clear", self.clear_steps, pady=4).pack(
            side="left", fill="x", expand=True, padx=(2, 0))
        tk.Button(right, text="Save routine", command=self.save_routine, bg=ACCENT, fg=BG,
                  activebackground=ACCENT, activeforeground=BG, relief="flat", bd=0,
                  highlightthickness=0, cursor="hand2", font=(self.ui_font, 10, "bold"),
                  pady=5).pack(fill="x", padx=14, pady=(6, 0))
        shead = tk.Frame(right, bg=PANEL)
        shead.pack(fill="x", padx=14, pady=(10, 4))
        tk.Label(shead, text="SAVED  (name [trigger] (steps))", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(side="left")
        tk.Button(shead, text="Delete all", command=self.delete_all_routines, bg=PANEL, fg=MUTED,
                  activebackground=PANEL_2, activeforeground=ERR, relief="flat", bd=0,
                  highlightthickness=0, cursor="hand2",
                  font=(self.ui_font, 8, "bold")).pack(side="right")
        self.rt_saved_lb = self.make_listbox(right, 3)
        row2 = tk.Frame(right, bg=PANEL)
        row2.pack(fill="x", padx=14, pady=(4, 12))
        for text, cmd in (("Run", self.run_saved), ("Edit", self.edit_saved),
                          ("Delete", self.delete_saved)):
            self.speed_button(row2, text, cmd, pady=4).pack(
                side="left", fill="x", expand=True, padx=1)

        self.rt_status = tk.Label(win, text="", bg=BG, fg=MUTED, anchor="w", justify="left",
                                  wraplength=720, font=(self.ui_font, 9))
        self.rt_status.pack(fill="x", padx=m, pady=(6, m))
        self.refresh_steps()
        self.refresh_saved()
        if not free:
            self.rt_say("No free gestures in the model yet. Train new ones and they will "
                        "appear in TRIGGER GESTURE.")
        win.update_idletasks()
        x = self.root.winfo_rootx() + max(0, (self.root.winfo_width() - win.winfo_width()) // 2)
        y = self.root.winfo_rooty() + max(0, (self.root.winfo_height() - win.winfo_height()) // 2)
        win.geometry("+%d+%d" % (x, y))

    def close_routine_window(self):
        self.rt_name = self.rt_steps_lb = self.rt_saved_lb = self.rt_status = self.rt_trigger = None
        self.rt_wait_btns = {}
        if self.routine_win is not None and self.routine_win.winfo_exists():
            self.routine_win.destroy()
        self.routine_win = None

    def set_wait(self, ms):
        self.step_wait = ms
        for v, b in self.rt_wait_btns.items():
            self.paint(b, v == ms)

    def add_step(self, gesture):
        if len(self.steps) >= MAX_USER_STEPS:
            self.rt_say("Maximum %d steps per routine" % MAX_USER_STEPS, WARN)
            return
        self.steps.append([gesture, self.step_wait])
        self.refresh_steps()

    def undo_step(self):
        if self.steps:
            self.steps.pop()
            self.refresh_steps()

    def clear_steps(self):
        self.steps = []
        self.refresh_steps()

    def refresh_steps(self):
        lb = self.rt_steps_lb
        lb.delete(0, "end")
        for i, (g, w) in enumerate(self.steps, 1):
            lb.insert("end", "%2d  %-12s %g s" % (i, g, w / 1000))
        lb.see("end")

    def refresh_saved(self):
        lb = self.rt_saved_lb
        lb.delete(0, "end")
        for name, r in self.user_routines.items():
            tag = "  [%s]" % r["trigger"] if r["trigger"] else ""
            lb.insert("end", "%s%s  (%d)" % (name, tag, len(r["steps"])))

    def selected_routine(self):
        sel = self.rt_saved_lb.curselection()
        if not sel:
            self.rt_say("Select a saved routine first", WARN)
            return None
        return list(self.user_routines)[sel[0]]

    def store(self, routines):
        """Guarda en disco y, si salió bien, actualiza la lista y los disparadores del motor."""
        try:
            save_user_routines(routines)
        except OSError as e:
            self.rt_say("Could not save: %s" % e, ERR)
            return False
        self.user_routines = routines
        self.engine.set_triggers(routines)
        self.refresh_saved()
        return True

    def save_routine(self):
        name = self.rt_name.get().strip()[:40]
        trigger = self.rt_trigger.get()
        trigger = None if trigger == NO_TRIGGER else trigger
        if not name:
            self.rt_say("Write a name for the routine first", WARN)
            return
        if not self.steps:
            self.rt_say("Add at least one gesture", WARN)
            return
        if (name in self.user_routines and name != self.editing and
                not messagebox.askyesno("Replace routine", "A routine called “%s” already "
                                        "exists. Replace it?" % name, parent=self.routine_win)):
            return
        updated = {n: dict(r) for n, r in self.user_routines.items()}
        if trigger:
            for other, r in updated.items():       # un gesto solo puede disparar una rutina
                if other != name and (r["trigger"] or "").lower() == trigger.lower():
                    if not messagebox.askyesno(
                            "Gesture already in use",
                            "“%s” already starts “%s”.\nAssign it to “%s” instead? “%s” will "
                            "stay saved, without a trigger." % (trigger, other, name, other),
                            parent=self.routine_win):
                        return
                    r["trigger"] = None
        updated[name] = {"trigger": trigger, "steps": [list(s) for s in self.steps]}
        if self.store(updated):
            self.editing = name
            self.rt_say("Saved “%s” (%d steps)%s" % (
                name, len(self.steps), "  ·  starts with %s" % trigger if trigger else ""), OK)

    def run_saved(self):
        name = self.selected_routine()
        if name is None:
            return
        started = self.engine.start_routine(None, name, steps=self.user_routines[name]["steps"],
                                            send=self.engine.send_gesture)
        if started:
            self.rt_say("Running “%s”…" % name, OK)
        else:
            self.rt_say("Not started: emergency stop active or another routine is running "
                        "(see ERRORES tab)", ERR)

    def edit_saved(self):
        name = self.selected_routine()
        if name is None:
            return
        r = self.user_routines[name]
        self.steps = [list(s) for s in r["steps"]]
        self.editing = name
        self.rt_name.delete(0, "end")
        self.rt_name.insert(0, name)
        self.rt_trigger.set(r["trigger"] or NO_TRIGGER)
        self.refresh_steps()
        self.rt_say("Editing “%s”. Press Save routine when done" % name)

    def delete_saved(self):
        name = self.selected_routine()
        if name is None:
            return
        if messagebox.askyesno("Delete routine", "Delete “%s”?" % name, parent=self.routine_win):
            updated = dict(self.user_routines)
            del updated[name]
            if self.store(updated):
                self.rt_say("Deleted “%s”" % name)

    def delete_all_routines(self):
        if not self.user_routines:
            self.rt_say("There are no saved routines")
            return
        if messagebox.askyesno("Delete all", "Delete all %d saved routines?"
                               % len(self.user_routines), parent=self.routine_win):
            if self.store({}):
                self.rt_say("All routines deleted")

    def build_gesture_card(self, parent):
        card = self.card(parent)
        tk.Label(card, text="GESTO DETECTADO", bg=PANEL, fg=MUTED, anchor="w",
                 font=(self.ui_font, 8, "bold")).pack(fill="x", padx=14, pady=(12, 0))
        self.lbl_gesture = tk.Label(card, text="Sin mano", bg=PANEL, fg=MUTED, anchor="w",
                                    justify="left", font=(self.ui_font, 16 if self.compact else 24, "bold"),
                                    wraplength=self.side_w - 40)
        self.lbl_gesture.pack(fill="x", padx=14)
        row = tk.Frame(card, bg=PANEL)
        row.pack(fill="x", padx=14, pady=(2, 14))
        self.bar = tk.Canvas(row, width=BAR_W - (40 if self.compact else 0), height=8, bg=PANEL_2, highlightthickness=0)
        self.bar.pack(side="left")
        self.bar_fill = self.bar.create_rectangle(0, 0, 0, 8, fill=MUTED, outline="")
        self.lbl_pct = tk.Label(row, text="", bg=PANEL, fg=TEXT, width=5, anchor="e",
                                font=(self.mono_font, 10, "bold"))
        self.lbl_pct.pack(side="right")
        return card

    def build_log_card(self, parent):
        card = self.card(parent)
        tabs = tk.Frame(card, bg=PANEL)
        tabs.pack(fill="x")
        self.tab_sent = tk.Label(tabs, text="ENVIADO", cursor="hand2", padx=14, pady=8,
                                 font=(self.ui_font, 8, "bold"))
        self.tab_sent.pack(side="left")
        self.tab_err = tk.Label(tabs, text="ERRORES", cursor="hand2", padx=14, pady=8,
                                font=(self.ui_font, 8, "bold"))
        self.tab_err.pack(side="left")
        self.tab_sent.bind("<Button-1>", lambda e: self.show_log("sent"))
        self.tab_err.bind("<Button-1>", lambda e: self.show_log("err"))
        holder = tk.Frame(card, bg="#0b0d12")
        holder.pack(fill="both", expand=True)
        self.txt_sent = self.make_log(holder, OK)
        self.txt_err = self.make_log(holder, ERR)
        self.show_log("sent")
        return card

    def make_log(self, parent, color):
        txt = tk.Text(parent, bg="#0b0d12", fg=color, relief="flat", bd=0, highlightthickness=0,
                      font=(self.mono_font, 9), wrap="word", height=4, padx=10, pady=8,
                      state="disabled", cursor="arrow")
        txt.tag_configure("ts", foreground=MUTED)
        txt.tag_configure("msg", foreground=color)
        return txt

    def show_log(self, which):
        self.active_log = which
        self.txt_sent.pack_forget()
        self.txt_err.pack_forget()
        (self.txt_sent if which == "sent" else self.txt_err).pack(fill="both", expand=True)
        if which == "err":
            self._err_unseen = 0
        self.tab_sent.configure(bg=PANEL_2 if which == "sent" else PANEL,
                                fg=TEXT if which == "sent" else MUTED)
        self.update_error_tab()

    def update_error_tab(self):
        active = self.active_log == "err"
        label = "ERRORES" + (" (%d)" % self._err_unseen if self._err_unseen else "")
        fg = ERR if self._err_unseen else (TEXT if active else MUTED)
        self.tab_err.configure(text=label, fg=fg, bg=PANEL_2 if active else PANEL)

    def toggle_fullscreen(self):
        current = str(self.root.attributes("-fullscreen")).lower() in ("1", "true")
        self.root.attributes("-fullscreen", not current)

    # ---- Actualización ----
    def set(self, key, widget, **kw):
        if self.shown.get(key) != kw:           # Tk es lento en la Raspberry: solo si cambió
            widget.configure(**kw)
            self.shown[key] = kw

    def add_log(self, kind, text):
        widget = self.txt_sent if kind == "sent" else self.txt_err
        widget.configure(state="normal")
        widget.insert("end", time.strftime("%H:%M:%S") + "  ", "ts")
        widget.insert("end", text + "\n", "msg")
        lines = int(float(widget.index("end-1c")))
        if lines > MAX_LOG_LINES:
            widget.delete("1.0", "%d.0" % (lines - MAX_LOG_LINES))
        widget.see("end")
        widget.configure(state="disabled")
        if kind == "err" and self.active_log != "err":
            self._err_unseen += 1
            self.update_error_tab()

    def on_video_resize(self, event):
        self.engine.preview_box = (max(event.width, 50), max(event.height, 50))
        self.video_canvas.coords(self.video_msg, event.width // 2, event.height // 2)

    def show_frame(self, frame_rgb):
        img = ImageTk.PhotoImage(Image.fromarray(frame_rgb))
        self._imgtk = img                       # guardar referencia o Tk la borra
        self.video_canvas.itemconfigure(self.video_item, image=img, state="normal")
        self.video_canvas.coords(self.video_item, self.video_canvas.winfo_width() // 2,
                                 self.video_canvas.winfo_height() // 2)
        self.video_canvas.itemconfigure(self.video_msg, state="hidden")

    def poll(self):
        text, pct, color, mqtt_state, frame = self.engine.snapshot()
        self.set("g", self.lbl_gesture, text=text, fg=color)
        if pct is None:
            self.set("p", self.lbl_pct, text="")
            if self.shown.get("bar") != (0, MUTED):
                self.bar.coords(self.bar_fill, 0, 0, 0, 8)
                self.shown["bar"] = (0, MUTED)
        else:
            self.set("p", self.lbl_pct, text="%d%%" % pct)
            if self.shown.get("bar") != (pct, color):
                self.bar.coords(self.bar_fill, 0, 0, BAR_W * pct / 100, 8)
                self.bar.itemconfigure(self.bar_fill, fill=color)
                self.shown["bar"] = (pct, color)
        label, mcolor = self.MQTT_LOOK[mqtt_state]
        self.set("m", self.lbl_mqtt, text=label, fg=mcolor)

        while True:
            try:
                kind, msg = self.engine.events.get_nowait()
            except queue.Empty:
                break
            self.add_log(kind, msg)

        if frame is not None and frame is not self._last_frame:
            self._last_frame = frame
            self.show_frame(frame)
        self.root.after(POLL_MS, self.poll)

    def close(self):
        self.engine.stop()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fullscreen", action="store_true")
    parser.add_argument("--usb", action="store_true", help="forzar webcam USB en vez de Picamera2")
    parser.add_argument("--broker", default=MQTT_BROKER,
                        help="IP del broker MQTT (default %s)" % MQTT_BROKER)
    parser.add_argument("--port", type=int, default=MQTT_PORT)
    parser.add_argument("--topic", default=MQTT_TOPIC)
    parser.add_argument("--backend", choices=("auto", "tflite", "mediapipe"), default="auto",
                        help="detector de mano (auto: TFLite si se puede, si no MediaPipe)")
    parser.add_argument("--no-preview", action="store_true", help="no mostrar el video (más rápido)")
    args = parser.parse_args()

    for path in (HAND_MODEL, GESTURE_MODEL):
        if not os.path.exists(path):
            sys.exit("Falta el archivo: " + path)

    try:
        camera = Camera(force_usb=args.usb)
    except Exception as e:
        sys.exit("No se pudo abrir la cámara: %s" % e)
    engine = GestureEngine(camera, preview=not args.no_preview,
                           broker=args.broker, port=args.port, topic=args.topic,
                           backend=args.backend)
    engine.start()
    root = tk.Tk()
    App(root, engine, fullscreen=args.fullscreen)
    root.mainloop()


if __name__ == "__main__":
    main()