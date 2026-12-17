"""
============================================================================
 Controle pelo OBS + Face Tracking - Cisco PrecisionHD (via ESP32)
============================================================================
 Roda FORA do OBS (Python 3.13) e conversa com ele pelo OBS WebSocket.
 NÃO adicione este arquivo em Ferramentas > Scripts do OBS: rode pelo
 "Iniciar tracker.bat".

 O que faz:
   - Troca de cena no OBS -> câmera vai pro preset da cena
   - Cena marcada pra tracking -> câmera segue o rosto automaticamente
   - Movimento suave: zona morta com histerese, velocidade proporcional,
     curva de aceleração e rampa (sem trancos), pan e tilt independentes
   - Perdeu o rosto -> desacelera e para (não sai procurando sozinha)

 Como marcar as cenas (no próprio nome da cena no OBS):
   "Púlpito [P1]"           -> chama o preset 1
   "Louvor [P2]"            -> chama o preset 2
   "Pregador [P1][FT]"      -> vai pro preset 1 e depois ativa o tracking
   "Pregação livre [FT]"    -> ativa o tracking sem mudar de preset
   Cenas sem marcação       -> não mexem na câmera

 Instalação (uma vez):
   py -3.13 -m pip install opencv-python numpy obsws-python

 No OBS: Ferramentas > Configurações do Servidor WebSocket > Ativar
         (anote a porta e a senha e coloque na configuração abaixo)

 Uso:
   py -3.13 obs_camera_tracker.py

 Teclas na janela de prévia:  T = liga/desliga tracking manual   Q = sair
============================================================================
"""

import base64
import json
import os
import re
import socket
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import obsws_python as obs

# =============================== CONFIGURAÇÃO ===============================
ESP_HOST = "camera.local"       # IP do ESP32 (ex.: "192.168.0.50") ou "camera.local"
VISCA_PORT = 52381

OBS_HOST = "localhost"
OBS_PORT = 4455
OBS_PASSWORD = ""               # senha do WebSocket do OBS

CAMERA_SOURCE = "ptz"           # nome EXATO da fonte da câmera no OBS

DOCK_PORT = 8770                # doca do OBS: http://localhost:8770

ANALYSIS_W, ANALYSIS_H = 512, 288   # resolução usada na análise (leve)
FPS = 15                            # quadros analisados por segundo
SHOW_PREVIEW = True                 # janela com o rosto marcado

PRESET_SETTLE_S = 3.0           # espera o preset chegar antes de rastrear

# --- Enquadramento (posição desejada do rosto na imagem, 0..1) ---
TARGET_X = 0.50                 # centro horizontal
TARGET_Y = 0.38                 # um pouco acima do meio (espaço da cabeça)

# --- Modo de controle ---
# "position": lê a posição da câmera e manda movimentos absolutos suaves
#             (como auto-tracking profissional). Requer firmware 2.0. (recomendado)
#             Se a câmera não responder à posição, cai pro modo "smooth".
# "smooth": movimento contínuo com rampa, prevendo o atraso da imagem pra
#           desacelerar antes do ponto (fluido, sem oscilar).
# "pulse":  toques curtos com pausa (preciso, mas dá solavancos)
# "continuous": contínuo simples, sem previsão (pode oscilar)
CONTROL_MODE = "position"

# --- Modo posição ---
MOVE_SPEED_MIN, MOVE_SPEED_MAX = 1, 3   # velocidade dos reenquadramentos
                                        # (com firmware 2.1: 1 = bem lento)
LEAD_S = 0.8                    # antecipa o movimento de quem está andando
SETTLE_EXTRA_S = 0.25           # espera extra após parar, antes de medir de novo
ZOOM_BUCKET = 1024              # agrupa calibrações por faixa de zoom
# Limites de segurança (unidades da câmera). None = sem limite.
# Dica: aponte a câmera pro limite e veja os valores em /api?cmd=pos
PAN_LIMITS = (None, None)       # (mínimo, máximo)
TILT_LIMITS = (None, None)
# Perdeu a pessoa por mais que isso: volta pro preset (None = fica parada)
LOST_RETURN_S = 10.0
LOST_RETURN_PRESET = None

# --- Modo suave ---
PRED_LATENCY_S = 0.45           # atraso total (imagem + análise + comando)
SMOOTH_GAIN_PAN = 0.35          # chute inicial: quanto a imagem anda por s
SMOOTH_GAIN_TILT = 0.5          #   por nível de velocidade (aprende sozinho)

# --- Área de tolerância (fração da metade da imagem) ---
# A câmera só começa a se mexer quando o rosto sai da área *_START e para
# quando volta pra dentro da *_STOP. Valores maiores = câmera mais calma.
PAN_DZ_START, PAN_DZ_STOP = 0.30, 0.10
TILT_DZ_START, TILT_DZ_STOP = 0.38, 0.14
PULSE_SETTLE_S = 0.55           # espera após cada toque (atraso da imagem)
PULSE_MIN_S, PULSE_MAX_S = 0.05, 0.6
PULSE_FRACTION = 0.6            # corrige 60% do erro por toque (sem passar)
PULSE_GAIN_PAN = 2.0            # chute inicial: quanto a imagem anda por segundo
PULSE_GAIN_TILT = 2.5           # (o programa aprende o valor real sozinho)
PULSE_EXTRA_S = 0.12            # a câmera anda mais um pouco depois do "parar"
                                # (atraso do comando); o programa ajusta sozinho

# --- Suavidade (modo contínuo) ---
DEADZONE_START = 0.18           # começa a mover só se o erro passar disso
DEADZONE_STOP = 0.07            # para quando o erro cair abaixo disso
PAN_MIN, PAN_MAX = 1, 4         # velocidades VISCA de pan (1..24)
TILT_MIN, TILT_MAX = 1, 3       # velocidades VISCA de tilt (1..20)
SPEED_CURVE = 1.7               # >1 = mais devagar perto do alvo
RAMP_UP_S = 0.09                # tempo pra subir 1 nível de velocidade
RAMP_DOWN_S = 0.06              # tempo pra descer 1 nível
SMOOTHING = 0.45                # suavização da posição (0..1, maior = mais rápido)

# --- Direção dos motores ---
# Se a câmera gira pro lado ERRADO, troque pra True. Com AUTO_CALIBRATE ligado
# o programa descobre sozinho e salva em "calibracao.json" (apague o arquivo
# pra recalibrar, por exemplo se mudar a câmera de lugar/posição).
INVERT_PAN = False
INVERT_TILT = False
AUTO_CALIBRATE = True
CALIB_WINDOW_S = 0.8            # tempo observando se o erro diminui ou aumenta
CALIB_DELTA = 0.12              # quanto o erro precisa mudar pra decidir
LOST_GRACE_S = 1.5              # tempo sem rosto antes de desistir dele
JUMP_LIMIT = 0.40               # quanto o rosto pode "pular" entre quadros
                                # (fração da largura) e ainda ser a mesma pessoa

# --- Detecção ---
MIN_SCORE = 0.60                # confiança mínima do detector
MIN_FACE_FRAC = 0.025           # ignora rostos menores que 2,5% da largura

# --- Zoom automático (opcional, experimental) ---
AUTO_ZOOM = False
ZOOM_TARGET = 0.16              # altura do rosto / altura da imagem
ZOOM_TOL = 0.05
ZOOM_SPEED = 1                  # 0..7

MODEL_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")
MODEL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "face_detection_yunet_2023mar.onnx")
CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "calibracao.json")
# ============================================================================


# ------------------------------- Câmera -------------------------------------
class Camera:
    """Envia VISCA puro por UDP pro ESP32 e usa a API HTTP pros presets."""

    def __init__(self, host):
        self.host = host
        self.addr = (host, VISCA_PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.last_drive = None
        self.last_zoom = None

    def _send(self, data):
        try:
            self.sock.sendto(bytes(data), self.addr)
        except OSError as e:
            print(f"[camera] erro UDP: {e}")
        self._drain()

    def _drain(self):
        try:
            while True:
                self.sock.recvfrom(64)
        except (BlockingIOError, OSError):
            pass

    def drive(self, pan_dir, tilt_dir, pan_speed, tilt_speed):
        """pan_dir: -1 esq, 0, 1 dir | tilt_dir: 1 cima, 0, -1 baixo"""
        pan_speed = max(1, min(0x18, int(pan_speed)))
        tilt_speed = max(1, min(0x14, int(tilt_speed)))
        key = (pan_dir, tilt_dir,
               pan_speed if pan_dir else 0, tilt_speed if tilt_dir else 0)
        if key == self.last_drive:
            return
        self.last_drive = key
        xx = {-1: 0x01, 1: 0x02, 0: 0x03}[pan_dir]
        yy = {1: 0x01, -1: 0x02, 0: 0x03}[tilt_dir]
        self._send([0x81, 0x01, 0x06, 0x01, pan_speed, tilt_speed, xx, yy, 0xFF])

    def stop(self):
        self.last_drive = None
        self.drive(0, 0, 1, 1)

    def prepare(self):
        """Desliga o controle por IR da câmera. Sem isso a Cisco ignora a
        velocidade VISCA e acelera sozinha. A câmera esquece essa configuração
        quando é desligada, então mandamos sempre que o tracking começa."""
        self._send([0x81, 0x01, 0x06, 0x09, 0x03, 0xFF])
        time.sleep(0.1)

    def zoom(self, direction):
        """1 aproxima, -1 afasta, 0 para"""
        if direction == self.last_zoom:
            return
        self.last_zoom = direction
        p = 0x00
        if direction > 0:
            p = 0x20 | ZOOM_SPEED
        elif direction < 0:
            p = 0x30 | ZOOM_SPEED
        self._send([0x81, 0x01, 0x04, 0x07, p, 0xFF])

    def recall_preset(self, n):
        url = f"http://{self.host}/api?cmd=recall&n={n}"
        try:
            with urllib.request.urlopen(url, timeout=3) as r:
                print(f"[camera] {r.read().decode(errors='ignore')}")
        except OSError as e:
            print(f"[camera] erro ao chamar preset {n}: {e}")


# --------------------------- Controle de um eixo ----------------------------
class Axis:
    """Zona morta com histerese + velocidade proporcional + rampa."""

    def __init__(self, vmin, vmax, dz_start=None, dz_stop=None):
        self.vmin, self.vmax = vmin, vmax
        self.dz_start = DEADZONE_START if dz_start is None else dz_start
        self.dz_stop = DEADZONE_STOP if dz_stop is None else dz_stop
        self.reset()

    def reset(self):
        self.active = False
        self.dir = 0
        self.speed = 0
        self.t_last = 0.0

    def update(self, err, now):
        mag = abs(err)
        if self.active and mag < self.dz_stop:
            self.active = False
        elif not self.active and mag > self.dz_start:
            self.active = True

        want_dir, want = 0, 0
        if self.active:
            want_dir = 1 if err > 0 else -1
            x = (mag - self.dz_stop) / (1.0 - self.dz_stop)
            x = max(0.0, min(1.0, x))
            want = round(self.vmin + (self.vmax - self.vmin) * (x ** SPEED_CURVE))

        if self.speed == 0:
            self.dir = want_dir
        target = want if want_dir == self.dir else 0  # inverter = parar antes

        if self.speed < target and now - self.t_last >= RAMP_UP_S:
            self.speed += 1
            self.t_last = now
        elif self.speed > target and now - self.t_last >= RAMP_DOWN_S:
            self.speed -= 1
            self.t_last = now

        if self.speed == 0:
            return 0, 1
        return self.dir, self.speed


# ------------------------------ Detector ------------------------------------
def load_detector():
    if not os.path.exists(MODEL_FILE):
        print("[tracker] baixando modelo de detecção de rosto...")
        urllib.request.urlretrieve(MODEL_URL, MODEL_FILE)
    return cv2.FaceDetectorYN.create(MODEL_FILE, "", (ANALYSIS_W, ANALYSIS_H),
                                     score_threshold=MIN_SCORE,
                                     nms_threshold=0.3, top_k=20)


def pick_face(faces, prev, w, h):
    """Segue o mesmo rosto. Sem rosto anterior, pega o mais perto do ponto
    alvo (a pessoa que o operador enquadrou antes de ligar o tracking)."""
    if faces is None:
        return None
    cands = [f for f in faces if f[14] >= MIN_SCORE and f[2] >= MIN_FACE_FRAC * w]
    if not cands:
        return None
    if prev is not None:
        px, py = prev
        best = min(cands, key=lambda f: (f[0] + f[2] / 2 - px) ** 2 +
                                        (f[1] + f[3] / 2 - py) ** 2)
        bx, by = best[0] + best[2] / 2, best[1] + best[3] / 2
        if (bx - px) ** 2 + (by - py) ** 2 < (JUMP_LIMIT * w) ** 2:
            return best
        return None   # não pula pra outra pessoa: espera reencontrar
    tx, ty = TARGET_X * w, TARGET_Y * h
    return min(cands, key=lambda f: (f[0] + f[2] / 2 - tx) ** 2 +
                                    (f[1] + f[3] / 2 - ty) ** 2)


# ---------------------------- Calibração ------------------------------------
def load_calib():
    data = {"pan": {"invert": INVERT_PAN, "ok": False},
            "tilt": {"invert": INVERT_TILT, "ok": False},
            "k": {}}
    try:
        with open(CALIB_FILE, encoding="utf-8") as f:
            saved = json.load(f)
        for k in ("pan", "tilt"):
            if k in saved:
                data[k].update(saved[k])
        if isinstance(saved.get("k"), dict):
            data["k"] = saved["k"]
        print(f"[calibração] carregada: {data}")
    except (OSError, ValueError):
        pass
    return data


def save_calib(data):
    try:
        with open(CALIB_FILE, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
    except OSError as e:
        print(f"[calibração] não consegui salvar: {e}")


class DirectionCheck:
    """Observa se o erro diminui (direção certa) ou aumenta (invertida)."""

    def __init__(self):
        self.t0 = None
        self.e0 = 0.0

    def update(self, moving, err_abs, now):
        if not moving:
            self.t0 = None
            return None
        if self.t0 is None:
            self.t0, self.e0 = now, err_abs
            return None
        if now - self.t0 < CALIB_WINDOW_S:
            return None
        result = None
        if err_abs > self.e0 + CALIB_DELTA:
            result = "wrong"
        elif err_abs < self.e0 - CALIB_DELTA:
            result = "right"
        self.t0, self.e0 = now, err_abs
        return result


# ----------------------------- Modo suave -----------------------------------
class Predictor:
    """Prevê o erro descontando o quanto a câmera ainda vai andar durante o
    atraso da imagem (preditor de Smith simplificado). Aprende o ganho real
    (quanto a imagem anda por segundo em cada nível de velocidade) e confere
    a direção dos motores."""

    def __init__(self, calib):
        self.calib = calib
        self.gain = {"pan": SMOOTH_GAIN_PAN, "tilt": SMOOTH_GAIN_TILT}
        self.hist = {"pan": [], "tilt": []}

    def reset(self):
        self.hist = {"pan": [], "tilt": []}

    def predict(self, name, err, axis):
        return err - axis.dir * axis.speed * self.gain[name] * PRED_LATENCY_S

    def learn(self, name, err, axis, now):
        h = self.hist[name]
        h.append((now, err, axis.dir, axis.speed))
        cutoff = now - (PRED_LATENCY_S + 0.6)
        while h and h[0][0] < cutoff:
            h.pop(0)
        if len(h) < 6 or h[-1][0] - h[0][0] < PRED_LATENCY_S + 0.4:
            return
        d0, s0 = h[0][2], h[0][3]
        if s0 == 0 or any(x[2] != d0 or x[3] == 0 for x in h):
            return                       # só aprende com movimento constante
        # efeito visível só depois do atraso: usa a parte final da janela
        recent = [x for x in h if x[0] >= h[0][0] + PRED_LATENCY_S]
        if len(recent) < 3:
            return
        dt = recent[-1][0] - recent[0][0]
        if dt < 0.25:
            return
        rate = -(recent[-1][1] - recent[0][1]) / dt * d0    # >0 = indo certo
        speed = sum(x[3] for x in recent) / len(recent)
        if AUTO_CALIBRATE and not self.calib[name]["ok"]:
            if rate < -0.15:
                self.calib[name]["invert"] = not self.calib[name]["invert"]
                save_calib(self.calib)
                axis.reset()
                h.clear()
                print(f"[calibração] {name}: estava invertido, corrigido")
                return
            if rate > 0.1:
                self.calib[name]["ok"] = True
                save_calib(self.calib)
                print(f"[calibração] {name}: direção confirmada")
        if rate > 0.03:
            g = max(0.05, min(3.0, rate / speed))
            self.gain[name] = 0.8 * self.gain[name] + 0.2 * g
        h.clear()


# --------------------------- Controle por pulsos ----------------------------
class Pulser:
    """Toque curto -> para -> espera a imagem assentar -> mede -> corrige.
    Aprende quanto a imagem anda por segundo de movimento (ganho) em cada eixo
    e também confirma/corrige a direção dos motores."""

    def __init__(self, cam, calib):
        self.cam = cam
        self.calib = calib
        self.gain = {"pan": PULSE_GAIN_PAN, "tilt": PULSE_GAIN_TILT}
        self.extra = {"pan": PULSE_EXTRA_S, "tilt": PULSE_EXTRA_S}
        self.samples = {"pan": [], "tilt": []}
        self.active = {"pan": False, "tilt": False}
        self.busy_until = 0.0
        self.thread = None
        self.last = None
        self.hist = []

    def reset(self):
        self.last = None
        self.hist = []
        self.active = {"pan": False, "tilt": False}

    def busy(self, now):
        return (self.thread is not None and self.thread.is_alive()) or now < self.busy_until

    def _run(self, pd, td, dp, dt):
        cam = self.cam
        cam.last_drive = None
        cam.drive(pd, td, 1, 1)
        if dp > 0 and dt > 0:
            first = min(dp, dt)
            time.sleep(first)
            cam.drive(pd if dp > first else 0, td if dt > first else 0, 1, 1)
            time.sleep(max(dp, dt) - first)
        else:
            time.sleep(max(dp, dt))
        cam.stop()

    def _dur(self, name, err):
        limit = DEADZONE_STOP if self.active[name] else DEADZONE_START
        if abs(err) < limit:
            self.active[name] = False
            return 0.0
        g, x = self.gain[name], self.extra[name]
        d = PULSE_FRACTION * abs(err) / g - x
        if d < PULSE_MIN_S:
            # O menor toque possível anda g*(min+x). Se isso passaria muito do
            # ponto, é melhor não mexer: o rosto já está perto o bastante.
            if g * (PULSE_MIN_S + x) > 1.5 * abs(err):
                self.active[name] = False
                return 0.0
            d = PULSE_MIN_S
        self.active[name] = True
        return min(PULSE_MAX_S, d)

    def _learn(self, ex, ey):
        pex, pey, dp, dt = self.last
        self.last = None
        for name, before, after, dur in (("pan", pex, ex, dp), ("tilt", pey, ey, dt)):
            if dur <= 0:
                continue
            same_side = before * after > 0
            if AUTO_CALIBRATE and not self.calib[name]["ok"]:
                if same_side and abs(after) > abs(before) + 0.06:
                    self.calib[name]["invert"] = not self.calib[name]["invert"]
                    save_calib(self.calib)
                    print(f"[calibração] {name}: estava invertido, corrigido")
                    continue
                if abs(after) < abs(before) - 0.04 or not same_side:
                    self.calib[name]["ok"] = True
                    save_calib(self.calib)
                    print(f"[calibração] {name}: direção confirmada")
            moved = abs(before - after) if (not same_side or abs(after) < abs(before)) else 0
            if moved > 0.02:
                self._fit(name, dur, moved)

    def _fit(self, name, dur, moved):
        """Ajusta moved = ganho * (duração + extra) com os últimos toques."""
        sm = self.samples[name]
        sm.append((dur, moved))
        del sm[:-10]
        g, x = self.gain[name], self.extra[name]
        if len(sm) >= 4:
            n = len(sm)
            mx = sum(a for a, _ in sm) / n
            my = sum(b for _, b in sm) / n
            vx = sum((a - mx) ** 2 for a, _ in sm)
            if vx > 1e-4:
                a = sum((a - mx) * (b - my) for a, b in sm) / vx
                b = my - a * mx
                if a > 0.2:
                    g = 0.5 * g + 0.5 * min(10.0, a)
                    x = 0.5 * x + 0.5 * max(0.0, min(0.35, b / a))
        else:
            g = 0.5 * g + 0.5 * max(0.2, min(10.0, moved / (dur + x)))
        self.gain[name], self.extra[name] = g, x
        print(f"[pulso] {name}: ganho {g:.2f}  atraso {x:.2f}s")

    def step(self, ex, ey, now):
        """Chamar a cada quadro COM rosto visível (erro bruto, sem suavizar)."""
        if self.busy(now):
            self.hist = []
            return
        self.hist.append((ex, ey))
        if len(self.hist) < 2:          # espera 2 quadros novos após o toque
            return
        ex = sum(h[0] for h in self.hist) / len(self.hist)
        ey = sum(h[1] for h in self.hist) / len(self.hist)
        self.hist = []
        if self.last is not None:
            self._learn(ex, ey)
        dp, dt = self._dur("pan", ex), self._dur("tilt", ey)
        if dp == 0 and dt == 0:
            return
        pd = (1 if ex > 0 else -1) if dp else 0
        td = (-1 if ey > 0 else 1) if dt else 0      # rosto abaixo -> descer
        if self.calib["pan"]["invert"]:
            pd = -pd
        if self.calib["tilt"]["invert"]:
            td = -td
        self.last = (ex, ey, dp, dt)
        self.busy_until = now + max(dp, dt) + PULSE_SETTLE_S
        self.thread = threading.Thread(target=self._run, args=(pd, td, dp, dt), daemon=True)
        self.thread.start()


# ----------------------------- Modo posição ---------------------------------
def to_gray(frame):
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return np.float32(g)


def clamp_lim(v, lim):
    lo, hi = lim
    if lo is not None:
        v = max(lo, v)
    if hi is not None:
        v = min(hi, v)
    return v


class PositionTracker:
    """Reenquadramento por posição absoluta.

    k_pan / k_tilt = unidades de motor que deslocam a imagem em meia largura
    (ou meia altura). Medido sozinho comparando imagens antes/depois de um
    movimento conhecido (correlação de fase), por faixa de zoom."""

    def __init__(self, calib, state):
        self.calib = calib
        self.state = state
        self.available = False
        self.target = None
        self.zoom = 0
        self.moving = False
        self.move_started = 0.0
        self.last_poll = 0.0
        self.prev_poll = None
        self.settled_at = 0.0
        self.world = []          # (t, pan, tilt) onde o rosto está, em unidades
        self.glide_ok = False    # firmware 2.1+: deslizar suave até a posição
        self.last_moving = None

    # ---- comunicação ----
    def read_pos(self):
        try:
            d = json.loads(esp_get("/api?cmd=pos", timeout=1.5))
            self.glide_ok = "moving" in d
            self.last_moving = d.get("moving")
            return int(d["pan"]), int(d["tilt"]), int(d["zoom"])
        except (OSError, ValueError, KeyError):
            return None

    def goto(self, pan, tilt, speed, smooth=True):
        pan = int(clamp_lim(pan, PAN_LIMITS))
        tilt = int(clamp_lim(tilt, TILT_LIMITS))
        cmd = "glide" if (smooth and self.glide_ok) else "goto"
        try:
            esp_get(f"/api?cmd={cmd}&p={pan}&t={tilt}&s={int(speed)}", timeout=1.5)
        except OSError as e:
            print(f"[posição] erro ao mover: {e}")
        return pan, tilt

    def wait_settled(self, timeout=5.0):
        t_end = time.monotonic() + timeout
        prev = None
        while time.monotonic() < t_end:
            pos = self.read_pos()
            if pos and prev and abs(pos[0] - prev[0]) <= 2 and abs(pos[1] - prev[1]) <= 2:
                return pos
            prev = pos
            time.sleep(0.15)
        return prev

    # ---- calibração ----
    def bucket(self, zoom):
        return str(int(round(zoom / ZOOM_BUCKET)))

    def k(self):
        return self.calib["k"].get(self.bucket(self.zoom))

    def _status(self, msg):
        print(f"[posição] {msg}")
        with self.state.lock:
            self.state.status_msg = msg

    def calibrate(self, req):
        pos = self.wait_settled(3.0)
        if not pos:
            self._status("câmera não respondeu à posição")
            return False
        p0, t0, z = pos
        self.zoom = z
        self._status(f"calibrando (zoom {z})...")
        time.sleep(PRED_LATENCY_S)
        f0 = to_gray(grab_frame(req))
        h, w = f0.shape
        win = cv2.createHanningWindow((w, h), cv2.CV_32F)
        result = []
        for axis in ("pan", "tilt"):
            k = None
            for delta in (40, 80, 160, 320, 640, 1280):
                if axis == "pan":
                    self.goto(p0 + delta, t0, 3, smooth=False)
                else:
                    self.goto(p0, t0 + delta, 3, smooth=False)
                self.wait_settled(4.0)
                time.sleep(PRED_LATENCY_S + SETTLE_EXTRA_S)
                f1 = to_gray(grab_frame(req))
                (dx, dy), resp = cv2.phaseCorrelate(f0, f1, win)
                shift = dx / (w / 2) if axis == "pan" else dy / (h / 2)
                if abs(shift) >= 0.08 and resp > 0.03:
                    k = delta / shift
                    break
                if abs(shift) > 0.7:
                    break
            self.goto(p0, t0, 3, smooth=False)
            self.wait_settled(4.0)
            result.append(k)
        if result[0] is None or result[1] is None:
            self._status("calibração falhou (imagem sem detalhes? tente de novo)")
            return False
        self.calib["k"][self.bucket(z)] = [round(result[0], 2), round(result[1], 2)]
        save_calib(self.calib)
        self._status(f"calibrado: pan {result[0]:.0f}, tilt {result[1]:.0f} por meia tela")
        self.target = (p0, t0)
        self.settled_at = time.monotonic()
        return True

    # ---- ciclo ----
    def start(self, req):
        pos = self.wait_settled(3.0)
        if not pos:
            self.available = False
            self._status("sem leitura de posição: usando modo suave")
            return False
        self.available = True
        self.target = (pos[0], pos[1])
        self.zoom = pos[2]
        self.moving = False
        self.world = []
        self.settled_at = time.monotonic()
        if self.k() is None:
            return self.calibrate(req)
        self._status("pronto" + (" (deslizar suave)" if self.glide_ok
                                  else " (firmware antiga: movimento rápido)"))
        return True

    def step(self, ex, ey, has_face, now):
        """ex/ey: erro do rosto (suavizado) em frações da meia tela."""
        if self.moving:
            if now - self.last_poll < 0.2:
                return
            self.last_poll = now
            pos = self.read_pos()
            if pos is None:
                return
            if self.glide_ok and self.last_moving is not None:
                stopped = not self.last_moving and now - self.move_started > 0.3
            else:
                stopped = (self.prev_poll is not None and
                           abs(pos[0] - self.prev_poll[0]) <= 2 and
                           abs(pos[1] - self.prev_poll[1]) <= 2)
            self.prev_poll = pos
            if stopped or now - self.move_started > 25.0:
                self.moving = False
                self.target = (pos[0], pos[1])
                self.zoom = pos[2]
                self.settled_at = now
            return

        if now - self.settled_at < PRED_LATENCY_S + SETTLE_EXTRA_S or not has_face:
            return
        kk = self.k()
        if kk is None:
            return
        kp, kt = kk
        # Onde o rosto está, em unidades de motor (pra centralizar, ir até lá)
        wp = self.target[0] - ex * kp
        wt = self.target[1] - ey * kt
        self.world.append((now, wp, wt))
        self.world = [x for x in self.world if now - x[0] <= 2.0]

        move_p = abs(ex) > PAN_DZ_START
        move_t = abs(ey) > TILT_DZ_START
        if not (move_p or move_t):
            return

        goal_p = self.target[0]
        goal_t = self.target[1]
        if move_p:
            goal_p = wp
            if len(self.world) >= 4 and self.world[-1][0] - self.world[0][0] > 0.6:
                vp = (self.world[-1][1] - self.world[0][1]) / (self.world[-1][0] - self.world[0][0])
                if abs(vp) > abs(kp) * 0.08:          # andando de verdade
                    goal_p += vp * LEAD_S
        if move_t:
            goal_t = wt
        dist = max(abs(ex) if move_p else 0, abs(ey) if move_t else 0)
        speed = round(MOVE_SPEED_MIN + (MOVE_SPEED_MAX - MOVE_SPEED_MIN) * min(1.0, dist))
        self.target = self.goto(goal_p, goal_t, speed)
        self.moving = True
        self.move_started = now
        self.last_poll = now
        self.prev_poll = None
        self.world = []


# ------------------------------- Estado -------------------------------------
class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.scene_tracking = False
        self.manual_tracking = None      # None = segue a cena; True/False = forçado
        self.track_after = 0.0
        self.pending_preset = None
        self.scene_name = ""
        self.face_seen = False
        self.tracking_now = False
        self.manual_override = False   # operador assumiu pela doca
        self.status_msg = ""
        self.calib_request = False

    def tracking_enabled(self, now):
        with self.lock:
            on = self.manual_tracking if self.manual_tracking is not None \
                else self.scene_tracking
            return on and now >= self.track_after


def parse_scene(name):
    m = re.search(r"\[P(\d+)\]", name, re.IGNORECASE)
    preset = int(m.group(1)) if m else None
    track = "[FT]" in name.upper()
    return preset, track


def handle_scene(state, name):
    preset, track = parse_scene(name)
    print(f"[obs] cena: {name}  preset={preset}  tracking={track}")
    with state.lock:
        state.scene_name = name
        state.manual_tracking = None
        state.scene_tracking = track
        if preset is not None:
            state.pending_preset = preset
            state.track_after = time.monotonic() + PRESET_SETTLE_S
        else:
            state.track_after = time.monotonic()


# ------------------------------ Doca do OBS ---------------------------------
DOCK_HTML = r"""<!DOCTYPE html><html lang="pt-br"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Camera PTZ</title><style>
*{box-sizing:border-box;user-select:none;-webkit-user-select:none}
body{margin:0;padding:8px;background:#1e1f22;color:#ddd;font:13px system-ui,sans-serif}
.g3{display:grid;grid-template-columns:repeat(3,1fr);gap:5px}
button{background:#2d2f34;color:#ddd;border:1px solid #44474e;border-radius:6px;
 padding:9px 0;font-size:16px;cursor:pointer;touch-action:none}
button:hover{border-color:#6b6f78}
button.on{background:#2f6fd6;border-color:#2f6fd6;color:#fff}
.s{font-size:12px;padding:7px 0}
h4{margin:10px 0 5px;font-weight:500;font-size:12px;color:#9a9da4}
#ft{width:100%;font-size:14px;padding:10px 0;margin-bottom:4px}
#ft.track{background:#1f8a4c;border-color:#1f8a4c;color:#fff}
.save .p{border-color:#d6912f;color:#f0b45c}
label{display:flex;justify-content:space-between;font-size:12px;color:#9a9da4;margin-top:8px}
input[type=range]{width:100%}
#st{margin-top:8px;font-size:11px;color:#8c8f96;line-height:1.5}
.ok{color:#5fd18b}.bad{color:#e06464}
</style></head><body>
<button id="ft">Face tracking: --</button>
<div class="g3">
<button data-h="ul" data-s="stop">&#8598;</button><button data-h="up" data-s="stop">&#8593;</button><button data-h="ur" data-s="stop">&#8599;</button>
<button data-h="left" data-s="stop">&#8592;</button><button data-t="home" class="s">Centro</button><button data-h="right" data-s="stop">&#8594;</button>
<button data-h="dl" data-s="stop">&#8601;</button><button data-h="down" data-s="stop">&#8595;</button><button data-h="dr" data-s="stop">&#8600;</button>
</div>
<h4>Zoom e foco</h4>
<div class="g3">
<button data-h="zout" data-s="zstop" class="s">Zoom &minus;</button><button data-t="fauto" class="s">Foco auto</button><button data-h="zin" data-s="zstop" class="s">Zoom +</button>
</div>
<h4>Presets</h4>
<div class="g3" id="pre"></div>
<button id="sv" class="s" style="width:100%;margin-top:5px">Salvar preset: desligado</button>
<button id="cal" class="s" style="width:100%;margin-top:5px">Calibrar tracking (neste zoom)</button>
<label>Velocidade <span id="pv">-</span></label><input type="range" id="ps" min="1" max="24">
<label>Suavidade <span id="rv">-</span></label><input type="range" id="rs" min="0" max="2000" step="100">
<div id="st">Conectando...</div>
<script>
const $=id=>document.getElementById(id);let saveMode=false,zs=4;
function cmd(q){return fetch('/cmd?'+q).then(r=>r.text()).catch(()=>'')}
document.querySelectorAll('[data-h]').forEach(b=>{let t=null;
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);b.classList.add('on');
  cmd('cmd='+b.dataset.h);t=setInterval(()=>cmd('cmd='+b.dataset.h),400)});
 const up=()=>{if(!b.classList.contains('on'))return;b.classList.remove('on');clearInterval(t);cmd('cmd='+b.dataset.s)};
 ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,up));});
document.querySelectorAll('[data-t]').forEach(b=>b.onclick=()=>cmd('cmd='+b.dataset.t));
for(let i=1;i<=6;i++){const b=document.createElement('button');b.className='s p';b.textContent='P'+i;
 b.onclick=()=>{cmd('cmd='+(saveMode?'save':'recall')+'&n='+i);if(saveMode)toggleSave()};$('pre').appendChild(b)}
function toggleSave(){saveMode=!saveMode;document.body.classList.toggle('save',saveMode);
 $('sv').textContent='Salvar preset: '+(saveMode?'LIGADO (toque num P)':'desligado')}
$('sv').onclick=toggleSave;
$('ft').onclick=()=>fetch('/track?mode=toggle').then(refresh);
$('cal').onclick=()=>{if(confirm('A camera vai se mexer um pouco pra calibrar. Fazer agora?'))fetch('/calibrate')};
$('ps').oninput=()=>$('pv').textContent=$('ps').value;
$('rs').oninput=()=>$('rv').textContent=$('rs').value+' ms';
$('ps').onchange=$('rs').onchange=()=>cmd('cmd=speed&p='+$('ps').value+'&z='+zs+'&r='+$('rs').value);
let first=true;
function refresh(){return fetch('/status').then(r=>r.json()).then(s=>{
 const ft=$('ft');ft.textContent='Face tracking: '+(s.tracking?'LIGADO':'desligado');ft.classList.toggle('track',s.tracking);
 if(first&&s.esp){$('ps').value=s.esp.p;$('rs').value=s.esp.r;zs=s.esp.z;$('ps').oninput();$('rs').oninput();first=false}
 $('st').innerHTML='Cena: '+(s.scene||'-')+'<br>Rosto: '+(s.face?'<span class=ok>detectado</span>':'nenhum')+
  '<br>Tracker: '+(s.msg||'-')+'<br>ESP: '+(s.esp?'<span class=ok>online</span>'+(s.esp.cam?'':' (camera sem resposta)'):'<span class=bad>offline</span>');
}).catch(()=>{$('st').innerHTML='<span class=bad>Tracker parado</span>'})}
refresh();setInterval(refresh,1000);
</script></body></html>"""

MANUAL_CMDS = {"up", "down", "left", "right", "ul", "ur", "dl", "dr",
               "zin", "zout", "home", "recall"}


def esp_get(path, timeout=1.5):
    with urllib.request.urlopen(f"http://{ESP_HOST}{path}", timeout=timeout) as r:
        return r.read().decode(errors="ignore")


def start_dock(state):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype="text/plain; charset=utf-8"):
            data = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urllib.parse.urlparse(self.path)
            q = urllib.parse.parse_qs(url.query)
            if url.path == "/":
                return self._send(200, DOCK_HTML, "text/html; charset=utf-8")

            if url.path == "/cmd":
                c = q.get("cmd", [""])[0]
                if c in MANUAL_CMDS:     # mexeu na mão: desliga o tracking
                    with state.lock:
                        if state.tracking_now:
                            state.manual_tracking = False
                            state.manual_override = True
                try:
                    return self._send(200, esp_get("/api?" + url.query))
                except OSError as e:
                    return self._send(502, f"ESP offline: {e}")

            if url.path == "/track":
                mode = q.get("mode", ["toggle"])[0]
                with state.lock:
                    cur = state.manual_tracking if state.manual_tracking is not None \
                        else state.scene_tracking
                    new = (not cur) if mode == "toggle" else (mode == "on")
                    state.manual_tracking = new
                    state.track_after = time.monotonic()
                print(f"[doca] face tracking: {new}")
                return self._send(200, "ok")

            if url.path == "/calibrate":
                with state.lock:
                    state.calib_request = True
                return self._send(200, "ok")

            if url.path == "/status":
                try:
                    esp = json.loads(esp_get("/status", timeout=1.0))
                except (OSError, ValueError):
                    esp = None
                with state.lock:
                    on = state.manual_tracking if state.manual_tracking is not None \
                        else state.scene_tracking
                    body = {"tracking": bool(on), "face": state.face_seen,
                            "scene": state.scene_name, "esp": esp,
                            "msg": state.status_msg}
                return self._send(200, json.dumps(body), "application/json")

            self._send(404, "nao encontrado")

    srv = ThreadingHTTPServer(("127.0.0.1", DOCK_PORT), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"[doca] painel em http://localhost:{DOCK_PORT}")
    return srv


# -------------------------------- Main --------------------------------------
def grab_frame(req):
    resp = req.get_source_screenshot(CAMERA_SOURCE, "jpg", ANALYSIS_W, ANALYSIS_H, 70)
    data = resp.image_data.split(",", 1)[1]
    buf = np.frombuffer(base64.b64decode(data), np.uint8)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def main():
    cam = Camera(ESP_HOST)
    detector = load_detector()
    state = State()
    mode = CONTROL_MODE
    if CONTROL_MODE in ("smooth", "position"):
        pan = Axis(PAN_MIN, PAN_MAX, PAN_DZ_START, PAN_DZ_STOP)
        tilt = Axis(TILT_MIN, TILT_MAX, TILT_DZ_START, TILT_DZ_STOP)
    else:
        pan, tilt = Axis(PAN_MIN, PAN_MAX), Axis(TILT_MIN, TILT_MAX)
    dock = start_dock(state)
    calib = load_calib()
    checks = {"pan": DirectionCheck(), "tilt": DirectionCheck()}
    pulser = Pulser(cam, calib)
    predictor = Predictor(calib)
    postrk = PositionTracker(calib, state)
    lost_since = None

    print("[obs] conectando...")
    req = obs.ReqClient(host=OBS_HOST, port=OBS_PORT, password=OBS_PASSWORD, timeout=5)
    ev = obs.EventClient(host=OBS_HOST, port=OBS_PORT, password=OBS_PASSWORD)

    def on_current_program_scene_changed(data):
        handle_scene(state, data.scene_name)

    ev.callback.register(on_current_program_scene_changed)
    handle_scene(state, req.get_current_program_scene().current_program_scene_name)
    print("[obs] conectado. Ctrl+C ou Q pra sair.")

    smooth = None        # posição suavizada do rosto (x, y)
    last_seen = 0.0
    was_tracking = False
    period = 1.0 / FPS

    try:
        while True:
            t0 = time.monotonic()

            # Preset pedido pela troca de cena
            with state.lock:
                preset = state.pending_preset
                state.pending_preset = None
            if preset is not None:
                pan.reset(); tilt.reset(); cam.stop(); cam.zoom(0)
                cam.recall_preset(preset)
                smooth = None

            tracking = state.tracking_enabled(t0)
            with state.lock:
                state.tracking_now = tracking
                override = state.manual_override
                state.manual_override = False
            if tracking and not was_tracking:
                cam.prepare()
                pulser.reset()
                predictor.reset()
                lost_since = None
                if CONTROL_MODE == "position":
                    mode = "position" if postrk.start(req) else "smooth"
            if was_tracking and not tracking:
                pulser.reset()
                pan.reset(); tilt.reset()
                if override:
                    # O operador já está movendo pela doca: não manda parar,
                    # só esquece o último comando do tracker.
                    cam.last_drive = None
                    cam.last_zoom = None
                else:
                    cam.stop(); cam.zoom(0)
                smooth = None
            was_tracking = tracking

            try:
                frame = grab_frame(req)
            except Exception as e:
                print(f"[obs] sem imagem da fonte '{CAMERA_SOURCE}': {e}")
                time.sleep(1)
                continue
            if frame is None:
                continue
            h, w = frame.shape[:2]

            # Calibração pedida pela doca
            with state.lock:
                want_cal = state.calib_request
                state.calib_request = False
            if want_cal:
                pan.reset(); tilt.reset(); cam.stop()
                if postrk.calibrate(req) and tracking:
                    mode = "position"
                smooth = None
                continue

            detector.setInputSize((w, h))
            _, faces = detector.detect(frame)
            face = pick_face(faces, smooth, w, h)
            with state.lock:
                state.face_seen = face is not None

            ex = ey = 0.0
            if face is not None:
                cx, cy = face[0] + face[2] / 2, face[1] + face[3] / 2
                if smooth is None:
                    smooth = (cx, cy)
                else:
                    smooth = (smooth[0] + SMOOTHING * (cx - smooth[0]),
                              smooth[1] + SMOOTHING * (cy - smooth[1]))
                last_seen = t0
            elif t0 - last_seen > LOST_GRACE_S:
                smooth = None

            if tracking and smooth is not None:
                ex = (smooth[0] - TARGET_X * w) / (w / 2)
                ey = (smooth[1] - TARGET_Y * h) / (h / 2)

            # Perdeu a pessoa por muito tempo: volta pro preset geral
            if tracking and face is None:
                lost_since = lost_since or t0
                if (LOST_RETURN_PRESET and t0 - lost_since > LOST_RETURN_S):
                    print("[tracker] pessoa perdida: voltando pro preset")
                    pan.reset(); tilt.reset(); cam.stop()
                    cam.recall_preset(LOST_RETURN_PRESET)
                    postrk.moving = True
                    postrk.move_started = t0
                    lost_since = None
            else:
                lost_since = None

            if tracking and mode == "position":
                postrk.step(ex, ey, smooth is not None, t0)
            elif tracking and mode == "pulse":
                if face is not None:
                    rx = (face[0] + face[2] / 2 - TARGET_X * w) / (w / 2)
                    ry = (face[1] + face[3] / 2 - TARGET_Y * h) / (h / 2)
                    pulser.step(rx, ry, t0)
                else:
                    pulser.hist = []
            elif tracking and mode == "smooth":
                perr, terr = ex, -ey            # tilt: rosto acima = subir
                if smooth is not None:
                    predictor.learn("pan", perr, pan, t0)
                    predictor.learn("tilt", terr, tilt, t0)
                    perr = predictor.predict("pan", perr, pan)
                    terr = predictor.predict("tilt", terr, tilt)
                else:
                    predictor.reset()
                pdir, pspd = pan.update(perr, t0)
                tdir, tspd = tilt.update(terr, t0)
                if calib["pan"]["invert"]:
                    pdir = -pdir
                if calib["tilt"]["invert"]:
                    tdir = -tdir
                cam.drive(pdir, tdir, pspd, tspd)
            elif tracking:
                pdir, pspd = pan.update(ex, t0)
                tdir, tspd = tilt.update(-ey, t0)   # rosto acima = subir

                # Auto-calibração da direção (só até confirmar cada eixo)
                if AUTO_CALIBRATE and face is not None:
                    for name, ax, err in (("pan", pan, ex), ("tilt", tilt, ey)):
                        if calib[name]["ok"]:
                            continue
                        res = checks[name].update(ax.speed > 0, abs(err), t0)
                        if res == "right":
                            calib[name]["ok"] = True
                            save_calib(calib)
                            print(f"[calibração] {name}: direção confirmada")
                        elif res == "wrong":
                            calib[name]["invert"] = not calib[name]["invert"]
                            save_calib(calib)
                            ax.reset()
                            cam.stop()
                            print(f"[calibração] {name}: estava invertido, corrigido")
                    pdir, pspd = (pdir, pspd) if pan.speed else (0, 1)
                    tdir, tspd = (tdir, tspd) if tilt.speed else (0, 1)

                if calib["pan"]["invert"]:
                    pdir = -pdir
                if calib["tilt"]["invert"]:
                    tdir = -tdir
                cam.drive(pdir, tdir, pspd, tspd)

                if AUTO_ZOOM and face is not None and pdir == 0 and tdir == 0:
                    frac = face[3] / h
                    if frac < ZOOM_TARGET - ZOOM_TOL:
                        cam.zoom(1)
                    elif frac > ZOOM_TARGET + ZOOM_TOL:
                        cam.zoom(-1)
                    else:
                        cam.zoom(0)
                elif AUTO_ZOOM:
                    cam.zoom(0)

            if SHOW_PREVIEW:
                view = frame.copy()
                if mode in ("smooth", "position"):
                    bx0 = int((TARGET_X - PAN_DZ_START / 2) * w)
                    bx1 = int((TARGET_X + PAN_DZ_START / 2) * w)
                    by0 = int((TARGET_Y - TILT_DZ_START / 2) * h)
                    by1 = int((TARGET_Y + TILT_DZ_START / 2) * h)
                    cv2.rectangle(view, (bx0, by0), (bx1, by1), (0, 200, 255), 1)
                cv2.drawMarker(view, (int(TARGET_X * w), int(TARGET_Y * h)),
                               (0, 255, 255), cv2.MARKER_CROSS, 20, 1)
                if faces is not None:
                    for f in faces:
                        x, y, fw, fh = map(int, f[:4])
                        cv2.rectangle(view, (x, y), (x + fw, y + fh), (90, 90, 90), 1)
                if face is not None:
                    x, y, fw, fh = map(int, face[:4])
                    cv2.rectangle(view, (x, y), (x + fw, y + fh), (0, 220, 0), 2)
                status = "TRACKING" if tracking else "parado"
                if mode == "position":
                    kk = postrk.k()
                    info = (f"{status}  POSICAO  "
                            f"{'movendo' if postrk.moving else 'parada'}  "
                            f"k {kk if kk else 'sem calibracao'}")
                elif mode == "smooth":
                    info = (f"{status}  pan {pan.dir:+d}/{pan.speed}  "
                            f"tilt {tilt.dir:+d}/{tilt.speed}  "
                            f"g {predictor.gain['pan']:.2f}/{predictor.gain['tilt']:.2f}")
                elif mode == "pulse":
                    info = (f"{status}  ganho pan {pulser.gain['pan']:.1f}  "
                            f"tilt {pulser.gain['tilt']:.1f}")
                else:
                    info = (f"{status}  pan {pan.dir:+d}/{pan.speed}  "
                            f"tilt {tilt.dir:+d}/{tilt.speed}")
                cv2.putText(view, info,
                            (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 220, 0) if tracking else (0, 0, 255), 1)
                cv2.imshow("Face tracking - T liga/desliga, Q sai", view)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q")):
                    break
                if key in (ord("t"), ord("T")):
                    with state.lock:
                        cur = state.manual_tracking if state.manual_tracking is not None \
                            else state.scene_tracking
                        state.manual_tracking = not cur
                        state.track_after = time.monotonic()
                    print(f"[tracker] tracking manual: {not cur}")

            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        pass
    finally:
        print("[tracker] parando a câmera...")
        cam.stop()
        cam.zoom(0)
        dock.shutdown()
        try:
            ev.disconnect()
            req.disconnect()
        except Exception:
            pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
