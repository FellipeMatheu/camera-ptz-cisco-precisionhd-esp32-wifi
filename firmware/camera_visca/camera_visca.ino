/*
  ============================================================================
  Controle da câmera Cisco/Tandberg PrecisionHD TTC8-02 via ESP32
  ============================================================================
  Recursos:
    - Página web pra celular/PC: direção, zoom, foco, presets, velocidade
    - Wi-Fi: entra na rede da igreja (WiFiManager). Se não conseguir,
      cria a rede própria "Camera-Igreja" (senha: camera1234)
    - Endereço fixo por nome: http://camera.local  (ou o IP no Monitor Serial)
    - VISCA over IP (UDP 52381): Bitfocus Companion, plugins de OBS, vMix etc.
    - Presets salvos no ESP (sobrevivem a desligar) com fallback pra memória
      interna da câmera
    - Segurança: se o Wi-Fi cair com o botão apertado, a câmera para sozinha
    - Atualização sem cabo: http://camera.local/update (usuário admin) ou
      pela Arduino IDE em Ferramentas > Porta > "camera" (porta de rede)
    - Posição absoluta: /api?cmd=pos  e  /api?cmd=goto&p=..&t=..&z=..&s=..
    - Deslizar suave até a posição: /api?cmd=glide&p=..&t=..&s=..
      (movimento contínuo na velocidade escolhida, freando perto do alvo)

  Ligação (veja o esquema):
    ESP32 3,3 V  -> VCC do módulo MAX3232
    ESP32 GND    -> GND do módulo
    ESP32 GPIO17 -> RXD do módulo   (se não funcionar, troque 16 <-> 17)
    ESP32 GPIO16 -> TXD do módulo
    DB9 pino 2 -> RJ45 pino 3 | DB9 pino 3 -> RJ45 pino 6 | DB9 pino 5 -> RJ45 pino 2
    (RJ45 pinos 1 e 8 = +12 V da câmera: ISOLAR. Ver docs/esquema-ligacao.svg)

  Bibliotecas (Arduino IDE > Gerenciador de Bibliotecas):
    - WiFiManager (por tzapu), versão 2.x
  Placa: "ESP32 Dev Module" (pacote esp32 da Espressif)
  ============================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WiFiManager.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <Update.h>
#include <ArduinoOTA.h>

// ------------------------------- Configuração -------------------------------
#define VISCA_RX        16
#define VISCA_TX        17
#define VISCA_BAUD      9600
#define HOSTNAME        "camera"          // http://camera.local
#define AP_SSID         "Camera-Igreja"   // rede própria (reserva)
#define AP_PASS         "camera1234"      // mínimo 8 caracteres
#define VISCA_UDP_PORT  52381
#define NUM_PRESETS     6
#define MOVE_TIMEOUT_MS 1200              // para a câmera se o celular sumir
#define FW_VERSION      "2.1"

// Atualização sem cabo (navegador em /update e Arduino IDE pela rede)
#define OTA_USER        "admin"
#define OTA_PASS        "camera1234"      // troque se quiser

WebServer server(80);
WiFiUDP udp;
Preferences prefs;

uint8_t panSpeed  = 8;   // 1..24
uint8_t zoomSpeed = 4;   // 0..7
bool moving = false;
bool zooming = false;
uint32_t moveDeadline = 0;
bool cameraAnswered = false;
String lastReply = "-";
String modoWifi = "";

// ------------------------------ VISCA básico --------------------------------
String toHex(const uint8_t *b, size_t n) {
  String s;
  char t[4];
  for (size_t i = 0; i < n; i++) {
    snprintf(t, sizeof(t), "%02X ", b[i]);
    s += t;
  }
  s.trim();
  return s;
}

void viscaSend(const uint8_t *cmd, size_t len) {
  while (Serial2.available()) Serial2.read();
  Serial2.write(cmd, len);
  Serial2.flush();
  Serial.print("TX: ");
  Serial.println(toHex(cmd, len));
}

// Lê um pacote VISCA (termina em FF). Retorna o tamanho ou 0 se der timeout.
size_t viscaReadPacket(uint8_t *buf, size_t maxLen, uint32_t timeoutMs) {
  size_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (Serial2.available()) {
      uint8_t b = Serial2.read();
      if (n == 0 && (b == 0xFF || (b & 0x80) == 0)) continue;  // sincroniza
      if (n < maxLen) buf[n++] = b;
      if (b == 0xFF) {
        cameraAnswered = true;
        lastReply = toHex(buf, n);
        Serial.print("RX: ");
        Serial.println(lastReply);
        return n;
      }
    } else {
      delay(1);
    }
  }
  return 0;
}

// Envia uma pergunta e espera a resposta com dados (formato y0 50 ... FF)
bool viscaInquiry(const uint8_t *cmd, size_t len, uint8_t *out, size_t expectLen) {
  viscaSend(cmd, len);
  uint8_t buf[20];
  uint32_t t0 = millis();
  while (millis() - t0 < 400) {
    uint32_t rest = 400 - (millis() - t0);
    size_t n = viscaReadPacket(buf, sizeof(buf), rest);
    if (n == 0) break;
    if (n == expectLen && (buf[1] & 0xF0) == 0x50) {
      memcpy(out, buf, n);
      return true;
    }
  }
  return false;
}

// ------------------------------ Comandos ------------------------------------
void camInit() {
  const uint8_t addr[]  = {0x88, 0x30, 0x01, 0xFF};        // define endereço 1
  const uint8_t clear[] = {0x88, 0x01, 0x00, 0x01, 0xFF};  // limpa buffers
  viscaSend(addr, sizeof(addr));
  delay(200);
  viscaSend(clear, sizeof(clear));
  delay(200);
  // Desliga o controle direto pelo controle remoto IR. Com ele ligado, a
  // câmera ignora a velocidade VISCA e acelera sozinha no pan/tilt.
  const uint8_t irCamOff[] = {0x81, 0x01, 0x06, 0x09, 0x03, 0xFF};
  viscaSend(irCamOff, sizeof(irCamOff));
  delay(200);
}

void camPower(bool on) {
  uint8_t c[] = {0x81, 0x01, 0x04, 0x00, (uint8_t)(on ? 0x02 : 0x03), 0xFF};
  viscaSend(c, sizeof(c));
}

// ----------------------- Movimento com rampa suave --------------------------
// Ao apertar: começa na velocidade 1 e sobe até a velocidade escolhida.
// Ao soltar: desce gradualmente até parar. rampMs = tempo da rampa (0 = sem).
uint16_t rampMs = 800;
int dirX = 0, dirY = 0;
float curSpeed = 0;
uint8_t sentSpeed = 0;
bool stopping = false;
uint32_t lastTick = 0;

void sendDrive(int px, int ty, uint8_t sp) {
  uint8_t xx = px < 0 ? 0x01 : (px > 0 ? 0x02 : 0x03);
  uint8_t yy = ty > 0 ? 0x01 : (ty < 0 ? 0x02 : 0x03);
  uint8_t ts = sp > 0x14 ? 0x14 : sp;
  uint8_t c[] = {0x81, 0x01, 0x06, 0x01, sp, ts, xx, yy, 0xFF};
  viscaSend(c, sizeof(c));
}

void sendDrive2(int px, int ty, uint8_t ps, uint8_t ts) {
  uint8_t xx = px < 0 ? 0x01 : (px > 0 ? 0x02 : 0x03);
  uint8_t yy = ty > 0 ? 0x01 : (ty < 0 ? 0x02 : 0x03);
  ps = constrain(ps, 1, 0x18);
  ts = constrain(ts, 1, 0x14);
  uint8_t c[] = {0x81, 0x01, 0x06, 0x01, ps, ts, xx, yy, 0xFF};
  viscaSend(c, sizeof(c));
}

bool glideActive = false;   // declarado aqui pra ser cancelado por outros comandos

void camStopNow() {
  sendDrive(0, 0, 1);
  moving = false;
  stopping = false;
  curSpeed = 0;
  sentSpeed = 0;
}

// px: -1 esquerda, 0 parado, 1 direita | ty: 1 cima, 0 parado, -1 baixo
void camMove(int px, int ty) {
  moveDeadline = millis() + MOVE_TIMEOUT_MS;

  if (px == 0 && ty == 0) {          // soltou o botão: começa a desacelerar
    if (moving) {
      stopping = true;
      if (rampMs == 0) camStopNow();
    }
    return;
  }

  if (moving && px == dirX && ty == dirY) {  // mesmo botão (sinal de "ainda apertado")
    stopping = false;
    return;
  }

  // Novo movimento ou mudança de direção: recomeça a rampa
  glideActive = false;
  dirX = px;
  dirY = ty;
  curSpeed = (rampMs == 0) ? panSpeed : 1;
  stopping = false;
  moving = true;
  sentSpeed = (uint8_t)(curSpeed + 0.5f);
  sendDrive(dirX, dirY, sentSpeed);
  lastTick = millis();
}

// Chamado no loop: ajusta a velocidade aos poucos
void updateRamp() {
  if (!moving) return;
  uint32_t now = millis();
  uint32_t dt = now - lastTick;
  if (dt < 40) return;
  lastTick = now;

  float step = (rampMs == 0 || panSpeed <= 1) ? 100.0f
                                               : (float)(panSpeed - 1) * dt / rampMs;
  if (stopping) {
    curSpeed -= step;
    if (curSpeed <= 1.0f) {
      camStopNow();
      return;
    }
  } else {
    curSpeed += step;
    if (curSpeed > panSpeed) curSpeed = panSpeed;
  }

  uint8_t sp = (uint8_t)(curSpeed + 0.5f);
  if (sp < 1) sp = 1;
  if (sp != sentSpeed) {
    sendDrive(dirX, dirY, sp);
    sentSpeed = sp;
  }
}

void camZoom(int dir) {  // 1 aproxima, -1 afasta, 0 para
  uint8_t p = dir > 0 ? (0x20 | zoomSpeed) : (dir < 0 ? (0x30 | zoomSpeed) : 0x00);
  uint8_t c[] = {0x81, 0x01, 0x04, 0x07, p, 0xFF};
  viscaSend(c, sizeof(c));
  zooming = (dir != 0);
  moveDeadline = millis() + MOVE_TIMEOUT_MS;
}

void camFocusAuto(bool on) {
  uint8_t c[] = {0x81, 0x01, 0x04, 0x38, (uint8_t)(on ? 0x02 : 0x03), 0xFF};
  viscaSend(c, sizeof(c));
}

void camFocus(int dir) {  // 1 longe, -1 perto, 0 para
  if (dir != 0) {
    camFocusAuto(false);
    delay(30);
  }
  uint8_t p = dir > 0 ? 0x02 : (dir < 0 ? 0x03 : 0x00);
  uint8_t c[] = {0x81, 0x01, 0x04, 0x08, p, 0xFF};
  viscaSend(c, sizeof(c));
}

void camHome() {
  glideActive = false;
  if (moving) camStopNow();
  const uint8_t c[] = {0x81, 0x01, 0x06, 0x04, 0xFF};
  viscaSend(c, sizeof(c));
}

// -------------------------- Posição absoluta ---------------------------------
static void nib4(uint8_t *out, uint16_t v) {
  out[0] = (v >> 12) & 0x0F;
  out[1] = (v >> 8) & 0x0F;
  out[2] = (v >> 4) & 0x0F;
  out[3] = v & 0x0F;
}

static int16_t unnib4(const uint8_t *in) {
  return (int16_t)(((in[0] & 0x0F) << 12) | ((in[1] & 0x0F) << 8) |
                   ((in[2] & 0x0F) << 4) | (in[3] & 0x0F));
}

// Lê pan, tilt e zoom atuais. Retorna false se a câmera não responder.
bool camReadPos(int &pan, int &tilt, int &zoom) {
  const uint8_t qpt[] = {0x81, 0x09, 0x06, 0x12, 0xFF};
  const uint8_t qz[]  = {0x81, 0x09, 0x04, 0x47, 0xFF};
  uint8_t pt[11], zm[7];
  if (!viscaInquiry(qpt, sizeof(qpt), pt, 11)) return false;
  if (!viscaInquiry(qz, sizeof(qz), zm, 7)) return false;
  pan = unnib4(pt + 2);
  tilt = unnib4(pt + 6);
  zoom = (uint16_t)unnib4(zm + 2);
  return true;
}

// Vai até uma posição absoluta. sp = velocidade 1..24 (tilt limitado a 20).
void camGoto(int pan, int tilt, int zoom, int sp) {
  glideActive = false;
  if (moving) camStopNow();
  sp = constrain(sp, 1, 24);
  uint8_t c[15] = {0x81, 0x01, 0x06, 0x02, (uint8_t)sp, (uint8_t)min(sp, 0x14)};
  nib4(c + 6, (uint16_t)pan);
  nib4(c + 10, (uint16_t)tilt);
  c[14] = 0xFF;
  viscaSend(c, sizeof(c));
  if (zoom >= 0) {
    delay(40);
    uint8_t z[9] = {0x81, 0x01, 0x04, 0x47};
    nib4(z + 4, (uint16_t)zoom);
    z[8] = 0xFF;
    viscaSend(z, sizeof(z));
  }
}

// ------------------- Deslizar até a posição (glide) -------------------------
// Movimento contínuo (velocidade respeitada pela câmera) com leitura de
// posição a cada ~70 ms, freando ao chegar perto e parando no alvo.
#define GLIDE_SLOW_ZONE   150     // unidades: começa a frear a esta distância
#define GLIDE_TOL         4       // unidades: considera que chegou
#define GLIDE_POLL_MS     70
#define GLIDE_TIMEOUT_MS  20000

int glideGoalP = 0, glideGoalT = 0;
uint8_t glideMax = 3;
float glideSpP = 0, glideSpT = 0;
int glideDirP = 0, glideDirT = 0;
bool glideDoneP = true, glideDoneT = true;
uint32_t glideLastPoll = 0, glideStart = 0;
uint32_t glideChkP = 0, glideChkT = 0;
int glideBaseP = -1, glideBaseT = -1;
int glideSent[4] = {9, 0, 9, 0};
bool glInvP = false, glInvT = false;    // aprendido: sentido dos motores

bool camReadPT(int &pan, int &tilt) {
  const uint8_t q[] = {0x81, 0x09, 0x06, 0x12, 0xFF};
  uint8_t r[11];
  if (!viscaInquiry(q, sizeof(q), r, 11)) return false;
  pan = unnib4(r + 2);
  tilt = unnib4(r + 6);
  return true;
}

void glideStop() {
  if (glideActive) sendDrive(0, 0, 1);
  glideActive = false;
}

void camGlide(int pan, int tilt, int sp) {
  if (moving) camStopNow();
  glideGoalP = pan;
  glideGoalT = tilt;
  glideMax = constrain(sp, 1, 20);
  glideSpP = glideSpT = 0;
  glideDirP = glideDirT = 0;
  glideDoneP = glideDoneT = false;
  glideStart = millis();
  glideLastPoll = 0;
  glideChkP = glideChkT = 0;
  glideBaseP = glideBaseT = -1;
  glideSent[0] = 9; glideSent[2] = 9;
  glideActive = true;
}

// Calcula direção/velocidade de um eixo. Retorna true se o eixo terminou.
static void glideAxis(int err, int &dir, float &sp, bool &done, uint32_t dt) {
  if (done) return;
  int want = err > 0 ? 1 : -1;
  if (abs(err) <= GLIDE_TOL || (dir != 0 && want != dir)) {   // chegou ou passou
    done = true;
    dir = 0;
    sp = 0;
    return;
  }
  dir = want;
  float target = 1.0f + (glideMax - 1) * min(1.0f, abs(err) / (float)GLIDE_SLOW_ZONE);
  sp = max(1.0f, sp + dt / 110.0f);          // acelera ~1 nível a cada 110 ms
  if (sp > target) sp = target;              // freia ao se aproximar
}

void updateGlide() {
  if (!glideActive) return;
  uint32_t now = millis();
  if (now - glideLastPoll < GLIDE_POLL_MS) return;
  uint32_t dt = glideLastPoll ? now - glideLastPoll : 0;
  glideLastPoll = now;
  if (now - glideStart > GLIDE_TIMEOUT_MS) {
    glideStop();
    return;
  }
  int p, t;
  if (!camReadPT(p, t)) return;
  int eP = glideGoalP - p, eT = glideGoalT - t;

  // Confere o sentido dos motores: se o erro cresceu andando, inverte
  if (glideDirP != 0) {
    if (glideBaseP < 0) { glideBaseP = abs(eP); glideChkP = now + 400; }
    else if (now > glideChkP) {
      if (abs(eP) > glideBaseP + GLIDE_TOL) {
        glInvP = !glInvP;
        prefs.putBool("gip", glInvP);
        Serial.println("Glide: sentido do pan invertido");
      }
      glideBaseP = abs(eP);
      glideChkP = now + 400;
    }
  }
  if (glideDirT != 0) {
    if (glideBaseT < 0) { glideBaseT = abs(eT); glideChkT = now + 400; }
    else if (now > glideChkT) {
      if (abs(eT) > glideBaseT + GLIDE_TOL) {
        glInvT = !glInvT;
        prefs.putBool("git", glInvT);
        Serial.println("Glide: sentido do tilt invertido");
      }
      glideBaseT = abs(eT);
      glideChkT = now + 400;
    }
  }

  glideAxis(eP, glideDirP, glideSpP, glideDoneP, dt);
  glideAxis(eT, glideDirT, glideSpT, glideDoneT, dt);

  if (glideDoneP && glideDoneT) {
    glideStop();
    return;
  }
  int px = glideDirP * (glInvP ? -1 : 1);
  int ty = glideDirT * (glInvT ? -1 : 1);
  uint8_t ps = (uint8_t)(glideSpP + 0.5f), ts = (uint8_t)(glideSpT + 0.5f);
  if (px != glideSent[0] || ps != glideSent[1] || ty != glideSent[2] || ts != glideSent[3]) {
    sendDrive2(px, ty, ps ? ps : 1, ts ? ts : 1);
    glideSent[0] = px; glideSent[1] = ps; glideSent[2] = ty; glideSent[3] = ts;
  }
}

// ------------------------------ Presets -------------------------------------
// Tenta ler a posição atual (precisa do fio de volta). Se conseguir, guarda no
// ESP. Se não, usa a memória interna da câmera (CAM_Memory).
String presetSave(int n) {
  char key[5];
  snprintf(key, sizeof(key), "p%d", n);
  const uint8_t qpt[] = {0x81, 0x09, 0x06, 0x12, 0xFF};
  const uint8_t qz[]  = {0x81, 0x09, 0x04, 0x47, 0xFF};
  uint8_t pt[11], zm[7];
  if (viscaInquiry(qpt, sizeof(qpt), pt, 11) && viscaInquiry(qz, sizeof(qz), zm, 7)) {
    uint8_t data[12];
    memcpy(data, pt + 2, 8);
    memcpy(data + 8, zm + 2, 4);
    prefs.putBytes(key, data, 12);
    return "Preset " + String(n) + " salvo no ESP";
  }
  prefs.remove(key);
  uint8_t c[] = {0x81, 0x01, 0x04, 0x3F, 0x01, (uint8_t)(n - 1), 0xFF};
  viscaSend(c, sizeof(c));
  return "Preset " + String(n) + " salvo na camera (sem resposta)";
}

String presetRecall(int n) {
  glideActive = false;
  if (moving) camStopNow();
  char key[5];
  snprintf(key, sizeof(key), "p%d", n);
  uint8_t d[12];
  if (prefs.getBytesLength(key) == 12 && prefs.getBytes(key, d, 12) == 12) {
    uint8_t ts = panSpeed > 0x14 ? 0x14 : panSpeed;
    uint8_t c[] = {0x81, 0x01, 0x06, 0x02, panSpeed, ts,
                   d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], 0xFF};
    viscaSend(c, sizeof(c));
    delay(60);
    uint8_t z[] = {0x81, 0x01, 0x04, 0x47, d[8], d[9], d[10], d[11], 0xFF};
    viscaSend(z, sizeof(z));
    return "Indo pro preset " + String(n);
  }
  uint8_t c[] = {0x81, 0x01, 0x04, 0x3F, 0x02, (uint8_t)(n - 1), 0xFF};
  viscaSend(c, sizeof(c));
  return "Preset " + String(n) + " (memoria da camera)";
}

// ------------------------------ Página web ----------------------------------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="pt-br"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Camera</title>
<style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent}
body{margin:0;font-family:system-ui,sans-serif;background:#111;color:#eee;padding:12px;max-width:460px;margin:auto}
h1{font-size:18px;font-weight:500;margin:4px 0 12px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.row{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
button{background:#2a2a2a;color:#eee;border:1px solid #444;border-radius:10px;font-size:20px;padding:18px 0;touch-action:none}
button.on{background:#1d6fd6;border-color:#1d6fd6}
.sm{font-size:15px;padding:14px 0}
.pre{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
.save .p{border-color:#d68a1d;color:#f2b35a}
label{display:block;margin-top:14px;font-size:14px;color:#aaa}
input[type=range]{width:100%}
#st{margin-top:14px;font-size:13px;color:#8c8;min-height:18px}
h2{font-size:14px;font-weight:500;color:#aaa;margin:18px 0 0}
</style></head><body>
<h1>Camera PrecisionHD</h1>
<div class="pad">
<button data-hold="ul" data-stop="stop">&#8598;</button>
<button data-hold="up" data-stop="stop">&#8593;</button>
<button data-hold="ur" data-stop="stop">&#8599;</button>
<button data-hold="left" data-stop="stop">&#8592;</button>
<button data-tap="home" class="sm">Centro</button>
<button data-hold="right" data-stop="stop">&#8594;</button>
<button data-hold="dl" data-stop="stop">&#8601;</button>
<button data-hold="down" data-stop="stop">&#8595;</button>
<button data-hold="dr" data-stop="stop">&#8600;</button>
</div>
<h2>Zoom e foco</h2>
<div class="row">
<button data-hold="zout" data-stop="zstop" class="sm">Zoom &minus;</button>
<button data-tap="fauto" class="sm">Foco auto</button>
<button data-hold="zin" data-stop="zstop" class="sm">Zoom +</button>
<button data-hold="fnear" data-stop="fstop" class="sm">Foco perto</button>
<button data-tap="on" class="sm">Ligar</button>
<button data-hold="ffar" data-stop="fstop" class="sm">Foco longe</button>
</div>
<h2>Presets</h2>
<div class="pre" id="pre"></div>
<div class="row"><button id="sv" class="sm" style="grid-column:span 3">Modo salvar: desligado</button></div>
<label>Velocidade de movimento: <span id="pv">8</span></label>
<input type="range" id="ps" min="1" max="24" value="8">
<label>Velocidade do zoom: <span id="zv">4</span></label>
<input type="range" id="zs" min="0" max="7" value="4">
<label>Suavidade (rampa): <span id="rv">800</span> ms</label>
<input type="range" id="rs" min="0" max="2000" step="100" value="800">
<div id="st"></div>
<p style="text-align:center;margin-top:18px"><a href="/update" style="color:#777;font-size:12px">Atualizar firmware</a></p>
<script>
const st=document.getElementById('st');let saveMode=false;
function api(q){return fetch('/api?'+q).then(r=>r.text()).then(t=>st.textContent=t).catch(()=>st.textContent='Sem conexao com o ESP')}
document.querySelectorAll('[data-hold]').forEach(b=>{let t=null;
 const start=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);b.classList.add('on');api('cmd='+b.dataset.hold);
  t=setInterval(()=>api('cmd='+b.dataset.hold),400)};
 const stop=()=>{if(!b.classList.contains('on'))return;b.classList.remove('on');clearInterval(t);api('cmd='+b.dataset.stop)};
 b.addEventListener('pointerdown',start);['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,stop));
 b.addEventListener('contextmenu',e=>e.preventDefault());});
document.querySelectorAll('[data-tap]').forEach(b=>b.addEventListener('click',()=>api('cmd='+b.dataset.tap)));
const pre=document.getElementById('pre');
for(let i=1;i<=%NP%;i++){const b=document.createElement('button');b.className='sm p';b.textContent='Preset '+i;
 b.onclick=()=>{api('cmd='+(saveMode?'save':'recall')+'&n='+i);if(saveMode)toggleSave()};pre.appendChild(b)}
const sv=document.getElementById('sv');
function toggleSave(){saveMode=!saveMode;document.body.classList.toggle('save',saveMode);
 sv.textContent='Modo salvar: '+(saveMode?'LIGADO (toque num preset)':'desligado')}
sv.onclick=toggleSave;
const ps=document.getElementById('ps'),zs=document.getElementById('zs'),rs=document.getElementById('rs');
ps.oninput=()=>document.getElementById('pv').textContent=ps.value;
zs.oninput=()=>document.getElementById('zv').textContent=zs.value;
rs.oninput=()=>document.getElementById('rv').textContent=rs.value;
ps.onchange=zs.onchange=rs.onchange=()=>api('cmd=speed&p='+ps.value+'&z='+zs.value+'&r='+rs.value);
fetch('/status').then(r=>r.json()).then(s=>{ps.value=s.p;zs.value=s.z;rs.value=s.r;ps.oninput();zs.oninput();rs.oninput();
 st.textContent='Conectado ('+s.wifi+', '+s.ip+')'+(s.cam?' - camera respondendo':'')});
</script></body></html>)HTML";

void handleRoot() {
  String html = FPSTR(PAGE);
  html.replace("%NP%", String(NUM_PRESETS));
  server.send(200, "text/html; charset=utf-8", html);
}

void handleApi() {
  String c = server.arg("cmd");
  String resp = "OK: " + c;

  if      (c == "up")    camMove(0, 1);
  else if (c == "down")  camMove(0, -1);
  else if (c == "left")  camMove(-1, 0);
  else if (c == "right") camMove(1, 0);
  else if (c == "ul")    camMove(-1, 1);
  else if (c == "ur")    camMove(1, 1);
  else if (c == "dl")    camMove(-1, -1);
  else if (c == "dr")    camMove(1, -1);
  else if (c == "stop")  camMove(0, 0);
  else if (c == "zin")   camZoom(1);
  else if (c == "zout")  camZoom(-1);
  else if (c == "zstop") camZoom(0);
  else if (c == "fnear") camFocus(-1);
  else if (c == "ffar")  camFocus(1);
  else if (c == "fstop") camFocus(0);
  else if (c == "fauto") camFocusAuto(true);
  else if (c == "home")  camHome();
  else if (c == "on")    { camInit(); camPower(true); }
  else if (c == "standby") camPower(false);
  else if (c == "save" || c == "recall") {
    int n = server.arg("n").toInt();
    if (n < 1 || n > NUM_PRESETS) {
      server.send(400, "text/plain", "Preset invalido");
      return;
    }
    resp = (c == "save") ? presetSave(n) : presetRecall(n);
  }
  else if (c == "pos") {
    int p, t, z;
    if (!camReadPos(p, t, z)) {
      server.send(504, "text/plain", "Camera sem resposta");
      return;
    }
    server.send(200, "application/json",
                "{\"pan\":" + String(p) + ",\"tilt\":" + String(t) +
                ",\"zoom\":" + String(z) + ",\"moving\":" +
                (glideActive ? "true" : "false") + "}");
    return;
  }
  else if (c == "goto") {
    if (!server.hasArg("p") || !server.hasArg("t")) {
      server.send(400, "text/plain", "Use p= e t= (e opcional z= e s=)");
      return;
    }
    int z = server.hasArg("z") ? server.arg("z").toInt() : -1;
    int sp = server.hasArg("s") ? server.arg("s").toInt() : panSpeed;
    camGoto(server.arg("p").toInt(), server.arg("t").toInt(), z, sp);
    resp = "Indo para a posicao";
  }
  else if (c == "glide") {
    if (!server.hasArg("p") || !server.hasArg("t")) {
      server.send(400, "text/plain", "Use p= e t= (e opcional s=)");
      return;
    }
    int sp = server.hasArg("s") ? server.arg("s").toInt() : 2;
    camGlide(server.arg("p").toInt(), server.arg("t").toInt(), sp);
    resp = "Deslizando ate a posicao";
  }
  else if (c == "speed") {
    int p = constrain(server.arg("p").toInt(), 1, 24);
    int z = constrain(server.arg("z").toInt(), 0, 7);
    int r = server.hasArg("r") ? constrain(server.arg("r").toInt(), 0, 2000) : rampMs;
    panSpeed = p;
    zoomSpeed = z;
    rampMs = r;
    prefs.putUChar("ps", panSpeed);
    prefs.putUChar("zs", zoomSpeed);
    prefs.putUShort("rm", rampMs);
    resp = "Velocidade " + String(p) + " / zoom " + String(z) + " / rampa " + String(r) + " ms";
  }
  else {
    server.send(400, "text/plain", "Comando desconhecido");
    return;
  }
  server.send(200, "text/plain; charset=utf-8", resp);
}

void handleStatus() {
  String ip = (modoWifi == "rede propria") ? WiFi.softAPIP().toString()
                                           : WiFi.localIP().toString();
  String j = "{\"wifi\":\"" + modoWifi + "\",\"ip\":\"" + ip + "\",\"p\":" + panSpeed +
             ",\"z\":" + zoomSpeed + ",\"r\":" + rampMs + ",\"fw\":\"" FW_VERSION "\",\"cam\":" + (cameraAnswered ? "true" : "false") +
             ",\"last\":\"" + lastReply + "\"}";
  server.send(200, "application/json", j);
}

// ------------------------ Atualização pelo navegador -------------------------
const char UPDATE_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="pt-br"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Atualizar firmware</title><style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;padding:16px;max-width:460px;margin:auto}
h1{font-size:18px;font-weight:500}p{color:#aaa;font-size:14px;line-height:1.5}
input,button{width:100%;margin-top:10px;font-size:15px}
button{background:#1d6fd6;color:#fff;border:0;border-radius:8px;padding:12px}
progress{width:100%;height:18px;margin-top:14px}#m{margin-top:10px;font-size:14px}
</style></head><body>
<h1>Atualizar firmware da camera</h1>
<p>Na Arduino IDE use <b>Sketch &gt; Exportar binario compilado</b> e escolha aqui o
arquivo <b>camera_visca.ino.bin</b> (nao o "merged" nem o "bootloader").</p>
<input type="file" id="f" accept=".bin">
<button id="b">Enviar e atualizar</button>
<progress id="p" value="0" max="100"></progress><div id="m"></div>
<script>
document.getElementById('b').onclick=()=>{
 const f=document.getElementById('f').files[0],m=document.getElementById('m');
 if(!f){m.textContent='Escolha o arquivo .bin primeiro';return}
 const fd=new FormData();fd.append('firmware',f,f.name);
 const x=new XMLHttpRequest();x.open('POST','/update');
 x.upload.onprogress=e=>{if(e.lengthComputable)document.getElementById('p').value=e.loaded/e.total*100};
 x.onload=()=>{m.textContent=x.responseText;if(x.status==200)setTimeout(()=>location.href='/',8000)};
 x.onerror=()=>m.textContent='Falha na conexao';
 m.textContent='Enviando... nao desligue o ESP';x.send(fd)};
</script></body></html>)HTML";

void handleUpdatePage() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  server.send(200, "text/html; charset=utf-8", FPSTR(UPDATE_PAGE));
}

void handleUpdateDone() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  bool ok = !Update.hasError();
  server.sendHeader("Connection", "close");
  server.send(ok ? 200 : 500, "text/plain; charset=utf-8",
              ok ? "Atualizado! Reiniciando..." : String("Falhou: ") + Update.errorString());
  if (ok) {
    delay(600);
    ESP.restart();
  }
}

void handleUpdateUpload() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return;
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    glideStop();
    if (moving) camStopNow();
    Serial.printf("Atualizando: %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) Serial.printf("Atualizacao OK: %u bytes\n", up.totalSize);
    else Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    Serial.println("Atualizacao cancelada");
  }
}

// --------------------------- VISCA over IP (UDP) ----------------------------
// Aceita o formato Sony (cabeçalho de 8 bytes) e VISCA puro.
// Não espera a resposta da câmera (isso atrasava o próximo comando, como o
// "parar"); as respostas são repassadas pelo loop() ao último cliente UDP.
IPAddress udpClientIp;
uint16_t udpClientPort = 0;
bool udpClientSony = false;
uint8_t udpClientSeq[4] = {0, 0, 0, 0};
uint32_t udpClientAt = 0;

void forwardToUdpClient(const uint8_t *r, size_t rl) {
  if (udpClientPort == 0 || millis() - udpClientAt > 3000) return;
  udp.beginPacket(udpClientIp, udpClientPort);
  if (udpClientSony) {
    uint8_t h[8] = {0x01, 0x11, 0x00, (uint8_t)rl,
                    udpClientSeq[0], udpClientSeq[1], udpClientSeq[2], udpClientSeq[3]};
    udp.write(h, 8);
  }
  udp.write(r, rl);
  udp.endPacket();
}

void handleUdp() {
  int size = udp.parsePacket();
  if (size <= 0) return;
  uint8_t in[64];
  int n = udp.read(in, sizeof(in));
  if (n <= 0) return;

  IPAddress rip = udp.remoteIP();
  uint16_t rport = udp.remotePort();
  bool sony = (n >= 8 && (in[0] == 0x01 || in[0] == 0x02));
  uint8_t seq[4] = {0, 0, 0, 0};
  uint8_t *payload = in;
  int plen = n;

  if (sony) {
    memcpy(seq, in + 4, 4);
    if (in[0] == 0x02) {  // controle: reset de sequência
      uint8_t r[] = {0x02, 0x01, 0x00, 0x01, seq[0], seq[1], seq[2], seq[3], 0x01};
      udp.beginPacket(rip, rport);
      udp.write(r, sizeof(r));
      udp.endPacket();
      return;
    }
    payload = in + 8;
    plen = n - 8;
  }
  if (plen < 3 || payload[plen - 1] != 0xFF) return;
  if (payload[0] >= 0x81 && payload[0] <= 0x87) payload[0] = 0x81;  // câmera 1

  // Comando novo pela rede: o operador/tracker assumiu, cancela a rampa
  glideActive = false;
  if (moving) {
    moving = false;
    stopping = false;
    curSpeed = 0;
    sentSpeed = 0;
  }

  udpClientIp = rip;
  udpClientPort = rport;
  udpClientSony = sony;
  memcpy(udpClientSeq, seq, 4);
  udpClientAt = millis();

  Serial2.write(payload, plen);   // envia sem limpar o buffer nem esperar
}

// ------------------------------ Wi-Fi ---------------------------------------
void setupWifi() {
  WiFi.setHostname(HOSTNAME);
  WiFiManager wm;
  wm.setConfigPortalTimeout(180);  // 3 min pra configurar, senão segue
  wm.setConnectTimeout(20);
  Serial.println("Tentando entrar na rede salva...");
  Serial.println("Se nao houver, conecte no Wi-Fi '" AP_SSID "-Config' pra escolher a rede.");

  if (wm.autoConnect(AP_SSID "-Config", AP_PASS)) {
    modoWifi = "rede da igreja";
    WiFi.setSleep(false);  // resposta mais rápida
    Serial.print("Conectado! IP: ");
    Serial.println(WiFi.localIP());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    modoWifi = "rede propria";
    Serial.print("Sem rede. Criei o Wi-Fi '" AP_SSID "'. IP: ");
    Serial.println(WiFi.softAPIP());
  }

  // Atualização pela Arduino IDE (porta de rede). Também ativa o mDNS
  // (http://camera.local).
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    glideStop();
    if (moving) camStopNow();
    Serial.println("Atualizacao pela IDE iniciando...");
  });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("Erro OTA %u\n", e); });
  ArduinoOTA.begin();
  MDNS.addService("http", "tcp", 80);
  Serial.println("Acesse: http://" HOSTNAME ".local");
}

// ------------------------------ Setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Controle PrecisionHD v" FW_VERSION " ===");

  Serial2.begin(VISCA_BAUD, SERIAL_8N1, VISCA_RX, VISCA_TX);
  prefs.begin("camera", false);
  panSpeed  = prefs.getUChar("ps", 8);
  zoomSpeed = prefs.getUChar("zs", 4);
  rampMs    = prefs.getUShort("rm", 800);
  glInvP    = prefs.getBool("gip", false);
  glInvT    = prefs.getBool("git", false);

  setupWifi();

  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.on("/status", handleStatus);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.begin();
  udp.begin(VISCA_UDP_PORT);

  camInit();
  camPower(true);
  Serial.println("Pronto.");
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();
  handleUdp();

  // Segurança: o celular parou de mandar sinal com o botão apertado
  if ((moving || zooming) && (int32_t)(millis() - moveDeadline) > 0) {
    if (moving && !stopping) {
      Serial.println("Timeout: parando a camera");
      stopping = true;
    }
    if (zooming) camZoom(0);
  }

  updateRamp();
  updateGlide();

  // Mostra no Monitor Serial respostas que chegarem sozinhas
  if (Serial2.available()) {
    uint8_t b[24];
    size_t n = viscaReadPacket(b, sizeof(b), 10);
    if (n) forwardToUdpClient(b, n);
  }

  // Se cair da rede da igreja, o ESP tenta reconectar sozinho
  static uint32_t lastCheck = 0;
  if (modoWifi == "rede da igreja" && millis() - lastCheck > 10000) {
    lastCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("Wi-Fi caiu, reconectando...");
      WiFi.reconnect();
    }
  }
}
