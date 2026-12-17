# Câmera PTZ Cisco PrecisionHD (TTC8-02) — controle por Wi-Fi, OBS e face tracking

Reaproveitamento de uma câmera **Cisco / Tandberg PrecisionHD 1080p 12x (TTC8-02)**, originalmente usada com um codec de videoconferência, como **câmera PTZ de transmissão** para uma igreja — **sem o codec original**.

Um **ESP32** fica junto da câmera e conversa com ela pela porta serial **VISCA (RS-232)**. Tudo é controlado pela rede: pelo celular, por um painel dentro do **OBS Studio** e por um programa de **tracking automático** que segue o pregador.

![Esquema de ligação](docs/img/esquema-ligacao.svg)

---

## Sumário

- [Recursos](#recursos)
- [Como funciona](#como-funciona)
- [Materiais](#materiais)
- [Passo 1 — Montar o cabo](#passo-1--montar-o-cabo)
- [Passo 2 — Gravar a firmware no ESP32](#passo-2--gravar-a-firmware-no-esp32)
- [Passo 3 — Primeiro teste](#passo-3--primeiro-teste)
- [Passo 4 — Programa do PC (OBS + tracking)](#passo-4--programa-do-pc-obs--tracking)
- [Passo 5 — Calibrar e usar o tracking](#passo-5--calibrar-e-usar-o-tracking)
- [Atualizar a firmware sem cabo](#atualizar-a-firmware-sem-cabo)
- [Referência da API](#referência-da-api)
- [Solução de problemas](#solução-de-problemas)
- [Segurança](#segurança)
- [Estrutura do repositório](#estrutura-do-repositório)

---

## Recursos

**Firmware do ESP32 (v2.1)**
- Controle por Wi-Fi em uma página web (`http://camera.local`): pan, tilt, zoom, foco, 6 presets.
- **Rampa de aceleração** e velocidade ajustável (desliga o controle por IR da câmera, que faz ela ignorar a velocidade).
- Presets salvos no ESP (não se perdem ao desligar).
- **Trava de segurança**: se o Wi-Fi cair com um botão apertado, a câmera para sozinha.
- Wi-Fi com **WiFiManager**: se não achar a rede salva, cria um ponto de acesso para configurar pelo celular.
- **VISCA over IP** (UDP 52381): compatível com Bitfocus Companion, vMix, plugins de PTZ etc.
- **Posição absoluta**: ler (`pos`), ir direto (`goto`) e **deslizar suavemente** até uma posição (`glide`).
- **Atualização sem cabo**: pelo navegador (`/update`) ou pela Arduino IDE via Wi-Fi.

**Programa do PC (`obs_camera_tracker.py`)**
- **Painel (doca) dentro do OBS** com direção, zoom, foco, presets, velocidade, suavidade, botão de tracking e status.
- **Troca de cena move a câmera**: `Púlpito [P1]` chama o preset 1; `[FT]` liga o face tracking.
- **Face tracking** com detector YuNet (OpenCV):
  - **Modo posição** (padrão): calibração automática por correlação de fase; a câmera fica parada enquanto a pessoa está na área de tolerância e reenquadra com um único movimento suave, antecipando quem anda.
  - Trava na pessoa que estava no centro (não pula para a plateia).
  - Corrige sozinho o sentido invertido dos motores.
  - Modos alternativos: `smooth` (contínuo com previsão) e `pulse`.
- Mexer manualmente pelo painel desliga o tracking na hora (o operador assume).

---

## Como funciona

```mermaid
flowchart LR
    subgraph PC["PC da transmissão"]
        OBS["OBS Studio<br/>(cenas + painel)"]
        TRK["obs_camera_tracker.py<br/>(face tracking + doca)"]
    end
    CAP["Placa de captura HDMI"]
    ESP["ESP32<br/>firmware camera_visca"]
    MAX["Conversor MAX3232<br/>TTL ↔ RS-232"]
    CAM["Cisco PrecisionHD<br/>TTC8-02"]
    CEL["Celular / navegador"]

    CAM -->|HDMI| CAP
    CAP --> OBS
    OBS <-->|"WebSocket: cenas e imagem"| TRK
    TRK -->|"HTTP / VISCA over IP (Wi-Fi)"| ESP
    CEL -->|"página web (Wi-Fi)"| ESP
    ESP -->|"UART 9600 8N1"| MAX
    MAX -->|"RS-232 VISCA (RJ45)"| CAM
```

- A câmera fala **VISCA** (protocolo da Sony) pela porta **Camera control** (RJ45 → RS-232), a 9600 bps, 8N1.
- O **MAX3232** converte os níveis de tensão entre o ESP32 (3,3 V) e o RS-232 (±12 V).
- O **tracker** pega a imagem da fonte da câmera no OBS (WebSocket), detecta o rosto e manda comandos pro ESP pela rede.

---

## Materiais

| Item | Qtd. | Observação |
|---|---|---|
| Câmera Cisco/Tandberg PrecisionHD 1080p 12x (TTC8-02) | 1 | Com a fonte 12 V original |
| ESP32 (NodeMCU-32S / ESP32 DevKit, módulo ESP-WROOM-32) | 1 | Placa usada no projeto: NodeMCU ESP-32S |
| Módulo conversor **TTL ↔ RS-232 com DB9 (chip MAX3232)** | 1 | Tem que ser **MAX3232** (aceita 3,3 V). Pago ~R$ 10 |
| Adaptador **DB9 macho → bornes** (RS-232) | 1 | Opcional, evita fios soltos no DB9. Pago ~R$ 7,50 |
| Cabo de rede (pedaço com uma ponta RJ45) | 1 | Um cabo velho serve |
| Jumpers fêmea-fêmea | 4 | ESP32 ↔ conversor |
| Fonte USB 5 V + cabo micro-USB | 1 | Alimenta o ESP32 |
| Placa de captura HDMI → USB | 1 | Leva o vídeo da câmera pro PC/OBS |
| Fita isolante / termo-retrátil | — | Para isolar os fios não usados (inclusive +12 V) |

**Software:** Arduino IDE 2.x (pacote *esp32* da Espressif + biblioteca *WiFiManager* de tzapu), Python 3.10+ e OBS Studio 28+ (WebSocket embutido).

---

## Passo 1 — Montar o cabo

> ⚠️ Os pinos **1 e 8** do RJ45 da câmera levam **+12 V**. Isole cada fio separadamente. Se encostarem no ESP ou no conversor, queimam.

1. Corte o cabo de rede deixando a ponta RJ45 (o comprimento que precisar até o ESP).
2. Descubra o padrão do cabo: segure o RJ45 com a **trava para baixo e os contatos virados para você** — o pino 1 é o da esquerda. Se o pino 1 for **branco-verde**, é **T568A**; se for **branco-laranja**, é **T568B**.
3. Use apenas três fios e ligue nos bornes do adaptador DB9 (numeração do lado **macho**):

| Pino RJ45 | Função | Cor T568A | Cor T568B | Borne do adaptador DB9 |
|---|---|---|---|---|
| 2 | GND | verde | laranja | **5** |
| 3 | dados | branco-laranja | branco-verde | **2** |
| 6 | dados | laranja | verde | **3** |
| 1 e 8 | +12 V | branco-verde / marrom | branco-laranja / marrom | **isolar** |
| 4, 5, 7 | — | — | — | isolar |

4. Encaixe o adaptador verde no DB9 do conversor e aperte os parafusinhos.
5. Ligue o conversor ao ESP32 com 4 jumpers:

| Conversor MAX3232 | ESP32 |
|---|---|
| VCC | **3V3** (não use 5 V) |
| GND | **GND** |
| RXD | **G17** (TX2) |
| TXD | **G16** (RX2) |

> Não use os pinos **TX0/RX0** (GPIO1/3) — são do USB. E nunca use **CMD, CLK, SD0–SD3** (memória flash) nem **G12** (trava o boot com o erro `invalid header`).

6. Ligue o RJ45 na porta **Camera control** da câmera (não na *Daisy chain*).

---

## Passo 2 — Gravar a firmware no ESP32

1. Instale a **Arduino IDE 2.x**.
2. Em **Arquivo → Preferências → URLs adicionais**, adicione:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. **Ferramentas → Placa → Gerenciador de Placas**: instale **esp32** (Espressif).
4. **Gerenciador de Bibliotecas**: instale **WiFiManager** (tzapu).
5. Abra [`firmware/camera_visca/camera_visca.ino`](firmware/camera_visca/camera_visca.ino).
6. (Opcional) Troque no início do arquivo as senhas padrão `AP_PASS` e `OTA_PASS`.
7. Placa **ESP32 Dev Module**, escolha a porta COM do ESP e clique em **Upload**. Se travar em `Connecting...`, segure o botão **BOOT**.
8. **Configurar o Wi-Fi:** no celular, conecte na rede **`Camera-Igreja-Config`** (senha `camera1234`), toque em *Configure WiFi*, escolha a rede (2,4 GHz) e salve. O ESP reinicia e mostra o IP no Monitor Serial (115200).

---

## Passo 3 — Primeiro teste

1. Ligue a fonte da câmera, espere ~10 s e reinicie o ESP.
2. Abra `http://camera.local` (ou `http://IP-do-ESP`) e use as setas.
3. Abra `http://camera.local/status` — `"cam": true` indica que a câmera respondeu.

**Se a câmera não mexer:**
1. Faça um **loopback**: tire os fios do cabo dos bornes 2 e 3 e ligue o **borne 2 no 3** com um fio. No Monitor Serial cada `TX:` deve voltar como `RX:` igual. Se voltar, ESP + conversor estão OK.
2. Troque os fios dos **bornes 2 e 3**.
3. Se ainda não, troque os jumpers **G16 ↔ G17**.

---

## Passo 4 — Programa do PC (OBS + tracking)

O programa roda **fora** do OBS (não adicione em *Ferramentas → Scripts*).

1. Instale o **Python 3.10+** em python.org marcando **"Add python.exe to PATH"**.
2. Copie a pasta [`pc/`](pc/) para o computador e dê dois cliques em **`Instalar.bat`** (usa qualquer Python 3 instalado).
3. No **OBS**:
   - **Ferramentas → Configurações do servidor WebSocket → Ativar servidor WebSocket** (porta 4455). Em *Mostrar informações da conexão*, copie a senha.
   - Adicione a câmera como **Dispositivo de captura de vídeo** (a placa de captura) com o nome **`ptz`**.
4. Edite o início de `obs_camera_tracker.py`:
   ```python
   ESP_HOST = "192.168.0.50"     # IP do ESP (ou "camera.local")
   OBS_PASSWORD = "senha-do-websocket"
   CAMERA_SOURCE = "ptz"         # nome exato da fonte no OBS
   ```
5. Rode **`Iniciar tracker.bat`** e deixe a janela aberta.
6. **Painel no OBS:** *Painéis (Docks) → Painéis de navegador personalizados* → nome `Camera PTZ`, URL **`http://localhost:8770`**.
7. **Cenas que controlam a câmera** (marcações no nome da cena):

| Nome da cena | O que acontece |
|---|---|
| `Púlpito [P1]` | vai pro preset 1 |
| `Louvor [P2]` | vai pro preset 2 |
| `Pregador [P1][FT]` | vai pro preset 1 e liga o face tracking |
| `Pregação [FT]` | liga o face tracking sem mudar de preset |
| sem marcação | não mexe na câmera |

---

## Passo 5 — Calibrar e usar o tracking

1. Enquadre a cena com o zoom que vai usar (num lugar com detalhes, não numa parede lisa).
2. No painel, clique em **Calibrar tracking (neste zoom)**. A câmera faz alguns movimentos curtos (~10 s) e salva o resultado em `calibracao.json`. Recalibre se mudar bastante o zoom.
3. Ligue o tracking pelo botão do painel (ou por uma cena `[FT]`).

**Ajustes no início do `obs_camera_tracker.py`:**

| Parâmetro | Padrão | Efeito |
|---|---|---|
| `CONTROL_MODE` | `"position"` | `position` (recomendado), `smooth` ou `pulse` |
| `MOVE_SPEED_MIN, MOVE_SPEED_MAX` | `1, 3` | velocidade dos reenquadramentos (firmware 2.1+) |
| `PAN_DZ_START` / `TILT_DZ_START` | `0.30` / `0.38` | tamanho da área de tolerância (maior = câmera mais calma) |
| `TARGET_X`, `TARGET_Y` | `0.50`, `0.38` | onde o rosto fica no quadro |
| `PAN_LIMITS`, `TILT_LIMITS` | sem limite | impede apontar pro teto/plateia (valores de `/api?cmd=pos`) |
| `LOST_RETURN_PRESET` | `None` | preset para voltar se perder a pessoa por `LOST_RETURN_S` |
| `SHOW_PREVIEW` | `True` | janela com o rosto marcado e a área de tolerância |

---

## Atualizar a firmware sem cabo

**Pela Arduino IDE (via Wi-Fi):** com o PC na mesma rede, escolha em *Ferramentas → Porta* a porta de rede **`camera`** e clique em Upload (senha `OTA_PASS`).

**Pelo navegador:**
1. Na IDE: **Sketch → Exportar binário compilado**. O arquivo fica em `build/esp32.esp32.esp32/camera_visca.ino.bin`.
2. Abra `http://IP-do-ESP/update` (usuário `admin`, senha `OTA_PASS`) e envie **só** o `camera_visca.ino.bin` (não o *merged* nem o *bootloader*).
3. Confira a versão em `/status` (`"fw"`).

Se a transferência falhar, o ESP continua com a firmware anterior.

---

## Referência da API

**HTTP** (`http://IP-do-ESP/...`)

| Endpoint | Descrição |
|---|---|
| `/` | página de controle |
| `/status` | JSON: Wi-Fi, IP, velocidades, rampa, versão, se a câmera responde |
| `/api?cmd=up\|down\|left\|right\|ul\|ur\|dl\|dr\|stop` | movimento com rampa (reenviar a cada ~400 ms enquanto segura) |
| `/api?cmd=zin\|zout\|zstop` · `fnear\|ffar\|fstop\|fauto` | zoom e foco |
| `/api?cmd=home` · `on` · `standby` | centro, ligar, standby |
| `/api?cmd=save&n=1..6` · `recall&n=1..6` | salvar / chamar preset |
| `/api?cmd=speed&p=1..24&z=0..7&r=0..2000` | velocidade pan/tilt, zoom e rampa (ms) |
| `/api?cmd=pos` | `{"pan","tilt","zoom","moving"}` |
| `/api?cmd=goto&p=&t=&z=&s=` | vai direto a uma posição |
| `/api?cmd=glide&p=&t=&s=` | desliza suavemente até a posição |
| `/update` | atualização de firmware (autenticada) |

**VISCA over IP:** UDP **52381**, aceita o formato Sony (cabeçalho de 8 bytes) e VISCA puro. O endereço é forçado para a câmera 1.

**Alguns comandos VISCA usados** (câmera no endereço 1):

| Comando | Bytes |
|---|---|
| Definir endereço | `88 30 01 FF` |
| Ligar | `81 01 04 00 02 FF` |
| Desligar controle por IR (velocidade passa a valer) | `81 01 06 09 03 FF` |
| Pan/tilt contínuo | `81 01 06 01 VV WW XX YY FF` |
| Posição absoluta | `81 01 06 02 VV WW 0Y 0Y 0Y 0Y 0Z 0Z 0Z 0Z FF` |
| Ler pan/tilt | `81 09 06 12 FF` |
| Ler zoom | `81 09 04 47 FF` |

---

## Solução de problemas

| Sintoma | Causa / solução |
|---|---|
| `invalid header: 0xffffffff` em loop no boot | Jumper em pino errado (G12, CMD, SD0–SD3, CLK). Use só G16/G17. Se persistir sem nada ligado, regrave com *Erase All Flash* |
| Câmera não responde (`"cam": false`) | Faça o loopback; troque bornes 2/3; depois G16/G17; confira a porta *Camera control* |
| Velocidade não muda | A câmera esquece o "IR off" quando desliga. A firmware e o tracker reenviam; reinicie o ESP depois de ligar a câmera |
| Upload falha "No serial data received" | Porta COM errada (ex.: COM1). Escolha a do ESP; segure BOOT |
| `ModuleNotFoundError: cv2` no OBS | O tracker foi adicionado em *Scripts* do OBS. Remova e rode pelo `.bat` |
| `No suitable Python runtime found` | Python não instalado/no PATH. Instale e rode `Instalar.bat` |
| `ConnectionRefusedError` ao iniciar | WebSocket do OBS desligado ou porta/senha erradas |
| Painel não abre / porta em uso | Outro script usa a porta. Mude `DOCK_PORT` |
| Tracking oscila ou se perde | Recalibre; aumente `PAN_DZ_START`; reduza `MOVE_SPEED_MAX`; apague `calibracao.json` |
| Página `camera.local` não abre no Android | Use o IP. Reserve o IP no roteador (DHCP estático) |

---

## Segurança

- **Isole os pinos 1 e 8 do RJ45** (+12 V) individualmente.
- Alimente o conversor com **3V3**, nunca com os 12 V da câmera.
- Troque as senhas padrão (`AP_PASS`, `OTA_PASS`) antes de usar numa rede compartilhada.
- Não exponha o ESP à internet (sem redirecionamento de portas). Para acesso remoto, entre num PC da rede local (AnyDesk, RustDesk, etc.).

---

## Estrutura do repositório

```
├── firmware/
│   └── camera_visca/
│       └── camera_visca.ino      # firmware do ESP32 (v2.1)
├── pc/
│   ├── obs_camera_tracker.py     # tracking + painel do OBS
│   ├── Instalar.bat              # instala as bibliotecas Python
│   ├── Iniciar tracker.bat       # inicia o tracker
│   └── requirements.txt
└── docs/
    └── img/
        ├── esquema-ligacao.svg   # diagrama elétrico
        └── esquema-ligacao.png
```

---

## Créditos

- Projeto desenvolvido por **Matheus Fellipe** com auxílio do Claude (Anthropic).
- Detector de rosto: [YuNet / OpenCV Zoo](https://github.com/opencv/opencv_zoo) (baixado automaticamente na primeira execução).
- Configuração de Wi-Fi: [WiFiManager](https://github.com/tzapu/WiFiManager).
- Pinagem e comandos VISCA: documentação da Cisco TelePresence PrecisionHD.

Licença: [MIT](LICENSE).
