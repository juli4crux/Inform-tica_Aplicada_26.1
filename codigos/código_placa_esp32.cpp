/*
 * ============================================================================
 * ROBÔ MÓVEL OMNIDIRECIONAL (MECANUM) + PLATAFORMA TESOURA (3 ESTÁGIOS)
 * Firmware Final Confirmado: ESP32 (Wi-Fi AP + Painel Web) + PCA9685
 * ============================================================================
 * Rede Wi-Fi Criada pelo Robô:
 *   - SSID : Robo_Mecanum_Tesoura
 *   - Senha: 12345678
 *   - Painel de Controle no Navegador: http://192.168.4.1
 *
 * Ligações ESP32 <-> PCA9685:
 *   - SDA : GPIO 21
 *   - SCL : GPIO 22
 *   - VCC : 3V3 do ESP32 (lógica)
 *   - GND : GND comum (ESP32 + PCA9685 + Fonte 5V)
 *   - V+  : Saída 5V regulada (Boost + Capacitor 1000µF) nos bornes do PCA9685
 *
 * Canais dos Servos no PCA9685:
 *   - Canal 0 : Roda Frontal Esquerda (FE - 360°)
 *   - Canal 1 : Roda Frontal Direita  (FD - 360°)
 *   - Canal 2 : Roda Traseira Esquerda(TE - 360°)
 *   - Canal 3 : Roda Traseira Direita (TD - 360°)
 *   - Canal 4 : Plataforma Tesoura    (180°)
 *
 * Sensores Opcionais no ESP32 (ativar em USAR_SENSORES_SEGURANCA):
 *   - Fim de Curso Inferior : GPIO 32 (INPUT_PULLUP -> aciona em LOW)
 *   - Fim de Curso Superior : GPIO 33 (INPUT_PULLUP -> aciona em LOW)
 *   - Botão Emergência      : GPIO 34 (requer pull-up externo 10k -> LOW)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_PWMServoDriver.h>

// ============================================================================
// CONFIGURAÇÕES DE REDE WI-FI PRÓPRIA (ACCESS POINT) E SEGURANÇA
// ============================================================================
const char* WIFI_SSID = "Robo_Mecanum_Tesoura";
const char* WIFI_PASS = "12345678"; // Mínimo 8 caracteres

// 0 = Sem chaves físicas conectadas (proteção pelos limites de ângulo)
// 1 = Com fins de curso (GPIO 32/33) e botão E-STOP (GPIO 34) instalados
#define USAR_SENSORES_SEGURANCA 0

// false = Mantém último comando (ideal para cliques no painel Web)
// true  = Para as rodas automaticamente se ficar 3s sem comando
#define USAR_WATCHDOG_SINAL false

WebServer server(80);

// --- DRIVER PCA9685 (ENDEREÇO I2C PADRÃO 0x40) ---
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

const int I2C_SDA = 21;
const int I2C_SCL = 22;

// --- CANAIS NO PCA9685 (0 a 15) ---
const uint8_t CH_FE      = 0;
const uint8_t CH_FD      = 1;
const uint8_t CH_TE      = 2;
const uint8_t CH_TD      = 3;
const uint8_t CH_TESOURA = 4;

// --- PINOS DE SENSORES NO ESP32 ---
const int PIN_FIM_CURSO_INF = 32;
const int PIN_FIM_CURSO_SUP = 33;
const int PIN_EMERGENCIA    = 34;

// --- CALIBRAÇÃO DE PULSO PWM (50Hz -> PCA9685) ---
const int SERVO_MIN_US  = 500;
const int SERVO_MAX_US  = 2400;
const int FREQ_SERVO_HZ = 50;

// --- CALIBRAÇÃO DAS RODAS 360° (90 = PONTO MORTO) ---
const int PARADO  = 90;
int velRoda       = 35;   // Velocidade inicial segura (faixa: 15 a 65)
const int VEL_MIN = 15;
const int VEL_MAX = 65;

// --- CALIBRAÇÃO MECÂNICA DA TESOURA 180° ---
const int ANGULO_MIN = 20;               // Plataforma totalmente recolhida
const int ANGULO_MAX = 135;              // Altura máxima segura (evita ponto morto)
const int ANGULO_TRAVA_LOCOMOCAO = 45;   // Acima deste ângulo, bloqueia deslocamento
const int PASSO_GRAUS = 1;
const unsigned long INTERVALO_PASSO_MS = 18;

int anguloAtual = ANGULO_MIN;
int anguloAlvo  = ANGULO_MIN;
unsigned long ultimoPassoTesoura = 0;

// --- ESTADOS DE OPERAÇÃO E PROTEÇÃO ---
bool paradaEmergencia     = false;
bool bloquearAndarElevado = true;   // Evita tombamento com a plataforma alta
bool cicloAutomatico      = false;  // Sobe e desce continuamente quando ativo
bool pcaAtivo             = false;  // Controle de saída PWM do PCA9685
String ultimoEvento       = "Sistema inicializado e pronto.";

unsigned long ultimoComandoMs = 0;
const unsigned long TIMEOUT_COMUNICACAO_MS = 3000;

// --- VETORES DE MOVIMENTO OMNIDIRECIONAL (-1.0 a +1.0) ---
float vxCmd    = 0.0f; // Lateral: -1 = esquerda, +1 = direita
float vyCmd    = 0.0f; // Longitudinal: +1 = frente, -1 = ré
float omegaCmd = 0.0f; // Rotação: +1 = anti-horário, -1 = horário

// ============================================================================
// FUNÇÕES DE CONTROLE DO PCA9685 E SEGURANÇA
// ============================================================================

void escreverServoPCA(uint8_t canal, int graus) {
  if (!pcaAtivo) return;
  graus = constrain(graus, 0, 180);
  int pulsoUs = map(graus, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  pca.writeMicroseconds(canal, pulsoUs);
}

void desligarCanalPCA(uint8_t canal) {
  pca.setPWM(canal, 0, 0);
}

void ativarSaidasPCA() {
  if (pcaAtivo) return;
  pca.wakeup();
  pcaAtivo = true;
}

void desativarSaidasPCA() {
  if (!pcaAtivo) return;
  desligarCanalPCA(CH_FE);
  desligarCanalPCA(CH_FD);
  desligarCanalPCA(CH_TE);
  desligarCanalPCA(CH_TD);
  desligarCanalPCA(CH_TESOURA);
  pcaAtivo = false;
}

int clampAnguloTesoura(int deg) {
  return constrain(deg, ANGULO_MIN, ANGULO_MAX);
}

void registrarEvento(const String &msg) {
  ultimoEvento = msg;
  Serial.println(msg);
}

void pararRodas() {
  vxCmd = 0.0f;
  vyCmd = 0.0f;
  omegaCmd = 0.0f;
  if (!pcaAtivo) return;

  escreverServoPCA(CH_FE, PARADO);
  escreverServoPCA(CH_FD, PARADO);
  escreverServoPCA(CH_TE, PARADO);
  escreverServoPCA(CH_TD, PARADO);
}

void acionarEmergencia(const String &motivo) {
  pararRodas();
  cicloAutomatico = false;
  anguloAlvo = anguloAtual;
  paradaEmergencia = true;
  registrarEvento("[EMERGENCIA] " + motivo + " | Clique em REARMAR (K).");
}

// ============================================================================
// CINEMÁTICA INVERSA MECANUM (CONFIGURAÇÃO EM X)
// ============================================================================

void aplicarCinematicaMecanum(float vx, float vy, float omega) {
  if (paradaEmergencia || !pcaAtivo) {
    pararRodas();
    return;
  }

  bool querMover = (vx != 0.0f || vy != 0.0f || omega != 0.0f);

  // Intertravamento de energia: não movimenta rodas enquanto a tesoura está em curso
  if (querMover && anguloAtual != anguloAlvo) {
    pararRodas();
    registrarEvento("[PROTECAO ENERGIA] Aguarde a tesoura finalizar o movimento.");
    return;
  }

  // Proteção contra tombamento: bloqueia deslocamento com a tesoura elevada
  if (querMover && bloquearAndarElevado && anguloAtual > ANGULO_TRAVA_LOCOMOCAO) {
    pararRodas();
    registrarEvento("[TRAVA ALTURA] Abaixe a tesoura (< " + String(ANGULO_TRAVA_LOCOMOCAO) + " deg) para andar.");
    return;
  }

  float mFE = vy + vx + omega;
  float mFD = vy - vx - omega;
  float mTE = vy - vx + omega;
  float mTD = vy + vx - omega;

  float maxMag = max(max(fabs(mFE), fabs(mFD)), max(fabs(mTE), fabs(mTD)));
  if (maxMag > 1.0f) {
    mFE /= maxMag;
    mFD /= maxMag;
    mTE /= maxMag;
    mTD /= maxMag;
  }

  int cmdFE = constrain(PARADO + (int)roundf(mFE * velRoda), 0, 180);
  int cmdTE = constrain(PARADO + (int)roundf(mTE * velRoda), 0, 180);
  int cmdFD = constrain(PARADO - (int)roundf(mFD * velRoda), 0, 180);
  int cmdTD = constrain(PARADO - (int)roundf(mTD * velRoda), 0, 180);

  escreverServoPCA(CH_FE, cmdFE);
  escreverServoPCA(CH_FD, cmdFD);
  escreverServoPCA(CH_TE, cmdTE);
  escreverServoPCA(CH_TD, cmdTD);
}

// ============================================================================
// PROCESSAMENTO UNIFICADO DE COMANDOS (WI-FI WEB E SERIAL USB)
// ============================================================================

void processarComando(char rawCh) {
  char c = toupper(rawCh);
  if (c == '\r' || c == '\n' || c == ' ') return;

  ultimoComandoMs = millis();

  // 1. Parada de Emergência
  if (c == '!') {
    acionarEmergencia("Parada de emergencia acionada");
    return;
  }

  // 2. Rearme / Retorno da Troca de Bateria
  if (c == 'K') {
    paradaEmergencia = false;
    ativarSaidasPCA();
    pararRodas();
    escreverServoPCA(CH_TESOURA, anguloAtual);
    registrarEvento("[SISTEMA PRONTO] PCA9685 ativo e controle liberado.");
    return;
  }

  if (paradaEmergencia) {
    registrarEvento("[BLOQUEADO] Sistema em EMERGENCIA. Acione REARMAR (K).");
    return;
  }

  if (!pcaAtivo && c != 'B' && c != '?') {
    ativarSaidasPCA();
    escreverServoPCA(CH_TESOURA, anguloAtual);
    registrarEvento("[PWM RELIGADO] Canais do PCA9685 reativados.");
  }

  switch (c) {
    // --- MOVIMENTAÇÃO OMNIDIRECIONAL ---
    case 'W': case 'F':
      vxCmd = 0.0f; vyCmd = 1.0f; omegaCmd = 0.0f;
      registrarEvento("Rodas: FRENTE");
      break;
    case 'S':
      vxCmd = 0.0f; vyCmd = -1.0f; omegaCmd = 0.0f;
      registrarEvento("Rodas: RE");
      break;
    case 'A': case 'L':
      vxCmd = -1.0f; vyCmd = 0.0f; omegaCmd = 0.0f;
      registrarEvento("Rodas: LATERAL ESQUERDA");
      break;
    case 'D': case 'R':
      vxCmd = 1.0f; vyCmd = 0.0f; omegaCmd = 0.0f;
      registrarEvento("Rodas: LATERAL DIREITA");
      break;
    case 'Z':
      vxCmd = -0.7f; vyCmd = 0.7f; omegaCmd = 0.0f;
      registrarEvento("Rodas: DIAGONAL FRENTE-ESQUERDA");
      break;
    case 'C':
      vxCmd = 0.7f; vyCmd = 0.7f; omegaCmd = 0.0f;
      registrarEvento("Rodas: DIAGONAL FRENTE-DIREITA");
      break;
    case '1':
      vxCmd = -0.7f; vyCmd = -0.7f; omegaCmd = 0.0f;
      registrarEvento("Rodas: DIAGONAL TRAS-ESQUERDA");
      break;
    case '3':
      vxCmd = 0.7f; vyCmd = -0.7f; omegaCmd = 0.0f;
      registrarEvento("Rodas: DIAGONAL TRAS-DIREITA");
      break;
    case 'Q':
      vxCmd = 0.0f; vyCmd = 0.0f; omegaCmd = 1.0f;
      registrarEvento("Rodas: GIRAR ANTI-HORARIO");
      break;
    case 'E':
      vxCmd = 0.0f; vyCmd = 0.0f; omegaCmd = -1.0f;
      registrarEvento("Rodas: GIRAR HORARIO");
      break;
    case 'X': case '0':
      pararRodas();
      registrarEvento("Rodas: PARADAS");
      break;

    // --- VELOCIDADE ---
    case '+':
      velRoda = constrain(velRoda + 5, VEL_MIN, VEL_MAX);
      registrarEvento("Velocidade das rodas: " + String(velRoda));
      break;
    case '-':
      velRoda = constrain(velRoda - 5, VEL_MIN, VEL_MAX);
      registrarEvento("Velocidade das rodas: " + String(velRoda));
      break;

    // --- CONTROLE DA TESOURA ---
    case 'U':
      cicloAutomatico = false;
      pararRodas();
      anguloAlvo = ANGULO_MAX;
      registrarEvento("Tesoura: SUBINDO ate " + String(ANGULO_MAX) + " deg");
      break;
    case 'J': case 'N':
      cicloAutomatico = false;
      pararRodas();
      anguloAlvo = ANGULO_MIN;
      registrarEvento("Tesoura: DESCENDO ate " + String(ANGULO_MIN) + " deg");
      break;
    case 'M':
      cicloAutomatico = false;
      anguloAlvo = anguloAtual;
      registrarEvento("Tesoura: PARADA em " + String(anguloAtual) + " deg");
      break;
    case 'H':
      cicloAutomatico = false;
      pararRodas();
      anguloAlvo = ANGULO_MIN;
      registrarEvento("Tesoura: RECOLHENDO para base (" + String(ANGULO_MIN) + " deg)");
      break;
    case 'O':
      cicloAutomatico = !cicloAutomatico;
      if (cicloAutomatico) {
        pararRodas();
        anguloAlvo = (anguloAtual < (ANGULO_MIN + ANGULO_MAX) / 2) ? ANGULO_MAX : ANGULO_MIN;
        registrarEvento("Tesoura: CICLO AUTOMATICO ATIVADO");
      } else {
        anguloAlvo = anguloAtual;
        registrarEvento("Tesoura: CICLO AUTOMATICO DESATIVADO");
      }
      break;

    // --- MODO TROCA SEGURA DE BATERIA ---
    case 'B':
      cicloAutomatico = false;
      pararRodas();
      registrarEvento("[TROCA BATERIA] Recolhendo plataforma e cortando PWM...");
      while (anguloAtual > ANGULO_MIN) {
        anguloAtual--;
        escreverServoPCA(CH_TESOURA, anguloAtual);
        delay(INTERVALO_PASSO_MS);
      }
      anguloAlvo = ANGULO_MIN;
      delay(150);
      desativarSaidasPCA();
      registrarEvento("[TROCA BATERIA] PWM desligado! Troque a bateria e clique em REARMAR.");
      return;

    // --- TRAVA DE ALTURA ---
    case 'T':
      bloquearAndarElevado = !bloquearAndarElevado;
      registrarEvento("Trava andar elevado: " + String(bloquearAndarElevado ? "ATIVADA" : "DESATIVADA"));
      break;

    default:
      registrarEvento("Comando nao reconhecido: " + String(rawCh));
      break;
  }

  aplicarCinematicaMecanum(vxCmd, vyCmd, omegaCmd);
}

// ============================================================================
// INTERFACE WEB EMBARCADA (CONTROLE REMOTO PELO NAVEGADOR)
// ============================================================================

const char PAGINA_CONTROLE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>Controle Robô Mecanum + Tesoura</title>
<style>
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; user-select: none; }
  body { margin: 0; padding: 12px; background: #0f172a; color: #f8fafc; display: flex; flex-direction: column; align-items: center; }
  h2 { margin: 4px 0 8px; font-size: 1.15rem; color: #38bdf8; text-align: center; }
  .status-box { width: 100%; max-width: 420px; background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 10px; margin-bottom: 12px; font-size: 0.85rem; }
  .status-row { display: flex; justify-content: space-between; margin-bottom: 4px; }
  .badge { padding: 2px 8px; border-radius: 999px; font-weight: 700; font-size: 0.78rem; background: #0284c7; }
  .badge.warn { background: #dc2626; }
  .msg { color: #cbd5e1; font-size: 0.8rem; margin-top: 6px; border-top: 1px solid #334155; padding-top: 6px; min-height: 1.2em; }
  .card { width: 100%; max-width: 420px; background: #1e293b; border-radius: 12px; padding: 12px; margin-bottom: 12px; border: 1px solid #334155; }
  .card-title { font-size: 0.8rem; text-transform: uppercase; letter-spacing: 0.05em; color: #94a3b8; margin-bottom: 8px; font-weight: 700; }
  .grid-3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .grid-2 { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; }
  button { border: none; border-radius: 10px; padding: 14px 8px; font-size: 0.92rem; font-weight: 700; color: #fff; background: #334155; cursor: pointer; touch-action: manipulation; }
  button:active { transform: scale(0.96); filter: brightness(1.2); }
  .btn-move { background: #2563eb; }
  .btn-diag { background: #1d4ed8; font-size: 0.82rem; }
  .btn-stop { background: #dc2626; }
  .btn-lift { background: #059669; }
  .btn-auto { background: #7c3aed; }
  .btn-warn { background: #d97706; }
  .btn-emerg { background: #b91c1c; border: 2px solid #fca5a5; }
</style>
</head>
<body>
  <h2>Robô Mecanum + Tesoura</h2>

  <div class="status-box">
    <div class="status-row">
      <span>Ângulo Tesoura: <strong id="ang">20°</strong></span>
      <span>Velocidade: <strong id="vel">35</strong></span>
    </div>
    <div class="status-row">
      <span>PCA9685: <span id="pca" class="badge">ATIVO</span></span>
      <span>Trava Altura: <span id="trava" class="badge">ON</span></span>
    </div>
    <div class="msg" id="log">Conectado ao Wi-Fi do robô.</div>
  </div>

  <div class="card">
    <div class="card-title">Locomoção Omnidirecional (Mecanum)</div>
    <div class="grid-3">
      <button class="btn-diag" onclick="cmd('Z')">↖ Diag Esq</button>
      <button class="btn-move" onclick="cmd('W')">▲ Frente</button>
      <button class="btn-diag" onclick="cmd('C')">↗ Diag Dir</button>

      <button class="btn-move" onclick="cmd('A')">◀ Esq</button>
      <button class="btn-stop" onclick="cmd('X')">■ PARAR</button>
      <button class="btn-move" onclick="cmd('D')">▶ Dir</button>

      <button class="btn-diag" onclick="cmd('1')">↙ Trás Esq</button>
      <button class="btn-move" onclick="cmd('S')">▼ Ré</button>
      <button class="btn-diag" onclick="cmd('3')">↘ Trás Dir</button>
    </div>
    <div class="grid-2" style="margin-top:8px;">
      <button onclick="cmd('Q')">↺ Girar Anti-Hor</button>
      <button onclick="cmd('E')">↻ Girar Horário</button>
      <button onclick="cmd('-')">- Velocidade</button>
      <button onclick="cmd('+')">+ Velocidade</button>
    </div>
  </div>

  <div class="card">
    <div class="card-title">Plataforma Tesoura (3 Estágios)</div>
    <div class="grid-2">
      <button class="btn-lift" onclick="cmd('U')">▲ Subir (135°)</button>
      <button class="btn-lift" onclick="cmd('J')">▼ Descer (20°)</button>
      <button onclick="cmd('M')">❚❚ Parar Altura</button>
      <button class="btn-auto" onclick="cmd('O')">⟳ Ciclo Auto</button>
    </div>
  </div>

  <div class="card">
    <div class="card-title">Manutenção & Segurança</div>
    <div class="grid-2">
      <button class="btn-warn" onclick="cmd('B')">🔋 Troca Bateria</button>
      <button onclick="cmd('T')">🔒 Trava Altura</button>
      <button class="btn-emerg" onclick="cmd('!')">⚠ EMERGÊNCIA</button>
      <button class="btn-lift" onclick="cmd('K')">✔ REARMAR</button>
    </div>
  </div>

<script>
function atualizarUI(data) {
  document.getElementById('ang').innerText = data.angulo + '°';
  document.getElementById('vel').innerText = data.vel;
  document.getElementById('log').innerText = data.msg;
  const pcaEl = document.getElementById('pca');
  pcaEl.innerText = data.emerg ? 'EMERGÊNCIA' : (data.pca ? 'ATIVO' : 'DESLIGADO');
  pcaEl.className = (data.emerg || !data.pca) ? 'badge warn' : 'badge';
  document.getElementById('trava').innerText = data.trava ? 'ON' : 'OFF';
}

function cmd(c) {
  fetch('/cmd?c=' + encodeURIComponent(c))
    .then(r => r.json())
    .then(atualizarUI)
    .catch(() => {});
}

setInterval(() => {
  fetch('/status').then(r => r.json()).then(atualizarUI).catch(() => {});
}, 600);
</script>
</body>
</html>
)rawliteral";

String montarJsonStatus() {
  String json = "{";
  json += "\"angulo\":" + String(anguloAtual) + ",";
  json += "\"vel\":" + String(velRoda) + ",";
  json += "\"pca\":" + String(pcaAtivo ? "true" : "false") + ",";
  json += "\"trava\":" + String(bloquearAndarElevado ? "true" : "false") + ",";
  json += "\"emerg\":" + String(paradaEmergencia ? "true" : "false") + ",";
  String msgSegura = ultimoEvento;
  msgSegura.replace("\"", "'");
  json += "\"msg\":\"" + msgSegura + "\"";
  json += "}";
  return json;
}

void configurarRotasWeb() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", PAGINA_CONTROLE);
  });

  server.on("/cmd", HTTP_GET, []() {
    if (server.hasArg("c")) {
      String val = server.arg("c");
      if (val.length() > 0) {
        processarComando(val.charAt(0));
      }
    }
    server.send(200, "application/json", montarJsonStatus());
  });

  server.on("/status", HTTP_GET, []() {
    server.send(200, "application/json", montarJsonStatus());
  });
}

// ============================================================================
// LEITURA DE SENSORES E MOVIMENTO SUAVE DA TESOURA
// ============================================================================

void verificarSensoresSeguranca() {
#if USAR_SENSORES_SEGURANCA == 1
  if (!paradaEmergencia && digitalRead(PIN_EMERGENCIA) == LOW) {
    acionarEmergencia("Botao fisico E-STOP acionado");
    return;
  }

  if (anguloAlvo < anguloAtual && digitalRead(PIN_FIM_CURSO_INF) == LOW) {
    anguloAlvo = anguloAtual;
    if (cicloAutomatico) anguloAlvo = ANGULO_MAX;
    registrarEvento("[FIM DE CURSO] Limite INFERIOR atingido em " + String(anguloAtual) + " deg");
  }

  if (anguloAlvo > anguloAtual && digitalRead(PIN_FIM_CURSO_SUP) == LOW) {
    anguloAlvo = anguloAtual;
    if (cicloAutomatico) anguloAlvo = ANGULO_MIN;
    registrarEvento("[FIM DE CURSO] Limite SUPERIOR atingido em " + String(anguloAtual) + " deg");
  }
#endif
}

void atualizarTesouraSuave() {
  if (paradaEmergencia || !pcaAtivo) return;

  if (anguloAtual == anguloAlvo) {
    if (cicloAutomatico) {
      anguloAlvo = (anguloAtual <= ANGULO_MIN) ? ANGULO_MAX : ANGULO_MIN;
    }
    return;
  }

  unsigned long agora = millis();
  if (agora - ultimoPassoTesoura >= INTERVALO_PASSO_MS) {
    ultimoPassoTesoura = agora;
    if (anguloAtual < anguloAlvo) {
      anguloAtual = clampAnguloTesoura(anguloAtual + PASSO_GRAUS);
    } else {
      anguloAtual = clampAnguloTesoura(anguloAtual - PASSO_GRAUS);
    }
    escreverServoPCA(CH_TESOURA, anguloAtual);
  }
}

// ============================================================================
// SETUP E LOOP PRINCIPAL
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(250);

#if USAR_SENSORES_SEGURANCA == 1
  pinMode(PIN_FIM_CURSO_INF, INPUT_PULLUP);
  pinMode(PIN_FIM_CURSO_SUP, INPUT_PULLUP);
  pinMode(PIN_EMERGENCIA, INPUT); // GPIO 34 exige pull-up externo de 10k
#endif

  // 1. Inicializa I2C e PCA9685
  Wire.begin(I2C_SDA, I2C_SCL);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(FREQ_SERVO_HZ);
  delay(20);

  pcaAtivo = true;
  pararRodas();

  anguloAtual = clampAnguloTesoura(ANGULO_MIN);
  anguloAlvo  = anguloAtual;
  escreverServoPCA(CH_TESOURA, anguloAtual);

  // 2. Cria rede Wi-Fi própria (Access Point) no ESP32
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  IPAddress ipLocal = WiFi.softAPIP();

  // 3. Inicia servidor Web de controle remoto
  configurarRotasWeb();
  server.begin();

  ultimoComandoMs = millis();
  Serial.println("================================================");
  Serial.println("  REDE WI-FI DO ROBO CRIADA COM SUCESSO!        ");
  Serial.print("  SSID : "); Serial.println(WIFI_SSID);
  Serial.print("  SENHA: "); Serial.println(WIFI_PASS);
  Serial.print("  ACESSE NO NAVEGADOR: http://"); Serial.println(ipLocal);
  Serial.println("================================================");
}

void loop() {
  server.handleClient();

  while (Serial.available() > 0) {
    processarComando((char)Serial.read());
  }

#if USAR_WATCHDOG_SINAL == true
  if (!paradaEmergencia && (vxCmd != 0.0f || vyCmd != 0.0f || omegaCmd != 0.0f)) {
    if (millis() - ultimoComandoMs > TIMEOUT_COMUNICACAO_MS) {
      pararRodas();
      registrarEvento("[WATCHDOG] Sem sinal ha 3s - rodas paradas.");
    }
  }
#endif

  verificarSensoresSeguranca();
  atualizarTesouraSuave();
  delay(2);
}