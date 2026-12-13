// TCC v1.6.4 - controle coordenado e registro de ensaio
// ESP32 DevKit V1 / WROOM-32, Arduino-ESP32 2.x ou 3.x.
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <esp_arduino_version.h>

constexpr int EN_A = 13, A_IN1 = 12, A_IN2 = 14;
constexpr int EN_B = 25, B_IN1 = 26, B_IN2 = 27;
constexpr int ENC_A_1 = 33, ENC_A_2 = 32, ENC_B_1 = 35, ENC_B_2 = 34;
#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr int CH_A = 0, CH_B = 1;
#endif

constexpr int PWM_MAX = 255;
constexpr uint32_t PWM_FREQ = 5000;
constexpr uint8_t PWM_BITS = 8;
// Limites de variacao de PWM em unidades por segundo.
constexpr int RAMPA_NORMAL_POR_S = 240;
constexpr float REDUCAO_RAPIDA_POR_S = 560.0f;
constexpr float RECUPERACAO_PWM_POR_S = 160.0f;
constexpr int RAMPA_APOS_CORRECAO_POR_S = 160;
constexpr uint32_t PERIODO_RECUPERACAO_MS = 1000;
constexpr float PASSO_RPM = 25.0f, RPM_ALVO_MAX = 400.0f;
constexpr float PPR_A = 360.0f, PPR_B = 360.0f;
constexpr float RELACAO_A = 1.0f, RELACAO_B = 1.0f;
constexpr float CORRECAO_A = 3.2f, CORRECAO_B = 3.2f;
constexpr int SINAL_A = -1, SINAL_B = 1;
constexpr float KP_A = 0.41371f, KI_A = 0.27461f, PWM_BASE_A = 100.0f;
constexpr float KP_B = 0.413710f, KI_B = 0.27461f, PWM_BASE_B = 100.0f;
constexpr uint32_t CONTROLE_US = 10000, SERIAL_MS = 750, DURACAO_MS = 20000;
constexpr int CICLOS_POR_S = 1000000UL / CONTROLE_US;
constexpr float CICLO_S = CONTROLE_US / 1000000.0f;
constexpr size_t CICLOS_JANELA_RPM = 50000UL / CONTROLE_US;
constexpr uint32_t IGNORAR_PARTIDA_MS = 1000;
// 1 - (1 - 0.55)^(10 / 50): conserva a constante de tempo nominal do filtro.
constexpr float ALFA_FILTRO = 0.147602f;
constexpr float DIFERENCA_MIN_RPM = 12.0f, DIFERENCA_RELATIVA = 0.12f;
constexpr float RODA_ABAIXO_DO_ALVO = 0.92f, RODA_ACIMA_DO_ALVO = 1.12f;
constexpr uint8_t CONFIRMAR_QUEDA = 100000UL / CONTROLE_US;
constexpr uint8_t CONFIRMAR_RECUPERACAO = 200000UL / CONTROLE_US;
constexpr float DEADBAND_SINCRONISMO = 0.04f, GANHO_SINCRONISMO_POR_S = 7.0f;
constexpr uint32_t TEMPO_SEM_PULSOS_MS = 450;
constexpr int PWM_MIN_VERIFICAR = 75;
constexpr int16_t PI_INATIVO = -1;

enum ModoControle : uint8_t { NORMAL, COORD_A_LENTA, COORD_B_LENTA, RECUPERANDO };
enum EstadoRegistro : uint8_t {
  REG_INICIO, REG_PI, REG_COORD_A, REG_COORD_B, REG_RECUPERACAO, REG_SO_PI,
  REG_FIM, REG_MANUAL, REG_ALVO_ZERO, REG_FALHA_A, REG_FALHA_B, REG_REINICIO
};

float rpmAlvo = 25.0f;
volatile int32_t pulsosA = 0, pulsosB = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
int32_t contagemA = 0, contagemB = 0;
struct LeituraEncoder {
  int32_t a, b;
  uint32_t duracaoUs;
};
LeituraEncoder janelaRPM[CICLOS_JANELA_RPM] = {};
size_t proximaLeitura = 0;
float rpmFiltradoA = 0.0f, rpmFiltradoB = 0.0f;
float integradorA = 0.0f, integradorB = 0.0f;
int pwmA = 0, pwmB = 0;
int restoRampaPI = 0;
float restoCoordenacao = 0.0f;
int pwmMaxAntesCorrecaoA = 0, pwmMaxAntesCorrecaoB = 0;
uint8_t confirmacoesA = 0, confirmacoesB = 0, confirmacoesRecuperacao = 0;
uint32_t semPulsosAms = 0, semPulsosBms = 0;
uint32_t inicioMovimentoMs = 0, inicioMovimentoUs = 0, ultimoControleUs = 0;
uint32_t ultimaSerialMs = 0, inicioRecuperacaoMs = 0;
bool emMovimento = false, mitigacaoAtiva = true, falhaTravada = false;
ModoControle modo = NORMAL;

// Um slot por atualizacao de controle, mais o inicio e a parada.
// Memoria estatica. Cada novo ensaio substitui os dados do anterior.
struct Amostra {
  uint32_t tempoUs;
  float alvo, rpmA, rpmB;
  uint8_t pwmA, pwmB;
  int16_t pwmPiA, pwmPiB;
  EstadoRegistro estado;
};
constexpr size_t CAPACIDADE = DURACAO_MS * 1000UL / CONTROLE_US + 2;
Amostra buffer[CAPACIDADE];
size_t quantidade = 0;
size_t linhaExportacao = 0;
bool exportando = false;

void registrar(uint32_t agoraUs, EstadoRegistro estado,
               int16_t pwmPiA = PI_INATIVO, int16_t pwmPiB = PI_INATIVO) {
  if (quantidade < CAPACIDADE) {
    buffer[quantidade++] = {agoraUs - inicioMovimentoUs, rpmAlvo,
        rpmFiltradoA, rpmFiltradoB, static_cast<uint8_t>(pwmA),
        static_cast<uint8_t>(pwmB), pwmPiA, pwmPiB, estado};
  }
}

const char *estadoCsv(EstadoRegistro estado) {
  switch (estado) {
    case REG_INICIO: return "inicio";
    case REG_PI: return "pi";
    case REG_COORD_A: return "coord_a_lenta";
    case REG_COORD_B: return "coord_b_lenta";
    case REG_RECUPERACAO: return "recuperacao";
    case REG_SO_PI: return "so_pi";
    case REG_FIM: return "fim_tempo";
    case REG_MANUAL: return "parada_manual";
    case REG_ALVO_ZERO: return "alvo_zero";
    case REG_FALHA_A: return "falha_sem_pulsos_a";
    case REG_FALHA_B: return "falha_sem_pulsos_b";
    case REG_REINICIO: return "reinicio";
  }
  return "indefinido";
}

void iniciarExportacao() {
  if (emMovimento) {
    Serial.println("Pare com '0' ou aguarde o fim antes de exportar com 'd'.");
  } else if (quantidade == 0) {
    Serial.println("Nenhum ensaio no buffer. Inicie com '1' ou '2'.");
  } else {
    linhaExportacao = 0;
    exportando = true;
  }
}

void exportarLinha() {
  if (linhaExportacao == 0) {
    Serial.printf("TCC_CSV_INICIO,%lu\n", (unsigned long)quantidade);
  } else if (linhaExportacao == 1) {
    Serial.println("t_us,alvo_rpm,rpm_a,rpm_b,pwm_a,pwm_b,pwm_pi_a,pwm_pi_b,estado");
  } else if (linhaExportacao <= quantidade + 1) {
    const Amostra &amostra = buffer[linhaExportacao - 2];
    char piA[7] = "", piB[7] = "";
    if (amostra.pwmPiA != PI_INATIVO) snprintf(piA, sizeof piA, "%d", amostra.pwmPiA);
    if (amostra.pwmPiB != PI_INATIVO) snprintf(piB, sizeof piB, "%d", amostra.pwmPiB);
    Serial.printf("%lu,%.1f,%.2f,%.2f,%u,%u,%s,%s,%s\n",
        (unsigned long)amostra.tempoUs, amostra.alvo, amostra.rpmA, amostra.rpmB,
        (unsigned)amostra.pwmA, (unsigned)amostra.pwmB, piA, piB, estadoCsv(amostra.estado));
  } else {
    Serial.printf("TCC_CSV_FIM,%lu\n", (unsigned long)quantidade);
    exportando = false;
  }
  ++linhaExportacao;
}

void IRAM_ATTR encoderA() {
  const bool ch2 = digitalRead(ENC_A_2);
  portENTER_CRITICAL_ISR(&encoderMux);
  pulsosA += ch2 ? -1 : 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoderB() {
  const bool ch2 = digitalRead(ENC_B_2);
  portENTER_CRITICAL_ISR(&encoderMux);
  pulsosB += ch2 ? -1 : 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void configurarPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(EN_A, PWM_FREQ, PWM_BITS);
  ledcAttach(EN_B, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(CH_A, PWM_FREQ, PWM_BITS);
  ledcSetup(CH_B, PWM_FREQ, PWM_BITS);
  ledcAttachPin(EN_A, CH_A);
  ledcAttachPin(EN_B, CH_B);
#endif
}

void escreverPWM(int valorA, int valorB) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(EN_A, valorA);
  ledcWrite(EN_B, valorB);
#else
  ledcWrite(CH_A, valorA);
  ledcWrite(CH_B, valorB);
#endif
}

int aproximar(int atual, int alvo, int passo) {
  if (alvo > atual) return min(atual + passo, alvo);
  if (alvo < atual) return max(atual - passo, alvo);
  return atual;
}

int calcularPI(float alvo, float rpm, float kp, float ki,
               float pwmBase, float &integral, float dt) {
  if (alvo <= 0.0f) {
    integral = 0.0f;
    return 0;
  }
  const float erro = alvo - rpm;
  const float tentativa = integral + ki * erro * dt;
  const float saidaTentativa = pwmBase + kp * erro + tentativa;
  if ((saidaTentativa >= 0.0f && saidaTentativa <= PWM_MAX) ||
      (saidaTentativa > PWM_MAX && erro < 0.0f) ||
      (saidaTentativa < 0.0f && erro > 0.0f)) {
    integral = tentativa;
  }
  integral = constrain(integral, -255.0f, 255.0f);
  return (int)(constrain(pwmBase + kp * erro + integral, 0.0f, (float)PWM_MAX) + 0.5f);
}

void parar(EstadoRegistro motivo) {
  escreverPWM(0, 0);
  digitalWrite(A_IN1, LOW);
  digitalWrite(A_IN2, LOW);
  digitalWrite(B_IN1, LOW);
  digitalWrite(B_IN2, LOW);
  pwmA = pwmB = 0;
  // A parada registra PWM zero e o ultimo RPM observado antes do corte.
  if (emMovimento) registrar(micros(), motivo);
  emMovimento = false;
  integradorA = integradorB = 0.0f;
  rpmFiltradoA = rpmFiltradoB = 0.0f;
  contagemA = contagemB = 0;
  for (LeituraEncoder &leitura : janelaRPM) leitura = {};
  proximaLeitura = 0;
  restoRampaPI = 0;
  restoCoordenacao = 0.0f;
  pwmMaxAntesCorrecaoA = pwmMaxAntesCorrecaoB = 0;
  confirmacoesA = confirmacoesB = confirmacoesRecuperacao = 0;
  semPulsosAms = semPulsosBms = 0;
  modo = NORMAL;
}

void mover(char comando) {
  if (falhaTravada) {
    Serial.println("FALHA BLOQUEADA: inspecione a bancada e use 'r'.");
    return;
  }
  parar(REG_REINICIO);
  if (rpmAlvo <= 0.0f) {
    Serial.println("ERRO: referencia esta em zero RPM.");
    return;
  }
  const bool frente = comando == '1';
  digitalWrite(A_IN1, !frente);
  digitalWrite(A_IN2, frente);
  digitalWrite(B_IN1, frente);
  digitalWrite(B_IN2, !frente);
  portENTER_CRITICAL(&encoderMux);
  pulsosA = pulsosB = 0;
  portEXIT_CRITICAL(&encoderMux);
  inicioMovimentoMs = millis();
  inicioMovimentoUs = ultimoControleUs = micros();
  quantidade = 0;
  emMovimento = true;
  registrar(inicioMovimentoUs, REG_INICIO);
  Serial.printf("\nPARTIDA | Sentido %c | Alvo %.0f RPM | Coordenacao %s\n",
                comando, rpmAlvo, mitigacaoAtiva ? "LIGADA" : "DESLIGADA");
}

void medirRPM(uint32_t dtUs) {
  portENTER_CRITICAL(&encoderMux);
  contagemA = pulsosA;
  contagemB = pulsosB;
  pulsosA = pulsosB = 0;
  portEXIT_CRITICAL(&encoderMux);
  // A estimativa usa os ultimos 50 ms nominais; a protecao, o ciclo atual.
  janelaRPM[proximaLeitura] = {contagemA, contagemB, dtUs};
  proximaLeitura = (proximaLeitura + 1) % CICLOS_JANELA_RPM;
  LeituraEncoder total = {};
  for (const LeituraEncoder &leitura : janelaRPM) {
    total.a += leitura.a;
    total.b += leitura.b;
    total.duracaoUs += leitura.duracaoUs;
  }
  const float rpmA = SINAL_A * (float)total.a * 60000000.0f /
                    (PPR_A * RELACAO_A * total.duracaoUs) * CORRECAO_A;
  const float rpmB = SINAL_B * (float)total.b * 60000000.0f /
                    (PPR_B * RELACAO_B * total.duracaoUs) * CORRECAO_B;
  rpmFiltradoA += ALFA_FILTRO * (fabsf(rpmA) - rpmFiltradoA);
  rpmFiltradoB += ALFA_FILTRO * (fabsf(rpmB) - rpmFiltradoB);
}

bool verificarFaltaPulsos(uint32_t dtUs, uint32_t agoraMs) {
  if (agoraMs - inicioMovimentoMs < IGNORAR_PARTIDA_MS) {
    semPulsosAms = semPulsosBms = 0;
    return false;
  }
  const uint32_t dtMs = dtUs / 1000;
  semPulsosAms = (contagemA == 0 && pwmA >= PWM_MIN_VERIFICAR)
      ? min(TEMPO_SEM_PULSOS_MS, semPulsosAms + dtMs) : 0;
  semPulsosBms = (contagemB == 0 && pwmB >= PWM_MIN_VERIFICAR)
      ? min(TEMPO_SEM_PULSOS_MS, semPulsosBms + dtMs) : 0;
  if (semPulsosAms < TEMPO_SEM_PULSOS_MS && semPulsosBms < TEMPO_SEM_PULSOS_MS) {
    return false;
  }
  const bool falhaA = semPulsosAms >= TEMPO_SEM_PULSOS_MS;
  falhaTravada = true;
  parar(falhaA ? REG_FALHA_A : REG_FALHA_B);
  Serial.printf("\nFALHA | Roda %c sem pulsos | Ambos os PWMs em zero\n",
                falhaA ? 'A' : 'B');
  Serial.println("Inspecione a bancada antes de liberar com 'r'.");
  return true;
}

void verificarCoordenacao(uint32_t agoraMs) {
  if (!mitigacaoAtiva || agoraMs - inicioMovimentoMs < IGNORAR_PARTIDA_MS) {
    confirmacoesA = confirmacoesB = 0;
    return;
  }
  const float maisRapida = fmaxf(rpmFiltradoA, rpmFiltradoB);
  const float maisLenta = fminf(rpmFiltradoA, rpmFiltradoB);
  const float delta = maisRapida - maisLenta;
  if (modo == RECUPERANDO) {
    const bool recuperadas = maisLenta >= rpmAlvo * 0.90f &&
        delta <= fmaxf(10.0f, rpmAlvo * 0.08f);
    confirmacoesRecuperacao = recuperadas
        ? min(CONFIRMAR_RECUPERACAO, (uint8_t)(confirmacoesRecuperacao + 1)) : 0;
    if (agoraMs - inicioRecuperacaoMs >= PERIODO_RECUPERACAO_MS &&
        confirmacoesRecuperacao >= CONFIRMAR_RECUPERACAO) {
      modo = NORMAL;
      Serial.println("OPERACAO NORMAL RESTABELECIDA");
    }
    return;
  }

  if (modo == NORMAL) {
    const float limiteDelta = fmaxf(DIFERENCA_MIN_RPM, DIFERENCA_RELATIVA * maisRapida);
    const bool condicao = delta > limiteDelta && maisRapida >= 15.0f &&
        (maisLenta < rpmAlvo * RODA_ABAIXO_DO_ALVO ||
         maisRapida > rpmAlvo * RODA_ACIMA_DO_ALVO);
    confirmacoesA = condicao && rpmFiltradoA < rpmFiltradoB
        ? min(CONFIRMAR_QUEDA, (uint8_t)(confirmacoesA + 1)) : 0;
    confirmacoesB = condicao && rpmFiltradoB < rpmFiltradoA
        ? min(CONFIRMAR_QUEDA, (uint8_t)(confirmacoesB + 1)) : 0;
    if (confirmacoesA >= CONFIRMAR_QUEDA || confirmacoesB >= CONFIRMAR_QUEDA) {
      modo = confirmacoesA >= CONFIRMAR_QUEDA ? COORD_A_LENTA : COORD_B_LENTA;
      pwmMaxAntesCorrecaoA = pwmA;
      pwmMaxAntesCorrecaoB = pwmB;
      restoCoordenacao = 0.0f;
      restoRampaPI = 0;
      confirmacoesRecuperacao = 0;
      Serial.printf("\nCOORDENACAO | Roda lenta %c | Diferenca %.1f RPM\n",
                    modo == COORD_A_LENTA ? 'A' : 'B', delta);
    }
    return;
  }

  const float rpmAfetada = modo == COORD_A_LENTA ? rpmFiltradoA : rpmFiltradoB;
  confirmacoesRecuperacao = rpmAfetada >= rpmAlvo * 0.90f
      ? min(CONFIRMAR_RECUPERACAO, (uint8_t)(confirmacoesRecuperacao + 1)) : 0;
  if (confirmacoesRecuperacao >= CONFIRMAR_RECUPERACAO) {
    integradorA = integradorB = 0.0f;
    inicioRecuperacaoMs = millis();
    confirmacoesRecuperacao = 0;
    modo = RECUPERANDO;
    Serial.println("CORRECAO ENCERRADA | RECUPERACAO GRADUAL");
  }
}

void corrigirRodaLivre(float diferenca, int &pwmLivre, int teto, int tolerancia) {
  float ajuste = 0.0f;
  if (diferenca > tolerancia) {
    ajuste = -fminf(GANHO_SINCRONISMO_POR_S * (diferenca - tolerancia),
                    REDUCAO_RAPIDA_POR_S) * CICLO_S;
  } else if (diferenca < -tolerancia) {
    ajuste = RECUPERACAO_PWM_POR_S * CICLO_S;
  }
  // O PWM e inteiro. A fracao sobra para o proximo ciclo na mesma direcao.
  if (ajuste == 0.0f || ajuste * restoCoordenacao < 0.0f) restoCoordenacao = 0.0f;
  const float variacao = ajuste + restoCoordenacao;
  const int passo = (int)variacao;
  pwmLivre = constrain(pwmLivre + passo, 0, teto);
  restoCoordenacao = variacao - passo;
}

EstadoRegistro atualizarPWM(float dt, int16_t &pwmPiA, int16_t &pwmPiB) {
  if (modo == COORD_A_LENTA || modo == COORD_B_LENTA) {
    const int tolerancia = (int)fmaxf(5.0f, rpmAlvo * DEADBAND_SINCRONISMO);
    if (modo == COORD_A_LENTA) {
      pwmA = min(pwmA, pwmMaxAntesCorrecaoA);
      corrigirRodaLivre(rpmFiltradoB - rpmFiltradoA, pwmB, pwmMaxAntesCorrecaoB, tolerancia);
    } else {
      pwmB = min(pwmB, pwmMaxAntesCorrecaoB);
      corrigirRodaLivre(rpmFiltradoA - rpmFiltradoB, pwmA, pwmMaxAntesCorrecaoA, tolerancia);
    }
    escreverPWM(pwmA, pwmB);
    return modo == COORD_A_LENTA ? REG_COORD_A : REG_COORD_B;
  }

  const bool suspeitaA = modo == NORMAL && confirmacoesA > 0;
  const bool suspeitaB = modo == NORMAL && confirmacoesB > 0;
  pwmPiA = suspeitaA ? PI_INATIVO :
      calcularPI(rpmAlvo, rpmFiltradoA, KP_A, KI_A, PWM_BASE_A, integradorA, dt);
  pwmPiB = suspeitaB ? PI_INATIVO :
      calcularPI(rpmAlvo, rpmFiltradoB, KP_B, KI_B, PWM_BASE_B, integradorB, dt);
  // A 100 Hz, 240 unidades/s resultam em passos alternados de 2 e 3 PWM.
  const int taxa = modo == RECUPERANDO ? RAMPA_APOS_CORRECAO_POR_S : RAMPA_NORMAL_POR_S;
  restoRampaPI += taxa;
  const int passo = restoRampaPI / CICLOS_POR_S;
  restoRampaPI %= CICLOS_POR_S;
  if (!suspeitaA) pwmA = aproximar(pwmA, pwmPiA, passo);
  if (!suspeitaB) pwmB = aproximar(pwmB, pwmPiB, passo);
  escreverPWM(pwmA, pwmB);
  if (modo == RECUPERANDO) return REG_RECUPERACAO;
  return mitigacaoAtiva ? REG_PI : REG_SO_PI;
}

void atualizarControle() {
  if (!emMovimento) return;
  const uint32_t agoraUs = micros();
  const uint32_t dtUs = agoraUs - ultimoControleUs;
  if (dtUs < CONTROLE_US) return;
  ultimoControleUs = agoraUs;
  const uint32_t agoraMs = millis();
  medirRPM(dtUs);
  if (verificarFaltaPulsos(dtUs, agoraMs)) return;
  verificarCoordenacao(agoraMs);
  int16_t pwmPiA = PI_INATIVO, pwmPiB = PI_INATIVO;
  const EstadoRegistro estado = atualizarPWM(dtUs / 1000000.0f, pwmPiA, pwmPiB);
  registrar(agoraUs, estado, pwmPiA, pwmPiB);
}

const char *nomeModo() {
  if (falhaTravada) return "FALHA / BLOQUEADO";
  if (!emMovimento) return "PARADO";
  if (!mitigacaoAtiva) return "SOMENTE PI";
  switch (modo) {
    case NORMAL: return "PI NORMAL";
    case COORD_A_LENTA: return "A LENTA | AJUSTANDO PWM DE B";
    case COORD_B_LENTA: return "B LENTA | AJUSTANDO PWM DE A";
    case RECUPERANDO: return "RECUPERANDO GRADUALMENTE";
  }
  return "INDEFINIDO";
}

void imprimirStatus() {
  const uint32_t agoraMs = millis();
  if (agoraMs - ultimaSerialMs < SERIAL_MS) return;
  ultimaSerialMs = agoraMs;
  Serial.printf("\n--- TCC v1.6.4 | %s ---\n", nomeModo());
  Serial.printf(" Alvo %.0f RPM | Ensaio %.1f / %.0f s\n", rpmAlvo,
                emMovimento ? (agoraMs - inicioMovimentoMs) / 1000.0f : 0.0f,
                DURACAO_MS / 1000.0f);
  Serial.printf(" Roda A | %6.1f RPM | PWM %3d | %ld pulsos\n",
                rpmFiltradoA, pwmA, (long)contagemA);
  Serial.printf(" Roda B | %6.1f RPM | PWM %3d | %ld pulsos\n",
                rpmFiltradoB, pwmB, (long)contagemB);
  Serial.printf(" Diferenca de rotacao | %.1f RPM\n", fabsf(rpmFiltradoA - rpmFiltradoB));
  Serial.printf(" Buffer | %lu / %lu amostras%s\n", (unsigned long)quantidade,
                (unsigned long)CAPACIDADE, emMovimento ? "" : " | 'd' exporta");
}

void ajuda() {
  Serial.printf("\n1 / 2 = iniciar ensaio de %.0f s (sentidos diferentes)\n",
                DURACAO_MS / 1000.0f);
  Serial.printf("0 = parar | + / - = alvo em passos de %.0f RPM (max. %.0f)\n",
                PASSO_RPM, RPM_ALVO_MAX);
  Serial.println("t = alternar coordenacao | r = liberar falha apos inspecao");
  Serial.println("d = exportar ultimo ensaio em CSV (parado) | h = ajuda");
}

void lerComandos() {
  while (Serial.available() && !exportando) {
    switch (Serial.read()) {
      case '1': mover('1'); break;
      case '2': mover('2'); break;
      case '0':
        parar(REG_MANUAL);
        Serial.println("PARADA MANUAL");
        break;
      case '+':
        rpmAlvo = fminf(RPM_ALVO_MAX, rpmAlvo + PASSO_RPM);
        Serial.printf("ALVO AJUSTADO | %.0f RPM\n", rpmAlvo);
        break;
      case '-':
        rpmAlvo = fmaxf(0.0f, rpmAlvo - PASSO_RPM);
        if (rpmAlvo == 0.0f) parar(REG_ALVO_ZERO);
        Serial.printf("ALVO AJUSTADO | %.0f RPM\n", rpmAlvo);
        break;
      case 't': case 'T':
        if (emMovimento) {
          Serial.println("Pare com '0' antes de alterar a coordenacao.");
        } else {
          mitigacaoAtiva = !mitigacaoAtiva;
          Serial.printf("COORDENACAO | %s\n", mitigacaoAtiva ? "LIGADA" : "DESLIGADA");
        }
        break;
      case 'r': case 'R':
        if (emMovimento) {
          Serial.println("Pare antes de liberar falha.");
        } else {
          falhaTravada = false;
          Serial.println("BLOQUEIO LIBERADO");
        }
        break;
      case 'd': case 'D': iniciarExportacao(); break;
      case 'h': case 'H': ajuda(); break;
      default: break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(A_IN1, OUTPUT);
  pinMode(A_IN2, OUTPUT);
  pinMode(B_IN1, OUTPUT);
  pinMode(B_IN2, OUTPUT);
  digitalWrite(A_IN1, LOW);
  digitalWrite(A_IN2, LOW);
  digitalWrite(B_IN1, LOW);
  digitalWrite(B_IN2, LOW);
  configurarPWM();
  parar(REG_MANUAL);
  pinMode(ENC_A_1, INPUT);
  pinMode(ENC_A_2, INPUT);
  pinMode(ENC_B_1, INPUT);
  pinMode(ENC_B_2, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A_1), encoderA, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_B_1), encoderB, RISING);
  ultimaSerialMs = millis();
  Serial.printf("TCC v1.6.4 | Controle e telemetria a cada %lu ms\n",
                (unsigned long)(CONTROLE_US / 1000));
  ajuda();
}

void loop() {
  if (exportando) {
    while (Serial.available()) Serial.read();
    exportarLinha();
    return;
  }
  if (emMovimento && millis() - inicioMovimentoMs >= DURACAO_MS) {
    parar(REG_FIM);
    Serial.println("TEMPO DE TESTE ENCERRADO | Use 'd' para exportar.");
  }
  lerComandos();
  if (exportando) return;
  atualizarControle();
  imprimirStatus();
}
// FIM DO ARQUIVO - TCC v1.6.4
