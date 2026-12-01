#include "Aplicacao.h"
#include "BalancinhoAux.h"
#include "ConfigBancada.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr uint32_t PERIODO_US = 20000;
constexpr uint32_t SEM_DADO_US = 5 * PERIODO_US;
constexpr double RAD_POR_GRAU = 0.017453292519943295;
static_assert(GRAUS_SERVO_POR_GRAU_VIGA > 0, "Escala servo/viga deve ser positiva.");
constexpr double FAIXA_MM = 210.0;
constexpr double LIMITE_GRAUS = 10.0;
// A leitura do sensor já tem latência física. Habilite somente se o ensaio
// indicar que falta UM ciclo para reproduzir o atraso do modelo em Python.
constexpr bool ATRASAR_RETORNO_UM_CICLO = false;

// Linearização da posição. Entra m.position (mm, como sai do DistanceSensor)
// e sai a posição real do centro da bola (mm). Coeficientes do maior grau
// para o termo constante, no formato de np.polyfit(medido, real, grau).
// Ajuste linear sobre a tabela medido x real (16 pontos, sem o ponto saturado).
constexpr double POLI[] = {0.9556, -51.98};
// Alternativa de grau 2, com ganho de RMS desprezível sobre a reta nesses dados.
// constexpr double POLI[] = {-1.228e-4, 0.9616, -50.91};
constexpr size_t N_POLI = sizeof(POLI) / sizeof(POLI[0]);

double linearizar(double m) {
  double y = 0.0;
  for (size_t i = 0; i < N_POLI; ++i) y = y * m + POLI[i]; // Horner
  return y;
}

DistanceSensor sensor({210, 500, 4, 4, 60, 20000, 20});
ServoActuator servo({D2, 0, 50, 14, CENTRO_US, US_POR_GRAU_SERVO, 10.0f});
Avanco controle({0, 0, 0, 0, 0});
double compGraus = COMP_INICIAL_GRAUS;
bool pwmOk = false, sensorOk = false, ativo = false;
uint32_t tickUs = 0, tentativaMs = 0, ultimoValidoUs = 0;
double rMm = 0, amostras[3] = {}, mediaMm = 0, uGraus = 0;
uint8_t indice = 0, ciclosSemValida = 0;

// A fila curta evita que um monitor lento segure o ciclo de controle.
char tx[24] = {};
size_t txPos = 0, txTam = 0;

void enviarPendente() {
  if (!Serial) {
    txPos = txTam = 0;
    return;
  }
  const int vagas = Serial.availableForWrite();
  if (vagas <= 0 || txPos == txTam) return;
  const size_t resto = txTam - txPos;
  const size_t n = resto < static_cast<size_t>(vagas) ? resto : vagas;
  txPos += Serial.write(reinterpret_cast<const uint8_t*>(tx + txPos), n);
}

void aceitarLinha(char* linha) {
  while (isspace(static_cast<unsigned char>(*linha))) ++linha;
  char* fim = linha + strlen(linha);
  while (fim != linha && isspace(static_cast<unsigned char>(fim[-1]))) --fim;
  *fim = 0;
  if (!*linha) return;
<<<<<<<< HEAD:Balancinho/scr/Aplicacao.cpp
  if (strcmp(linha, "csv") == 0) { pedirCabecalho = true; return; }
  if (strncmp(linha, "comp ", 5) == 0) {
    char* fimComp = nullptr;
    const double valor = strtod(linha+5, &fimComp);
    if (fimComp != linha+5 && *fimComp == 0 && isfinite(valor) && valor >= 0 && valor <= 3) {
      compGraus = valor;
      aviso("Correcao do servo atualizada (graus).");
    } else aviso("Use comp 0 ou comp 2; intervalo de 0 a 3 graus.");
    return;
  }
========
>>>>>>>> fernando_B:Balancinho/src/Aplicacao.cpp
  if (*linha == 'r' || *linha == 'R') ++linha;
  for (char* c = linha; *c; ++c) if (*c == ',') *c = '.';
  char* depois = nullptr;
  const double valor = strtod(linha, &depois);
  if (depois == linha || *depois != 0 || !isfinite(valor)) return;
  rMm = constrain(valor, -FAIXA_MM, FAIXA_MM);
  // A referência entra pelo seu próprio coeficiente. Não reiniciar as
  // memórias quando o usuário altera o alvo.
}

void lerSerial() {
  static char linha[32];
  static size_t n = 0;
  static bool excedeu = false;
  static uint32_t ultimaLetraMs = 0;
  auto concluir = [&]() {
    if (!excedeu && n) { linha[n] = 0; aceitarLinha(linha); }
    n = 0;
    excedeu = false;
  };
  for (int i = 0; i < 32 && Serial.available() > 0; ++i) {
    const char c = static_cast<char>(Serial.read());
    ultimaLetraMs = millis();
    if (c == '\r' || c == '\n') concluir();
    else if (n < sizeof(linha)-1 && !excedeu) linha[n++] = c;
    else excedeu = true;
  }
  if ((n || excedeu) && millis()-ultimaLetraMs >= 1000) concluir();
}

void nivelar() {
  if (pwmOk) servo.write(0.0f);
  uGraus = 0;
  controle.reiniciar(0, rMm/1000.0);
  ativo = false;
}

void ciclo() {
  DistanceMeasurement m{};
  const bool nova = sensorOk && sensor.update(m);
  const uint32_t agora = micros();
  const double xMm = nova ? linearizar(m.position) : NAN;
  const bool valida = nova && m.valid && fabs(xMm) <= FAIXA_MM;
  // Vale também após um atraso longo do programa, mesmo se já houver
  // uma amostra nova para reinicializar o controlador neste ciclo.
  if (valida) ciclosSemValida = 0;
  else if (ciclosSemValida < 5) ++ciclosSemValida;
  if (ativo && (agora-ultimoValidoUs >= SEM_DADO_US || ciclosSemValida >= 5)) nivelar();
  const bool iniciando = !ativo;
  const double mediaAntiga = mediaMm;
  if (valida) {
    ultimoValidoUs = m.timestampUs;
    if (iniciando) {
      for (double& v : amostras) v = xMm;
      mediaMm = xMm;
      indice = 0;
      controle.reiniciar(xMm / 1000.0, rMm/1000.0);
    } else {
      amostras[indice] = xMm;
      indice = (indice+1) % 3;
      mediaMm = (amostras[0]+amostras[1]+amostras[2])/3.0;
    }
    ativo = true;
  }
  const double yMm = ATRASAR_RETORNO_UM_CICLO && !iniciando ? mediaAntiga : mediaMm;
  if (ativo) {
    const double limiteVirtual = fmin(LIMITE_GRAUS,
        (LIMITE_GRAUS-compGraus)/GRAUS_SERVO_POR_GRAU_VIGA);
    const double virtualRad = controle.calcular(rMm/1000., yMm/1000.,
        limiteVirtual*RAD_POR_GRAU, valida);
    const double virtualServo = virtualRad/RAD_POR_GRAU*GRAUS_SERVO_POR_GRAU_VIGA;
    const double faixa = fmax(-1., fmin(1., virtualServo/TRANSICAO_GRAUS));
    const float pedido = servo.write(virtualServo + compGraus*faixa);
    uGraus = pedido;  // comando; ângulo real requer medição

  }
  if (nova && valida && txPos == txTam && Serial) {
    const int n = snprintf(tx, sizeof(tx), "%.3f\n", xMm);
    txPos = 0;
    txTam = n > 0 && n < int(sizeof(tx)) ? size_t(n) : 0;
  }
}
}  // namespace

void iniciarBolaViga(Sintonia sintonia) {
  Serial.begin(115200);
  controle = Avanco(sintonia);
  pwmOk = servo.begin(); // aplica centro antes da inicialização do sensor
  if (pwmOk) sensorOk = sensor.begin();
  tentativaMs = millis();
  tickUs = micros();
}

void atualizarBolaViga() {
  enviarPendente();
  lerSerial();
  const uint32_t agora = micros();
  const uint32_t dt = agora - tickUs;
  if (dt < PERIODO_US) return;
  // Nunca executar vários passos em rajada com a mesma leitura.
  const uint32_t avancar = dt - dt % PERIODO_US;
  tickUs += avancar;
  if (!pwmOk) {
    return;
  }
  if (!sensorOk && millis()-tentativaMs >= 1000) {
    tentativaMs = millis();
    sensorOk = sensor.begin();
  }
  ciclo();
}