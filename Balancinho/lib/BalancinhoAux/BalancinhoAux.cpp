#include "BalancinhoAux.h"

ServoSweep::ServoSweep(const ServoSweepConfig& config)
    : config_(config),
      currentPulse_(config.centerPulse),
      targetPulse_(config.centerPulse + config.limitDegrees * config.microsecondsPerDegree),
      state_(0),
      lastStep_(0) {}

void ServoSweep::begin() {
  ledcAttachChannel(config_.pin, config_.frequency, config_.resolution,
                    config_.channel);
  writePulse(currentPulse_);
}

void ServoSweep::update(unsigned long now) {
  if (now - lastStep_ < config_.stepInterval) {
    return;
  }

  lastStep_ = now;

  if (currentPulse_ < targetPulse_) {
    currentPulse_ += config_.microsecondsPerDegree;
    if (currentPulse_ > targetPulse_) {
      currentPulse_ = targetPulse_;
    }
  } else if (currentPulse_ > targetPulse_) {
    currentPulse_ -= config_.microsecondsPerDegree;
    if (currentPulse_ < targetPulse_) {
      currentPulse_ = targetPulse_;
    }
  }

  writePulse(currentPulse_);

  if (currentPulse_ == targetPulse_) {
    selectNextTarget();
  }
}

int ServoSweep::currentPulse() const {
  return currentPulse_;
}

void ServoSweep::writePulse(int pulse) {
  const uint32_t maxDuty = (1UL << config_.resolution) - 1;
  const uint32_t duty = (static_cast<uint64_t>(pulse) * maxDuty) / 20000;
  ledcWriteChannel(config_.channel, duty);
}

void ServoSweep::selectNextTarget() {
  state_ = (state_ + 1) % 4;

  if (state_ == 0) {
    targetPulse_ = config_.centerPulse + config_.limitDegrees * config_.microsecondsPerDegree;
  } else if (state_ == 1 || state_ == 3) {
    targetPulse_ = config_.centerPulse;
  } else {
    targetPulse_ = config_.centerPulse - config_.limitDegrees * config_.microsecondsPerDegree;
  }
}

DistanceSensor::DistanceSensor(const DistanceSensorConfig& config)
    : config_(config) {}

bool DistanceSensor::begin() {
  Wire.begin();
  sensor_.setTimeout(config_.timeout);

  if (!sensor_.init()) {
    return false;
  }

  sensor_.setDistanceMode(VL53L1X::Short);
  sensor_.setROISize(config_.roiWidth, config_.roiHeight);
  sensor_.setROICenter(config_.roiCenter);
  sensor_.setMeasurementTimingBudget(config_.timingBudget);
  sensor_.startContinuous(config_.continuousPeriod);
  return true;
}

bool DistanceSensor::update(DistanceMeasurement& measurement) {
  if (!sensor_.dataReady()) {
    return false;
  }

  measurement.distance = sensor_.read(false);
  measurement.position = static_cast<int>(measurement.distance) - config_.centerPosition;
  return true;
}
// =====================================================================
// Funções da bancada bola-viga (usadas pelo main.cpp)
// =====================================================================
namespace {
// centerPosition, timeout (ms), ROI largura, ROI altura, ROI centro,
// timing budget (us), período contínuo (ms): 20000 us / 20 ms = 50 Hz.
DistanceSensor sensor({210, 500, 4, 4, 60, 20000, 20});

// Fator de escala da posição medida.
constexpr float POSITION_DIVISOR = 1.043f;

// Média móvel de FILTER_TAPS amostras com soma acumulada (O(1) por ciclo).
float filtrarPosicao(float entrada) {
  static float historico[FILTER_TAPS] = {};
  static float soma = 0.0f;
  static size_t indice = 0;
  static bool inicializado = false;

  if (!inicializado) {
    for (size_t i = 0; i < FILTER_TAPS; ++i) {
      historico[i] = entrada;
    }
    soma = entrada * FILTER_TAPS;
    inicializado = true;
  }

  soma += entrada - historico[indice];
  historico[indice] = entrada;
  indice = (indice + 1) % FILTER_TAPS;

  return soma / FILTER_TAPS;
}

// Converte o texto digitado em referência (mm).
// Retorna false se o texto não for um número.
bool interpretarReferencia(String comando, float& referenciaMm) {
  comando.trim();
  comando.replace(',', '.');  // aceita "12,5"

  // Basta digitar o número. Um "r" na frente ainda é tolerado.
  if (comando.length() > 0 && (comando[0] == 'r' || comando[0] == 'R')) {
    comando = comando.substring(1);
    comando.trim();
  }

  const char primeiro = comando.length() > 0 ? comando[0] : '\0';
  const bool numerico = (primeiro >= '0' && primeiro <= '9') ||
                        primeiro == '-' || primeiro == '+' || primeiro == '.';

  if (!numerico) {
    Serial.println("Valor invalido. Digite a referencia em mm (ex.: 50)");
    return false;
  }

  referenciaMm = saturar(comando.toFloat(), -MAX_VALID_POSITION, MAX_VALID_POSITION);

  Serial.print("Nova referencia (mm): ");
  Serial.println(referenciaMm);
  return true;
}
}  // namespace

void iniciarHardware() {
  Serial.begin(115200);

  ledcAttach(SERVO_PIN, 50, 14);
  escreverAngulo(0.0f);

  if (!sensor.begin()) {
    Serial.println("Sensor nao encontrado!");
    while (true) {
    }
  }

  Serial.println();
  Serial.println("Sistema iniciado.");
  Serial.println("Digite a referencia em mm e tecle Enter.");
  Serial.println("Exemplos: 0, 50, -30");
}

bool periodoControle(uint32_t periodoMs) {
  static uint32_t ultimoControle = 0;
  const uint32_t agora = millis();

  if (agora - ultimoControle < periodoMs) {
    return false;
  }

  // Avança exatamente um período (sem acumular deriva).
  // Se atrasou mais de um período, ressincroniza.
  ultimoControle += periodoMs;
  if (agora - ultimoControle >= periodoMs) {
    ultimoControle = agora;
  }
  return true;
}

EstadoSensor lerPosicao(float& posicaoMm) {
  static float posicaoBruta = 0.0f;
  static bool temMedicao = false;
  static uint8_t ciclosSemMedicao = 0;

  DistanceMeasurement medicao{};

  if (sensor.update(medicao)) {
    posicaoBruta = medicao.position;
    temMedicao = true;
    ciclosSemMedicao = 0;
  } else if (ciclosSemMedicao < 255) {
    ++ciclosSemMedicao;
  }

  if (!temMedicao) {
    return EstadoSensor::SemMedicao;
  }

  if (ciclosSemMedicao > MAX_STALE_CYCLES) {
    return EstadoSensor::SensorParado;
  }

  posicaoMm = filtrarPosicao(posicaoBruta) / POSITION_DIVISOR;

  if (posicaoMm > MAX_VALID_POSITION) {
    Serial.print("Medicao ignorada: ");
    Serial.println(posicaoMm);
    return EstadoSensor::MedicaoInvalida;
  }

  return EstadoSensor::Ok;
}

void escreverAngulo(float graus) {
  const int pulso = CENTER_PULSE + static_cast<int>(graus * US_PER_DEGREE);
  const uint32_t duty = (static_cast<uint64_t>(pulso) * ((1 << 14) - 1)) / 20000;
  ledcWrite(SERVO_PIN, duty);
}

// Leitura da serial sem bloquear o controle: monta a linha caractere a
// caractere e aceita \n, \r, \r\n ou nenhum terminador (envia após 1 s
// sem novos caracteres). Funciona com monitores que mandam cada tecla
// na hora, como o do PlatformIO.
bool lerReferencia(float& referenciaMm) {
  static String linha;
  static uint32_t ultimoCaractere = 0;
  bool nova = false;

  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    ultimoCaractere = millis();

    if (c == '\n' || c == '\r') {
      if (linha.length() > 0) {
        nova |= interpretarReferencia(linha, referenciaMm);
        linha = "";
      }
    } else if (linha.length() < 24) {
      linha += c;
    }
  }

  if (linha.length() > 0 && millis() - ultimoCaractere > 1000) {
    nova |= interpretarReferencia(linha, referenciaMm);
    linha = "";
  }

  return nova;
}

float saturar(float x, float minimo, float maximo) {
  if (x > maximo) return maximo;
  if (x < minimo) return minimo;
  return x;
}

void imprimirValores(std::initializer_list<float> valores) {
  bool primeiro = true;
  for (const float v : valores) {
    if (!primeiro) Serial.print(",");
    Serial.print(v, 3);
    primeiro = false;
  }
  Serial.println();
}
