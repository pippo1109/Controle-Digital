#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

struct ServoSweepConfig {
  int pin;
  int channel;
  int frequency;
  int resolution;
  int centerPulse;
  int microsecondsPerDegree;
  int limitDegrees;
  unsigned long stepInterval;
};

class ServoSweep {
 public:
  explicit ServoSweep(const ServoSweepConfig& config);

  void begin();
  void update(unsigned long now);
  int currentPulse() const;

 private:
  void writePulse(int pulse);
  void selectNextTarget();

  ServoSweepConfig config_;
  int currentPulse_;
  int targetPulse_;
  int state_;
  unsigned long lastStep_;
};

struct DistanceMeasurement {
  uint16_t distance;
  int position;
};

struct DistanceSensorConfig {
  int centerPosition;
  uint16_t timeout;
  uint8_t roiWidth;
  uint8_t roiHeight;
  uint8_t roiCenter;
  uint32_t timingBudget;
  uint32_t continuousPeriod;
};

class DistanceSensor {
 public:
  explicit DistanceSensor(const DistanceSensorConfig& config);

  bool begin();
  bool update(DistanceMeasurement& measurement);

 private:
  DistanceSensorConfig config_;
  VL53L1X sensor_;
};
// =====================================================================
// Funções da bancada bola-viga (usadas pelo main.cpp)
// =====================================================================
#include <initializer_list>

#define SERVO_PIN D2

// Centro recalibrado: a viga nivelava com o servo em ~-1,4° (~15 us).
// Ajuste fino: sem controle, procure o pulso em que a bola fica parada.
constexpr int CENTER_PULSE = 1478; // era 1493
constexpr int US_PER_DEGREE = 11;

// Limite de medição (mm).
constexpr float MAX_VALID_POSITION = 190.0f;

// Número de amostras da média móvel da posição (atraso ~ (N-1)/2 * 20 ms).
// 5 = 40 ms de atraso; 20 = 190 ms (exige compensador mais lento).
constexpr size_t FILTER_TAPS = 8;

// Ciclos seguidos sem medição nova antes de considerar o sensor parado.
constexpr uint8_t MAX_STALE_CYCLES = 2;

// Estado da leitura do sensor em um ciclo de controle.
enum class EstadoSensor {
  SemMedicao,       // ainda não chegou nenhuma medição desde o início
  SensorParado,     // várias amostras seguidas sem medição nova
  MedicaoInvalida,  // posição fora da faixa válida
  Ok                // posição válida (nova ou a última repetida)
};

// Inicializa serial, PWM do servo (centralizado) e sensor.
// Se o sensor não for encontrado, avisa na serial e trava.
void iniciarHardware();

// Retorna true uma vez a cada periodoMs (sem acumular deriva).
bool periodoControle(uint32_t periodoMs);

// Lê o sensor, filtra (média móvel de FILTER_TAPS) e converte para mm.
// Se não chegou medição nova, repete a última para manter T fixo.
EstadoSensor lerPosicao(float& posicaoMm);

// Escreve o ângulo do servo em graus (0 = viga nivelada).
void escreverAngulo(float graus);

// Lê comandos da serial sem bloquear. Retorna true quando o usuário
// digitou uma nova referência válida (em mm, já limitada à faixa).
bool lerReferencia(float& referenciaMm);

// Satura x no intervalo [minimo, maximo].
float saturar(float x, float minimo, float maximo);

// Imprime os valores separados por vírgula em uma linha.
// Uso: imprimirValores({posicao, referencia, angulo});
void imprimirValores(std::initializer_list<float> valores);
