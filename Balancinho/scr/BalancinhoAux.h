#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

// Cópia para este projeto: adaptação LEDC para Arduino-ESP32 2.x e 3.x.

// ---------------------------------------------------------------
// ServoSweep: varredura +-limite (usada na calibracao da faixa)
// ---------------------------------------------------------------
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

// ---------------------------------------------------------------
// ServoActuator: recebe angulo (graus de servo) e satura
// ---------------------------------------------------------------
struct ServoConfig {
  int pin;
  int channel;
  int frequency;
  int resolution;
  float centerPulse;             // us com a viga na horizontal
  float microsecondsPerDegree;   // us por grau de servo
  float limitDegrees;            // saturacao de seguranca (+/-)
};

class ServoActuator {
 public:
  explicit ServoActuator(const ServoConfig& config);

  bool begin();   // false se o LEDC nao aceitou pino, frequencia ou resolucao
  // Aplica o angulo (saturado em +/-limitDegrees) e devolve o valor aplicado.
  float write(float degrees);
  float currentPulse() const;

 private:
  ServoConfig config_;
  float currentPulse_;
};

// ---------------------------------------------------------------
// DistanceSensor: VL53L1X com validade e timestamp
// ---------------------------------------------------------------
struct DistanceMeasurement {
  uint16_t distance;      // mm
  int position;           // mm, relativo ao centro
  bool valid;             // range_status == RangeValid
  uint32_t timestampUs;   // micros() no instante da leitura
};

struct DistanceSensorConfig {
  int centerPosition;
  uint16_t timeout;
  uint8_t roiWidth;
  uint8_t roiHeight;
  uint8_t roiCenter;
  uint32_t timingBudget;      // us
  uint32_t continuousPeriod;  // ms (período >= orçamento expresso em ms)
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
