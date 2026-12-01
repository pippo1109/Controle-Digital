#include "BalancinhoAux.h"
#include <esp_arduino_version.h>

namespace {
bool anexarPwm(int pin, int hz, int bits, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttachChannel(pin, hz, bits, channel);
#else
  if (ledcSetup(channel, hz, bits) <= 0) return false;
  ledcAttachPin(pin, channel);
  return true;
#endif
}

void gravarPwm(int pin, int channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}
}  // namespace

// Clock do I2C. As capturas de identificacao foram feitas com 400 kHz.
// Se a leitura falhar depois de batidas ou com fios longos, tente 100000.
static constexpr uint32_t kI2cClockHz = 400000;

// ===============================================================
// ServoSweep
// ===============================================================
ServoSweep::ServoSweep(const ServoSweepConfig& config)
    : config_(config),
      currentPulse_(config.centerPulse),
      targetPulse_(config.centerPulse + config.limitDegrees * config.microsecondsPerDegree),
      state_(0),
      lastStep_(0) {}

void ServoSweep::begin() {
  anexarPwm(config_.pin, config_.frequency, config_.resolution,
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
  gravarPwm(config_.pin, config_.channel, duty);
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

// ===============================================================
// ServoActuator
// ===============================================================
ServoActuator::ServoActuator(const ServoConfig& config)
    : config_(config), currentPulse_(config.centerPulse) {}

bool ServoActuator::begin() {
  const bool ok = anexarPwm(config_.pin, config_.frequency, config_.resolution,
                                    config_.channel);
  if (ok) write(0.0f);
  return ok;
}

float ServoActuator::write(float degrees) {
  degrees = constrain(degrees, -config_.limitDegrees, config_.limitDegrees);
  currentPulse_ = config_.centerPulse + degrees * config_.microsecondsPerDegree;

  const float periodUs = 1000000.0f / config_.frequency;
  const uint32_t maxDuty = (1UL << config_.resolution) - 1;
  // O programa calibrado truncava o duty neutro (1201 contagens).
  // Arredondar apenas o deslocamento preserva esse centro para ambos os sentidos.
  const long neutro = static_cast<long>(config_.centerPulse / periodUs * maxDuty);
  const long delta = lroundf(degrees * config_.microsecondsPerDegree / periodUs * maxDuty);
  const uint32_t duty = constrain(neutro + delta, 0L, static_cast<long>(maxDuty));
  gravarPwm(config_.pin, config_.channel, duty);
  return degrees;
}

float ServoActuator::currentPulse() const {
  return currentPulse_;
}

// ===============================================================
// DistanceSensor
// ===============================================================
DistanceSensor::DistanceSensor(const DistanceSensorConfig& config)
    : config_(config) {}

bool DistanceSensor::begin() {
  Wire.begin();
  Wire.setClock(kI2cClockHz);
  sensor_.setTimeout(config_.timeout);

  if (!sensor_.init()) {
    return false;
  }

  if (!sensor_.setDistanceMode(VL53L1X::Short)) return false;
  sensor_.setROISize(config_.roiWidth, config_.roiHeight);
  sensor_.setROICenter(config_.roiCenter);
  if (!sensor_.setMeasurementTimingBudget(config_.timingBudget)) return false;
  sensor_.startContinuous(config_.continuousPeriod);
  return true;
}

bool DistanceSensor::update(DistanceMeasurement& measurement) {
  if (!sensor_.dataReady()) {
    return false;
  }

  sensor_.read(false);
  measurement.timestampUs = micros();
  measurement.distance = sensor_.ranging_data.range_mm;
  measurement.valid = (sensor_.ranging_data.range_status == VL53L1X::RangeValid);
  measurement.position = static_cast<int>(measurement.distance) - config_.centerPosition;
  return true;
}
