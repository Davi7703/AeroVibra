#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Adafruit_LSM6DSOX.h>
#include <Adafruit_BME280.h>
#include <Adafruit_INA219.h>
#include <Adafruit_Sensor.h>
#include <arduinoFFT.h>
#include <algorithm>
#include <math.h>

// ============================================================
// REDE / SERVIDOR
// ============================================================
const char* WIFI_SSID = "raspiAP";
const char* WIFI_PASSWORD = "raspberry";
const char* DATA_ENDPOINT = "http://10.0.0.226/aeroVibra/receber_dados.php";
const char* STATUS_ENDPOINT = "http://10.0.0.226/aeroVibra/receber_status_esp.php";

// Envia RSSI e estado ao servidor mesmo quando nao existe ensaio ativo.
constexpr uint32_t STATUS_INTERVAL_MS = 10000UL;      // Atualizacao normal: 10 s
constexpr uint32_t STATUS_RETRY_INTERVAL_MS = 5000UL; // Nova tentativa em caso de falha

constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS = 5000UL;
uint32_t lastWiFiReconnectMs = 0;

// ============================================================
// I2C / SENSORES
// ============================================================
// LSM6DSOX em barramento exclusivo
constexpr uint8_t IMU_SDA_PIN = 21;
constexpr uint8_t IMU_SCL_PIN = 22;
constexpr uint32_t IMU_I2C_HZ = 400000;

// BME280 + INA219 no mesmo segundo barramento I2C
constexpr uint8_t AUX_SDA_PIN = 25;
constexpr uint8_t AUX_SCL_PIN = 26;
constexpr uint32_t AUX_I2C_HZ = 100000;

TwoWire* imuWire = &Wire;
TwoWire SensorWire(1);

Adafruit_LSM6DSOX imu;
Adafruit_BME280 bme;
Adafruit_INA219 ina219;

bool imuOk = false;
bool bmeOk = false;
bool inaOk = false;
bool shuntOk = false;
bool busOk = false;

// ============================================================
// ANEMOMETROS
// ============================================================
constexpr uint8_t ANEM_MONT_PIN = 32;
constexpr uint8_t ANEM_JUS_PIN  = 33;
constexpr uint32_t ANEM_WINDOW_MS = 10000UL;
constexpr uint32_t ANEM_MIN_PULSE_INTERVAL_US = 20000UL; // 20 ms

constexpr float ANEM_SLOPE_MPS_PER_HZ = 0.765f;
constexpr float ANEM_OFFSET_MPS = 0.35f;

volatile uint32_t anemMontPulseCount = 0;
volatile uint32_t anemJusPulseCount = 0;

volatile uint32_t anemMontLastPulseUs = 0;
volatile uint32_t anemJusLastPulseUs = 0;

portMUX_TYPE anemMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR anemMontISR() {
  const uint32_t nowUs = micros();

  portENTER_CRITICAL_ISR(&anemMux);
  if ((uint32_t)(nowUs - anemMontLastPulseUs) >= ANEM_MIN_PULSE_INTERVAL_US) {
    anemMontPulseCount++;
    anemMontLastPulseUs = nowUs;
  }
  portEXIT_CRITICAL_ISR(&anemMux);
}

void IRAM_ATTR anemJusISR() {
 const uint32_t nowUs = micros();

  portENTER_CRITICAL_ISR(&anemMux);
  if ((uint32_t)(nowUs - anemJusLastPulseUs) >= ANEM_MIN_PULSE_INTERVAL_US) {
    anemJusPulseCount++;
    anemJusLastPulseUs = nowUs;
  }
  portEXIT_CRITICAL_ISR(&anemMux);
}
// janelas de medição
enum class AnemWindowType : uint8_t {
  NONE,
  INITIAL,
  STABLE
};

bool anemWindowActive = false;

AnemWindowType anemWindowType = AnemWindowType::NONE;
uint32_t anemWindowStartMs = 0;

int32_t initialWindMontMmS = 0;
int32_t initialWindJusMmS = 0;
bool initialWindReady = false;

int32_t stableWindMontMmS = 0;
int32_t stableWindJusMmS = 0;
bool stableWindReady = false;

void resetAnemPulseCounters() {
  portENTER_CRITICAL(&anemMux);
  anemMontPulseCount = 0;
  anemJusPulseCount = 0;

  anemMontLastPulseUs = 0;
  anemJusLastPulseUs = 0;
  portEXIT_CRITICAL(&anemMux);
}

void startAnemometerWindow(AnemWindowType type, uint32_t now) {
  resetAnemPulseCounters();
  anemWindowType = type;
  anemWindowStartMs = now;
  anemWindowActive = true;

  Serial.print("ANEM | iniciando janela de 10 s: ");
  Serial.println(type == AnemWindowType::INITIAL ? "INICIAL" : "POS-ESTABILIZACAO");
}

void serviceAnemometerWindow(uint32_t now) {
  if (!anemWindowActive) return;
  if ((uint32_t)(now - anemWindowStartMs) < ANEM_WINDOW_MS) return;

  uint32_t montPulses = 0;
  uint32_t jusPulses = 0;

  portENTER_CRITICAL(&anemMux);
  montPulses = anemMontPulseCount;
  jusPulses = anemJusPulseCount;
  anemMontPulseCount = 0;
  anemJusPulseCount = 0;
  portEXIT_CRITICAL(&anemMux);

  const float elapsedS = (now - anemWindowStartMs) / 1000.0f;
  const float freqMontHz = montPulses / elapsedS;
  const float freqJusHz = jusPulses / elapsedS;

  // Se nao houve pulso, considera vento zero. Isso evita armazenar o offset
  // matematico de 0,35 m/s quando o anemometro esta completamente parado.
  const float windMontMps = montPulses == 0 ? 0.0f : (ANEM_SLOPE_MPS_PER_HZ * freqMontHz + ANEM_OFFSET_MPS);
  const float windJusMps = jusPulses == 0 ? 0.0f : (ANEM_SLOPE_MPS_PER_HZ * freqJusHz + ANEM_OFFSET_MPS);

  const int32_t windMontMmS = static_cast<int32_t>(lroundf(windMontMps * 1000.0f));
  const int32_t windJusMmS = static_cast<int32_t>(lroundf(windJusMps * 1000.0f));

  if (anemWindowType == AnemWindowType::INITIAL) {
    initialWindMontMmS = windMontMmS;
    initialWindJusMmS = windJusMmS;
    initialWindReady = true;
  } else if (anemWindowType == AnemWindowType::STABLE) {
    stableWindMontMmS = windMontMmS;
    stableWindJusMmS = windJusMmS;
    stableWindReady = true;
  }

  Serial.printf(
      "ANEM | %s | montante=%lu pulsos, %.2f Hz, %ld mm/s | jusante=%lu pulsos, %.2f Hz, %ld mm/s\n",
      anemWindowType == AnemWindowType::INITIAL ? "INICIAL" : "POS-ESTAB",
      static_cast<unsigned long>(montPulses),
      freqMontHz,
      static_cast<long>(windMontMmS),
      static_cast<unsigned long>(jusPulses),
      freqJusHz,
      static_cast<long>(windJusMmS));

  anemWindowActive = false;
  anemWindowType = AnemWindowType::NONE;
}

// ============================================================
// INA219 - ELETRICO
// ============================================================
constexpr uint32_t INA_INTERVAL_MS = 10000UL; // 10 s
constexpr int32_t TEST_START_VOLTAGE_MV = 100;
constexpr int32_t TEST_START_CURRENT_MA = 20;
constexpr float STABILITY_TOLERANCE = 0.10f; // 10%
constexpr uint8_t STABILITY_SAMPLES = 3;     // 30 s de janela
constexpr float END_RATIO = 0.02f;            // 2% do pico
constexpr uint8_t END_CONFIRMATIONS_REQUIRED = 2;


int32_t Barramento = 0;
int32_t Shunt = 0;

int32_t voltageMv = 0;
int32_t currentMa = 0;
int32_t powerMw = 0;
uint32_t inaReadCounter = 0;
uint32_t lastInaReadMs = 0;
bool inaHasReading = false;

int32_t peakVoltageMv = 0;
int32_t peakCurrentMaAbs = 0;

int32_t finalVoltageMv = 0;
int32_t finalCurrentMa = 0;
int32_t finalPowerMw = 0;

int32_t stabilityVoltage[STABILITY_SAMPLES] = {0};
int32_t stabilityCurrentAbs[STABILITY_SAMPLES] = {0};
uint8_t stabilityCount = 0;
uint8_t stabilityWriteIndex = 0;
uint8_t endConfirmationCount = 0;

bool readINA219Now() {
  if (!inaOk) return false;

  const float busMv = ina219.getBusVoltage_V() * 1000.0f;
  bool busOK = ina219.success();
  const float shuntMv = ina219.getShuntVoltage_mV();
  bool shuntOK = ina219.success();
  const float current = ina219.getCurrent_mA();
  bool currentOK = ina219.success();
  const float power = ina219.getPower_mW();
  float tensaoMv = busMv + shuntMv;
  if (!isfinite(tensaoMv) || !isfinite(current) || !isfinite(power)) {
    Serial.println("INA219 | leitura invalida ignorada.");
    return false;
  }
  Barramento = static_cast<int32_t>(lroundf(busMv));
  Shunt = static_cast<int32_t>(lroundf(shuntMv));
  voltageMv = static_cast<int32_t>(lroundf(tensaoMv));
  currentMa = static_cast<int32_t>(lroundf(current));
  powerMw = static_cast<int32_t>(lroundf(power));
  inaReadCounter++;
  lastInaReadMs = millis();
  inaHasReading = true;

  Serial.printf("INA219 | #%lu | V=%ld mV | I=%ld mA | P=%ld mW\n",
                static_cast<unsigned long>(inaReadCounter),
                static_cast<long>(voltageMv),
                static_cast<long>(currentMa),
                static_cast<long>(powerMw));
  return true;
}

// ============================================================
// BME280 - AMBIENTE
// ============================================================
constexpr uint32_t BME_DURING_TEST_INTERVAL_MS = 5UL * 60UL * 1000UL; // 5 min
uint32_t lastBmeTestReadMs = 0;

// Como existe somente um conjunto de campos ambientais no banco, guardamos
// a media das leituras feitas no inicio, a cada 5 min e no fim do ensaio.
double tempSumC = 0.0;
double humiditySumPct = 0.0;
double pressureSumHpa = 0.0;
uint32_t environmentSampleCount = 0;

float lastTemperatureC = NAN;
float lastHumidityPct = NAN;
float lastPressureHpa = NAN;

bool readBME280ForTest(const char* reason) {
  if (!bmeOk) return false;

  const float t = bme.readTemperature();
  const float h = bme.readHumidity();
  const float p = bme.readPressure() / 100.0f;

  if (!isfinite(t) || !isfinite(h) || !isfinite(p)) {
    Serial.println("BME280 | leitura invalida ignorada.");
    return false;
  }

  lastTemperatureC = t;
  lastHumidityPct = h;
  lastPressureHpa = p;

  environmentSampleCount++;
  lastBmeTestReadMs = millis();

  Serial.printf("BME280 | %s | T=%.2f C | UR=%.2f %% | P=%.2f hPa | amostra=%lu\n",
                reason,
                t,
                h,
                p,
                static_cast<unsigned long>(environmentSampleCount));
  return true;
}

// ============================================================
// VIBRACAO / FFT
// ============================================================
constexpr float SAMPLE_RATE_HZ = 416.0f;
constexpr uint16_t FFT_SAMPLES = 2048;
constexpr uint16_t RING_SIZE = 4096;
constexpr uint16_t FFT_HOP_SIZE = 512;
constexpr float GRAVITY = 9.80665f;
constexpr float MIN_PEAK_FREQ_HZ = 2.0f;
constexpr float MAX_PEAK_FREQ_HZ = 60.0f;
constexpr uint8_t TOP_PEAKS = 10;
constexpr uint8_t MIN_PEAK_SEPARATION_BINS = 4;
constexpr uint32_t VIBRATION_MEASUREMENT_MS = 2UL * 60UL * 1000UL; // 2 min

constexpr float FREQ_RESOLUTION_HZ = SAMPLE_RATE_HZ / FFT_SAMPLES;

float ringBuffer[RING_SIZE];
volatile uint16_t ringWriteIndex = 0;
volatile uint64_t vibrationTotalSamples = 0;
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool collectVibration = false;

float timeFrame[FFT_SAMPLES];
float vReal[FFT_SAMPLES];
float vImag[FFT_SAMPLES];
float hannWindow[FFT_SAMPLES];
float hannWindowSum = 0.0f;
ArduinoFFT<float> FFT(vReal, vImag, FFT_SAMPLES, SAMPLE_RATE_HZ);

// Soma dos espectros calculados durante os 2 minutos. Ao final, dividimos
// pelo numero de frames: isso produz uma amplitude media para cada frequencia.
double spectrumSum[FFT_SAMPLES / 2];
float averagedSpectrum[FFT_SAMPLES / 2];
uint32_t vibrationFramesAccumulated = 0;
uint64_t lastVibrationAnalyzedSample = 0;
uint32_t vibrationWindowStartMs = 0;
bool vibrationResultReady = false;

struct FinalPeak {
  float frequencyHz;
  float amplitudeMps2;
  uint16_t bin;
};
FinalPeak finalPeaks[TOP_PEAKS];
uint8_t finalPeakCount = 0;

void buildHannWindow() {
  hannWindowSum = 0.0f;
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    const float w = 0.5f * (1.0f - cosf((2.0f * PI * i) / (FFT_SAMPLES - 1)));
    hannWindow[i] = w;
    hannWindowSum += w;
  }
}

void acquisitionTask(void* parameter) {
  while (true) {
    if (!imuOk || !imu.accelerationAvailable()) {
      taskYIELD();
      continue;
    }

    float xG, yG, zG;
    if (!imu.readAcceleration(xG, yG, zG)) {
      taskYIELD();
      continue;
    }

    if (collectVibration) {
      const float xMps2 = xG * GRAVITY;
      portENTER_CRITICAL(&ringMux);
      ringBuffer[ringWriteIndex] = xMps2;
      ringWriteIndex = (ringWriteIndex + 1) % RING_SIZE;
      vibrationTotalSamples++;
      portEXIT_CRITICAL(&ringMux);
    }

    taskYIELD();
  }
}

void resetVibrationMeasurement(uint32_t now) {
  portENTER_CRITICAL(&ringMux);
  ringWriteIndex = 0;
  vibrationTotalSamples = 0;
  portEXIT_CRITICAL(&ringMux);

  for (uint16_t i = 0; i < FFT_SAMPLES / 2; i++) {
    spectrumSum[i] = 0.0;
    averagedSpectrum[i] = 0.0f;
  }

  vibrationFramesAccumulated = 0;
  lastVibrationAnalyzedSample = 0;
  finalPeakCount = 0;
  vibrationResultReady = false;
  vibrationWindowStartMs = now;
  collectVibration = imuOk;

  Serial.println("VIBRACAO | janela de medicao de 2 minutos iniciada.");
}

bool copyLatestVibrationFrame(uint64_t& snapshotCount) {
  portENTER_CRITICAL(&ringMux);

  if (vibrationTotalSamples < FFT_SAMPLES) {
    portEXIT_CRITICAL(&ringMux);
    return false;
  }

  const uint16_t start = (ringWriteIndex + RING_SIZE - FFT_SAMPLES) % RING_SIZE;
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    timeFrame[i] = ringBuffer[(start + i) % RING_SIZE];
  }
  snapshotCount = vibrationTotalSamples;

  portEXIT_CRITICAL(&ringMux);
  return true;
}

void accumulateSpectrumFromFrame() {
  double mean = 0.0;
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) mean += timeFrame[i];
  mean /= FFT_SAMPLES;

  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    vReal[i] = (timeFrame[i] - static_cast<float>(mean)) * hannWindow[i];
    vImag[i] = 0.0f;
  }

  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  const float amplitudeScale = 2.0f / hannWindowSum;
  const uint16_t lastBin = std::min<uint16_t>(
      (FFT_SAMPLES / 2) - 1,
      static_cast<uint16_t>(floorf(MAX_PEAK_FREQ_HZ / FREQ_RESOLUTION_HZ)));

  const uint16_t firstBin = std::max<uint16_t>(
      1,
      static_cast<uint16_t>(ceilf(MIN_PEAK_FREQ_HZ / FREQ_RESOLUTION_HZ)));

  for (uint16_t k = firstBin; k <= lastBin; k++) {
    spectrumSum[k] += static_cast<double>(vReal[k] * amplitudeScale);
  }

  vibrationFramesAccumulated++;
}

void serviceVibrationProcessing() {
  if (!collectVibration || !imuOk) return;

  uint64_t currentSamples = 0;
  portENTER_CRITICAL(&ringMux);
  currentSamples = vibrationTotalSamples;
  portEXIT_CRITICAL(&ringMux);

  if (currentSamples < FFT_SAMPLES) return;
  if ((currentSamples - lastVibrationAnalyzedSample) < FFT_HOP_SIZE) return;

  uint64_t snapshotCount = 0;
  if (!copyLatestVibrationFrame(snapshotCount)) return;

  accumulateSpectrumFromFrame();
  lastVibrationAnalyzedSample = snapshotCount;
}

struct PeakCandidate {
  float frequencyHz;
  float amplitudeMps2;
  uint16_t bin;
};

void finalizeVibrationResult() {
  collectVibration = false;
  finalPeakCount = 0;

  if (vibrationFramesAccumulated == 0) {
    Serial.println("VIBRACAO | nenhuma FFT valida coletada.");
    vibrationResultReady = false;
    return;
  }

  const uint16_t firstBin = std::max<uint16_t>(
      1,
      static_cast<uint16_t>(ceilf(MIN_PEAK_FREQ_HZ / FREQ_RESOLUTION_HZ)));
  const uint16_t lastBin = std::min<uint16_t>(
      (FFT_SAMPLES / 2) - 2,
      static_cast<uint16_t>(floorf(MAX_PEAK_FREQ_HZ / FREQ_RESOLUTION_HZ)));

  for (uint16_t k = firstBin; k <= lastBin + 1; k++) {
    averagedSpectrum[k] = static_cast<float>(spectrumSum[k] / vibrationFramesAccumulated);
  }

  static PeakCandidate candidates[FFT_SAMPLES / 4];
  uint16_t candidateCount = 0;

  for (uint16_t k = firstBin; k <= lastBin; k++) {
    const float left = averagedSpectrum[k - 1];
    const float center = averagedSpectrum[k];
    const float right = averagedSpectrum[k + 1];

    if (center > left && center >= right) {
      const float denominator = left - 2.0f * center + right;
      float delta = 0.0f;
      if (fabsf(denominator) > 1e-12f) {
        delta = 0.5f * (left - right) / denominator;
        delta = constrain(delta, -0.5f, 0.5f);
      }

      const float interpolatedAmplitude = center - 0.25f * (left - right) * delta;
      const float interpolatedFrequency = (k + delta) * FREQ_RESOLUTION_HZ;

      if (candidateCount < (FFT_SAMPLES / 4)) {
        candidates[candidateCount++] = {interpolatedFrequency, interpolatedAmplitude, k};
      }
    }
  }

  std::sort(candidates, candidates + candidateCount,
            [](const PeakCandidate& a, const PeakCandidate& b) {
              return a.amplitudeMps2 > b.amplitudeMps2;
            });

  for (uint16_t i = 0; i < candidateCount && finalPeakCount < TOP_PEAKS; i++) {
    bool tooClose = false;
    for (uint8_t p = 0; p < finalPeakCount; p++) {
      const int distance = abs(static_cast<int>(candidates[i].bin) -
                               static_cast<int>(finalPeaks[p].bin));
      if (distance < MIN_PEAK_SEPARATION_BINS) {
        tooClose = true;
        break;
      }
    }

    if (!tooClose) {
      finalPeaks[finalPeakCount++] = {
          candidates[i].frequencyHz,
          candidates[i].amplitudeMps2,
          candidates[i].bin};
    }
  }

  vibrationResultReady = finalPeakCount > 0;

  Serial.printf("VIBRACAO | finalizada | %lu frames FFT usados na media.\n",
                static_cast<unsigned long>(vibrationFramesAccumulated));
  for (uint8_t i = 0; i < finalPeakCount; i++) {
    Serial.printf("  Pico %u | %.3f Hz | amplitude media %.6f m/s2\n",
                  i,
                  finalPeaks[i].frequencyHz,
                  finalPeaks[i].amplitudeMps2);
  }
}

// ============================================================
// ESTADO DO ENSAIO
// ============================================================
enum class TestState : uint8_t {
  IDLE,
  WAITING_STABILITY,
  VIBRATION_MEASUREMENT,
  WAITING_END,
  PENDING_SEND
};

TestState testState = TestState::IDLE;
uint32_t testStartMs = 0;
uint32_t testStableMs = 0;
uint32_t testEndMs = 0;
bool finalEnvironmentCaptured = false;
bool periodicServerSendRequested = false;
const char* periodicServerSendReason = "";
uint32_t lastPeriodicServerAttemptMs = 0;
constexpr uint32_t SERVER_RETRY_INTERVAL_MS = 5000UL; // 5 s

// Controle de telemetria do estado e intensidade do Wi-Fi.
uint32_t lastStatusSendMs = 0;
uint32_t lastStatusAttemptMs = 0;
bool statusEverSent = false;
bool statusAttempted = false;
TestState lastStatusSentState = TestState::IDLE;

const char* stateName(TestState state) {
  switch (state) {
    case TestState::IDLE: return "IDLE";
    case TestState::WAITING_STABILITY: return "WAITING_STABILITY";
    case TestState::VIBRATION_MEASUREMENT: return "VIBRATION_MEASUREMENT";
    case TestState::WAITING_END: return "WAITING_END";
    case TestState::PENDING_SEND: return "PENDING_SEND";
    default: return "UNKNOWN";
  }
}

// Envia somente estado atual, MAC e sinal RSSI, sem inserir linha de medicao.
bool sendEspStatusToServer() {
  if (WiFi.status() != WL_CONNECTED) return false;

  const int32_t wifiRssiDbm = WiFi.RSSI(); // dBm, geralmente valor negativo
  const char* currentState = stateName(testState);

  String payload;
  payload.reserve(140);
  payload += "mac_address=" + WiFi.macAddress();
  payload += "&estado=" + String(currentState);
  payload += "&rssi_dbm=" + String(static_cast<long>(wifiRssiDbm));

  HTTPClient http;
  http.setTimeout(2000); // Minimiza a interferencia nas FFTs do loop principal.
  if (!http.begin(STATUS_ENDPOINT)) return false;
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  const int code = http.POST(payload);
  if (code >= 200 && code < 300) {
    http.end();
    Serial.printf("STATUS | %s | RSSI=%ld dBm | HTTP=%d\n",
                  currentState, static_cast<long>(wifiRssiDbm), code);
    return true;
  }

  if (code > 0) {
    Serial.printf("STATUS | HTTP %d | falha ao registrar estado\n", code);
  } else {
    Serial.printf("STATUS | falha na rede: %s\n", http.errorToString(code).c_str());
  }
  http.end();
  return false;
}

// Executada no loop() para atender estados e manter heartbeat de 10 segundos.
// O envio ocorre tambem em IDLE e PENDING_SEND.
void serviceEspStatus(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED) {
    // Reenviar imediatamente apos uma futura reconexao.
    statusEverSent = false;
    statusAttempted = false;
    return;
  }

  const bool stateChanged = !statusEverSent || testState != lastStatusSentState;
  const bool regularUpdateDue = !statusEverSent ||
      (uint32_t)(now - lastStatusSendMs) >= STATUS_INTERVAL_MS;

  if (!stateChanged && !regularUpdateDue) return;

  // Evita tentativas repetidas de HTTP a cada iteracao em caso de falha.
  if (statusAttempted &&
      (uint32_t)(now - lastStatusAttemptMs) < STATUS_RETRY_INTERVAL_MS) return;

  statusAttempted = true;
  lastStatusAttemptMs = millis();
  const TestState stateBeingSent = testState;

  if (sendEspStatusToServer()) {
    lastStatusSendMs = millis();
    lastStatusSentState = stateBeingSent;
    statusEverSent = true;
    // Permite notificar a proxima mudanca de estado sem atraso artificial.
    statusAttempted = false;
  }
}

void clearStabilityWindow() {
  stabilityCount = 0;
  stabilityWriteIndex = 0;
  for (uint8_t i = 0; i < STABILITY_SAMPLES; i++) {
    stabilityVoltage[i] = 0;
    stabilityCurrentAbs[i] = 0;
  }
}

void addStabilitySample(int32_t vMv, int32_t iMa) {
  stabilityVoltage[stabilityWriteIndex] = abs(vMv);
  stabilityCurrentAbs[stabilityWriteIndex] = abs(iMa);
  stabilityWriteIndex = (stabilityWriteIndex + 1) % STABILITY_SAMPLES;
  if (stabilityCount < STABILITY_SAMPLES) stabilityCount++;
}

bool valuesStableWithin5Percent() {
  if (stabilityCount < STABILITY_SAMPLES) return false;

  int32_t vMin = stabilityVoltage[0], vMax = stabilityVoltage[0];
  int32_t iMin = stabilityCurrentAbs[0], iMax = stabilityCurrentAbs[0];
  double vSum = 0.0, iSum = 0.0;

  for (uint8_t i = 0; i < STABILITY_SAMPLES; i++) {
    vMin = std::min(vMin, stabilityVoltage[i]);
    vMax = std::max(vMax, stabilityVoltage[i]);
    iMin = std::min(iMin, stabilityCurrentAbs[i]);
    iMax = std::max(iMax, stabilityCurrentAbs[i]);
    vSum += stabilityVoltage[i];
    iSum += stabilityCurrentAbs[i];
  }

  const double vMean = vSum / STABILITY_SAMPLES;
  const double iMean = iSum / STABILITY_SAMPLES;

  if (vMean < 1.0 || iMean < 1.0) return false;

  const double vVariation = (vMax - vMin) / vMean;
  const double iVariation = (iMax - iMin) / iMean;

  Serial.printf("ESTABILIDADE | dV=%.2f %% | dI=%.2f %% | limite=%.0f %%\n",
                vVariation * 100.0,
                iVariation * 100.0,
                STABILITY_TOLERANCE * 100.0f);

  return vVariation <= STABILITY_TOLERANCE &&
         iVariation <= STABILITY_TOLERANCE;
}

void resetTestData() {
  peakVoltageMv = 0;
  peakCurrentMaAbs = 0;
  finalVoltageMv = 0;
  finalCurrentMa = 0;
  finalPowerMw = 0;
  endConfirmationCount = 0;

  initialWindMontMmS = 0;
  initialWindJusMmS = 0;
  initialWindReady = false;
  stableWindMontMmS = 0;
  stableWindJusMmS = 0;
  stableWindReady = false;
  anemWindowActive = false;
  anemWindowType = AnemWindowType::NONE;
  resetAnemPulseCounters();

  environmentSampleCount = 0;
  lastTemperatureC = NAN;
  lastHumidityPct = NAN;
  lastPressureHpa = NAN;
  lastBmeTestReadMs = 0;

  clearStabilityWindow();

  collectVibration = false;
  vibrationResultReady = false;
  vibrationFramesAccumulated = 0;
  finalPeakCount = 0;
}

void beginTest(uint32_t now) {
  resetTestData();
  testStartMs = now;
  testState = TestState::WAITING_STABILITY;

  peakVoltageMv = abs(voltageMv);
  peakCurrentMaAbs = abs(currentMa);
  addStabilitySample(voltageMv, currentMa);

  Serial.println();
  Serial.println("================ INICIO DO ENSAIO ================");
  Serial.printf("INA inicial | V=%ld mV | I=%ld mA\n",
                static_cast<long>(voltageMv),
                static_cast<long>(currentMa));

  readBME280ForTest("INICIO DO ENSAIO");
  startAnemometerWindow(AnemWindowType::INITIAL, now);

  periodicServerSendRequested = true;
  periodicServerSendReason = "INICIO > 100 mV";

  lastPeriodicServerAttemptMs = now - SERVER_RETRY_INTERVAL_MS;
}

void onStabilized(uint32_t now) {
  testStableMs = now;
  testState = TestState::VIBRATION_MEASUREMENT;

  Serial.println();
  Serial.println("================ AEROGERADOR ESTABILIZADO ================");
  Serial.printf("Variacao de tensao e corrente <= %.0f %%.\n", STABILITY_TOLERANCE * 100.0f);

  startAnemometerWindow(AnemWindowType::STABLE, now);
  resetVibrationMeasurement(now);
}

void updatePeaksFromElectrical() {
  peakVoltageMv = std::max(peakVoltageMv, abs(voltageMv));
  peakCurrentMaAbs = std::max(peakCurrentMaAbs, abs(currentMa));
}

bool endConditionReached() {
  const bool voltageHasPeak = peakVoltageMv > 0;
  const bool currentHasPeak = peakCurrentMaAbs > 0;

  const int32_t vThreshold = voltageHasPeak
      ? static_cast<int32_t>(lroundf(peakVoltageMv * END_RATIO))
      : 0;
  const int32_t iThreshold = currentHasPeak
      ? static_cast<int32_t>(lroundf(peakCurrentMaAbs * END_RATIO))
      : 0;

  const bool voltageEnded = voltageHasPeak && abs(voltageMv) <= vThreshold;
  const bool currentEnded = currentHasPeak && abs(currentMa) <= iThreshold;
  return voltageEnded || currentEnded;
}

void finishTest(uint32_t now) {
  testEndMs = now;

  // A ultima leitura real do INA219 e congelada como resultado eletrico final.
  finalVoltageMv = voltageMv;
  finalCurrentMa = currentMa;
  finalPowerMw = powerMw;

  if (collectVibration) finalizeVibrationResult();

  readBME280ForTest("FIM DO ENSAIO");
  finalEnvironmentCaptured = true;

  testState = TestState::PENDING_SEND;

  Serial.println();
  Serial.println("================ FIM DO ENSAIO ================");
  Serial.printf("Ultima leitura INA219 | V=%ld mV | I=%ld mA | P=%ld mW\n",
                static_cast<long>(finalVoltageMv),
                static_cast<long>(finalCurrentMa),
                static_cast<long>(finalPowerMw));
}

void processElectricalReading(uint32_t now) {
  if (!inaHasReading) return;

  if (testState == TestState::IDLE) {
    if (voltageMv > TEST_START_VOLTAGE_MV ||
        abs(currentMa) >= TEST_START_CURRENT_MA) {
      beginTest(now);
    }
    return;
  }

  if (testState == TestState::PENDING_SEND) return;

  updatePeaksFromElectrical();

  if (testState == TestState::WAITING_STABILITY) {
    addStabilitySample(voltageMv, currentMa);
    if (valuesStableWithin5Percent()) {
      onStabilized(now);
    }
  }

  // A condicao de fim e observada durante todo o ensaio, inclusive antes
  // da estabilizacao. Assim um ensaio interrompido nao fica preso em espera.
  if (testState == TestState::WAITING_STABILITY ||
      testState == TestState::VIBRATION_MEASUREMENT ||
      testState == TestState::WAITING_END) {
    if (endConditionReached()) {
      endConfirmationCount++;
      Serial.printf("FIM | abaixo de 2 %% do pico: confirmacao %u/%u\n",
                    endConfirmationCount,
                    END_CONFIRMATIONS_REQUIRED);
    } else {
      endConfirmationCount = 0;
    }

    if (endConfirmationCount >= END_CONFIRMATIONS_REQUIRED) {
      finishTest(now);
    }
  }
}

// ============================================================
// SERVIDOR
// ============================================================

bool sendElectricalDataToServer() {
  if (WiFi.status() != WL_CONNECTED) return false;

  String payload;
  payload.reserve(500);

  payload += "mac_address=" + WiFi.macAddress();

  // VALORES ATUAIS DO INA219
  payload += "&v_aero=" + String(static_cast<long>(voltageMv));
  payload += "&i_aero=" + String(static_cast<long>(currentMa));

  // Última leitura disponível do BME280
  int32_t tempToSend = isfinite(lastTemperatureC)
      ? static_cast<int32_t>(lroundf(lastTemperatureC * 100.0f))
      : 0;

  int32_t humidityToSend = isfinite(lastHumidityPct)
      ? static_cast<int32_t>(lroundf(lastHumidityPct))
      : 0;

  int32_t pressureToSend = isfinite(lastPressureHpa)
      ? static_cast<int32_t>(lroundf(lastPressureHpa))
      : 0;

  payload += "&t_amb=" + String(static_cast<long>(tempToSend));
  payload += "&p_atm=" + String(static_cast<long>(pressureToSend));
  payload += "&u_rel=" + String(static_cast<long>(humidityToSend));

  // Anemômetros: usa a leitura disponível
  const int32_t windMontToSend =
      stableWindReady ? stableWindMontMmS :
      initialWindReady ? initialWindMontMmS : 0;

  const int32_t windJusToSend =
      stableWindReady ? stableWindJusMmS :
      initialWindReady ? initialWindJusMmS : 0;

  payload += "&vv_mont=" + String(static_cast<long>(windMontToSend));
  payload += "&vv_jus=" + String(static_cast<long>(windJusToSend));

  // Se a vibração ainda não terminou, envia zeros.
  // Depois dos 2 minutos passa a enviar os resultados finais.
  for (uint8_t i = 0; i < TOP_PEAKS; i++) {
    int32_t freqMilliHz = 0;
    int32_t ampMicroMps2 = 0;

    if (vibrationResultReady && i < finalPeakCount) {
      freqMilliHz =
          static_cast<int32_t>(
              lroundf(finalPeaks[i].frequencyHz * 1000.0f));

      ampMicroMps2 =
          static_cast<int32_t>(
              lroundf(finalPeaks[i].amplitudeMps2 * 1000000.0f));
    }

    payload += "&freq_" + String(i) +
               "=" + String(static_cast<long>(freqMilliHz));

    payload += "&ac_" + String(i) +
               "=" + String(static_cast<long>(ampMicroMps2));
  }

  HTTPClient http;
  http.setTimeout(4000);

  if (!http.begin(DATA_ENDPOINT)) return false;

  http.addHeader(
      "Content-Type",
      "application/x-www-form-urlencoded");

  Serial.printf(
      "SERVIDOR | enviando leitura | V=%ld mV | I=%ld mA\n",
      static_cast<long>(voltageMv),
      static_cast<long>(currentMa));

  const int code = http.POST(payload);

  if (code > 0) {
    Serial.printf("SERVIDOR | HTTP %d\n", code);

    const String response = http.getString();
    Serial.println(response);

    http.end();

    return code >= 200 && code < 300;
  }

  Serial.printf(
      "SERVIDOR | erro: %s\n",
      http.errorToString(code).c_str());

  http.end();

  return false;
}


bool sendFinalDataToServer() {
  if (WiFi.status() != WL_CONNECTED) return false;

  const int32_t envTempCentiC = isfinite(lastTemperatureC) ? static_cast<int32_t>(lroundf(lastTemperatureC * 100.0f)) : 0;

  const int32_t envHumidityPct = isfinite(lastHumidityPct) ? static_cast<int32_t>(lroundf(lastHumidityPct)) : 0;

  const int32_t envPressureHpa = isfinite(lastPressureHpa) ? static_cast<int32_t>(lroundf(lastPressureHpa)) : 0;

  // Para o banco existe apenas um par vv_mont/vv_jus. Preferimos a segunda
  // medicao, feita depois da estabilizacao; se ela nao existir, usamos a inicial.
  const int32_t windMontToSend = stableWindReady ? stableWindMontMmS : initialWindMontMmS;
  const int32_t windJusToSend = stableWindReady ? stableWindJusMmS : initialWindJusMmS;

  String payload;
  payload.reserve(900);
  payload += "mac_address=" + WiFi.macAddress();
  payload += "&v_aero=" + String(static_cast<long>(finalVoltageMv));
  payload += "&i_aero=" + String(static_cast<long>(finalCurrentMa));
  payload += "&vv_mont=" + String(static_cast<long>(windMontToSend));
  payload += "&vv_jus=" + String(static_cast<long>(windJusToSend));
  payload += "&t_amb=" + String(static_cast<long>(envTempCentiC));
  payload += "&p_atm=" + String(static_cast<long>(envPressureHpa));
  payload += "&u_rel=" + String(static_cast<long>(envHumidityPct));

  for (uint8_t i = 0; i < TOP_PEAKS; i++) {
    int32_t freqMilliHz = 0;
    int32_t ampMicroMps2 = 0;

    if (i < finalPeakCount) {
      freqMilliHz = static_cast<int32_t>(lroundf(finalPeaks[i].frequencyHz * 1000.0f));
      ampMicroMps2 = static_cast<int32_t>(lroundf(finalPeaks[i].amplitudeMps2 * 1000000.0f));
    }

    payload += "&freq_" + String(i) + "=" + String(static_cast<long>(freqMilliHz));
    payload += "&ac_" + String(i) + "=" + String(static_cast<long>(ampMicroMps2));
  }

  HTTPClient http;
  http.setTimeout(4000);
  if (!http.begin(DATA_ENDPOINT)) return false;
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  Serial.println("SERVIDOR | enviando registro final...");
  const int code = http.POST(payload);

  if (code > 0) {
    const String response = http.getString();
    Serial.printf("SERVIDOR | HTTP %d\n", code);
    Serial.print("SERVIDOR | resposta: ");
    Serial.println(response);
    http.end();
    return code >= 200 && code < 300;
  }

  Serial.printf("SERVIDOR | erro: %s\n", http.errorToString(code).c_str());
  http.end();
  return false;
}

// ============================================================
// WIFI
// ============================================================
void serviceWiFi(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) return;
  if ((uint32_t)(now - lastWiFiReconnectMs) < WIFI_RECONNECT_INTERVAL_MS) return;

  lastWiFiReconnectMs = now;
  Serial.println("Wi-Fi | tentando conectar/reconectar ao raspiAP...");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// ============================================================
// DIAGNOSTICO SERIAL
// ============================================================
constexpr uint32_t SERIAL_INTERVAL_MS = 5000UL;
uint32_t lastSerialMs = 0;

void printSerialStatus(uint32_t now) {
  Serial.println();
  Serial.println("================ STATUS DO ENSAIO ================");
  Serial.printf("Estado: %s\n", stateName(testState));
  Serial.printf("Wi-Fi: %s | IP: %s\n",
                WiFi.status() == WL_CONNECTED ? "OK" : "DESCONECTADO",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "0.0.0.0");

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi | raspiAP | RSSI=%ld dBm\n", static_cast<long>(WiFi.RSSI()));
  } else {
    Serial.println("Wi-Fi | raspiAP | sem conexao (RSSI indisponivel)");
  }

  if (inaHasReading) {
    Serial.printf("INA219: #%lu | V=%ld mV | I=%ld mA | P=%ld mW | idade=%lu ms\n",
                  static_cast<unsigned long>(inaReadCounter),
                  static_cast<long>(voltageMv),
                  static_cast<long>(currentMa),
                  static_cast<long>(powerMw),
                  static_cast<unsigned long>(now - lastInaReadMs)              
                );

                Serial.printf("INA219: barramento=%ld mV | shunt=%ld mV\n",
                  static_cast<long>(Barramento),
                  static_cast<long>(Shunt));
                  Serial.printf("INA219: leitura shunt valida: %s\n",
                  shuntOk ? "OK" : "ERRO");
                    Serial.printf("INA219: leitura barramento valida: %s\n",
                  busOk ? "OK" : "ERRO");
  } else {
    Serial.println("INA219: sem leitura valida.");
  }

  if (testState != TestState::IDLE) {
    Serial.printf("Picos eletricos: V=%ld mV | I=%ld mA\n",
                  static_cast<long>(peakVoltageMv),
                  static_cast<long>(peakCurrentMaAbs));
    Serial.printf("BME: %lu amostras no ensaio\n",
                  static_cast<unsigned long>(environmentSampleCount));
    Serial.printf("Anemometro inicial: %s | pos-estabilizacao: %s\n",
                  initialWindReady ? "OK" : "aguardando",
                  stableWindReady ? "OK" : "aguardando");
  }

  if (testState == TestState::VIBRATION_MEASUREMENT) {
    const uint32_t elapsed = now - vibrationWindowStartMs;
    const uint32_t remaining = elapsed >= VIBRATION_MEASUREMENT_MS ? 0 : VIBRATION_MEASUREMENT_MS - elapsed;
    Serial.printf("Vibracao: %lu frames FFT | restante=%lu s\n",
                  static_cast<unsigned long>(vibrationFramesAccumulated),
                  static_cast<unsigned long>(remaining / 1000UL));
  } else if (vibrationResultReady) {
    Serial.printf("Vibracao final: %u picos | %lu frames na media\n",
                  finalPeakCount,
                  static_cast<unsigned long>(vibrationFramesAccumulated));
  }

  Serial.println("==================================================");
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("NOVO SISTEMA DE ENSAIO - AEROGERADOR");

  buildHannWindow();

  // LSM6DSOX
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire.setClock(IMU_I2C_HZ);
  imuOk = imu.begin_I2C(0x6A, &Wire) || imu.begin_I2C(0x6B, &Wire);
  if (imuOk) {
    imu.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
    imu.setAccelDataRate(LSM6DS_RATE_416_HZ);
    imu.setGyroDataRate(LSM6DS_RATE_SHUTDOWN);
    Serial.println("LSM6DSOX: OK");
  } else {
    Serial.println("LSM6DSOX: NAO ENCONTRADO");
  }

  // BME280 + INA219 no mesmo I2C auxiliar
  SensorWire.begin(AUX_SDA_PIN, AUX_SCL_PIN, AUX_I2C_HZ);
  SensorWire.setClock(AUX_I2C_HZ);
  SensorWire.setTimeOut(50);

  bmeOk = bme.begin(0x76, &SensorWire);
  if (!bmeOk) bmeOk = bme.begin(0x77, &SensorWire);
  Serial.println(bmeOk ? "BME280: OK" : "BME280: NAO ENCONTRADO");

  inaOk = ina219.begin(&SensorWire);
  if (inaOk) {
    ina219.setCalibration_32V_2A();
    Serial.println("INA219: OK");
  } else {
    Serial.println("INA219: NAO ENCONTRADO");
  }

  // Anemometros
  pinMode(ANEM_MONT_PIN, INPUT_PULLUP);
  pinMode(ANEM_JUS_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ANEM_MONT_PIN), anemMontISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(ANEM_JUS_PIN), anemJusISR, FALLING);
  Serial.println("Anemometros: GPIO32 / GPIO33");

  // Wi-Fi nao bloqueante
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // Aquisicao de vibracao em task separada; logica do ensaio fica no loop().
  if (imuOk) {
    BaseType_t ok = xTaskCreatePinnedToCore(
        acquisitionTask,
        "LSM6DSOX_Acquisition",
        4096,
        nullptr,
        1,
        nullptr,
        0);
    Serial.println(ok == pdPASS ? "Task LSM6DSOX: OK" : "Task LSM6DSOX: FALHA");
  }

  // Primeira leitura eletrica ja no inicio para que o sistema possa detectar
  // um ensaio que tenha comecado antes do boot terminar.
  if (readINA219Now()) {
    processElectricalReading(millis());
  }

  Serial.println("Sistema pronto. INA=10 s | Serial=5 s | BME=5 min durante ensaio.");
}

// ============================================================
// LOOP PRINCIPAL - SEM delay() / vTaskDelay()
// ============================================================
void loop() {
  const uint32_t now = millis();

  serviceWiFi(now);
  serviceAnemometerWindow(now);
  serviceVibrationProcessing();

  // INA219 a cada 10 segundos em TODOS os estados.
  if ((uint32_t)(now - lastInaReadMs) >= INA_INTERVAL_MS) {
    if (readINA219Now()) {

        const TestState stateBeforeProcessing = testState;

        processElectricalReading(now);

      if(testState != TestState::IDLE && testState !=TestState::PENDING_SEND){

      periodicServerSendRequested = true;

      if(stateBeforeProcessing == TestState::IDLE){
        periodicServerSendReason = "INICIO > 100 mV";
      } else {
        periodicServerSendReason = "ELETRICO 10 S";

      }
    }
    }
  }

  // Executa o envio periodico ao servidor
  if (periodicServerSendRequested &&
      testState != TestState::IDLE &&
      testState != TestState::PENDING_SEND){
        
        if((uint32_t)(now - lastPeriodicServerAttemptMs) >= SERVER_RETRY_INTERVAL_MS) {
          
          lastPeriodicServerAttemptMs = now;

          if(sendElectricalDataToServer()) {

            periodicServerSendRequested = false;

            Serial.printf("SERVIDOR | envio realizado :%s\n", periodicServerSendReason);



          }
        }
      }





  // BME280 a cada 5 minutos apenas durante um ensaio ativo.
  if (testState != TestState::IDLE &&
      testState != TestState::PENDING_SEND &&
      environmentSampleCount > 0 &&
      (uint32_t)(now - lastBmeTestReadMs) >= BME_DURING_TEST_INTERVAL_MS) {

    if(readBME280ForTest("PERIODICA 5 MIN")){
      periodicServerSendRequested = true;
      periodicServerSendReason = "BME 5 MIN";

      lastPeriodicServerAttemptMs = now - SERVER_RETRY_INTERVAL_MS;
      
    }

  }

  // Ao completar os 2 minutos apos a estabilizacao, finaliza o espectro medio.
  if (testState == TestState::VIBRATION_MEASUREMENT &&
      (uint32_t)(now - vibrationWindowStartMs) >= VIBRATION_MEASUREMENT_MS) {
    finalizeVibrationResult();
    testState = TestState::WAITING_END;
    Serial.println("VIBRACAO | 2 minutos concluidos; aguardando apenas o fim eletrico do ensaio.");

    //ENVIA IMEDIATAMENTE AS 10 FREQUENCIAS
    //E AMPLITUDES MEDIAS CALCULADAS
    periodicServerSendRequested = true;
    periodicServerSendReason = "VIBRACAO 2 MIN";
    lastPeriodicServerAttemptMs = now - SERVER_RETRY_INTERVAL_MS;
  }

  // Envio final: uma unica linha por ensaio.
  if (testState == TestState::PENDING_SEND) {
    static uint32_t lastSendAttemptMs = 0;
    if ((uint32_t)(now - lastSendAttemptMs) >= 5000UL) {
      lastSendAttemptMs = now;
      if (sendFinalDataToServer()) {
        Serial.println("SERVIDOR | dados do ensaio gravados com sucesso.");
        testState = TestState::IDLE;
        resetTestData();
      }
    }
  }

  // Publica o estado corrente e o RSSI independentemente de haver ensaio.
  // millis() atualizado porque as operacoes HTTP acima podem levar tempo.
  serviceEspStatus(millis());

  if ((uint32_t)(now - lastSerialMs) >= SERIAL_INTERVAL_MS) {
    lastSerialMs = now;
    printSerialStatus(now);
  }

  taskYIELD();
}
