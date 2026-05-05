/*
 * ============================================================
 *  Driver Drowsiness — Sensor Board (ESP32)
 *  MPU6050 (x2) + Pulse Sensor → outputs scores via Serial
 *
 *  Wiring:
 *    MPU6050 #1 (head)   AD0 → GND   → I2C addr 0x68
 *    MPU6050 #2 (body)   AD0 → 3.3V  → I2C addr 0x69
 *    Both SDA → GPIO 21, SCL → GPIO 22
 *    Pulse Sensor S → GPIO 34, + → 3.3V, - → GND
 *
 *  Serial output (115200 baud) — Python parses this:
 *    SENSOR,<imu_score>,<pulse_score>,<bpm>,<head_pitch>,<body_pitch>
 *    Example: SENSOR,3.20,1.00,72.4,8.50,2.30
 *
 *  Status messages:
 *    STATUS,<message string>
 * ============================================================
 */

#include <Wire.h>
#include <math.h>

// ─────────────────────────────────────────────
//  I2C PINS
// ─────────────────────────────────────────────
#define SDA_PIN 21
#define SCL_PIN 22

// ─────────────────────────────────────────────
//  MPU6050 ADDRESSES + REGISTERS
// ─────────────────────────────────────────────
#define MPU_HEAD      0x68    // AD0 → GND
#define MPU_BODY      0x69    // AD0 → 3.3V
#define PWR_MGMT_1    0x6B
#define CONFIG_REG    0x1A
#define SMPLRT_DIV    0x19
#define GYRO_CONFIG   0x1B
#define ACCEL_CONFIG  0x1C
#define ACCEL_XOUT_H  0x3B

// Complementary filter coefficient
const float ALPHA        = 0.98;
const int   CALIB_SAMPLES = 500;

// IMU score thresholds (degrees)
const float IMU_THRESH_1  = 12.0;   // normal driving movement below this
const float IMU_THRESH_10 = 35.0;   // clear head droop above this
const float IMU_SMOOTH    = 0.90;   // EMA for IMU score

// ─────────────────────────────────────────────
//  PULSE SENSOR
// ─────────────────────────────────────────────
#define PULSE_PIN         34
#define SAMPLE_US         4000     // 250 Hz sample rate
#define MIN_IBI_MS        333      // max 180 BPM
#define MAX_IBI_MS        1500     // min 40 BPM
#define IBI_BUFFER_SIZE   8
#define PEAK_HOLD_THRESH  0.55
#define SIGNAL_VALID_MIN  100      // minimum amplitude to trust signal

#define BASELINE_READINGS 8        // beats before baseline is locked
#define DROP_SCORE_1      5.0      // BPM drop to score 1
#define DROP_SCORE_10     30.0     // BPM drop to score 10
#define PULSE_SMOOTH      0.85

// ─────────────────────────────────────────────
//  REPORT INTERVAL
// ─────────────────────────────────────────────
#define REPORT_MS 3000

// ─────────────────────────────────────────────
//  IMU STRUCT
// ─────────────────────────────────────────────
struct IMU {
  uint8_t       addr;
  float         gyroOffset = 0;
  float         pitch      = 0;
  float         pitchZero  = 0;
  unsigned long lastTime   = 0;
};

IMU head { MPU_HEAD };
IMU body { MPU_BODY };

float         imuScoreSmoothed = 1.0;
unsigned long tiltStart        = 0;

// ─────────────────────────────────────────────
//  PULSE GLOBALS
// ─────────────────────────────────────────────
volatile uint32_t ibiBuffer[IBI_BUFFER_SIZE];
volatile uint8_t  ibiIndex   = 0;
volatile uint8_t  ibiCount   = 0;
volatile bool     beatFlag   = false;
volatile float    currentBPM = 0;

int      signalMin  = 4095;
int      signalMax  = 0;
int      threshold  = 2048;
bool     risingEdge = false;
uint32_t lastPeakMs = 0;

float   baselineBPM        = 0;
uint8_t baselineCount      = 0;
bool    baselineLocked     = false;
float   pulseScoreSmoothed = 1.0;

hw_timer_t*  pulseTimer = NULL;
portMUX_TYPE timerMux   = portMUX_INITIALIZER_UNLOCKED;

uint32_t lastReportMs = 0;


// ─────────────────────────────────────────────
//  PULSE TIMER ISR (250 Hz)
// ─────────────────────────────────────────────
void IRAM_ATTR onPulseTimer() {
  portENTER_CRITICAL_ISR(&timerMux);

  int raw = analogRead(PULSE_PIN);

  // Adaptive min/max tracking
  if (raw < signalMin) signalMin = raw; else signalMin += 1;
  if (raw > signalMax) signalMax = raw; else signalMax -= 1;

  int amplitude = signalMax - signalMin;
  if (amplitude < SIGNAL_VALID_MIN) {
    portEXIT_CRITICAL_ISR(&timerMux);
    return;
  }

  threshold      = signalMin + (int)(amplitude * PEAK_HOLD_THRESH);
  uint32_t nowMs = millis();

  if (raw > threshold && !risingEdge) {
    risingEdge = true;
  } else if (raw < threshold && risingEdge) {
    risingEdge = false;
    uint32_t ibi = nowMs - lastPeakMs;

    if (ibi > MIN_IBI_MS && ibi < MAX_IBI_MS) {
      ibiBuffer[ibiIndex % IBI_BUFFER_SIZE] = ibi;
      ibiIndex++;
      if (ibiCount < IBI_BUFFER_SIZE) ibiCount++;

      uint32_t sum = 0;
      uint8_t  cnt = (ibiCount < IBI_BUFFER_SIZE) ? ibiCount : IBI_BUFFER_SIZE;
      for (uint8_t i = 0; i < cnt; i++) sum += ibiBuffer[i];
      currentBPM = 60000.0f / ((float)sum / cnt);
      beatFlag   = true;
    }
    lastPeakMs = nowMs;
  }

  portEXIT_CRITICAL_ISR(&timerMux);
}


// ─────────────────────────────────────────────
//  MPU6050 HELPERS
// ─────────────────────────────────────────────
void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readMPU(uint8_t addr,
             int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx) {
  Wire.beginTransmission(addr);
  Wire.write(ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 14, true) != 14) return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read();  // skip temperature
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void initMPU(uint8_t addr) {
  writeReg(addr, PWR_MGMT_1,   0x00); delay(50);
  writeReg(addr, CONFIG_REG,   0x03);
  writeReg(addr, SMPLRT_DIV,   4);
  writeReg(addr, GYRO_CONFIG,  0x00);
  writeReg(addr, ACCEL_CONFIG, 0x00);
}

float accelPitch(float ax, float ay, float az) {
  return atan2f(ay, sqrtf(ax * ax + az * az)) * 57.2958f;
}

void calibrateGyro(IMU &imu) {
  float sum = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    int16_t ax, ay, az, gx;
    if (readMPU(imu.addr, ax, ay, az, gx))
      sum += (gx / 131.0f);
    delay(2);
  }
  imu.gyroOffset = sum / CALIB_SAMPLES;
}

void calibrateZero(IMU &imu) {
  float sum = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    int16_t ax, ay, az, gx;
    if (readMPU(imu.addr, ax, ay, az, gx))
      sum += accelPitch(ax / 16384.0f, ay / 16384.0f, az / 16384.0f);
    delay(2);
  }
  imu.pitchZero = sum / CALIB_SAMPLES;
  imu.pitch     = imu.pitchZero;
}

bool updateIMU(IMU &imu) {
  int16_t axr, ayr, azr, gxr;
  if (!readMPU(imu.addr, axr, ayr, azr, gxr)) return false;

  float ax = axr / 16384.0f;
  float ay = ayr / 16384.0f;
  float az = azr / 16384.0f;
  float gx = (gxr / 131.0f) - imu.gyroOffset;

  unsigned long nowUs = micros();
  float dt = (nowUs - imu.lastTime) / 1000000.0f;
  imu.lastTime = nowUs;

  float accelP = accelPitch(ax, ay, az);
  imu.pitch    = ALPHA * (imu.pitch + gx * dt) + (1.0f - ALPHA) * accelP;
  return true;
}


// ─────────────────────────────────────────────
//  IMU SCORE
// ─────────────────────────────────────────────
float computeIMUScore(float relTheta) {
  float absRel = fabsf(relTheta);

  if (absRel <= IMU_THRESH_1)  return 1.0f;
  if (absRel >= IMU_THRESH_10) return 10.0f;

  float angleScore = 1.0f + 9.0f * (absRel - IMU_THRESH_1)
                                  / (IMU_THRESH_10 - IMU_THRESH_1);
  // Extra penalty for sustained tilt
  float timeBoost = 0;
  if (tiltStart != 0) {
    float t = (millis() - tiltStart) / 1000.0f;
    timeBoost = min(3.0f, t);
  }

  return constrain(angleScore + timeBoost, 1.0f, 10.0f);
}


// ─────────────────────────────────────────────
//  PULSE SCORE
// ─────────────────────────────────────────────
float computePulseScore(float bpm, float baseline) {
  if (baseline <= 0 || bpm <= 0) return 1.0f;
  float drop = baseline - bpm;
  if (drop <= DROP_SCORE_1)  return 1.0f;
  if (drop >= DROP_SCORE_10) return 10.0f;
  return 1.0f + 9.0f * (drop - DROP_SCORE_1) / (DROP_SCORE_10 - DROP_SCORE_1);
}


// ─────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  // ADC config for pulse sensor
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // Pulse timer — ESP32 core v3.x API
  pulseTimer = timerBegin(1000000);            // 1 MHz tick
  timerAttachInterrupt(pulseTimer, &onPulseTimer);
  timerAlarm(pulseTimer, SAMPLE_US, true, 0);  // fire every SAMPLE_US ticks

  // MPU6050 init
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  initMPU(MPU_HEAD);
  initMPU(MPU_BODY);

  Serial.println("STATUS,Calibrating MPU6050 — keep head/body still...");
  calibrateGyro(head);
  calibrateGyro(body);
  calibrateZero(head);
  calibrateZero(body);
  head.lastTime = micros();
  body.lastTime = micros();

  Serial.println("STATUS,IMU ready. Waiting for pulse signal...");
}


// ─────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────
void loop() {
  uint32_t nowMs = millis();

  // ── IMU update ──────────────────────────────
  if (!updateIMU(head) || !updateIMU(body)) {
    Serial.println("STATUS,MPU read error — check wiring");
    delay(100);
    return;
  }

  float headPitch = head.pitch - head.pitchZero;
  float bodyPitch = body.pitch - body.pitchZero;
  float relTheta  = headPitch - bodyPitch;

  // Track start of sustained tilt
  if (fabsf(relTheta) > IMU_THRESH_1) {
    if (tiltStart == 0) tiltStart = millis();
  } else {
    tiltStart = 0;
  }

  float rawIMU     = computeIMUScore(relTheta);
  imuScoreSmoothed = IMU_SMOOTH * imuScoreSmoothed
                   + (1.0f - IMU_SMOOTH) * rawIMU;

  // ── Pulse baseline ───────────────────────────
  float bpmNow  = 0;
  bool  newBeat = false;

  portENTER_CRITICAL(&timerMux);
  if (beatFlag) {
    bpmNow   = currentBPM;
    beatFlag = false;
    newBeat  = true;
  }
  portEXIT_CRITICAL(&timerMux);

  if (newBeat && !baselineLocked && bpmNow > 45 && bpmNow < 120) {
    baselineBPM   = (baselineBPM * baselineCount + bpmNow)
                  / (baselineCount + 1);
    baselineCount++;
    if (baselineCount >= BASELINE_READINGS) {
      baselineLocked = true;
      Serial.print("STATUS,Pulse baseline locked: ");
      Serial.print(baselineBPM, 1);
      Serial.println(" BPM");
    }
  }

  // ── Report every REPORT_MS ───────────────────
  if (nowMs - lastReportMs >= REPORT_MS) {
    lastReportMs = nowMs;

    portENTER_CRITICAL(&timerMux);
    float reportBPM = currentBPM;
    portEXIT_CRITICAL(&timerMux);

    float rawPulse = baselineLocked
                   ? computePulseScore(reportBPM, baselineBPM)
                   : 1.0f;

    pulseScoreSmoothed = PULSE_SMOOTH * pulseScoreSmoothed
                       + (1.0f - PULSE_SMOOTH) * rawPulse;
    pulseScoreSmoothed = constrain(pulseScoreSmoothed, 1.0f, 10.0f);

    // Output line for Python
    // Format: SENSOR,imu_score,pulse_score,bpm,head_pitch,body_pitch
    Serial.print("SENSOR,");
    Serial.print(imuScoreSmoothed,   2);  Serial.print(",");
    Serial.print(pulseScoreSmoothed, 2);  Serial.print(",");
    Serial.print(reportBPM,          1);  Serial.print(",");
    Serial.print(headPitch,          2);  Serial.print(",");
    Serial.println(bodyPitch,        2);
  }

  delay(10);
}
