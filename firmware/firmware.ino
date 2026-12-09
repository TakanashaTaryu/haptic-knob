/*
 * Haptic Knob Firmware for ESP32-S3 WROOM
 * ----------------------------------------
 * Hardware:
 *   - MCU          : ESP32-S3 WROOM (Board: ESP32S3 Dev Module)
 *   - Encoder      : Magnetic Encoder (AS5600) via I2C (SDA, SCL)
 *   - Motor Driver : L298N (ENA = PWM, IN1 & IN2 = Direction)
 *   - Actuator     : 12V DC Motor (e.g., RS365) powered by 12V PSU
 *
 * Communication (PC <-> ESP32-S2 via USB Serial @ 115200 baud):
 *   - Outgoing (ESP32 -> PC) at ~100 Hz:
 *       K,<angle_deg>,<velocity_dps>,<raw_12bit>\n
 *   - Incoming (PC -> ESP32):
 *       T,<torque_norm>\n   where torque_norm is in [-1.0, 1.0]
 *       Z\n                 zero/tare current knob angle to 0.0 deg
 *       S\n                 emergency stop (set motor torque to 0)
 */

#include <Arduino.h>
#include <Wire.h>

// ============================================================================
// Pin Configuration (ESP32-S2 WROOM)
// Adjust these GPIO numbers if your specific ESP32-S2 board differs.
// ============================================================================
constexpr int PIN_I2C_SDA = 8;
constexpr int PIN_I2C_SCL = 9;

constexpr int PIN_L298_ENA = 10;  // PWM output to L298N ENA
constexpr int PIN_L298_IN1 = 11;  // Direction pin 1 to L298N IN1
constexpr int PIN_L298_IN2 = 12;  // Direction pin 2 to L298N IN2

// ============================================================================
// AS5600 Magnetic Encoder Constants
// ============================================================================
constexpr uint8_t AS5600_ADDR        = 0x36;
constexpr uint8_t AS5600_REG_STATUS  = 0x0B;
constexpr uint8_t AS5600_REG_RAW_HI  = 0x0C;  // Raw Angle (11:8)
constexpr int     AS5600_COUNTS      = 4096;  // 12-bit resolution (0..4095)

// ============================================================================
// PWM & Motor Control Configuration
// ============================================================================
constexpr uint32_t PWM_FREQ_HZ       = 20000; // 20 kHz (silent, above audible range)
constexpr uint8_t  PWM_RES_BITS      = 8;     // 0..255 duty cycle
constexpr int      PWM_MAX_DUTY      = (1 << PWM_RES_BITS) - 1;
constexpr int      PWM_MIN_DEADZONE  = 45;    // Minimum PWM to overcome static friction on 12V motor via L298N
constexpr float    TORQUE_DEADBAND   = 0.02f; // Ignore tiny torque noise around 0

#if !defined(ESP_ARDUINO_VERSION_VAL)
  #define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  #define USE_ESP32_CORE_V3 1
#else
  #define USE_ESP32_CORE_V3 0
  constexpr uint8_t PWM_CHANNEL = 0;
#endif

// ============================================================================
// Timing & Safety Watchdog
// ============================================================================
constexpr uint32_t SERIAL_BAUD          = 115200;
constexpr uint32_t TELEMETRY_PERIOD_MS  = 10;    // 100 Hz telemetry loop
constexpr uint32_t CMD_WATCHDOG_MS      = 500;   // Stop motor if no PC command within 500 ms

// ============================================================================
// State Variables
// ============================================================================
uint16_t prevRawAngle   = 0;
int32_t  turnCount      = 0;
double   zeroOffsetDeg  = 0.0;
double   totalAngleDeg  = 0.0;
double   prevAngleDeg   = 0.0;
double   velocityDps    = 0.0;

uint32_t lastTelemetryMs = 0;
uint32_t lastCmdMs       = 0;
float    targetTorque    = 0.0f;

String   rxBuffer        = "";

// ============================================================================
// Helper: PWM Setup & Write (Compatible with Arduino-ESP32 v2.x & v3.x)
// ============================================================================
void setupMotorPwm() {
  pinMode(PIN_L298_IN1, OUTPUT);
  pinMode(PIN_L298_IN2, OUTPUT);
  digitalWrite(PIN_L298_IN1, LOW);
  digitalWrite(PIN_L298_IN2, LOW);

#if USE_ESP32_CORE_V3
  ledcAttach(PIN_L298_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_L298_ENA, 0);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_L298_ENA, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);
#endif
}

void writeMotorPwm(int duty) {
  duty = constrain(duty, 0, PWM_MAX_DUTY);
#if USE_ESP32_CORE_V3
  ledcWrite(PIN_L298_ENA, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

// ============================================================================
// Motor Control: Apply normalized torque [-1.0, 1.0] to L298N
// ============================================================================
void applyMotorTorque(float torqueNorm) {
  torqueNorm = constrain(torqueNorm, -1.0f, 1.0f);

  if (fabsf(torqueNorm) < TORQUE_DEADBAND) {
    // Coast / Freewheel
    digitalWrite(PIN_L298_IN1, LOW);
    digitalWrite(PIN_L298_IN2, LOW);
    writeMotorPwm(0);
    return;
  }

  if (torqueNorm > 0.0f) {
    // Forward / Clockwise torque
    digitalWrite(PIN_L298_IN1, HIGH);
    digitalWrite(PIN_L298_IN2, LOW);
  } else {
    // Reverse / Counter-Clockwise torque
    digitalWrite(PIN_L298_IN1, LOW);
    digitalWrite(PIN_L298_IN2, HIGH);
  }

  float mag = fabsf(torqueNorm);
  int pwm = PWM_MIN_DEADZONE + static_cast<int>(mag * (PWM_MAX_DUTY - PWM_MIN_DEADZONE));
  writeMotorPwm(pwm);
}

// ============================================================================
// AS5600 I2C Read Functions
// ============================================================================
bool readAS5600RawAngle(uint16_t &rawOut) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(AS5600_REG_RAW_HI);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(AS5600_ADDR, static_cast<uint8_t>(2));
  if (received < 2) {
    return false;
  }

  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  rawOut = (static_cast<uint16_t>(hi & 0x0F) << 8) | lo;
  return true;
}

void updateEncoder(double dtSec) {
  uint16_t raw = 0;
  if (!readAS5600RawAngle(raw)) {
    return;
  }

  // Unwrap 12-bit wrap-around (detect crossing 0 <-> 4095)
  int32_t delta = static_cast<int32_t>(raw) - static_cast<int32_t>(prevRawAngle);
  if (delta > (AS5600_COUNTS / 2)) {
    turnCount--;
  } else if (delta < -(AS5600_COUNTS / 2)) {
    turnCount++;
  }
  prevRawAngle = raw;

  double unwrappedCounts = static_cast<double>(turnCount) * AS5600_COUNTS + static_cast<double>(raw);
  double rawTotalDeg = (unwrappedCounts / static_cast<double>(AS5600_COUNTS)) * 360.0;
  totalAngleDeg = rawTotalDeg - zeroOffsetDeg;

  if (dtSec > 0.0005) {
    double instVel = (totalAngleDeg - prevAngleDeg) / dtSec;
    // Exponential moving average to smooth velocity quantization noise
    velocityDps = 0.7 * velocityDps + 0.3 * instVel;
  }
  prevAngleDeg = totalAngleDeg;
}

void zeroEncoder() {
  zeroOffsetDeg += totalAngleDeg;
  totalAngleDeg = 0.0;
  prevAngleDeg = 0.0;
  velocityDps = 0.0;
}

// ============================================================================
// Serial Protocol Parser
// ============================================================================
void handleSerialCommand(const String &line) {
  if (line.length() == 0) {
    return;
  }

  char cmd = line.charAt(0);
  if (cmd == 'T' && line.length() >= 3 && line.charAt(1) == ',') {
    targetTorque = line.substring(2).toFloat();
    lastCmdMs = millis();
    applyMotorTorque(targetTorque);
  } else if (cmd == 'Z') {
    zeroEncoder();
    lastCmdMs = millis();
  } else if (cmd == 'S') {
    targetTorque = 0.0f;
    applyMotorTorque(0.0f);
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      rxBuffer.trim();
      handleSerialCommand(rxBuffer);
      rxBuffer = "";
    } else if (c != '\r') {
      if (rxBuffer.length() < 64) {
        rxBuffer += c;
      } else {
        rxBuffer = ""; // Prevent runaway buffer on malformed input
      }
    }
  }
}

// ============================================================================
// Arduino Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  // Brief wait for USB CDC on ESP32-S2 (non-blocking if no host attached)
  uint32_t startWait = millis();
  while (!Serial && (millis() - startWait < 1500)) {
    delay(10);
  }

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000); // 400 kHz Fast Mode I2C

  setupMotorPwm();
  applyMotorTorque(0.0f);

  // Initialize encoder baseline
  uint16_t initialRaw = 0;
  if (readAS5600RawAngle(initialRaw)) {
    prevRawAngle = initialRaw;
  }
  zeroOffsetDeg = (static_cast<double>(prevRawAngle) / static_cast<double>(AS5600_COUNTS)) * 360.0;
  totalAngleDeg = 0.0;
  prevAngleDeg  = 0.0;

  lastTelemetryMs = millis();
  lastCmdMs       = millis();
}

void loop() {
  pollSerial();

  uint32_t now = millis();

  // Safety watchdog: cut motor power if PC stops sending commands
  if (now - lastCmdMs > CMD_WATCHDOG_MS) {
    if (targetTorque != 0.0f) {
      targetTorque = 0.0f;
      applyMotorTorque(0.0f);
    }
  }

  // Periodic encoder read & telemetry transmission
  uint32_t elapsedMs = now - lastTelemetryMs;
  if (elapsedMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    double dtSec = static_cast<double>(elapsedMs) / 1000.0;

    updateEncoder(dtSec);

    // Send: K,<angle_deg>,<velocity_dps>,<raw_12bit>\n
    Serial.print("K,");
    Serial.print(totalAngleDeg, 2);
    Serial.print(',');
    Serial.print(velocityDps, 2);
    Serial.print(',');
    Serial.println(prevRawAngle);
  }
}
