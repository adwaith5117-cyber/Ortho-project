/*
 * ElbowROM_Chest.ino  —  v5 (LED Matrix Status Display)
 * Arduino Uno R4 WiFi — Chest sensor for Elbow/Shoulder ROM Assessment
 *
 * LED Matrix states:
 *   Boot        → row-by-row wipe fill animation
 *   Advertising → "BLE" static frame
 *   Connected   → checkmark frame
 *   Streaming   → heartbeat pulse (heart ↔ empty, 600ms)
 *   Error       → "ERR" static frame
 */

#include <Arduino_BMI270_BMM150.h>
#include <ArduinoBLE.h>
#include "Arduino_LED_Matrix.h"

// ── BLE ──────────────────────────────────────────────────────────────────────
BLEService romService("19b10000-e8f2-537e-4f6c-d104768a1214");
BLEStringCharacteristic chestAngleChar(
  "19b10001-e8f2-537e-4f6c-d104768a1214",
  BLERead | BLENotify,
  50
);

// ── LED Matrix ────────────────────────────────────────────────────────────────
ArduinoLEDMatrix matrix;

enum LedState { LED_ADVERTISING, LED_CONNECTED, LED_STREAMING, LED_ERROR };
LedState ledState       = LED_ADVERTISING;
bool     ledPulseOn     = false;
unsigned long lastLedUpdate = 0;
const unsigned long PULSE_INTERVAL = 600; // heartbeat timing ms

// "BLE" — displayed while waiting for phone to connect
byte frameBLE[8][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {1,1,0,0,1,0,0,1,1,1,0,0},
  {1,0,1,0,1,0,0,1,0,0,0,0},
  {1,1,0,0,1,0,0,1,1,0,0,0},
  {1,0,1,0,1,0,0,1,0,0,0,0},
  {1,1,0,0,1,1,1,1,1,1,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0}
};

// Checkmark — displayed on successful BLE connection (before first data)
byte frameCheck[8][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,1},
  {0,0,0,0,0,0,0,0,0,0,1,1},
  {0,0,0,0,0,0,0,0,0,1,1,0},
  {0,1,0,0,0,0,0,0,1,1,0,0},
  {0,1,1,0,0,0,0,1,1,0,0,0},
  {0,0,1,1,0,0,1,1,0,0,0,0},
  {0,0,0,1,1,1,1,0,0,0,0,0}
};

// Heart — pulsed while streaming IMU data
byte frameHeart[8][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,1,1,0,0,0,1,1,0,0,0,0},
  {1,1,1,1,0,1,1,1,1,0,0,0},
  {1,1,1,1,1,1,1,1,1,0,0,0},
  {0,1,1,1,1,1,1,1,0,0,0,0},
  {0,0,1,1,1,1,1,0,0,0,0,0},
  {0,0,0,1,1,1,0,0,0,0,0,0},
  {0,0,0,0,1,0,0,0,0,0,0,0}
};

// Empty — alternated with heart for the heartbeat pulse
byte frameEmpty[8][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0}
};

// "ERR" — displayed when IMU or BLE fails to initialise
byte frameERR[8][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {1,1,0,0,1,1,0,1,1,1,0,0},
  {1,0,1,0,1,0,1,0,1,0,0,0},
  {1,1,0,0,1,1,0,0,1,0,0,0},
  {1,0,1,0,1,0,1,0,1,0,0,0},
  {1,0,1,0,1,0,1,0,1,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0}
};

void setLedState(LedState state) {
  ledState     = state;
  ledPulseOn   = true;
  lastLedUpdate = 0; // force immediate redraw
}

// Non-blocking LED update — call every loop iteration
void updateLED() {
  unsigned long now = millis();
  if (ledState == LED_STREAMING) {
    if (now - lastLedUpdate >= PULSE_INTERVAL) {
      lastLedUpdate = now;
      ledPulseOn = !ledPulseOn;
      if (ledPulseOn) { matrix.renderBitmap(frameHeart, 8, 12); }
      else            { matrix.renderBitmap(frameEmpty, 8, 12); }
    }
  } else {
    // Static states — just re-render occasionally to keep display alive
    if (now - lastLedUpdate >= 100) {
      lastLedUpdate = now;
      switch (ledState) {
        case LED_ADVERTISING: matrix.renderBitmap(frameBLE,   8, 12); break;
        case LED_CONNECTED:   matrix.renderBitmap(frameCheck, 8, 12); break;
        case LED_ERROR:       matrix.renderBitmap(frameERR,   8, 12); break;
        default: break;
      }
    }
  }
}

// ── 9-Axis Sensors ────────────────────────────────────────────────────────────
float Ax, Ay, Az;
float Gx, Gy, Gz;
float Mx, My, Mz;

float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
const float BETA = 0.1f;

unsigned long lastSendTime = 0;
unsigned long lastTime     = 0;
const unsigned long SEND_INTERVAL_MS = 20;

bool wasConnected = false;
bool wasStreaming  = false; // true once we've sent first BLE data packet

void madgwickUpdate9Axis(float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float mx, float my, float mz, float dt);

// =============================================================================
void setup() {
  Serial.begin(9600);

  // Start LED matrix and run boot wipe animation
  matrix.begin();
  byte wipeFrame[8][12];
  memset(wipeFrame, 0, sizeof(wipeFrame));
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 12; col++) wipeFrame[row][col] = 1;
    matrix.renderBitmap(wipeFrame, 8, 12);
    delay(70); // 70ms × 8 rows = ~560ms total wipe
  }
  delay(400); // brief hold with all LEDs on

  if (!IMU.begin()) {
    setLedState(LED_ERROR);
    Serial.println("ERROR: IMU init failed!");
    while (1) { updateLED(); delay(10); }
  }
  Serial.println("IMU (Accel+Gyro+Mag) ready.");

  if (!BLE.begin()) {
    setLedState(LED_ERROR);
    Serial.println("ERROR: BLE init failed!");
    while (1) { updateLED(); delay(10); }
  }

  BLE.setLocalName("ElbowROM_Chest");
  BLE.setAdvertisedService(romService);
  romService.addCharacteristic(chestAngleChar);
  BLE.addService(romService);
  chestAngleChar.writeValue("0.00,0.00,0.00");
  BLE.advertise();

  setLedState(LED_ADVERTISING);
  Serial.println("Broadcasting BLE as 'ElbowROM_Chest'...");

  lastTime     = millis();
  lastSendTime = millis();
}

// =============================================================================
// Always run IMU + Madgwick so filter stays converged even when disconnected.
// On reconnect angles are immediately accurate — no convergence delay.
void loop() {
  BLE.poll();
  updateLED(); // non-blocking, must be called every iteration

  BLEDevice central = BLE.central();
  unsigned long now = millis();

  // Always update IMU + Madgwick at SEND_INTERVAL_MS rate, regardless of BLE state
  if (now - lastTime >= SEND_INTERVAL_MS) {
    IMU.readAcceleration(Ax, Ay, Az);
    IMU.readGyroscope(Gx, Gy, Gz);
    IMU.readMagneticField(Mx, My, Mz);

    float gx = Gx * PI / 180.0f;
    float gy = Gy * PI / 180.0f;
    float gz = Gz * PI / 180.0f;

    float dt = (now - lastTime) / 1000.0f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.02f;
    lastTime = now;

    // Z-axis fix: BMI270 reports +Az face-up (Z up), Madgwick NED needs Z down
    madgwickUpdate9Axis(gx, gy, gz, Ax, Ay, -Az, Mx, My, -Mz, dt);

    // Only send BLE data when a central is connected
    if (central && central.connected()) {
      float roll  = atan2(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * 180.0f / PI;
      float pitch = asin(constrain(2.0f*(q0*q2 - q3*q1), -1.0f, 1.0f))        * 180.0f / PI;
      float yaw   = atan2(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * 180.0f / PI;

      String data = String(yaw, 2) + "," + String(pitch, 2) + "," + String(roll, 2);
      chestAngleChar.writeValue(data);
      Serial.println(data);
      lastSendTime = now;

      // Switch LED to heartbeat once first data packet is sent
      if (!wasStreaming) {
        wasStreaming = true;
        setLedState(LED_STREAMING);
      }
    }
  }

  // Track connection state transitions (runs every loop, not rate-limited)
  if (central && central.connected()) {
    if (!wasConnected) {
      wasConnected = true;
      wasStreaming  = false;       // reset: will switch to STREAMING on first data
      setLedState(LED_CONNECTED); // show checkmark immediately on connect
      Serial.print("Connected: ");
      Serial.println(central.address());
    }
  } else {
    if (wasConnected) {
      wasConnected = false;
      wasStreaming  = false;
      setLedState(LED_ADVERTISING); // back to "BLE" frame
      Serial.println("Disconnected. Advertising again...");
      BLE.advertise();
    }
  }
}

// =============================================================================
// Full 9-Axis Madgwick Filter (with all safety guards)
// =============================================================================
void madgwickUpdate9Axis(float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float mx, float my, float mz, float dt) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float hx, hy;
  float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz, _2q0, _2q1, _2q2, _2q3, _2q0q2, _2q2q3;
  float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  // Compute feedback only if accelerometer measurement valid
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

    // Normalise accelerometer measurement
    recipNorm = 1.0f / sqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    // Normalise magnetometer measurement (guard against zero vector)
    float magNorm = sqrt(mx * mx + my * my + mz * mz);
    if (magNorm == 0.0f) return;
    recipNorm = 1.0f / magNorm;
    mx *= recipNorm; my *= recipNorm; mz *= recipNorm;

    // Auxiliary variables
    _2q0mx = 2.0f * q0 * mx; _2q0my = 2.0f * q0 * my; _2q0mz = 2.0f * q0 * mz;
    _2q1mx = 2.0f * q1 * mx;
    _2q0 = 2.0f * q0; _2q1 = 2.0f * q1; _2q2 = 2.0f * q2; _2q3 = 2.0f * q3;
    _2q0q2 = 2.0f * q0 * q2; _2q2q3 = 2.0f * q2 * q3;
    q0q0 = q0*q0; q0q1 = q0*q1; q0q2 = q0*q2; q0q3 = q0*q3;
    q1q1 = q1*q1; q1q2 = q1*q2; q1q3 = q1*q3;
    q2q2 = q2*q2; q2q3 = q2*q3; q3q3 = q3*q3;

    // Reference direction of Earth's magnetic field
    hx = mx*q0q0 - _2q0my*q3 + _2q0mz*q2 + mx*q1q1 + _2q1*my*q2 + _2q1*mz*q3 - mx*q2q2 - mx*q3q3;
    hy = _2q0mx*q3 + my*q0q0 - _2q0mz*q1 + _2q1mx*q2 - my*q1q1 + my*q2q2 + _2q2*mz*q3 - my*q3q3;
    _2bx = sqrt(hx*hx + hy*hy);
    _2bz = -_2q0mx*q2 + _2q0my*q1 + mz*q0q0 + _2q1mx*q3 - mz*q1q1 + _2q2*my*q3 - mz*q2q2 + mz*q3q3;
    _4bx = 2.0f * _2bx; _4bz = 2.0f * _2bz;

    // Gradient descent corrective step
    s0 = -_2q2*(2.0f*q1q3 - _2q0q2 - ax) + _2q1*(2.0f*q0q1 + _2q2q3 - ay) - _2bz*q2*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx) + (-_2bx*q3 + _2bz*q1)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my) + _2bx*q2*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
    s1 = _2q3*(2.0f*q1q3 - _2q0q2 - ax) + _2q0*(2.0f*q0q1 + _2q2q3 - ay) - 4.0f*q1*(1.0f - 2.0f*q1q1 - 2.0f*q2q2 - az) + _2bz*q3*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx) + (_2bx*q2 + _2bz*q0)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my) + (_2bx*q3 - _4bz*q1)*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
    s2 = -_2q0*(2.0f*q1q3 - _2q0q2 - ax) + _2q3*(2.0f*q0q1 + _2q2q3 - ay) - 4.0f*q2*(1.0f - 2.0f*q1q1 - 2.0f*q2q2 - az) + (-_4bx*q2 - _2bz*q0)*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx) + (_2bx*q1 + _2bz*q3)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my) + (_2bx*q0 - _4bz*q2)*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
    s3 = _2q1*(2.0f*q1q3 - _2q0q2 - ax) + _2q2*(2.0f*q0q1 + _2q2q3 - ay) + (-_4bx*q3 + _2bz*q1)*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx) + (-_2bx*q0 + _2bz*q2)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my) + _2bx*q1*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);

    // Guard against degenerate step vector
    float stepNorm = sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
    if (stepNorm > 0.0f) {
      recipNorm = 1.0f / stepNorm;
      s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;
      qDot1 -= BETA * s0; qDot2 -= BETA * s1;
      qDot3 -= BETA * s2; qDot4 -= BETA * s3;
    }
  }

  // Integrate rate of change of quaternion
  q0 += qDot1 * dt; q1 += qDot2 * dt;
  q2 += qDot3 * dt; q3 += qDot4 * dt;

  // Normalise quaternion (reset to identity if norm is zero)
  float qNorm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  if (qNorm == 0.0f) { q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f; return; }
  recipNorm = 1.0f / qNorm;
  q0 *= recipNorm; q1 *= recipNorm;
  q2 *= recipNorm; q3 *= recipNorm;
}
