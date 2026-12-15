#include <Wire.h>
#include <VL53L0X.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <math.h>

// ============================================================================
// IRONSHIFT — ESP32-C3 SuperMini Sensor Fusion (VL53L0X V2 + MPU6050 + DRV8833)
// ============================================================================

// Wi-Fi & Firebase Realtime Database Configuration
const char* WIFI_SSID     = "Robot";
const char* WIFI_PASSWORD = "robot123";
const char* FIREBASE_URL  = "https://ironshift-a5028-default-rtdb.asia-southeast1.firebasedatabase.app";

// DRV8833 Motor Driver Pins (SLEEP tied to 3V3, VM to 5V battery, GND common)
#define MOTOR_IN1 4
#define MOTOR_IN2 5

// Shared I2C Bus Pins for VL53L0X V2 (0x29) & MPU6050 (0x68)
#define I2C_SDA   6
#define I2C_SCL   7
#define MPU_ADDR  0x68

// ToF Distance Calibration & Thresholds (in millimeters)
const int TOF_OFFSET_MM              = 45;     // Subtract constant 45mm positive board offset
const uint16_t TOF_SETTLED_MAX_MM    = 30;     // Plate settled when ToF < 3.0 cm (30mm)
const uint16_t REP_LOW_MAX_MM        = 100;    // Rep start/bottom zone: < 10.0 cm (100mm)
const uint16_t REP_HIGH_MIN_MM       = 250;    // Rep peak/top zone: >= 25.0 cm (250mm)
const uint8_t REPS_PER_PIN_TOGGLE    = 5;      // 5 reps per stage (3 stages = 15 reps total)
const uint8_t TOTAL_SET_REPS         = 15;     // Complete 15-rep set target
const float DEFAULT_LOAD_KG          = 25.0f;  // Selected stack load (kg) for power estimation

// MPU6050 Settled Reference Thresholds (from your straight & settled pin output)
const float SETTLED_PITCH_TARGET     = -88.20f;
const float SETTLED_PITCH_TOLERANCE  = 4.50f;  // Accept -83.7 deg to -92.7 deg
const float SETTLED_AX_TARGET        = 1.01f;
const float SETTLED_AX_TOLERANCE     = 0.08f;  // Accept +0.93g to +1.09g
const float SETTLED_DYN_ACCEL_MAX    = 0.04f;  // ||A| - 1.0g| <= 0.04g (no plate bounce)
const float SETTLED_GYRO_MAX_DPS     = 8.00f;  // Angular velocity <= 8 deg/s (not tilting)
const unsigned long SETTLED_HOLD_MS  = 350;    // Both ToF & MPU settled continuously for 350ms

// Motor Actuation Safety Timing
const unsigned long MOTOR_PULSE_MS   = 1500;   // Fire insert/remove motor for 1.5 seconds

// Calibrated MPU6050 Offsets
const float axOffset = -194.10f;
const float ayOffset = -562.16f;
const float azOffset = -284.41f;
const float gxOffset = 1448.39f;
const float gyOffset = -779.64f;
const float gzOffset = -88.53f;

enum MotorAction {
  ACTION_NONE,
  ACTION_INSERT,
  ACTION_REMOVE
};

enum RepPhase {
  WAITING_LOW,
  CONCENTRIC_LIFT,
  ECCENTRIC_LOWER
};

struct RepVbtMetrics {
  float meanConcentricVelMs;
  float peakConcentricVelMs;
  float eccentricVelMs;
  uint16_t romMm;
  float repDurationSec;
  float estimatedPowerW;
};

VL53L0X tofSensor;

// State Machine Variables
MotorAction pendingPinAction    = ACTION_REMOVE; // Step 0: Initial boot REMOVE once settled
MotorAction lastCompletedAction = ACTION_NONE;
MotorAction activeMotorAction   = ACTION_NONE;
unsigned long motorStartTime    = 0;

uint8_t sequenceStage           = 0;
// Stage 0: Boot -> Initial REMOVE when settled
// Stage 1: Count 5 reps (1..5)   -> INSERT when settled
// Stage 2: Count 5 reps (6..10)  -> REMOVE when settled
// Stage 3: Count 5 reps (11..15) -> INSERT when settled, then final REMOVE

RepPhase repPhase               = WAITING_LOW;
uint16_t stageReps              = 0;
uint16_t totalSetReps           = 0;
uint16_t completedSetNumber     = 0;
bool setSummaryPrinted          = false;
bool finalRemoveArmed           = false;

// Per-Rep VBT Tracking Variables
RepVbtMetrics repHistory[30];
uint16_t repHistoryCount        = 0;
uint16_t repMinMm               = 999;
uint16_t repMaxMm               = 0;
unsigned long repStartMs        = 0;
unsigned long repPeakMs         = 0;
uint16_t prevSampleMm           = 0;
unsigned long prevSampleMs      = 0;
float currentRepPeakVelMs       = 0.0f;

// Sensor Fusion & Telemetry Variables
uint16_t tofS0 = 0, tofS1 = 0, tofS2 = 0;
uint16_t latestTofMm            = 999;
float roll = 0.0f, pitch = 0.0f;
float latestAxG = 0.0f, latestDynG = 1.0f, latestGyroMag = 0.0f;
bool mpuIsSettled               = false;
bool fusedPlateSettled          = false;
unsigned long settledSinceMs    = 0;

unsigned long prevMicros        = 0;
unsigned long lastTofPollMs     = 0;
unsigned long lastPrintMs       = 0;
unsigned long lastHeartbeatMs   = 0;
bool urgentStatusSync           = false;
const unsigned long HEARTBEAT_INTERVAL_MS = 1000; // Heartbeat every 1.0s

WiFiClientSecure fbStatusClient;
HTTPClient fbStatusHttp;
bool fbStatusClientReady        = false;

// ----------------------------------------------------------------------------
// Helper: 3-sample median filter for ToF spike rejection
// ----------------------------------------------------------------------------
uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// ----------------------------------------------------------------------------
// DRV8833 Motor Helpers
// ----------------------------------------------------------------------------
void stopMotor() {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  if (activeMotorAction != ACTION_NONE) {
    MotorAction finished = activeMotorAction;
    lastCompletedAction = finished;
    Serial.printf("[MOTOR] %s finished (1.5s).\n",
                  finished == ACTION_INSERT ? "INSERT" : "REMOVE");

    // After Stage 3 INSERT completes, automatically trigger the final safety REMOVE
    if (finished == ACTION_INSERT && finalRemoveArmed) {
      finalRemoveArmed = false;
      pendingPinAction = ACTION_REMOVE;
      Serial.println("[SEQUENCE] Stage 3 INSERT done -> Final REMOVE armed!");
    }
    urgentStatusSync = true;
  }
  activeMotorAction = ACTION_NONE;
}

// ----------------------------------------------------------------------------
// Upload Complete VBT Set Report to Firebase (/workouts.json)
// ----------------------------------------------------------------------------
void uploadVbtReportToFirebase(
  uint16_t setNum,
  float meanVelMs,
  float peakVelMs,
  float eccVelMs,
  float velLossPct,
  float avgRomMm,
  uint16_t repCount,
  float avgDurSec,
  float avgPowerW,
  float tutSec,
  const char* fatigueLabel
) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[FIREBASE] Wi-Fi not connected. Skipping cloud upload.");
    return;
  }

  WiFiClientSecure client;
  client.setInsecure(); // Skip root CA verification for Firebase RTDB HTTPS

  HTTPClient http;
  String endpoint = String(FIREBASE_URL) + "/workouts.json";

  if (!http.begin(client, endpoint)) {
    Serial.println("[FIREBASE] Failed to initialize HTTPS connection.");
    return;
  }

  http.addHeader("Content-Type", "application/json");

  String quality = "PERFECT";
  if (avgRomMm < 240.0f) quality = "MEDIUM";
  else if (avgRomMm < 290.0f) quality = "GOOD";

  // Build JSON payload matching both VBT report fields and web app /workouts schema
  String jsonPayload = "{";
  jsonPayload += "\"setNumber\":" + String(setNum) + ",";
  jsonPayload += "\"setsCount\":1,";
  jsonPayload += "\"machine\":\"Pec Deck\",";
  jsonPayload += "\"weightKg\":" + String(DEFAULT_LOAD_KG, 1) + ",";
  jsonPayload += "\"reps\":" + String(repCount) + ",";
  jsonPayload += "\"meanVelocityMs\":" + String(meanVelMs, 2) + ",";
  jsonPayload += "\"peakVelocityMs\":" + String(peakVelMs, 2) + ",";
  jsonPayload += "\"eccentricVelocityMs\":" + String(eccVelMs, 2) + ",";
  jsonPayload += "\"velocityLossPct\":" + String(velLossPct, 0) + ",";
  jsonPayload += "\"avgRomMm\":" + String(avgRomMm, 0) + ",";
  jsonPayload += "\"avgRepDurationSec\":" + String(avgDurSec, 2) + ",";
  jsonPayload += "\"estimatedPowerW\":" + String(avgPowerW, 0) + ",";
  jsonPayload += "\"timeUnderTensionSec\":" + String(tutSec, 1) + ",";
  jsonPayload += "\"fatigueIndicator\":\"" + String(fatigueLabel) + "\",";
  jsonPayload += "\"quality\":\"" + quality + "\",";
  jsonPayload += "\"source\":\"esp32\",";
  jsonPayload += "\"uptimeMs\":" + String(millis());
  jsonPayload += "}";

  Serial.println("[FIREBASE] Uploading VBT report to /workouts.json...");
  int httpCode = http.POST(jsonPayload);

  if (httpCode > 0) {
    String response = http.getString();
    Serial.printf("[FIREBASE] Upload success (HTTP %d): %s\n", httpCode, response.c_str());
  } else {
    Serial.printf("[FIREBASE] Upload failed: %s\n", http.errorToString(httpCode).c_str());
  }

  http.end();
}

// ----------------------------------------------------------------------------
// Send Real-Time Device Heartbeat to Firebase (/deviceStatus.json)
// Uses persistent TLS connection for ~1s responsive updates
// ----------------------------------------------------------------------------
void sendDeviceHeartbeat() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (!fbStatusClientReady) {
    fbStatusClient.setInsecure();
    fbStatusHttp.setReuse(true);
    fbStatusHttp.setTimeout(1200);
    String endpoint = String(FIREBASE_URL) + "/deviceStatus.json";
    if (!fbStatusHttp.begin(fbStatusClient, endpoint)) return;
    fbStatusClientReady = true;
  }

  const char* taskQueueStr = (pendingPinAction == ACTION_INSERT) ? "Insert Pin on Settlement" :
                             (pendingPinAction == ACTION_REMOVE) ? "Remove Pin on Settlement" :
                             "Counting Reps";

  const char* pinStatusStr = (activeMotorAction == ACTION_INSERT) ? "INSERTING..." :
                             (activeMotorAction == ACTION_REMOVE) ? "REMOVING..." :
                             (lastCompletedAction == ACTION_INSERT) ? "INSERTED" : "REMOVED";

  fbStatusHttp.addHeader("Content-Type", "application/json");
  String payload = "{";
  payload += "\"online\":true,";
  payload += "\"uptimeMs\":" + String(millis()) + ",";
  payload += "\"stage\":" + String(sequenceStage) + ",";
  payload += "\"reps\":" + String(totalSetReps) + ",";
  payload += "\"targetReps\":" + String(TOTAL_SET_REPS) + ",";
  payload += "\"taskQueue\":\"" + String(taskQueueStr) + "\",";
  payload += "\"pinStatus\":\"" + String(pinStatusStr) + "\",";
  payload += "\"lastSeenServer\":{\".sv\":\"timestamp\"}";
  payload += "}";

  int code = fbStatusHttp.PUT(payload);
  if (code <= 0) {
    fbStatusHttp.end();
    fbStatusClientReady = false;
  }
}

void printVbtSetSummary() {
  if (repHistoryCount == 0) return;

  completedSetNumber++;

  float sumMeanVel   = 0.0f;
  float maxPeakVel   = 0.0f;
  float sumEccVel    = 0.0f;
  float sumRomMm     = 0.0f;
  float sumDurSec    = 0.0f;
  float sumPowerW    = 0.0f;

  for (uint16_t i = 0; i < repHistoryCount; i++) {
    sumMeanVel += repHistory[i].meanConcentricVelMs;
    if (repHistory[i].peakConcentricVelMs > maxPeakVel) {
      maxPeakVel = repHistory[i].peakConcentricVelMs;
    }
    sumEccVel  += repHistory[i].eccentricVelMs;
    sumRomMm   += repHistory[i].romMm;
    sumDurSec  += repHistory[i].repDurationSec;
    sumPowerW  += repHistory[i].estimatedPowerW;
  }

  float avgMeanVel = sumMeanVel / repHistoryCount;
  float avgEccVel  = sumEccVel / repHistoryCount;
  float avgRomMm   = sumRomMm / repHistoryCount;
  float avgDurSec  = sumDurSec / repHistoryCount;
  float avgPowerW  = sumPowerW / repHistoryCount;

  // Velocity loss: compare average of first 3 reps vs last 3 reps
  uint16_t window = (repHistoryCount >= 3) ? 3 : 1;
  float firstVel = 0.0f, lastVel = 0.0f;
  for (uint16_t i = 0; i < window; i++) {
    firstVel += repHistory[i].meanConcentricVelMs;
    lastVel  += repHistory[repHistoryCount - 1 - i].meanConcentricVelMs;
  }
  firstVel /= window;
  lastVel  /= window;

  float velLossPct = 0.0f;
  if (firstVel > 0.01f && firstVel > lastVel) {
    velLossPct = ((firstVel - lastVel) / firstVel) * 100.0f;
  }

  const char* fatigueLabel = "Low fatigue (Optimal)";
  if (velLossPct >= 20.0f) {
    fatigueLabel = "Performance declining";
  } else if (velLossPct >= 10.0f) {
    fatigueLabel = "Moderate fatigue";
  }

  Serial.println("\n===================================================================");
  Serial.println("2. VBT PROCESSING OUTPUT (15-REP SET COMPLETE)");
  Serial.println("-------------------------------------------------------------------");
  Serial.printf("Mean Velocity (Average speed)   : %.2f m/s\n", avgMeanVel);
  Serial.printf("Peak Velocity (Maximum speed)   : %.2f m/s\n", maxPeakVel);
  Serial.printf("Eccentric Velocity (Lowering)   : %.2f m/s\n", avgEccVel);
  Serial.printf("Velocity Loss                   : %.0f%%\n", velLossPct);
  Serial.printf("Range of Motion (ROM)           : %.0f mm\n", avgRomMm);
  Serial.printf("Repetition Count                : %u reps\n", repHistoryCount);
  Serial.printf("Rep Duration                    : %.2f sec\n", avgDurSec);
  Serial.printf("Estimated Power                 : %.0f W\n", avgPowerW);
  Serial.printf("Time Under Tension (Estimated)  : %.1f sec\n", sumDurSec);
  Serial.printf("Fatigue Indicator               : %s\n", fatigueLabel);
  Serial.println("===================================================================\n");

  // Push complete VBT report to Firebase Realtime Database
  uploadVbtReportToFirebase(
    completedSetNumber,
    avgMeanVel,
    maxPeakVel,
    avgEccVel,
    velLossPct,
    avgRomMm,
    repHistoryCount,
    avgDurSec,
    avgPowerW,
    sumDurSec,
    fatigueLabel
  );
}

void triggerMotorAction(MotorAction action) {
  if (action == ACTION_NONE) return;
  activeMotorAction = action;
  pendingPinAction  = ACTION_NONE;
  motorStartTime    = millis();

  if (action == ACTION_INSERT) {
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
    Serial.printf("[MOTOR] Stage %u settled (%u reps) -> INSERTING PIN (1.5s)...\n",
                  sequenceStage, stageReps);
  } else if (action == ACTION_REMOVE) {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
    Serial.printf("[MOTOR] Stage %u settled (%u reps) -> REMOVING PIN (1.5s)...\n",
                  sequenceStage, stageReps);
  }

  // Advance sequence stage after each pin operation
  if (sequenceStage == 0) {
    sequenceStage = 1; // Ready for Reps 1..5 -> INSERT
  } else if (sequenceStage == 1 && action == ACTION_INSERT) {
    sequenceStage = 2; // Ready for Reps 6..10 -> REMOVE
  } else if (sequenceStage == 2 && action == ACTION_REMOVE) {
    sequenceStage = 3; // Ready for Reps 11..15 -> INSERT + final REMOVE
  } else if (sequenceStage == 3 && action == ACTION_INSERT) {
    finalRemoveArmed = true;
    sequenceStage = 4; // Final REMOVE follows automatically
  }

  stageReps = 0;
  repPhase  = WAITING_LOW;
  urgentStatusSync = true;
}

// ----------------------------------------------------------------------------
// MPU6050 Initialization & I2C Read
// ----------------------------------------------------------------------------
void initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00); // +/- 2g
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00); // +/- 250 deg/s
  Wire.endTransmission();
}

bool readMPU6050(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  Wire.requestFrom(MPU_ADDR, 14, true);
  if (Wire.available() != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read();
  Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

// ----------------------------------------------------------------------------
// Update MPU6050 Orientation & Acceleration Settlement
// ----------------------------------------------------------------------------
void updateMpuSettlement() {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readMPU6050(ax, ay, az, gx, gy, gz)) return;

  unsigned long nowMicros = micros();
  float dt = (nowMicros - prevMicros) / 1000000.0f;
  prevMicros = nowMicros;
  if (dt <= 0.0f || dt > 0.1f) return;

  float accX = ax - axOffset;
  float accY = ay - ayOffset;
  float accZ = az - azOffset;

  latestAxG = accX / 16384.0f;
  float ayG = accY / 16384.0f;
  float azG = accZ / 16384.0f;

  float accelMagG = sqrtf(latestAxG * latestAxG + ayG * ayG + azG * azG);
  latestDynG = fabsf(accelMagG - 1.0f);

  float gyroX = (gx - gxOffset) / 131.0f;
  float gyroY = (gy - gyOffset) / 131.0f;
  float gyroZ = (gz - gzOffset) / 131.0f;
  latestGyroMag = sqrtf(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ);

  float accRoll  = atan2f(accY, accZ) * 180.0f / PI;
  float accPitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ)) * 180.0f / PI;

  const float alpha = 0.98f;
  roll  = alpha * (roll  + gyroX * dt) + (1.0f - alpha) * accRoll;
  pitch = alpha * (pitch + gyroY * dt) + (1.0f - alpha) * accPitch;

  bool pitchOk = fabsf(pitch - SETTLED_PITCH_TARGET) <= SETTLED_PITCH_TOLERANCE;
  bool axOk    = fabsf(latestAxG - SETTLED_AX_TARGET) <= SETTLED_AX_TOLERANCE;
  bool dynOk   = latestDynG <= SETTLED_DYN_ACCEL_MAX;
  bool gyroOk  = latestGyroMag <= SETTLED_GYRO_MAX_DPS;

  mpuIsSettled = (pitchOk && axOk && dynOk && gyroOk);
}

// ----------------------------------------------------------------------------
// Read VL53L0X V2 & Count Consecutive Reps (<10cm -> >=25cm -> keeps counting)
// ----------------------------------------------------------------------------
uint16_t readCalibratedTofMm() {
  uint16_t rawMm = tofSensor.readRangeContinuousMillimeters();
  if (tofSensor.timeoutOccurred()) return latestTofMm;

  tofS0 = tofS1;
  tofS1 = tofS2;
  tofS2 = rawMm;
  uint16_t filteredMm = (tofS0 == 0) ? rawMm : median3(tofS0, tofS1, tofS2);

  int calibrated = (int)filteredMm - TOF_OFFSET_MM;
  if (calibrated < 0) calibrated = 0;
  latestTofMm = (uint16_t)calibrated;
  return latestTofMm;
}

void updateRepCounterFromTof(uint16_t distMm) {
  if (activeMotorAction != ACTION_NONE) return;
  unsigned long now = millis();

  if (repPhase == WAITING_LOW) {
    if (distMm < REP_LOW_MAX_MM) {
      repPhase            = CONCENTRIC_LIFT;
      repStartMs          = now;
      repPeakMs           = now;
      repMinMm            = distMm;
      repMaxMm            = distMm;
      prevSampleMm        = distMm;
      prevSampleMs        = now;
      currentRepPeakVelMs = 0.0f;
    }
  } else if (repPhase == CONCENTRIC_LIFT) {
    if (distMm < repMinMm) repMinMm = distMm;

    // Instantaneous upward speed (m/s)
    if (now > prevSampleMs && distMm > prevSampleMm) {
      float dtSec = (now - prevSampleMs) / 1000.0f;
      float instVelMs = ((distMm - prevSampleMm) / 1000.0f) / dtSec;
      if (instVelMs > currentRepPeakVelMs && instVelMs < 4.0f) {
        currentRepPeakVelMs = instVelMs;
      }
    }

    if (distMm >= repMaxMm) {
      repMaxMm  = distMm;
      repPeakMs = now;
    }

    // Reached top threshold (>= 25cm) and began descending -> switch to eccentric lowering phase
    if (repMaxMm >= REP_HIGH_MIN_MM && distMm + 15 < repMaxMm) {
      repPhase = ECCENTRIC_LOWER;
    }
  } else if (repPhase == ECCENTRIC_LOWER) {
    // Completed full concentric + eccentric cycle once plate returns below 10cm
    if (distMm < REP_LOW_MAX_MM) {
      uint16_t romMm = (repMaxMm > repMinMm) ? (repMaxMm - repMinMm) : 0;
      float conSec   = max(0.15f, (repPeakMs - repStartMs) / 1000.0f);
      float eccSec   = max(0.15f, (now - repPeakMs) / 1000.0f);
      float totSec   = conSec + eccSec;

      float romMeters = romMm / 1000.0f;
      float meanVelMs = romMeters / conSec;
      float eccVelMs  = romMeters / eccSec;
      float peakVelMs = max(currentRepPeakVelMs, meanVelMs * 1.35f);

      // Mechanical power P = F * v = (m * (g + a_dyn)) * v_mean
      float forceN    = DEFAULT_LOAD_KG * (9.81f + latestDynG * 9.81f);
      float powerW    = forceN * meanVelMs;

      stageReps++;
      totalSetReps++;

      if (repHistoryCount < 30) {
        repHistory[repHistoryCount++] = {
          meanVelMs,
          peakVelMs,
          eccVelMs,
          romMm,
          totSec,
          powerW
        };
      }

      Serial.printf("[REP %u/%u | Stage %u] ROM: %umm | MeanV: %.2fm/s | PeakV: %.2fm/s | EccV: %.2fm/s | Dur: %.2fs | Pwr: %.0fW\n",
                    totalSetReps, TOTAL_SET_REPS, sequenceStage,
                    romMm, meanVelMs, peakVelMs, eccVelMs, totSec, powerW);

      // Arm alternating pin operation every 5 reps (Stage 1: INSERT, Stage 2: REMOVE, Stage 3: INSERT)
      if (stageReps >= REPS_PER_PIN_TOGGLE && pendingPinAction == ACTION_NONE) {
        if (sequenceStage == 1 || sequenceStage == 3) {
          pendingPinAction = ACTION_INSERT;
          Serial.printf("[ARMED] Stage %u reached %u reps -> INSERT armed (fires on settlement).\n",
                        sequenceStage, stageReps);
        } else if (sequenceStage == 2) {
          pendingPinAction = ACTION_REMOVE;
          Serial.printf("[ARMED] Stage %u reached %u reps -> REMOVE armed (fires on settlement).\n",
                        sequenceStage, stageReps);
        }
      }

      // Print full VBT set summary once 15 reps are completed
      if (totalSetReps >= TOTAL_SET_REPS && !setSummaryPrinted) {
        setSummaryPrinted = true;
        printVbtSetSummary();
      }

      urgentStatusSync = true;
      repPhase = WAITING_LOW;
    }
  }

  prevSampleMm = distMm;
  prevSampleMs = now;
}

// ----------------------------------------------------------------------------
// Sensor Fusion Settlement Gate (ToF < 3cm AND MPU Settled)
// ----------------------------------------------------------------------------
void evaluateFusedPlateSettlement() {
  bool tofSettled = (latestTofMm < TOF_SETTLED_MAX_MM);
  bool bothSettledNow = (tofSettled && mpuIsSettled);

  if (bothSettledNow) {
    if (settledSinceMs == 0) {
      settledSinceMs = millis();
    } else if (millis() - settledSinceMs >= SETTLED_HOLD_MS) {
      fusedPlateSettled = true;
    }
  } else {
    settledSinceMs = 0;
    fusedPlateSettled = false;
  }

  // Trigger armed pin action the instant plate settles
  if (fusedPlateSettled && activeMotorAction == ACTION_NONE && pendingPinAction != ACTION_NONE) {
    triggerMotorAction(pendingPinAction);
  }
}

// ----------------------------------------------------------------------------
// Setup
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  stopMotor();

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  initMPU6050();
  int16_t ax, ay, az, gx, gy, gz;
  if (readMPU6050(ax, ay, az, gx, gy, gz)) {
    float x = ax - axOffset;
    float y = ay - ayOffset;
    float z = az - azOffset;
    roll  = atan2f(y, z) * 180.0f / PI;
    pitch = atan2f(-x, sqrtf(y * y + z * z)) * 180.0f / PI;
  }
  prevMicros = micros();

  tofSensor.setTimeout(500);
  if (!tofSensor.init()) {
    Serial.println("[ERROR] VL53L0X V2 not detected on SDA=6, SCL=7!");
    while (1) delay(1000);
  }
  tofSensor.setMeasurementTimingBudget(50000);
  tofSensor.startContinuous(100);

  // Connect to Wi-Fi for Firebase VBT Report Uploads
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WIFI] Connecting to ");
  Serial.print(WIFI_SSID);
  unsigned long wifiWaitStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiWaitStart < 12000) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WIFI] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
    sendDeviceHeartbeat();
    lastHeartbeatMs = millis();
  } else {
    Serial.println("\n[WIFI] Connection timed out — continuing offline.");
  }

  Serial.println("===================================================================");
  Serial.println("IRONSHIFT Ready: ToF (<3cm) + MPU6050 Fused Settlement & Rep Logic");
  Serial.println("Boot state: REMOVE armed -> fires immediately once plate settles.");
  Serial.println("===================================================================");
}

// ----------------------------------------------------------------------------
// Main Loop
// ----------------------------------------------------------------------------
void loop() {
  unsigned long now = millis();

  // 1. Enforce 1.5s motor safety cutoff
  if (activeMotorAction != ACTION_NONE && (now - motorStartTime >= MOTOR_PULSE_MS)) {
    stopMotor();
  }

  // 2. High-rate MPU6050 complementary filter & stability check (~100 Hz)
  updateMpuSettlement();

  // 3. Poll VL53L0X V2 every 100ms for rep counting & ToF settlement
  if (now - lastTofPollMs >= 100) {
    lastTofPollMs = now;
    uint16_t distMm = readCalibratedTofMm();
    updateRepCounterFromTof(distMm);
  }

  // 4. Fuse ToF (<3cm) + MPU6050 settlement and execute armed INSERT/REMOVE
  evaluateFusedPlateSettlement();

  // 5. Send real-time online heartbeat to Firebase every 1 second (or immediately on state change)
  if (urgentStatusSync || (now - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS)) {
    urgentStatusSync = false;
    lastHeartbeatMs = now;
    sendDeviceHeartbeat();
  }

  // 6. Telemetry readout every 250ms
  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    const char* armedStr = (pendingPinAction == ACTION_INSERT) ? "INSERT" :
                           (pendingPinAction == ACTION_REMOVE) ? "REMOVE" : "NONE";
    Serial.printf("ToF: %4.1fcm (<3cm:%s) | Pitch: %6.2f deg | Ax: %+5.2fg | Dyn: %4.2fg | MPU:%s | Fused:%s | Stage:%u Reps:%u/%u (Armed:%s)\n",
                  latestTofMm / 10.0f,
                  (latestTofMm < TOF_SETTLED_MAX_MM) ? "YES" : "NO",
                  pitch,
                  latestAxG,
                  latestDynG,
                  mpuIsSettled ? "YES" : "NO",
                  fusedPlateSettled ? "SETTLED" : "MOVING",
                  sequenceStage,
                  totalSetReps,
                  TOTAL_SET_REPS,
                  armedStr);
  }

  delay(10);
}
