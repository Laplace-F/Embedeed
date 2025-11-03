/*
  Smart Safety Helmet - Complete sketch (ESP32)
  Features:
   - MPU6050 reading (I2C) with calibration offsets applied on device
   - Fall detection (freefall + impact / threshold)
   - Ublox NEO-6M GPS reading via Serial2 (GPIO16 RX2, GPIO17 TX2) using TinyGPS++
   - Piezo active buzzer (digital on/off)
   - Push button: long hold >= 3000ms sets SOS ON (buzzer ON), short press while buzzer ON -> SOS OFF
   - Serial Monitor outputs: MPU raw/converted, GPS NMEA/parsed, notifications (SOS, FALL, BUTTON)
*/

#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050.h"
#include <TinyGPS++.h>

// -------------------- PIN DEFINITIONS --------------------
const int PIN_SDA = 21;           // I2C SDA (MPU6050)
const int PIN_SCL = 22;           // I2C SCL (MPU6050)
const int PIN_BUZZER = 25;        // Active piezo buzzer (digital output)
const int PIN_BUTTON = 13;        // SOS button (use INPUT_PULLUP)
const int GPS_RX_PIN = 16;        // GPS TX -> ESP32 RX2
const int GPS_TX_PIN = 17;        // GPS RX <- ESP32 TX2

// -------------------- MPU6050 --------------------
MPU6050 mpu(0x68);
int16_t ax, ay, az, gx, gy, gz;

// Use the offsets you obtained from calibration (apply on device)
const int16_t OFFSET_XA = -4775;
const int16_t OFFSET_YA = -1791;
const int16_t OFFSET_ZA = 1205;
const int16_t OFFSET_XG = 102;
const int16_t OFFSET_YG = -34;
const int16_t OFFSET_ZG = 34;

// MPU scales
const float ACCEL_SCALE = 16384.0; // LSB per g for ±2g
const float GYRO_SCALE  = 131.0;   // LSB per °/s for ±250 °/s

// -------------------- GPS --------------------
TinyGPSPlus gps;
HardwareSerial SerialGPS(2); // use UART2

// -------------------- Fall detection parameters --------------------
// Using simple two-stage logic: detect free-fall (low accel) then impact (high accel)
const float FREEFALL_THRESHOLD_G = 0.9;   // below this g => potential freefall
const unsigned long FREEFALL_MIN_MS = 80; // must be below threshold at least this ms
const float IMPACT_THRESHOLD_G = 1.5;     // above this g => impact
const unsigned long IMPACT_WINDOW_MS = 1200; // time window after freefall to see impact

// A "hard fall" direct impact threshold (backup)
const float HARD_IMPACT_G = 2.0;

// State vars
bool inFreefall = false;
unsigned long freefallStartMs = 0;
bool sosActive = false;
bool buzzerOn = false;

// -------------------- Button handling --------------------
unsigned long buttonDownMs = 0;
bool buttonPressedState = false;
const unsigned long LONG_PRESS_MS = 3000; // 3 seconds
const unsigned long DEBOUNCE_MS = 50;

// For debouncing
unsigned long lastButtonChangeMs = 0;
int lastButtonRead = HIGH;

// -------------------- Timers for prints --------------------
unsigned long lastMPUPrint = 0;
const unsigned long MPU_PRINT_INTERVAL_MS = 200; // print MPU data every 200ms


unsigned long lastGPSPrint = 0;
const unsigned long GPS_PRINT_INTERVAL_MS = 1000; // print GPS summary every 1s

// -------------------- Setup --------------------
void setup() {
  // Serial monitors
  Serial.begin(115200);
  delay(200);
  Serial.println(F("Smart Safety Helmet - Starting..."));

  // Initialize I2C & MPU
  Wire.begin(PIN_SDA, PIN_SCL);
  // TWBR = 12; // set I2C clock (optional) ~400kHz; on ESP32 not strictly needed
  mpu.initialize();

  // apply offsets to MPU (set into device registers)
  mpu.setXAccelOffset(OFFSET_XA);
  mpu.setYAccelOffset(OFFSET_YA);
  mpu.setZAccelOffset(OFFSET_ZA);
  mpu.setXGyroOffset(OFFSET_XG);
  mpu.setYGyroOffset(OFFSET_YG);
  mpu.setZGyroOffset(OFFSET_ZG);

  Serial.println(F("MPU6050 initialized and offsets applied."));

  // Verify MPU
  if (!mpu.testConnection()) {
    Serial.println(F("MPU-6050 connection FAILED. Check wiring."));
    // Proceeding but readings won't be valid
  } else {
    Serial.println(F("MPU-6050 OK."));
  }

  // Initialize GPS serial
  SerialGPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println(F("GPS UART2 initialized (9600 baud)."));

  // Pins
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(PIN_BUTTON, INPUT_PULLUP); // button connects to GND when pressed

  Serial.println(F("Setup complete."));
  Serial.println(F("-----------------------------------------------"));
}

// -------------------- Helpers --------------------
float accelMagnitudeG(int16_t ax, int16_t ay, int16_t az) {
  // Convert raw accel to g and compute vector magnitude
  float xg = (float)ax / ACCEL_SCALE;
  float yg = (float)ay / ACCEL_SCALE;
  float zg = (float)az / ACCEL_SCALE;
  return sqrt(xg*xg + yg*yg + zg*zg);
}

void setBuzzer(bool on) {
  buzzerOn = on;
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// -------------------- Fall detection logic (call each loop) --------------------
void processFallDetection(int16_t ax, int16_t ay, int16_t az) {
  float mag = accelMagnitudeG(ax, ay, az);
  unsigned long now = millis();

  // Simple immediate hard-impact trigger
  if (mag >= HARD_IMPACT_G) {
    Serial.printf("HARD IMPACT detected! mag=%.2f g\n", mag);
    if (!sosActive) {
      sosActive = true;
      setBuzzer(true);
      Serial.println("SOS ON (auto because HARD IMPACT).");
    }
    // reset freefall state
    inFreefall = false;
    return;
  }

  // Freefall detection
  if (!inFreefall) {
    if (mag <= FREEFALL_THRESHOLD_G) {
      inFreefall = true;
      freefallStartMs = now;
      Serial.printf("POTENTIAL FREEFALL start (mag=%.2f g)\n", mag);
    }
  } else {
    // still in freefall window
    if (mag <= FREEFALL_THRESHOLD_G) {
      // still freefall
      if (now - freefallStartMs >= FREEFALL_MIN_MS) {
        // confirmed short freefall period, now wait for impact in window
        // Wait in next loops to see impact event
      }
    } else {
      // magnitude rose above freefall threshold -> potential impact
      if ((now - freefallStartMs) <= IMPACT_WINDOW_MS) {
        if (mag >= IMPACT_THRESHOLD_G) {
          // final trigger: freefall followed by impact
          Serial.printf("FALL detected (freefall->impact), mag impact=%.2f g\n", mag);
          if (!sosActive) {
            sosActive = true;
            setBuzzer(true);
            Serial.println("SOS ON (auto because FALL DETECTED).");
          }
          inFreefall = false;
          return;
        } else {
          // magnitude rose but not enough for impact: clear freefall
          inFreefall = false;
        }
      } else {
        // timeout window expired
        inFreefall = false;
      }
    }

    // if a while has passed without impact, reset freefall
    if ((now - freefallStartMs) > IMPACT_WINDOW_MS) {
      inFreefall = false;
    }
  }
}

// -------------------- Button logic (non-blocking) --------------------
void handleButton() {
  int raw = digitalRead(PIN_BUTTON);
  unsigned long now = millis();

  // Debounce
  if (raw != lastButtonRead) {
    lastButtonChangeMs = now;
    lastButtonRead = raw;
  }
  if ((now - lastButtonChangeMs) < DEBOUNCE_MS) return;

  // button is active low (pressed -> LOW)
  if (raw == LOW && !buttonPressedState) {
    // button just pressed
    buttonPressedState = true;
    buttonDownMs = now;
    Serial.println("BUTTON PRESSED (down)");
  } else if (raw == HIGH && buttonPressedState) {
    // button released
    unsigned long held = now - buttonDownMs;
    buttonPressedState = false;
    Serial.printf("BUTTON RELEASED (held %.0f ms)\n", (float)held);

    if (held >= LONG_PRESS_MS) {
      // long press finished -> set SOS ON
      if (!sosActive) {
        sosActive = true;
        setBuzzer(true);
        Serial.println("SOS ON (manual long-press).");
      } else {
        Serial.println("SOS already active.");
      }
    } else {
      // short press: if buzzer active -> turn off SOS/buzzer
      if (sosActive) {
        sosActive = false;
        setBuzzer(false);
        Serial.println("SOS OFF (short press while SOS active).");
      } else {
        Serial.println("Short press but SOS not active -> no action.");
      }
    }
  }

  // Also: if button remains pressed for LONG_PRESS while holding, optionally show message
  if (buttonPressedState && (now - buttonDownMs >= LONG_PRESS_MS) && (now - buttonDownMs < LONG_PRESS_MS + 200)) {
    // Just passed LONG_PRESS_MS threshold
    Serial.println("BUTTON HOLD threshold reached (3s). Keep holding to trigger SOS on release.");
  }
}

// -------------------- Loop --------------------
void loop() {
  unsigned long now = millis();

  // 1) Read MPU6050 (non-blocking manner)
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Print MPU readings periodically
  if (now - lastMPUPrint >= MPU_PRINT_INTERVAL_MS) {
    lastMPUPrint = now;
    float ax_g = (float)ax / ACCEL_SCALE;
    float ay_g = (float)ay / ACCEL_SCALE;
    float az_g = (float)az / ACCEL_SCALE;
    float gx_dps = (float)gx / GYRO_SCALE;
    float gy_dps = (float)gy / GYRO_SCALE;
    float gz_dps = (float)gz / GYRO_SCALE;

    Serial.printf("MPU: ax=%6d (%.2fg), ay=%6d (%.2fg), az=%6d (%.2fg) | gx=%6d (%.1f dps), gy=%6d (%.1f dps), gz=%6d (%.1f dps)\n",
                  ax, ax_g, ay, ay_g, az, az_g, gx, gx_dps, gy, gy_dps, gz, gz_dps);
  }

  // 2) Process fall detection
  processFallDetection(ax, ay, az);

  // 3) Handle button input
  handleButton();

  // 4) Read GPS serial and feed TinyGPS++
  while (SerialGPS.available() > 0) {
    char c = SerialGPS.read();
    gps.encode(c);
    // Optionally, echo raw NMEA to serial for debugging:
    // Serial.write(c);
  }

  // Print GPS summary periodically
  if (now - lastGPSPrint >= GPS_PRINT_INTERVAL_MS) {
    lastGPSPrint = now;
    if (gps.location.isValid()) {
      Serial.printf("GPS: lat=%.6f, lng=%.6f, sats=%d, hdop=%.1f\n",
                    gps.location.lat(), gps.location.lng(), gps.satellites.value(), gps.hdop.hdop());
    } else {
      Serial.println("GPS: no fix yet...");
    }
    if (gps.time.isValid()) {
      Serial.printf("GPS Time: %02d:%02d:%02d UTC\n", gps.time.hour(), gps.time.minute(), gps.time.second());
    }
  }

  // 5) Manage buzzer/SOS (if sosActive but buzzer is handled earlier)
  // (buzzer On is simply a state variable; already set whenever sosActive toggled)
  // Here we keep buzzer in sync with sosActive (in case external code changed)
  if (sosActive && !buzzerOn) setBuzzer(true);
  if (!sosActive && buzzerOn) setBuzzer(false);

  // small yield to free RTOS tasks
  delay(5);
}
