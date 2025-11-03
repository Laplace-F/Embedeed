// Smart Safety Helmet - MPU6050 fall detection + Neo-6M GPS + Buzzer + SOS button
// For ESP32 DOIT (HW Serial2 for GPS: RX2=16, TX2=17)
// Requires: I2Cdev, MPU6050, TinyGPSPlus

#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050.h"
#include <TinyGPSPlus.h>

// ---------- PIN ASSIGNMENTS ----------
#define PIN_BUZZER    25    // active buzzer + -> GPIO25, - -> GND
#define PIN_BUTTON    13    // push button (use INPUT_PULLUP, active LOW)
#define SDA_PIN       21    // I2C SDA
#define SCL_PIN       22    // I2C SCL
#define GPS_RX_PIN    16    // GPS TX -> ESP32 RX2 (Serial2 RX)
#define GPS_TX_PIN    17    // GPS RX <- ESP32 TX2 (Serial2 TX)

// ---------- MPU6050 INSTANCE ----------
MPU6050 accelgyro(0x68);

// Use the offsets you have calibrated
const int16_t OFF_XA = -4775;
const int16_t OFF_YA = -1791;
const int16_t OFF_ZA = 1205;
const int16_t OFF_XG = 102;
const int16_t OFF_YG = -34;
const int16_t OFF_ZG = 34;

// ---------- GPS ----------
TinyGPSPlus gps;
HardwareSerial SerialGPS(2); // Serial2

// ---------- FALL DETECTION PARAMETERS ----------
const float G_SCALE = 16384.0f; // MPU6050 accel LSB/g for ±2g (default)
// thresholds (tweak these in field tests)
const float TH_FREEFALL_G = 0.6f;      // below this -> possible freefall (g)
const float TH_IMPACT_G = 2.5f;        // above this shortly after -> impact (g)
const unsigned long FREEFALL_MAX_MS = 1500; // time window between freefall and impact

// immediate high-impact detection
const float TH_HARD_IMPACT_G = 4.0f;   // immediate impact threshold -> treat as fall

// sampling
unsigned long lastMPUread = 0;
const unsigned long MPU_INTERVAL_MS = 20; // 50 Hz sampling

// state and timers
bool possibleFreefall = false;
unsigned long freefallStart = 0;

bool sosActive = false;
bool buzzerOn = false;

// ---------- BUTTON (SOS / mute) ----------
unsigned long buttonPressedAt = 0;
bool buttonWasPressed = false;
const unsigned long HOLD_SOS_MS = 3000;
const unsigned long DEBOUNCE_MS = 50;
unsigned long lastButtonChange = 0;

// ---------- Helper for buzzer ----------
void buzzerSet(bool on) {
  buzzerOn = on;
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// ---------- Init ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("Smart Safety Helmet - Booting..."));

  // pins
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP); // active LOW

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // MPU init
  Serial.println(F("Initializing MPU6050..."));
  accelgyro.initialize();
  delay(200);
  if (!accelgyro.testConnection()) {
    Serial.println(F("MPU6050 connection FAILED! Check wiring."));
    // don't hang; continue but MPU data invalid
  } else {
    Serial.println(F("MPU6050 OK"));
  }

  // set offsets (from calibration)
  accelgyro.setXAccelOffset(OFF_XA);
  accelgyro.setYAccelOffset(OFF_YA);
  accelgyro.setZAccelOffset(OFF_ZA);
  accelgyro.setXGyroOffset(OFF_XG);
  accelgyro.setYGyroOffset(OFF_YG);
  accelgyro.setZGyroOffset(OFF_ZG);
  Serial.println(F("Applied MPU offsets."));

  // Configure MPU sample rate / DLPF if desired (optional)
  // accelgyro.setRate(...); accelgyro.setFullScaleAccelRange(...); etc.

  // GPS Serial (HardwareSerial 2)
  SerialGPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println(F("GPS serial (Serial2) started @ 9600 baud."));

  // initial state
  possibleFreefall = false;
  sosActive = false;
  buzzerSet(false);
}

// ---------- Read MPU6050 and detect fall ----------
void handleMPU() {
  if (millis() - lastMPUread < MPU_INTERVAL_MS) return;
  lastMPUread = millis();

  int16_t ax, ay, az, gx, gy, gz;
  accelgyro.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Convert to g
  float ax_g = (float)ax / G_SCALE;
  float ay_g = (float)ay / G_SCALE;
  float az_g = (float)az / G_SCALE;

  // resultant acceleration magnitude (g)
  float acc_g = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);

  // Debug (comment out if too verbose)
  // Serial.print("acc_g: "); Serial.println(acc_g, 3);

  unsigned long now = millis();

  // Immediate hard impact -> trigger fall
  if (acc_g >= TH_HARD_IMPACT_G) {
    Serial.println(F("[MPU] Hard impact detected -> FALL"));
    triggerFall();
    // reset freefall tracking
    possibleFreefall = false;
    return;
  }

  // Freefall detection: low magnitude below threshold
  if (!possibleFreefall) {
    if (acc_g <= TH_FREEFALL_G) {
      possibleFreefall = true;
      freefallStart = now;
      // Serial.println("[MPU] Possible freefall start");
    }
  } else {
    // we are in freefall window; look for impact spike
    if (acc_g >= TH_IMPACT_G) {
      Serial.println(F("[MPU] Impact after freefall -> FALL"));
      triggerFall();
      possibleFreefall = false;
      return;
    }
    // timeout: no impact within window => cancel
    if (now - freefallStart > FREEFALL_MAX_MS) {
      possibleFreefall = false;
      // Serial.println("[MPU] Freefall window expired");
    }
  }
}

// ---------- Trigger fall: activate SOS + buzzer + print GPS ----------
void triggerFall() {
  sosActive = true;
  // enable buzzer
  buzzerSet(true);

  Serial.println(F("=== FALL DETECTED ==="));
  printGPSonce();
  // Could add additional actions: send message, flash LED, log event
}

// ---------- Read GPS stream and handle parsing ----------
void handleGPS() {
  while (SerialGPS.available()) {
    char c = SerialGPS.read();
    gps.encode(c);
  }
  // optionally print updates periodically
  // if (gps.location.isUpdated()) { Serial.print("Lat: "); Serial.println(gps.location.lat(), 6); }
}

// Print current GPS position once (if available)
void printGPSonce() {
  if (gps.location.isValid()) {
    double lat = gps.location.lat();
    double lng = gps.location.lng();
    Serial.print(F("[GPS] Lat: ")); Serial.print(lat, 6);
    Serial.print(F("  Lon: ")); Serial.println(lng, 6);
    // Optionally print HDOP / sats
    Serial.print(F("[GPS] Sats: ")); Serial.println(gps.satellites.value());
    Serial.print(F("[GPS] HDOP: ")); if (gps.hdop.isValid()) Serial.println(gps.hdop.hdop()); else Serial.println("n/a");
  } else {
    Serial.println(F("[GPS] No fix yet."));
  }
}

// ---------- Button handling (debounced, detect hold) ----------
void handleButton() {
  bool reading = digitalRead(PIN_BUTTON) == LOW; // pressed = LOW

  unsigned long now = millis();
  if (reading != buttonWasPressed && now - lastButtonChange > DEBOUNCE_MS) {
    // state changed
    lastButtonChange = now;
    buttonWasPressed = reading;
    if (buttonWasPressed) {
      // just pressed
      buttonPressedAt = now;
    } else {
      // just released
      unsigned long held = now - buttonPressedAt;
      if (held >= HOLD_SOS_MS) {
        // handled in hold logic below; release after hold - do nothing here
      } else {
        // short press -> toggle mute if buzzer on
        Serial.println(F("[BTN] Short press detected"));
        if (buzzerOn) {
          Serial.println(F("[BTN] Muting buzzer (user)"));
          buzzerSet(false);
          // optionally keep sosActive true but muted; here we keep sosActive true
        } else {
          // if buzzer off & not sosActive, short press does nothing
          Serial.println(F("[BTN] No action (buzzer off)"));
        }
      }
    }
  }

  // If button held down and beyond hold threshold -> manual SOS
  if (buttonWasPressed) {
    unsigned long held = now - buttonPressedAt;
    if (held >= HOLD_SOS_MS) {
      // trigger manual SOS once while hold (prevent repeated triggers)
      static bool manualSosionce = false;
      if (!manualSosionce) {
        Serial.println(F("[BTN] Hold 3s detected -> Manual SOS"));
        sosActive = true;
        buzzerSet(true);
        printGPSonce();
        manualSosionce = true;
      }
    } else {
      // if released then reset manualSosionce
      // handled when button releases (see else block above) - but ensure reset if not holding
    }
  } else {
    // reset manual flag on release
    static bool manualSosionce = false;
    manualSosionce = false;
  }
}

// ---------- Optional: periodic SOS heartbeat (e.g., every 30s print GPS while sosActive) ----------
unsigned long lastSosHeartbeat = 0;
const unsigned long SOS_HEARTBEAT_MS = 30000;

void handleSosHeartbeat() {
  if (!sosActive) return;
  unsigned long now = millis();
  if (now - lastSosHeartbeat >= SOS_HEARTBEAT_MS) {
    lastSosHeartbeat = now;
    Serial.println(F("[SOS] Heartbeat - current GPS:"));
    printGPSonce();
  }
}

// ---------- Main loop ----------
void loop() {
  handleGPS();
  handleMPU();
  handleButton();
  handleSosHeartbeat();

  // small yield
  delay(2); // tiny delay to let CPU breathe; still non-blocking
}
