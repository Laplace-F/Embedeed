/*  Smart Safety Helmet - ESP32 + GPS + MPU6050 + MQTT (JSON)
    - Startup beep (2x, non-blocking)
    - Fall detection
    - GPS NEO-6M
    - MPU6050
    - MQTT publish JSON
    - Non-blocking loop
*/

#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050.h"
#include <TinyGPS++.h>
#include <WiFi.h>
#include <PubSubClient.h>

// -------------------- WIFI CONFIG --------------------
const char* WIFI_SSID = "YOUR_WIFI";
const char* WIFI_PASS = "YOUR_PASS";

// -------------------- MQTT CONFIG --------------------
const char* MQTT_SERVER = "test.mosquitto.org";
const int   MQTT_PORT   = 1883;

WiFiClient espClient;
PubSubClient mqtt(espClient);

// -------------------- PIN DEFINITIONS --------------------
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_BUZZER = 25;
const int PIN_BUTTON = 13;
const int GPS_RX_PIN = 16;
const int GPS_TX_PIN = 17;

// -------------------- MPU6050 --------------------
MPU6050 mpu(0x68);
int16_t ax, ay, az, gx, gy, gz;

const int16_t OFFSET_XA = -4775;
const int16_t OFFSET_YA = -1791;
const int16_t OFFSET_ZA = 1205;
const int16_t OFFSET_XG = 102;
const int16_t OFFSET_YG = -34;
const int16_t OFFSET_ZG = 34;

const float ACCEL_SCALE = 16384.0;
const float GYRO_SCALE  = 131.0;

// -------------------- GPS --------------------
TinyGPSPlus gps;
HardwareSerial SerialGPS(2);

// -------------------- Fall detection --------------------
const float FREEFALL_THRESHOLD_G = 0.9;
const unsigned long FREEFALL_MIN_MS = 80;
const float IMPACT_THRESHOLD_G = 1.5;
const unsigned long IMPACT_WINDOW_MS = 1200;
const float HARD_IMPACT_G = 2.0;

bool inFreefall = false;
unsigned long freefallStartMs = 0;
bool sosActive = false;
bool buzzerOn = false;

// -------------------- Button --------------------
unsigned long buttonDownMs = 0;
bool buttonPressedState = false;
const unsigned long LONG_PRESS_MS = 3000;
const unsigned long DEBOUNCE_MS = 50;

unsigned long lastButtonChangeMs = 0;
int lastButtonRead = HIGH;
bool longPressTriggered = false;

// -------------------- Timers --------------------
unsigned long lastMPUPrint   = 0;
unsigned long lastGPSPrint   = 0;
unsigned long lastMQTTPublish = 0;

const unsigned long MPU_PRINT_INTERVAL_MS = 200;
const unsigned long GPS_PRINT_INTERVAL_MS = 1000;
const unsigned long MQTT_INTERVAL_MS      = 1000;

// -------------------- Startup beep (non-blocking) ---------------
bool startupBeepDone = false;
unsigned long startupBeepTimer = 0;
int startupBeepStage = 0;

// ----------------------------------------------------
// -------------------- HELPER FUNCTIONS --------------
// ----------------------------------------------------

float accelMagnitudeG(int16_t ax, int16_t ay, int16_t az) {
  float xg = ax / ACCEL_SCALE;
  float yg = ay / ACCEL_SCALE;
  float zg = az / ACCEL_SCALE;
  return sqrt(xg*xg + yg*yg + zg*zg);
}

void setBuzzer(bool on) {
  buzzerOn = on;
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// -------------------- WIFI --------------------
void connectWiFi() {
  Serial.print("Connecting to WiFi...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
}

// -------------------- MQTT --------------------
void connectMQTT() {
  while (!mqtt.connected()) {
    Serial.print("Connecting to MQTT...");
    if (mqtt.connect("SmartHelmetESP32")) {
      Serial.println("connected!");
    } else {
      Serial.print("failed, rc=");
      Serial.println(mqtt.state());
      delay(2000);
    }
  }
}

// -------------------- GPS Print (Serial only) ------
void displayLocationInfo() {
  Serial.println("-------------------------------------");
  Serial.println(" Location Info:");

  if (gps.location.isValid()) {
    Serial.print("Latitude:  ");
    Serial.println(gps.location.lat(), 6);
    Serial.print("Longitude: ");
    Serial.println(gps.location.lng(), 6);
  } else {
    Serial.println("Latitude: Invalid");
    Serial.println("Longitude: Invalid");
  }

  Serial.print("Satellites: ");
  Serial.println(gps.satellites.value());
  Serial.println("-------------------------------------");
}

// -------------------- FALL DETECTION --------------------
void processFallDetection(int16_t ax, int16_t ay, int16_t az) {
  float mag = accelMagnitudeG(ax, ay, az);
  unsigned long now = millis();

  if (mag >= HARD_IMPACT_G) {
    if (!sosActive) {
      sosActive = true;
      setBuzzer(true);
    }
    inFreefall = false;
    return;
  }

  if (!inFreefall) {
    if (mag <= FREEFALL_THRESHOLD_G) {
      inFreefall = true;
      freefallStartMs = now;
    }
  } else {
    if (mag <= FREEFALL_THRESHOLD_G) {
      if (now - freefallStartMs >= FREEFALL_MIN_MS) {}
    } else {
      if ((now - freefallStartMs) <= IMPACT_WINDOW_MS && mag >= IMPACT_THRESHOLD_G) {
        if (!sosActive) {
          sosActive = true;
          setBuzzer(true);
        }
        inFreefall = false;
        return;
      } else {
        inFreefall = false;
      }
    }
    if ((now - freefallStartMs) > IMPACT_WINDOW_MS) inFreefall = false;
  }
}

// -------------------- BUTTON --------------------
void handleButton() {
  int raw = digitalRead(PIN_BUTTON);
  unsigned long now = millis();

  if (raw != lastButtonRead) {
    lastButtonChangeMs = now;
    lastButtonRead = raw;
  }
  if ((now - lastButtonChangeMs) < DEBOUNCE_MS) return;

  if (raw == LOW && !buttonPressedState) {
    buttonPressedState = true;
    buttonDownMs = now;
    longPressTriggered = false;

  } else if (raw == HIGH && buttonPressedState) {
    unsigned long held = now - buttonDownMs;
    buttonPressedState = false;

    if (!longPressTriggered) {
      if (held < LONG_PRESS_MS) {
        if (sosActive) {
          sosActive = false;
          setBuzzer(false);
        }
      }
    }
  }

  if (buttonPressedState && !longPressTriggered && (now - buttonDownMs >= LONG_PRESS_MS)) {
    longPressTriggered = true;
    if (!sosActive) {
      sosActive = true;
      setBuzzer(true);
    }
  }
}

// -------------------- STARTUP BEEP (NON-BLOCKING) --------------
void handleStartupBeep() {
  if (startupBeepDone) return;

  unsigned long now = millis();

  switch (startupBeepStage) {
    case 0:
      digitalWrite(PIN_BUZZER, HIGH);
      startupBeepTimer = now;
      startupBeepStage = 1;
      break;

    case 1:
      if (now - startupBeepTimer >= 120) {
        digitalWrite(PIN_BUZZER, LOW);
        startupBeepTimer = now;
        startupBeepStage = 2;
      }
      break;

    case 2:
      if (now - startupBeepTimer >= 120) {
        digitalWrite(PIN_BUZZER, HIGH);
        startupBeepTimer = now;
        startupBeepStage = 3;
      }
      break;

    case 3:
      if (now - startupBeepTimer >= 120) {
        digitalWrite(PIN_BUZZER, LOW);
        startupBeepDone = true;
      }
      break;
  }
}

// ----------------------------------------------------
// -------------------- SETUP -------------------------
// ----------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("Smart Safety Helmet - Starting...");

  Wire.begin(PIN_SDA, PIN_SCL);
  mpu.initialize();

  mpu.setXAccelOffset(OFFSET_XA);
  mpu.setYAccelOffset(OFFSET_YA);
  mpu.setZAccelOffset(OFFSET_ZA);
  mpu.setXGyroOffset(OFFSET_XG);
  mpu.setYGyroOffset(OFFSET_YG);
  mpu.setZGyroOffset(OFFSET_ZG);

  SerialGPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  digitalWrite(PIN_BUZZER, LOW);

  connectWiFi();
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);

  Serial.println("Setup complete.");
}

// ----------------------------------------------------
// -------------------- MAIN LOOP ---------------------
// ----------------------------------------------------
void loop() {
  unsigned long now = millis();

  handleStartupBeep();

  if (!mqtt.connected()) connectMQTT();
  mqtt.loop();

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  if (now - lastMPUPrint >= MPU_PRINT_INTERVAL_MS) {
    lastMPUPrint = now;
    Serial.printf("MPU: ax=%d ay=%d az=%d\n", ax, ay, az);
  }

  processFallDetection(ax, ay, az);
  handleButton();

  while (SerialGPS.available() > 0) gps.encode(SerialGPS.read());

  if (now - lastGPSPrint >= GPS_PRINT_INTERVAL_MS) {
    lastGPSPrint = now;
    displayLocationInfo();
  }

  if (sosActive && !buzzerOn) setBuzzer(true);
  if (!sosActive && buzzerOn) setBuzzer(false);

  // -------------------- MQTT PUBLISH --------------------
  if (now - lastMQTTPublish >= MQTT_INTERVAL_MS) {
    lastMQTTPublish = now;

    char mpuJSON[150];
    sprintf(mpuJSON,
      "{\"ax\":%d,\"ay\":%d,\"az\":%d}",
      ax, ay, az
    );
    mqtt.publish("helmet/mpu", mpuJSON);

    char gpsJSON[200];
    sprintf(gpsJSON,
      "{\"lat\":%.6f,\"lng\":%.6f,\"sat\":%d}",
      gps.location.lat(),
      gps.location.lng(),
      gps.satellites.value()
    );
    mqtt.publish("helmet/gps", gpsJSON);

    char statusJSON[50];
    sprintf(statusJSON,
      "{\"sos\":%s}",
      sosActive ? "true" : "false"
    );
    mqtt.publish("helmet/status", statusJSON);
  }

}
