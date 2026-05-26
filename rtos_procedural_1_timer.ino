#define BLYNK_TEMPLATE_ID "TMPL3K9g_Hvvf"
#define BLYNK_TEMPLATE_NAME "alert"
#define BLYNK_AUTH_TOKEN "smdZ2uJnO9A2m_rwGPdKapkqolVCB_2M"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"

/* WIFI */
#define WIFI_SSID "Joshua"
#define WIFI_PASS "abcd@12345"

/* BUZZER */
#define BUZZER_PIN 25

/* I2C */
#define MPU_SDA 18
#define MPU_SCL 19
#define MAX_SDA 21
#define MAX_SCL 22

#define MPU6050_ADDR 0x68
#define MIN_IR_VALUE 25000

/* DEADLINES */
#define HEART_PERIOD   50
#define FALL_PERIOD    100
#define HEART_DEADLINE 50
#define FALL_DEADLINE  100

TwoWire I2C_1 = TwoWire(1);

/* SENSOR */
MAX30105 sensor;

long lastBeat = 0;
float beatsPerMinute = 0;
float spO2 = 0;

/* ================= PERFORMANCE ================= */

unsigned long eventTime = 0;
unsigned long responseTime = 0;

unsigned long lastHeartExec = 0;
unsigned long lastFallExec = 0;

unsigned long heartInterval = 0;
unsigned long fallInterval = 0;

int eventCount = 0;

/* ================= EVENT SYSTEM ================= */

typedef enum {
  EVENT_NONE,
  EVENT_FALL,
  EVENT_HIGH_BPM,
  EVENT_LOW_SPO2
} EventType;

typedef struct {
  EventType type;
  float value;
} EventData;

volatile bool commPending = false;
EventData currentEvent;

/* ================= HELPER ================= */

boolean mycheckForBeat(long irValue) {
  static long prevIrValue = 0;
  static boolean prevState = false;

  boolean beatDetected =
    (irValue > prevIrValue + 20) &&
    prevState &&
    (millis() - lastBeat > 300);

  prevIrValue = irValue;
  prevState = (irValue > MIN_IR_VALUE);

  return beatDetected;
}

float calculateSpO2(long redValue, long irValue) {
  float ratio = (float)redValue / (float)irValue;
  float spO2 = 110.0 - (25.0 * ratio);
  return constrain(spO2, 0.0, 100.0);
}

/* ================= COMM TASK ================= */

void comm_task() {

  if (!commPending) return;

  static unsigned long lastSend = 0;

  if (millis() - lastSend < 2000) return;

  responseTime = millis() - eventTime;

  Serial.println("\n====== PERFORMANCE ======");
  Serial.print("Response Time: "); Serial.println(responseTime);
  Serial.print("Events Count: "); Serial.println(eventCount);
  Serial.println("========================");

  // 💣 simulate network delay
  delay(500);

  switch (currentEvent.type) {

    case EVENT_FALL:
      Blynk.logEvent("fall_alert",
        String("Fall! Acc: ") + currentEvent.value);
      break;

    case EVENT_HIGH_BPM:
      Blynk.logEvent("high_bpm",
        String("BPM: ") + currentEvent.value);
      break;

    case EVENT_LOW_SPO2:
      Blynk.logEvent("low_spo2",
        String("SpO2: ") + currentEvent.value);
      break;

    default:
      break;
  }

  commPending = false;
  lastSend = millis();
}

/* ================= TRIGGER ================= */

void triggerEvent(EventType type, float value) {
  currentEvent.type = type;
  currentEvent.value = value;
  commPending = true;

  eventTime = millis();   // start response timer
  eventCount++;

  comm_task();   // interrupt-like
}

/* ================= FALL ================= */

void fall_detect() {

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 6, true);

  int16_t AccX = Wire.read() << 8 | Wire.read();
  int16_t AccY = Wire.read() << 8 | Wire.read();
  int16_t AccZ = Wire.read() << 8 | Wire.read();

  float ax = AccX / 16384.0;
  float ay = AccY / 16384.0;
  float az = AccZ / 16384.0;

  float magnitude = sqrt(ax*ax + ay*ay + az*az);

  if (magnitude > 2.0) {   // stress threshold

    Serial.println("🚨 FALL DETECTED!");

    for (int i = 0; i < 5; i++) {
      digitalWrite(BUZZER_PIN, HIGH);
      delay(200);
      digitalWrite(BUZZER_PIN, LOW);
      delay(200);
    }

    triggerEvent(EVENT_FALL, magnitude);
  }
}

/* ================= BPM ================= */

void read_bpm(long irValue) {

  if (mycheckForBeat(irValue)) {

    long delta = millis() - lastBeat;

    if (delta > 300) {
      lastBeat = millis();

      float bpm = 60 / (delta / 1000.0);

      if (bpm > 40 && bpm < 180) {
        beatsPerMinute = bpm;
      }
    }
  }

  if (beatsPerMinute > 100) {

    digitalWrite(BUZZER_PIN, HIGH);
    delay(200);
    digitalWrite(BUZZER_PIN, LOW);

    triggerEvent(EVENT_HIGH_BPM, beatsPerMinute);
  }
}

/* ================= SPO2 ================= */

void read_spo2(long redValue, long irValue) {

  spO2 = calculateSpO2(redValue, irValue);

  if (spO2 < 95) {

    for (int i = 0; i < 3; i++) {
      digitalWrite(BUZZER_PIN, HIGH);
      delay(300);
      digitalWrite(BUZZER_PIN, LOW);
      delay(200);
    }

    triggerEvent(EVENT_LOW_SPO2, spO2);
  }
}

/* ================= HEART ================= */

void read_heart() {

  sensor.check();

  if (!sensor.available()) return;

  long irValue = sensor.getIR();
  long redValue = sensor.getRed();
  sensor.nextSample();

  if (irValue < MIN_IR_VALUE) return;

  read_bpm(irValue);
  read_spo2(redValue, irValue);

  Serial.printf("BPM: %.2f | SpO2: %.2f\n", beatsPerMinute, spO2);
}

/* ================= SETUP ================= */

void setup() {

  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);

  Wire.begin(MPU_SDA, MPU_SCL);
  I2C_1.begin(MAX_SDA, MAX_SCL);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  sensor.begin(I2C_1, I2C_SPEED_FAST);
  sensor.setup(50, 4, 2, 100, 411, 8192);
  sensor.setPulseAmplitudeRed(0x3F);
  sensor.setPulseAmplitudeIR(0x3F);

  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);

  Serial.println("System Initialized");
}

/* ================= LOOP ================= */

void loop() {

  Blynk.run();

  unsigned long now = millis();

  // HEART TASK (50 ms)
  if (now - lastHeartExec >= HEART_PERIOD) {

    heartInterval = now - lastHeartExec;
    lastHeartExec = now;

    Serial.print("Heart Interval: ");
    Serial.println(heartInterval);

    if (heartInterval > HEART_DEADLINE) {
      Serial.println("❌ HEART DEADLINE MISSED");
    }

    read_heart();
  }

  // FALL TASK (100 ms)
  if (now - lastFallExec >= FALL_PERIOD) {

    fallInterval = now - lastFallExec;
    lastFallExec = now;

    Serial.print("Fall Interval: ");
    Serial.println(fallInterval);

    if (fallInterval > FALL_DEADLINE) {
      Serial.println("❌ FALL DEADLINE MISSED");
    }

    fall_detect();
  }

  comm_task();
}